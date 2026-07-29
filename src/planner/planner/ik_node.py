#!/usr/bin/env python3
"""轻量级逆运动学求解节点。

加载 MuJoCo 模型用于运动学计算（不跑物理仿真），订阅目标末端位姿，
通过 DLS（阻尼最小二乘）雅可比迭代求解关节角度，直接发布关节指令。

与 MoveIt plan_node 话题兼容（相同的 target_pose 话题），
但省去 MoveGroup action 的 IPC 开销，适合 RL 训练时的高频调用。

核心约束：``max_delta`` 限制每步关节角变化上限，确保解在当前位置邻域内。

话题:
    输入:
        left_arm/target_pose   (PoseStamped)  — 左臂末端目标位姿
        right_arm/target_pose  (PoseStamped)  — 右臂末端目标位姿
        /sim/joint_states/left_arm  (ArmJoints)  — 左臂当前关节状态
        /sim/joint_states/right_arm (ArmJoints)  — 右臂当前关节状态
    输出:
        /joint_command/left_arm   (ArmJoints)  — 左臂关节指令
        /joint_command/right_arm  (ArmJoints)  — 右臂关节指令

参数:
    max_delta        (double, 默认 0.1)   — 每步关节角变化上限 (rad)
    damping          (double, 默认 0.1)   — DLS 阻尼因子
    max_iterations   (int, 默认 50)       — IK 迭代次数上限
    tolerance_pos    (double, 默认 0.001) — 位置收敛阈值 (m)
    tolerance_ori    (double, 默认 0.01)  — 朝向收敛阈值 (rad)
    nullspace_gain   (double, 默认 0.05)  — 零空间拉回当前姿态的强度
    position_gain    (double, 默认 1.0)   — 位置误差增益
    orientation_gain (double, 默认 0.5)   — 朝向误差增益
"""

import os
import numpy as np
import mujoco

from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped
from msgs.msg import ArmJoints
import rclpy
from rclpy.node import Node


# ── 臂关节名称（MJCF 中的命名）──
ARM_JOINT_NAMES = [
    "shoulder_pitch",   # 格式化为 shoulder_pitch_{side}_joint
    "shoulder_roll",
    "shoulder_yaw",
    "elbow_pitch",
    "elbow_yaw",
    "wrist_pitch",
    "wrist_roll",
]

# TCP 在 wrist_roll 体坐标系下的偏移（来自 MJCF geom 定义）
TCP_OFFSET = {
    "left":  np.array([0.0,  3.5454e-05, -0.084799]),
    "right": np.array([0.0, -3.5405e-05, -0.084799]),
}


# ── 辅助：四元数运算 ──

def _quat_multiply(q1, q2):
    """四元数乘法 q1 * q2（q = [x, y, z, w]）。"""
    x1, y1, z1, w1 = q1
    x2, y2, z2, w2 = q2
    return np.array([
        w1*x2 + x1*w2 + y1*z2 - z1*y2,
        w1*y2 - x1*z2 + y1*w2 + z1*x2,
        w1*z2 + x1*y2 - y1*x2 + z1*w2,
        w1*w2 - x1*x2 - y1*y2 - z1*z2,
    ])


def _quat_conjugate(q):
    """四元数共轭。"""
    return np.array([-q[0], -q[1], -q[2], q[3]])


def _orientation_error(q_current, q_target):
    """计算朝向误差（轴角形式，与角速度雅可比兼容）。

    q_err = q_target * q_current^{-1}，
    返回 θ·axis ∈ ℝ³。
    """
    q_curr_conj = _quat_conjugate(q_current)
    q_err = _quat_multiply(q_target, q_curr_conj)
    v = q_err[:3]     # 向量部分
    w = q_err[3]      # 标量部分
    norm_v = float(np.linalg.norm(v))
    if norm_v < 1e-12:
        return np.zeros(3)
    theta = 2.0 * np.arctan2(norm_v, float(w))
    # 限制到 [-π, π]
    if theta > np.pi:
        theta -= 2.0 * np.pi
    elif theta < -np.pi:
        theta += 2.0 * np.pi
    return theta * v / norm_v


# ── 主节点 ──

class IKNode(Node):
    """轻量级 IK 节点：订阅目标位姿 → 求解关节角 → 发布关节指令。"""

    def __init__(self):
        super().__init__("ik_node")

        # ── 加载 MuJoCo 模型 ──
        model_path = self._resolve_model_path()
        self.get_logger().info(f"加载模型: {model_path}")
        self._model = mujoco.MjModel.from_xml_path(model_path)
        self._data = mujoco.MjData(self._model)

        # ── 臂关节映射 ──
        self._arm_info = {
            "left":  self._build_arm_info("l"),
            "right": self._build_arm_info("r"),
        }

        # ── 末端体 ID ──
        self._wrist_body = {
            "left":  mujoco.mj_name2id(self._model,
                         mujoco.mjtObj.mjOBJ_BODY, "wrist_roll_l_link"),
            "right": mujoco.mj_name2id(self._model,
                         mujoco.mjtObj.mjOBJ_BODY, "wrist_roll_r_link"),
        }

        # ── 当前关节状态 ──
        self._current_q = {
            "left":  np.zeros(7),
            "right": np.zeros(7),
        }
        self._state_received = {"left": False, "right": False}

        # ── 参数 ──
        self.declare_parameter("max_delta", 0.1)
        self.declare_parameter("damping", 0.1)
        self.declare_parameter("max_iterations", 100)
        self.declare_parameter("tolerance_pos", 0.001)
        self.declare_parameter("tolerance_ori", 0.01)
        self.declare_parameter("nullspace_gain", 0.05)
        self.declare_parameter("position_gain", 1.0)
        self.declare_parameter("orientation_gain", 0.5)

        # ── 状态订阅 ──
        self._sub_left_state = self.create_subscription(
            ArmJoints, "/sim/joint_states/left_arm",
            lambda m: self._on_state(m, "left"), 10)
        self._sub_right_state = self.create_subscription(
            ArmJoints, "/sim/joint_states/right_arm",
            lambda m: self._on_state(m, "right"), 10)

        # ── 位姿订阅 ──
        self._sub_left_pose = self.create_subscription(
            PoseStamped, "left_arm/target_pose",
            lambda m: self._on_target(m, "left"), 10)
        self._sub_right_pose = self.create_subscription(
            PoseStamped, "right_arm/target_pose",
            lambda m: self._on_target(m, "right"), 10)

        # ── 指令发布 ──
        self._pub_left = self.create_publisher(
            ArmJoints, "/joint_command/left_arm", 10)
        self._pub_right = self.create_publisher(
            ArmJoints, "/joint_command/right_arm", 10)

        self.get_logger().info(
            "IK 节点已就绪 | "
            "订阅 left_arm/target_pose right_arm/target_pose | "
            "发布 /joint_command/{left_arm,right_arm}"
        )

    # ── 模型路径解析 ──

    @staticmethod
    def _resolve_model_path() -> str:
        """从 planner 包 share 目录推算 workspace 根目录下的 robot_model。"""
        share = get_package_share_directory("planner")
        ws_root = os.path.abspath(
            os.path.join(share, "..", "..", "..", ".."))
        # 优先使用含摄像头的机器人模型（不需场景物体）
        model_path = os.path.join(
            ws_root, "robot_model", "tianyi2_with_camera.xml")
        if os.path.isfile(model_path):
            return model_path
        # 回退：合并后的场景模型
        fallback = os.path.join(
            ws_root, "robot_model", "scene_with_robot.xml")
        if os.path.isfile(fallback):
            return fallback
        raise FileNotFoundError(
            f"找不到 MuJoCo 模型: {model_path} 或 {fallback}")

    # ── 臂关节信息 ──

    def _build_arm_info(self, side: str) -> dict:
        """构建单臂的关节映射信息。

        Returns:
            dict with keys:
                qpos_addrs  (np.ndarray, 7) — qpos 索引
                dof_addrs   (np.ndarray, 7) — dof 索引（雅可比列号）
                limits_lo   (np.ndarray, 7) — 下限
                limits_hi   (np.ndarray, 7) — 上限
        """
        qpos_addrs = []
        dof_addrs = []
        limits_lo = []
        limits_hi = []
        for name_base in ARM_JOINT_NAMES:
            full_name = f"{name_base}_{side}_joint"
            jid = mujoco.mj_name2id(
                self._model, mujoco.mjtObj.mjOBJ_JOINT, full_name)
            if jid < 0:
                raise ValueError(f"找不到关节: {full_name}")
            qpos_addrs.append(int(self._model.jnt_qposadr[jid]))
            dof_addrs.append(int(self._model.jnt_dofadr[jid]))
            limits_lo.append(float(self._model.jnt_range[jid][0]))
            limits_hi.append(float(self._model.jnt_range[jid][1]))
        return {
            "qpos_addrs": np.array(qpos_addrs, dtype=np.int32),
            "dof_addrs":  np.array(dof_addrs, dtype=np.int32),
            "limits_lo":  np.array(limits_lo, dtype=np.float64),
            "limits_hi":  np.array(limits_hi, dtype=np.float64),
        }

    # ── 回调 ──

    def _on_state(self, msg: ArmJoints, side: str):
        """记录当前关节状态。"""
        self._current_q[side] = np.array([
            msg.shoulder_pitch,
            msg.shoulder_roll,
            msg.shoulder_yaw,
            msg.elbow_pitch,
            msg.elbow_yaw,
            msg.wrist_pitch,
            msg.wrist_roll,
        ], dtype=np.float64)
        self._state_received[side] = True

    def _on_target(self, msg: PoseStamped, side: str):
        """收到目标位姿，求解并发布关节指令。"""
        if not self._state_received[side]:
            self.get_logger().warn(
                f"[{side}] 尚未收到关节状态，跳过"),
            return

        q_sol, converged = self._solve_ik(msg, side)
        if q_sol is None:
            self.get_logger().warn(f"[{side}] IK 未收敛")
            return

        self._publish_command(q_sol, side)

        if converged:
            p = msg.pose.position
            self.get_logger().debug(
                f"[{side}] IK 收敛 → ({p.x:.3f}, {p.y:.3f}, {p.z:.3f})")
        else:
            p = msg.pose.position
            self.get_logger().warn(
                f"[{side}] IK 未完全收敛 → ({p.x:.3f}, {p.y:.3f}, {p.z:.3f}) "
                f"(已达最大迭代次数)")

    # ── IK 求解 ──

    def _solve_ik(self, target_pose: PoseStamped, side: str) -> tuple:
        """DLS + 零空间优化求解逆运动学。

        Returns:
            (q_solution, converged): 关节角 (7,) 和是否收敛
        """
        info = self._arm_info[side]
        qpos_addrs = info["qpos_addrs"]
        dof_addrs  = info["dof_addrs"]
        lo = info["limits_lo"]
        hi = info["limits_hi"]
        wrist_body = self._wrist_body[side]
        tcp_offset = TCP_OFFSET[side]

        q = self._current_q[side].copy()

        # 目标
        tp = target_pose.pose
        target_pos = np.array([tp.position.x, tp.position.y,
                               tp.position.z], dtype=np.float64)
        target_quat = np.array([tp.orientation.x, tp.orientation.y,
                                tp.orientation.z, tp.orientation.w],
                               dtype=np.float64)

        max_iter = self.get_parameter("max_iterations").value
        damping = self.get_parameter("damping").value
        tol_pos = self.get_parameter("tolerance_pos").value
        tol_ori = self.get_parameter("tolerance_ori").value
        max_delta = self.get_parameter("max_delta").value
        ns_gain = self.get_parameter("nullspace_gain").value
        k_pos = self.get_parameter("position_gain").value
        k_ori = self.get_parameter("orientation_gain").value

        q0 = q.copy()   # 起始姿态，用于零空间约束

        converged = False
        for _ in range(max_iter):
            # ── 写入 qpos → 前向运动学 ──
            for i, addr in enumerate(qpos_addrs):
                self._data.qpos[addr] = q[i]
            mujoco.mj_forward(self._model, self._data)

            # ── 当前末端位姿 ──
            body_pos = self._data.xpos[wrist_body].copy()
            # MuJoCo xmat 按列主序存储，reshape(3,3,order='F') 恢复标准旋转矩阵
            body_rot = self._data.xmat[wrist_body].copy().reshape(3, 3, order='F')
            # TCP 偏移转到世界系
            ee_pos = body_pos + body_rot @ tcp_offset

            # 末端朝向四元数（从旋转矩阵恢复）
            ee_quat = self._rotmat_to_quat(body_rot)

            # ── 位姿误差 ──
            raw_pos_err = target_pos - ee_pos
            raw_ori_err = _orientation_error(ee_quat, target_quat)

            # ── 收敛检查（用原始误差）──
            if (float(np.linalg.norm(raw_pos_err)) < tol_pos and
                    float(np.linalg.norm(raw_ori_err)) < tol_ori):
                converged = True
                break

            # 应用增益后的误差用于 DLS 求解
            pos_err = k_pos * raw_pos_err
            ori_err = k_ori * raw_ori_err
            error_6d = np.concatenate([pos_err, ori_err])  # (6,)

            # ── 雅可比 ──
            # 位置雅可比：解析计算（mj_jac 位置部分已验证正确）
            jacp = np.zeros((3, self._model.nv), dtype=np.float64)
            jacr_dummy = np.zeros((3, self._model.nv), dtype=np.float64)
            mujoco.mj_jac(self._model, self._data,
                          jacp, jacr_dummy, ee_pos, wrist_body)
            Jp = jacp[:, dof_addrs]  # 3×7

            # 朝向雅可比：数值差分（mj_jac 朝向部分存在符号/精度问题）
            Jr = np.zeros((3, 7), dtype=np.float64)
            eps_jac = 1e-5
            saved_qpos = np.array(
                [self._data.qpos[a] for a in qpos_addrs], dtype=np.float64)
            body_rot_0 = body_rot.copy()
            for j in range(7):
                self._data.qpos[qpos_addrs[j]] += eps_jac
                mujoco.mj_forward(self._model, self._data)
                br_p = self._data.xmat[wrist_body].copy().reshape(
                    3, 3, order='F')
                self._data.qpos[qpos_addrs[j]] = saved_qpos[j]
                # 旋转增量（世界系）：R_w = br_p @ br_0^T
                R_w = br_p @ body_rot_0.T
                Jr[:, j] = np.array([
                    R_w[2, 1] - R_w[1, 2],
                    R_w[0, 2] - R_w[2, 0],
                    R_w[1, 0] - R_w[0, 1],
                ], dtype=np.float64) / (2.0 * eps_jac)
            # 恢复 qpos
            for i, a in enumerate(qpos_addrs):
                self._data.qpos[a] = saved_qpos[i]

            jac = np.vstack([Jp, Jr])  # 6×7

            # ── DLS（增广矩阵形式，避免 JJ^T 平方条件数）──
            # min ½ |J·dq − e|² + ½·λ²·|dq|²
            # ⇔ |[J; λI] dq − [e; 0]|²
            aug_J = np.vstack([jac, damping * np.eye(7)])
            aug_err = np.concatenate([error_6d, np.zeros(7)])
            delta_q = np.linalg.lstsq(aug_J, aug_err, rcond=None)[0]

            # ── 零空间优化：拉向起始姿态 ──
            # N = I - J^+ J (7×7)
            J_pinv = np.linalg.lstsq(jac, np.eye(6), rcond=None)[0]   # 7×6
            null_space = np.eye(7) - J_pinv @ jac
            delta_ns = ns_gain * (null_space @ (q0 - q))

            delta_q += delta_ns

            # ── 裁剪每步变化 ──
            delta_q = np.clip(delta_q, -max_delta, max_delta)

            # ── 更新 ──
            q = q + delta_q

            # ── 关节限位裁剪 ──
            q = np.clip(q, lo, hi)

        return q, converged

    # ── 旋转矩阵 → 四元数 ──

    @staticmethod
    def _rotmat_to_quat(R: np.ndarray) -> np.ndarray:
        """3×3 旋转矩阵（列=基向量）→ 四元数 [x, y, z, w]。"""
        tr = float(np.trace(R))
        if tr > 0:
            s = np.sqrt(tr + 1.0) * 2.0
            w = 0.25 * s
            x = (R[2, 1] - R[1, 2]) / s
            y = (R[0, 2] - R[2, 0]) / s
            z = (R[1, 0] - R[0, 1]) / s
        elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
            s = np.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2.0
            w = (R[2, 1] - R[1, 2]) / s
            x = 0.25 * s
            y = (R[0, 1] + R[1, 0]) / s
            z = (R[0, 2] + R[2, 0]) / s
        elif R[1, 1] > R[2, 2]:
            s = np.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2.0
            w = (R[0, 2] - R[2, 0]) / s
            x = (R[0, 1] + R[1, 0]) / s
            y = 0.25 * s
            z = (R[1, 2] + R[2, 1]) / s
        else:
            s = np.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2.0
            w = (R[1, 0] - R[0, 1]) / s
            x = (R[0, 2] + R[2, 0]) / s
            y = (R[1, 2] + R[2, 1]) / s
            z = 0.25 * s
        return np.array([x, y, z, w], dtype=np.float64)

    # ── 发布 ──

    def _publish_command(self, q: np.ndarray, side: str):
        """发布 ArmJoints 指令。"""
        msg = ArmJoints()
        msg.shoulder_pitch = float(q[0])
        msg.shoulder_roll  = float(q[1])
        msg.shoulder_yaw   = float(q[2])
        msg.elbow_pitch    = float(q[3])
        msg.elbow_yaw      = float(q[4])
        msg.wrist_pitch    = float(q[5])
        msg.wrist_roll     = float(q[6])
        if side == "left":
            self._pub_left.publish(msg)
        else:
            self._pub_right.publish(msg)


# ── 入口 ──

def main(args=None):
    rclpy.init(args=args)
    node = IKNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
