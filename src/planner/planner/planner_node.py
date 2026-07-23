#!/usr/bin/env python3
"""
MoveIt 规划节点
===============
订阅末端目标位姿 (geometry_msgs/PoseStamped), 通过逆运动学求解关节角度,
发布到 /joint_command 控制关节到达目标位姿。

架构:
    /left_arm/target_pose  ─┐
                              ├──> IK Solver ──> /joint_command (JointState)
    /right_arm/target_pose ─┘

支持:
  - 左右臂独立控制 (分别订阅不同 topic)
  - 基于 URDF 运动学链的数值 IK 求解
  - 保持身体关节不动，仅优化手臂关节

参数:
    urdf_path      - URDF 模型文件路径 (默认: robot_model/tianyi2.0_urdf_with_hands.urdf)
    ik_max_iter    - IK 最大迭代次数 (默认: 500)
    ik_tolerance   - IK 收敛容差 (默认: 1e-9)
"""

import os
import threading

import numpy as np
from geometry_msgs.msg import PoseStamped
import rclpy
from rclpy.node import Node

from msgs.msg import JointState, BodyJoints, ArmJoints, HandJoints
from planner.ik_solver import ArmIKSolver


# ── 关节名映射 (与 sim/joint.py 一致) ──────────────────

BODY_MSG_FIELDS = [
    ("first_leg_pitch",   "first_leg_pitch_joint"),
    ("second_leg_pitch",  "second_leg_pitch_joint"),
    ("waist_pitch",       "waist_pitch_joint"),
    ("waist_yaw",         "waist_yaw_joint"),
    ("head_yaw",          "head_yaw_joint"),
    ("head_pitch",        "head_pitch_joint"),
    ("head_roll",         "head_roll_joint"),
]

ARM_MSG_FIELDS = [
    ("shoulder_pitch", "shoulder_pitch_{side}_joint"),
    ("shoulder_roll",  "shoulder_roll_{side}_joint"),
    ("shoulder_yaw",   "shoulder_yaw_{side}_joint"),
    ("elbow_pitch",    "elbow_pitch_{side}_joint"),
    ("elbow_yaw",      "elbow_yaw_{side}_joint"),
    ("wrist_pitch",    "wrist_pitch_{side}_joint"),
    ("wrist_roll",     "wrist_roll_{side}_joint"),
]

HAND_MSG_FIELDS = [
    ("thumb_1",  "{side}_thumb_1_joint"),
    ("thumb_2",  "{side}_thumb_2_joint"),
    ("thumb_3",  "{side}_thumb_3_joint"),
    ("thumb_4",  "{side}_thumb_4_joint"),
    ("index_1",  "{side}_index_1_joint"),
    ("index_2",  "{side}_index_2_joint"),
    ("middle_1", "{side}_middle_1_joint"),
    ("middle_2", "{side}_middle_2_joint"),
    ("ring_1",   "{side}_ring_1_joint"),
    ("ring_2",   "{side}_ring_2_joint"),
    ("little_1", "{side}_little_1_joint"),
    ("little_2", "{side}_little_2_joint"),
]


class PlannerNode(Node):
    """基于 IK 的运动规划节点

    订阅:
      /left_arm/target_pose  (PoseStamped) — 左臂末端目标位姿
      /right_arm/target_pose (PoseStamped) — 右臂末端目标位姿
      /joint_states          (JointState)  — 当前关节状态 (用于初始猜测)

    发布:
      /joint_command              (JointState)  — 目标关节角度
      /left_arm/current_pose      (PoseStamped) — 左臂当前末端位姿 (world)
      /right_arm/current_pose     (PoseStamped) — 右臂当前末端位姿 (world)
    """

    def __init__(self):
        super().__init__("planner_node")

        # ── 参数 ──
        self.declare_parameter("urdf_path", "")
        self.declare_parameter("ik_max_iter", 500)
        self.declare_parameter("ik_tolerance", 1e-12)
        self.declare_parameter("pose_publish_rate", 50)

        urdf_path = self.get_parameter("urdf_path").value
        ik_max_iter = self.get_parameter("ik_max_iter").value
        self._ik_tolerance = self.get_parameter("ik_tolerance").value
        pose_rate = self.get_parameter("pose_publish_rate").value

        # 默认 URDF 路径
        if not urdf_path:
            ws = os.path.join(os.path.dirname(__file__), "../../..")
            urdf_path = os.path.join(
                ws, "robot_model", "tianyi2.0_urdf_with_hands.urdf"
            )
            urdf_path = os.path.normpath(urdf_path)

        if not os.path.exists(urdf_path):
            self.get_logger().error(f"URDF 文件不存在: {urdf_path}")
            raise FileNotFoundError(urdf_path)

        self.get_logger().info(f"加载 URDF: {urdf_path}")

        # ── IK 求解器 ──
        # 左右臂运动链: 从 waist_yaw_link (躯干) 到末端 tcp
        self._left_solver = ArmIKSolver(
            urdf_path, end_link="left_tcp_link", root_link="waist_yaw_link"
        )
        self._right_solver = ArmIKSolver(
            urdf_path, end_link="right_tcp_link", root_link="waist_yaw_link"
        )
        # 身体运动链: base → waist_yaw_link (用于坐标系变换)
        self._body_solver = ArmIKSolver(
            urdf_path, end_link="waist_yaw_link", root_link="base"
        )

        self._ik_max_iter = ik_max_iter

        self.get_logger().info(
            f"左臂关节 ({self._left_solver.n_joints}): {self._left_solver.joint_names}"
        )
        self.get_logger().info(
            f"右臂关节 ({self._right_solver.n_joints}): {self._right_solver.joint_names}"
        )
        self.get_logger().info(
            f"身体关节 ({self._body_solver.n_joints}): {self._body_solver.joint_names}"
        )

        # ── 当前关节状态 ──
        self._lock = threading.Lock()
        self._current_state: JointState | None = None

        # ── 订阅 ──
        self._sub_left_target = self.create_subscription(
            PoseStamped, "/left_arm/target_pose",
            lambda msg: self._on_target(msg, "left"), 10,
        )
        self._sub_right_target = self.create_subscription(
            PoseStamped, "/right_arm/target_pose",
            lambda msg: self._on_target(msg, "right"), 10,
        )
        self._sub_state = self.create_subscription(
            JointState, "/joint_states", self._on_joint_state, 10,
        )

        # ── 发布 ──
        self._pub_cmd = self.create_publisher(JointState, "/joint_command", 10)
        self._pub_left_pose = self.create_publisher(PoseStamped, "/left_arm/current_pose", 10)
        self._pub_right_pose = self.create_publisher(PoseStamped, "/right_arm/current_pose", 10)

        # ── 定时发布末端位姿 ──
        period = 1.0 / pose_rate
        self._pose_timer = self.create_timer(period, self._publish_current_poses)

        self.get_logger().info("规划节点已就绪, 等待目标位姿...")

    # ── 回调 ──

    def _on_joint_state(self, msg: JointState):
        with self._lock:
            self._current_state = msg

    def _on_target(self, msg: PoseStamped, side: str):
        """接收末端目标位姿, 求解 IK 并发布关节指令"""
        solver = self._left_solver if side == "left" else self._right_solver

        # 提取目标位置和 RPY 姿态
        target_pos = np.array([
            msg.pose.position.x,
            msg.pose.position.y,
            msg.pose.position.z,
        ])
        target_rpy = _quat_to_rpy(
            msg.pose.orientation.x,
            msg.pose.orientation.y,
            msg.pose.orientation.z,
            msg.pose.orientation.w,
        )

        self.get_logger().info(
            f"收到 {'左' if side == 'left' else '右'}臂目标: "
            f"pos=({target_pos[0]:.4f}, {target_pos[1]:.4f}, {target_pos[2]:.4f}), "
            f"rpy=({np.degrees(target_rpy[0]):.1f}°, "
            f"{np.degrees(target_rpy[1]):.1f}°, {np.degrees(target_rpy[2]):.1f}°)"
        )

        # 获取当前关节角度作为初始猜测
        initial_guess = self._get_arm_angles(side)

        # 将世界坐标系 (base) 下的目标变换到躯干坐标系 (waist_yaw_link)
        target_pos_local, target_rpy_local = self._transform_to_torso(
            target_pos, target_rpy
        )

        # 求解 IK
        result = solver.ik(
            target_pos_local, target_rpy_local,
            initial_guess=initial_guess,
            max_iter=self._ik_max_iter,
            ftol=self._ik_tolerance,
            xtol=self._ik_tolerance,
            gtol=self._ik_tolerance,
        )

        if result is None:
            self.get_logger().warn(
                f"{'左' if side == 'left' else '右'}臂 IK 求解失败 — "
                f"目标可能不可达"
            )
            return

        # 验证解的质量: FK 反算末端位姿误差
        arm_pos, arm_quat = solver.fk(result)
        pos_err = np.linalg.norm(arm_pos - target_pos_local)
        # 姿态误差 (SO(3) 对数)
        from planner.ik_solver import _so3_log, _quat_to_rot, _rpy_to_rot
        R_current = _quat_to_rot(arm_quat)
        R_target = _rpy_to_rot(target_rpy_local)
        R_err = R_current @ R_target.T
        rot_err = np.linalg.norm(_so3_log(R_err))

        if pos_err > 0.02:
            self.get_logger().warn(
                f"{'左' if side == 'left' else '右'}臂 IK 解位置偏差较大: "
                f"{pos_err:.3f} m (目标在 workspace 边界附近)"
            )

        self.get_logger().info(
            f"规划成功 — "
            f"位置误差={pos_err*100:.1f}cm, 姿态误差={np.degrees(rot_err):.2f}°"
        )

        # 发布关节指令 (只更新目标臂的关节, 保持其他关节不变)
        cmd = self._build_command(result, side)
        self._pub_cmd.publish(cmd)

    # ── 坐标系变换 ──

    def _transform_to_torso(
        self, world_pos: np.ndarray, world_rpy: np.ndarray
    ) -> tuple[np.ndarray, np.ndarray]:
        """将目标从世界 (base) 坐标系变换到躯干 (waist_yaw_link) 坐标系"""
        body_angles = self._get_body_angles()

        # 仅使用前 4 个身体关节 (腿 + 腰, 不包括头)
        # 躯干变换只需 first_leg_pitch, second_leg_pitch, waist_pitch, waist_yaw
        # 头关节在 waist_yaw_link 之后, 不影响躯干位姿
        torso_chain_angles = body_angles[:self._body_solver.n_joints]

        torso_pos, torso_quat = self._body_solver.fk(torso_chain_angles)

        # 躯干位姿的逆变换: 把世界目标变到躯干坐标系
        T_torso = _pose_to_matrix(torso_pos, torso_quat)
        T_world_target = _rpy_xyz_to_matrix(world_rpy, world_pos)
        T_local = np.linalg.inv(T_torso) @ T_world_target

        local_pos = T_local[:3, 3]
        local_rpy = _rot_to_rpy(T_local[:3, :3])

        return local_pos, local_rpy

    # ── 关节角度读取 ──

    def _get_body_angles(self) -> np.ndarray:
        """从当前 JointState 中提取身体关节角度 (base → waist_yaw_link)"""
        with self._lock:
            state = self._current_state

        angles = []
        name_map = {
            "first_leg_pitch_joint": 0.0,
            "second_leg_pitch_joint": 0.0,
            "waist_pitch_joint": 0.0,
            "waist_yaw_joint": 0.0,
        }

        if state is not None:
            for msg_attr, jname in BODY_MSG_FIELDS:
                if jname in name_map:
                    name_map[jname] = getattr(state.body, msg_attr, 0.0)

        # 按链中的顺序返回
        for jname in self._body_solver.joint_names:
            angles.append(name_map.get(jname, 0.0))

        return np.array(angles)

    def _get_arm_angles(self, side: str) -> np.ndarray:
        """从当前 JointState 中提取手臂关节角度"""
        with self._lock:
            state = self._current_state

        solver = self._left_solver if side == "left" else self._right_solver
        side_code = "l" if side == "left" else "r"

        # 构建关节名 → 当前角度映射
        name_map: dict[str, float] = {}
        if state is not None:
            arm_msg = state.left_arm if side == "left" else state.right_arm
            for msg_attr, jname_tpl in ARM_MSG_FIELDS:
                jname = jname_tpl.format(side=side_code)
                name_map[jname] = getattr(arm_msg, msg_attr, 0.0)

        angles = []
        for jname in solver.joint_names:
            angles.append(name_map.get(jname, 0.0))

        return np.array(angles)

    # ── 构建输出消息 ──

    def _build_command(self, arm_angles: np.ndarray, side: str) -> JointState:
        """构建 JointState 指令消息, 更新目标臂关节, 其他保持不变"""
        with self._lock:
            state = self._current_state

        cmd = JointState()

        # Body — 保持当前值
        cmd.body = BodyJoints()
        if state is not None:
            for attr, _ in BODY_MSG_FIELDS:
                setattr(cmd.body, attr, getattr(state.body, attr, 0.0))

        # Arms — 只更新目标侧
        if side == "left":
            cmd.left_arm = self._pack_arm(arm_angles, "l")
            cmd.right_arm = state.right_arm if state else ArmJoints()
        else:
            cmd.left_arm = state.left_arm if state else ArmJoints()
            cmd.right_arm = self._pack_arm(arm_angles, "r")

        # Hands — 保持不变
        cmd.left_hand = state.left_hand if state else HandJoints()
        cmd.right_hand = state.right_hand if state else HandJoints()

        return cmd

    def _pack_arm(self, angles: np.ndarray, side_code: str) -> ArmJoints:
        """将关节角度数组打包为 ArmJoints 消息"""
        arm = ArmJoints()
        solver = self._left_solver if side_code == "l" else self._right_solver

        # 构建 joint_name → angle 映射
        angle_map = dict(zip(solver.joint_names, angles))

        for msg_attr, jname_tpl in ARM_MSG_FIELDS:
            jname = jname_tpl.format(side=side_code)
            setattr(arm, msg_attr, float(angle_map.get(jname, 0.0)))

        return arm


    # ── 末端位姿计算与发布 ──

    def _compute_ee_pose_world(self, side: str) -> tuple[np.ndarray, np.ndarray] | tuple[None, None]:
        """计算指定手臂末端在 world (base) 坐标系下的位姿

        Args:
            side: 'left' | 'right'

        Returns:
            (position [3], quaternion [x,y,z,w]) 或 (None, None)
        """
        with self._lock:
            state = self._current_state

        if state is None:
            return None, None  # 尚未收到关节状态

        solver = self._left_solver if side == "left" else self._right_solver

        # 1. 躯干坐标系下的臂 FK
        arm_angles = self._get_arm_angles(side)
        arm_pos, arm_quat = solver.fk(arm_angles)

        # 2. 躯干在世界坐标系下的位姿
        body_angles = self._get_body_angles()
        body_pos, body_quat = self._body_solver.fk(body_angles[:self._body_solver.n_joints])

        # 3. 组合: world → torso → arm_ee
        T_body = _pose_to_matrix(body_pos, body_quat)
        T_arm = _pose_to_matrix(arm_pos, arm_quat)
        T_world = T_body @ T_arm

        world_pos = T_world[:3, 3]
        world_quat = _rot_to_quat(T_world[:3, :3])

        return world_pos, world_quat

    def _publish_current_poses(self):
        """定时发布左右臂当前末端位姿"""
        now = self.get_clock().now().to_msg()

        for side, pub in [("left", self._pub_left_pose),
                           ("right", self._pub_right_pose)]:
            pos, quat = self._compute_ee_pose_world(side)
            if pos is None:
                continue

            msg = PoseStamped()
            msg.header.stamp = now
            msg.header.frame_id = "base"
            msg.pose.position.x = float(pos[0])
            msg.pose.position.y = float(pos[1])
            msg.pose.position.z = float(pos[2])
            msg.pose.orientation.x = float(quat[0])
            msg.pose.orientation.y = float(quat[1])
            msg.pose.orientation.z = float(quat[2])
            msg.pose.orientation.w = float(quat[3])
            pub.publish(msg)


# ── 辅助函数 ──

def _quat_to_rpy(x: float, y: float, z: float, w: float) -> np.ndarray:
    """四元数 → RPY (xyz 固定轴)"""
    # Roll (x-axis rotation)
    sinr_cosp = 2.0 * (w * x + y * z)
    cosr_cosp = 1.0 - 2.0 * (x * x + y * y)
    roll = np.arctan2(sinr_cosp, cosr_cosp)

    # Pitch (y-axis rotation)
    sinp = 2.0 * (w * y - z * x)
    if abs(sinp) >= 1.0:
        pitch = np.sign(sinp) * np.pi / 2.0
    else:
        pitch = np.arcsin(sinp)

    # Yaw (z-axis rotation)
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    yaw = np.arctan2(siny_cosp, cosy_cosp)

    return np.array([roll, pitch, yaw])


def _pose_to_matrix(pos: np.ndarray, quat: np.ndarray) -> np.ndarray:
    """[x,y,z] + [qx,qy,qz,qw] → 4x4 齐次矩阵"""
    x, y, z, w = quat
    R = np.array([
        [1-2*(y*y+z*z), 2*(x*y-z*w),   2*(x*z+y*w)],
        [2*(x*y+z*w),   1-2*(x*x+z*z), 2*(y*z-x*w)],
        [2*(x*z-y*w),   2*(y*z+x*w),   1-2*(x*x+y*y)],
    ])
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = pos
    return T


def _rpy_xyz_to_matrix(rpy: np.ndarray, xyz: np.ndarray) -> np.ndarray:
    """RPY + xyz → 4x4 齐次矩阵"""
    return _pose_to_matrix(xyz, _rpy_to_quat(rpy))


def _rpy_to_quat(rpy: np.ndarray) -> np.ndarray:
    """RPY → [qx, qy, qz, qw]"""
    cr = np.cos(rpy[0] * 0.5); sr = np.sin(rpy[0] * 0.5)
    cp = np.cos(rpy[1] * 0.5); sp = np.sin(rpy[1] * 0.5)
    cy = np.cos(rpy[2] * 0.5); sy = np.sin(rpy[2] * 0.5)
    return np.array([
        sr*cp*cy - cr*sp*sy,
        cr*sp*cy + sr*cp*sy,
        cr*cp*sy - sr*sp*cy,
        cr*cp*cy + sr*sp*sy,
    ])


def _rot_to_quat(R: np.ndarray) -> np.ndarray:
    """3x3 旋转矩阵 → [x, y, z, w] 四元数"""
    m00, m01, m02 = R[0, 0], R[0, 1], R[0, 2]
    m10, m11, m12 = R[1, 0], R[1, 1], R[1, 2]
    m20, m21, m22 = R[2, 0], R[2, 1], R[2, 2]
    trace = m00 + m11 + m22
    if trace > 0:
        s = 0.5 / np.sqrt(trace + 1.0)
        return np.array([(m21 - m12) * s, (m02 - m20) * s, (m10 - m01) * s, 0.25 / s])
    if m00 > m11 and m00 > m22:
        s = 2.0 * np.sqrt(1.0 + m00 - m11 - m22)
        return np.array([0.25 * s, (m01 + m10) / s, (m02 + m20) / s, (m21 - m12) / s])
    if m11 > m22:
        s = 2.0 * np.sqrt(1.0 + m11 - m00 - m22)
        return np.array([(m01 + m10) / s, 0.25 * s, (m12 + m21) / s, (m02 - m20) / s])
    s = 2.0 * np.sqrt(1.0 + m22 - m00 - m11)
    return np.array([(m02 + m20) / s, (m12 + m21) / s, 0.25 * s, (m10 - m01) / s])


def _rot_to_rpy(R: np.ndarray) -> np.ndarray:
    """3x3 旋转矩阵 → RPY"""
    sy = np.sqrt(R[0, 0]**2 + R[1, 0]**2)
    singular = sy < 1e-6
    if not singular:
        return np.array([
            np.arctan2(R[2, 1], R[2, 2]),
            np.arctan2(-R[2, 0], sy),
            np.arctan2(R[1, 0], R[0, 0]),
        ])
    return np.array([np.arctan2(-R[1, 2], R[1, 1]), np.arctan2(-R[2, 0], sy), 0.0])


# ── 入口 ──

def main(args=None):
    rclpy.init(args=args)
    node = PlannerNode()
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
