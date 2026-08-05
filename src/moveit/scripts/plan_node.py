#!/usr/bin/env python3
"""plan_node — 话题驱动的 MoveIt 规划执行节点。

支持五种输入模式（每种分左右臂）：

============ ========================== ====== ============================================
模式          话题                       消息    说明
============ ========================== ====== ============================================
末端绝对位姿  left_arm/target_pose       Pose   ``PositionConstraint`` + ``OrientationConstraint``
末端位姿增量  left_arm/delta_pose        Pose   查当前末端 TF，世界坐标系叠加后同模式 1
目标关节角度  left_arm/joint_target      Joint  直接构建 ``JointConstraint`` 列表
关节角度增量  left_arm/delta_joint       Joint  查 ``/joint_states`` 当前值，叠加后同模式 3
位姿+关节组合 left_arm/delta_pose_joint  DeltaPoseJoint
                                        查当前 TF/关节值叠加；有关节增量时经
                                        ``/compute_ik`` 求解后发关节目标，
                                        无关节增量时直接发位姿约束（遥操作增量模式）
============ ========================== ====== ============================================

（右臂话题将 ``left_arm`` 换为 ``right_arm``，下同。）

参数:
    velocity_scaling       (double, 默认 0.1)  — 速度缩放因子
    delta_velocity_scaling (double, 默认 0.3)  — 组合增量模式（模式 5）速度缩放因子
    delta_planning_time    (double, 默认 0.5)  — 组合增量模式单次规划超时 (s)
    delta_joint_tolerance  (double, 默认 0.02)— 组合增量模式关节位置容差 (rad)
    acceleration_scaling   (double, 默认 0.1)  — 加速度缩放因子
    planner_id             (string, 默认 "")   — 规划器 ID（空=使用默认）
    allowed_planning_time  (double, 默认 0.1)  — 单次规划超时 (s)
    orientation_tol        (double, 默认 0.01) — 朝向容差 (rad)
    joint_tolerance        (double, 默认 0.001)— 关节位置容差 (rad)
"""

import rclpy
from rclpy.node import Node
from rclpy.time import Time
from rclpy.duration import Duration
from rclpy.action import ActionClient

from geometry_msgs.msg import PoseStamped, Pose, Quaternion, Point, TransformStamped
from sensor_msgs.msg import JointState
from msgs.msg import DeltaPoseJoint
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import (
    BoundingVolume,
    Constraints,
    JointConstraint,
    OrientationConstraint,
    PositionConstraint,
)
from moveit_msgs.srv import GetPositionIK
from shape_msgs.msg import SolidPrimitive

import tf2_ros


# ═══════════════════════════════════════════════════════════════
# 臂关节名（与 moveit_bridge_node 中 ARM_MSG_FIELDS 保持一致）
# ═══════════════════════════════════════════════════════════════

_ARM_JOINT_FIELDS = [
    "shoulder_pitch",
    "shoulder_roll",
    "shoulder_yaw",
    "elbow_pitch",
    "elbow_yaw",
    "wrist_pitch",
    "wrist_roll",
]

LEFT_ARM_JOINTS = [f"{name}_l_joint" for name in _ARM_JOINT_FIELDS]
RIGHT_ARM_JOINTS = [f"{name}_r_joint" for name in _ARM_JOINT_FIELDS]


# ═══════════════════════════════════════════════════════════════
# 臂配置：话题 → 规划组 / 末端 link
# ═══════════════════════════════════════════════════════════════

ARM_CONFIG = {
    "left_arm": {
        "pose_topic":       "left_arm/target_pose",
        "delta_pose_topic": "left_arm/delta_pose",
        "joint_topic":      "left_arm/joint_target",
        "delta_joint_topic":"left_arm/delta_joint",
        "delta_pose_joint_topic": "left_arm/delta_pose_joint",
        "group": "left_arm",
        "link":  "left_tcp_link",
    },
    "right_arm": {
        "pose_topic":       "right_arm/target_pose",
        "delta_pose_topic": "right_arm/delta_pose",
        "joint_topic":      "right_arm/joint_target",
        "delta_joint_topic":"right_arm/delta_joint",
        "delta_pose_joint_topic": "right_arm/delta_pose_joint",
        "group": "right_arm",
        "link":  "right_tcp_link",
    },
}


# ═══════════════════════════════════════════════════════════════
# 辅助函数
# ═══════════════════════════════════════════════════════════════

def _make_goal_constraints(pose: PoseStamped, link_name: str, orientation_tol: float) -> Constraints:
    """从 PoseStamped 构建 goal_constraints（位置 + 朝向）。

    位置约束：以目标点为中心、半径 1mm 的球体区域。
    朝向约束：容差由 orientation_tol 控制（单位 rad）。
    """
    tiny_sphere = SolidPrimitive(
        type=SolidPrimitive.SPHERE, dimensions=[0.001],
    )
    return Constraints(
        position_constraints=[
            PositionConstraint(
                header=pose.header,
                link_name=link_name,
                constraint_region=BoundingVolume(
                    primitives=[tiny_sphere],
                    primitive_poses=[pose.pose],
                ),
                weight=1.0,
            ),
        ],
        orientation_constraints=[
            OrientationConstraint(
                header=pose.header,
                orientation=pose.pose.orientation,
                link_name=link_name,
                absolute_x_axis_tolerance=orientation_tol,
                absolute_y_axis_tolerance=orientation_tol,
                absolute_z_axis_tolerance=orientation_tol,
                weight=1.0,
            ),
        ],
    )


def _make_joint_constraints(
    joint_names: list[str],
    positions: list[float],
    tolerance: float = 0.001,
) -> Constraints:
    """从关节名/位置对构建 goal_constraints（关节约束）。"""
    return Constraints(
        joint_constraints=[
            JointConstraint(
                joint_name=name,
                position=pos,
                tolerance_above=tolerance,
                tolerance_below=tolerance,
                weight=1.0,
            )
            for name, pos in zip(joint_names, positions)
        ],
    )


def _quat_multiply(q1: Quaternion, q2: Quaternion) -> Quaternion:
    """四元数乘法 q1 * q2（先应用 q2 再应用 q1）。"""
    return Quaternion(
        x=q1.w * q2.x + q1.x * q2.w + q1.y * q2.z - q1.z * q2.y,
        y=q1.w * q2.y - q1.x * q2.z + q1.y * q2.w + q1.z * q2.x,
        z=q1.w * q2.z + q1.x * q2.y - q1.y * q2.x + q1.z * q2.w,
        w=q1.w * q2.w - q1.x * q2.x - q1.y * q2.y - q1.z * q2.z,
    )


def _transform_to_pose(t: TransformStamped) -> Pose:
    """TransformStamped → Pose。"""
    return Pose(
        position=Point(
            x=t.transform.translation.x,
            y=t.transform.translation.y,
            z=t.transform.translation.z,
        ),
        orientation=t.transform.rotation,
    )


def _apply_delta_pose(current: Pose, delta: Pose) -> Pose:
    """在 current 位姿上叠加 world 坐标系增量 delta，返回新位姿。

    位置: new = current + delta
    朝向: new = delta.orientation * current.orientation（delta 旋转作用于 world 系）
    """
    return Pose(
        position=Point(
            x=current.position.x + delta.position.x,
            y=current.position.y + delta.position.y,
            z=current.position.z + delta.position.z,
        ),
        orientation=_quat_multiply(delta.orientation, current.orientation),
    )


# ═══════════════════════════════════════════════════════════════
# PlanNode
# ═══════════════════════════════════════════════════════════════

class PlanNode(Node):
    """订阅四种目标话题，转化为 MoveGroup action 并发送。"""

    def __init__(self):
        super().__init__("plan_node")

        # ── 参数 ──
        self.declare_parameter("velocity_scaling", 0.1)
        self.declare_parameter("delta_velocity_scaling", 0.3)
        self.declare_parameter("delta_planning_time", 0.5)
        self.declare_parameter("delta_joint_tolerance", 0.02)
        self.declare_parameter("accel_scaling", 0.1)
        self.declare_parameter("planner_id", "")
        self.declare_parameter("orientation_tol", 0.01)
        self.declare_parameter("joint_tolerance", 0.001)

        # ── Action 客户端 ──
        self._action_client = ActionClient(self, MoveGroup, "/move_action")

        if not self._action_client.wait_for_server(timeout_sec=10.0):
            self.get_logger().error("move_group action server 未就绪，退出")
            raise RuntimeError("Action server not available")
        self.get_logger().info("已连接 move_group action server")

        # ── TF 缓存与监听（位姿增量模式查询当前末端位姿）──
        self._tf_buffer = tf2_ros.Buffer()
        self._tf_listener = tf2_ros.TransformListener(self._tf_buffer, self)

        # ── IK 服务客户端（组合增量模式：目标位姿+关节约束 → 关节解）──
        self._ik_client = self.create_client(GetPositionIK, "/compute_ik")

        # ── 当前关节状态缓存（关节增量模式查询当前关节值）──
        self._joint_positions: dict[str, float] = {}
        self.create_subscription(
            JointState, "/joint_states", self._on_joint_state, 10,
        )

        # ── 订阅五种话题 × 双臂 = 10 个订阅 ──
        self._subs: dict[str, list] = {}
        for arm, cfg in ARM_CONFIG.items():
            subs = []
            # 1) 末端绝对位姿
            subs.append(self.create_subscription(
                PoseStamped, cfg["pose_topic"],
                lambda msg, a=arm, c=cfg: self._on_target_pose(msg, a, c), 10,
            ))
            # 2) 末端位姿增量
            subs.append(self.create_subscription(
                PoseStamped, cfg["delta_pose_topic"],
                lambda msg, a=arm, c=cfg: self._on_delta_pose(msg, a, c), 10,
            ))
            # 3) 目标关节角度
            subs.append(self.create_subscription(
                JointState, cfg["joint_topic"],
                lambda msg, a=arm, c=cfg: self._on_joint_target(msg, a, c), 10,
            ))
            # 4) 关节角度增量
            subs.append(self.create_subscription(
                JointState, cfg["delta_joint_topic"],
                lambda msg, a=arm, c=cfg: self._on_delta_joint(msg, a, c), 10,
            ))
            # 5) 位姿+关节组合增量（遥操作按钮模式）
            subs.append(self.create_subscription(
                DeltaPoseJoint, cfg["delta_pose_joint_topic"],
                lambda msg, a=arm, c=cfg: self._on_delta_pose_joint(msg, a, c), 10,
            ))
            self._subs[arm] = subs

        self.get_logger().info(
            f"plan_node 已就绪 | 每种模式各 2 路 = 10 个话题 | "
            f"pose / delta_pose / joint_target / delta_joint / delta_pose_joint"
        )

    # ── 关节状态缓存 ──────────────────────────────────────────

    def _on_joint_state(self, msg: JointState):
        """缓存 /joint_states 当前值，供关节增量模式使用。"""
        for name, pos in zip(msg.name, msg.position):
            self._joint_positions[name] = pos

    # ── 模式 1：末端绝对位姿 ─────────────────────────────────

    def _on_target_pose(self, msg: PoseStamped, arm: str, cfg: dict):
        """收到绝对目标位姿。"""
        orientation_tol = self._get_orientation_tol()
        constraints = _make_goal_constraints(msg, cfg["link"], orientation_tol)
        self._send_goal(arm, cfg, constraints)

    # ── 模式 2：末端位姿增量 ─────────────────────────────────

    def _on_delta_pose(self, msg: PoseStamped, arm: str, cfg: dict):
        """收到位姿增量（world 坐标系），叠加到当前末端位姿。"""
        try:
            transform = self._tf_buffer.lookup_transform(
                "base", cfg["link"], Time(), timeout=Duration(seconds=0.5),
            )
        except tf2_ros.LookupException as e:
            self.get_logger().warn(
                f"[{arm}] delta_pose: TF 查询失败 ({e})，跳过"
            )
            return

        current_pose = _transform_to_pose(transform)
        new_pose = _apply_delta_pose(current_pose, msg.pose)

        # 构造 PoseStamped 复用位姿约束逻辑
        target = PoseStamped()
        target.header.stamp = self.get_clock().now().to_msg()
        target.header.frame_id = "base"
        target.pose = new_pose

        orientation_tol = self._get_orientation_tol()
        constraints = _make_goal_constraints(target, cfg["link"], orientation_tol)

        p = new_pose.position
        self.get_logger().info(
            f"[{arm}] 位姿增量 → ({p.x:.3f}, {p.y:.3f}, {p.z:.3f}) 规划中..."
        )
        self._send_goal(arm, cfg, constraints)

    # ── 模式 3：目标关节角度 ─────────────────────────────────

    def _on_joint_target(self, msg: JointState, arm: str, cfg: dict):
        """收到目标关节角度，直接构建 JointConstraint。"""
        if not msg.name:
            self.get_logger().warn(f"[{arm}] joint_target: JointState.name 为空，跳过")
            return

        joint_tol = self._get_joint_tolerance()
        constraints = _make_joint_constraints(msg.name, msg.position, joint_tol)

        names_str = ", ".join(
            f"{n}={p:.3f}" for n, p in zip(msg.name[:3], msg.position[:3])
        )
        if len(msg.name) > 3:
            names_str += ", …"
        self.get_logger().info(
            f"[{arm}] 关节目标 ({names_str}) → 规划中..."
        )
        self._send_goal(arm, cfg, constraints)

    # ── 模式 4：关节角度增量 ─────────────────────────────────

    def _on_delta_joint(self, msg: JointState, arm: str, cfg: dict):
        """收到关节角度增量，叠加到当前关节值。"""
        if not msg.name:
            self.get_logger().warn(f"[{arm}] delta_joint: JointState.name 为空，跳过")
            return

        target_names = []
        target_positions = []
        for name, delta in zip(msg.name, msg.position):
            current = self._joint_positions.get(name, 0.0)
            target_names.append(name)
            target_positions.append(current + delta)

        joint_tol = self._get_joint_tolerance()
        constraints = _make_joint_constraints(target_names, target_positions, joint_tol)

        names_str = ", ".join(
            f"{n}={tp:.3f}(+{d:.3f})"
            for n, tp, d in zip(target_names[:3], target_positions[:3], msg.position[:3])
        )
        if len(msg.name) > 3:
            names_str += ", …"
        self.get_logger().info(
            f"[{arm}] 关节增量 ({names_str}) → 规划中..."
        )
        self._send_goal(arm, cfg, constraints)

    # ── 模式 5：位姿+关节组合增量（遥操作按钮模式）──────────────

    def _on_delta_pose_joint(self, msg: DeltaPoseJoint, arm: str, cfg: dict):
        """收到位姿增量 + 关节增量，叠加到当前位姿/关节值后规划。

        无关节增量（mode1）: 目标位姿直接构建位姿约束（含当前朝向）规划。
        有关节增量（mode2）: 先调 /compute_ik 以"目标位姿 + 关节约束"
        求解 7 关节解，再发关节目标 —— 实测 MoveIt 对"位置球 + 关节约束"
        混合 goal 的目标区域采样无法命中（Invalid goal state → 超时），
        而纯位姿/纯关节目标均可正常规划，故经 IK 统一为关节目标。
        """
        try:
            transform = self._tf_buffer.lookup_transform(
                "base", cfg["link"], Time(), timeout=Duration(seconds=0.5),
            )
        except tf2_ros.LookupException as e:
            self.get_logger().warn(
                f"[{arm}] delta_pose_joint: TF 查询失败 ({e})，跳过"
            )
            return

        current_pose = _transform_to_pose(transform)
        new_pose = _apply_delta_pose(current_pose, msg.pose.pose)

        # 构造 PoseStamped 复用位姿约束 / IK 逻辑
        target = PoseStamped()
        target.header.stamp = self.get_clock().now().to_msg()
        target.header.frame_id = "base"
        target.pose = new_pose

        p = new_pose.position
        has_joints = bool(msg.joints.name)
        if not has_joints:
            # mode1：位姿增量（含当前朝向）
            constraints = _make_goal_constraints(
                target, cfg["link"], self._get_orientation_tol())
            self.get_logger().info(
                f"[{arm}] 组合增量 → ({p.x:.3f}, {p.y:.3f}, {p.z:.3f}) 规划中..."
            )
            self._send_goal(
                arm, cfg, constraints,
                velocity_scaling=self._get_delta_velocity(),
                planning_time=self._get_delta_planning_time(),
            )
            return

        # mode2：异步 IK 求解（目标位姿 + 关节约束）→ 关节目标
        # 注意不能在回调内阻塞等待服务响应（SingleThreadedExecutor
        # 嵌套 spin 死锁），故 call_async + done_callback 非阻塞处理。
        joint_targets: list[tuple[str, float]] = []
        for name, delta in zip(msg.joints.name, msg.joints.position):
            joint_targets.append(
                (name, self._joint_positions.get(name, 0.0) + delta))

        if not self._ik_client.wait_for_service(timeout_sec=0.5):
            self.get_logger().warn(f"[{arm}] /compute_ik 服务不可用，跳过")
            return

        req = GetPositionIK.Request()
        req.ik_request.group_name = cfg["group"]
        req.ik_request.pose_stamped = target
        req.ik_request.robot_state.is_diff = True  # 以当前规划场景状态为种子
        req.ik_request.timeout.sec = 2
        req.ik_request.avoid_collisions = True
        req.ik_request.constraints = Constraints(
            joint_constraints=[
                JointConstraint(
                    joint_name=name,
                    position=pos,
                    tolerance_above=self._get_delta_joint_tolerance(),
                    tolerance_below=self._get_delta_joint_tolerance(),
                    weight=1.0,
                )
                for name, pos in joint_targets
            ],
        )

        future = self._ik_client.call_async(req)
        future.add_done_callback(
            lambda f, a=arm, c=cfg, t=joint_targets, ps=p:
                self._on_ik_result(f, a, c, t, ps))

    def _on_ik_result(self, future, arm: str, cfg: dict,
                      joint_targets: list[tuple[str, float]], p) -> None:
        """IK 响应处理：解出 7 关节解后发关节目标。"""
        if not future.done() or future.result() is None:
            self.get_logger().warn(f"[{arm}] IK 无响应，跳过")
            return
        resp = future.result()
        if resp.error_code.val != 1:
            self.get_logger().warn(
                f"[{arm}] IK 求解失败 (error_code.val={resp.error_code.val})，跳过")
            return

        solution = resp.solution.joint_state
        group_names = (LEFT_ARM_JOINTS if arm == "left_arm" else RIGHT_ARM_JOINTS)
        sol_positions = {n: v for n, v in zip(solution.name, solution.position)}
        positions = [sol_positions[n] for n in group_names]

        # 校验受限关节是否落在目标内（KDL 可能忽略关节约束，给出告警）
        for name, pos in joint_targets:
            got = sol_positions.get(name)
            if got is not None and abs(got - pos) > self._get_delta_joint_tolerance():
                self.get_logger().warn(
                    f"[{arm}] IK 未满足关节约束 {name}={pos:.3f}，"
                    f"实际 {got:.3f}（z 控制不受影响）")

        constraints = _make_joint_constraints(
            group_names, positions, self._get_delta_joint_tolerance())
        self.get_logger().info(
            f"[{arm}] 组合增量 → IK 解 (wrist_roll={positions[-1]:.3f}) "
            f"目标位姿 ({p.x:.3f}, {p.y:.3f}, {p.z:.3f}) 规划中..."
        )
        self._send_goal(
            arm, cfg, constraints,
            velocity_scaling=self._get_delta_velocity(),
            planning_time=self._get_delta_planning_time(),
        )

    # ── 通用：构建 Goal 并异步发送 ────────────────────────────

    def _send_goal(self, arm: str, cfg: dict, constraints: Constraints,
                   velocity_scaling: float | None = None,
                   planning_time: float | None = None):
        """构建 MoveGroup.Goal 并异步发送（五种模式共用）。

        velocity_scaling / planning_time 非空时覆盖全局参数（增量模式用）。
        """
        goal = MoveGroup.Goal()

        goal.request.group_name = cfg["group"]
        goal.request.start_state.is_diff = True
        goal.request.planner_id = (
            self.get_parameter("planner_id").get_parameter_value().string_value
        )
        vs = (velocity_scaling if velocity_scaling is not None
              else self.get_parameter("velocity_scaling")
                     .get_parameter_value().double_value)
        goal.request.max_velocity_scaling_factor = vs
        pt = (planning_time if planning_time is not None else 0.1)
        goal.request.allowed_planning_time = pt
        goal.request.max_acceleration_scaling_factor = (
            self.get_parameter("accel_scaling").get_parameter_value().double_value
        )

        goal.request.goal_constraints = [constraints]

        goal.planning_options.plan_only = False
        goal.planning_options.look_around = False

        send_goal_future = self._action_client.send_goal_async(
            goal, feedback_callback=self._on_feedback(arm),
        )
        send_goal_future.add_done_callback(
            lambda f, a=arm: self._on_goal_response(f, a)
        )

    # ── Action 回调（不变）────────────────────────────────────

    def _on_goal_response(self, future, arm: str):
        """goal 被 accept/reject 后的回调。"""
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().warn(f"[{arm}] goal 被拒绝")
            return
        self.get_logger().info(f"[{arm}] goal 已接受，执行中...")
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(
            lambda f, a=arm: self._on_result(f, a)
        )

    def _on_result(self, future, arm: str):
        """执行完成后的回调。"""
        result = future.result()
        status = result.result.error_code
        if status.val == 1:  # MoveItErrorCodes: 1 = SUCCESS
            self.get_logger().info(f"[{arm}] 执行成功")
        else:
            self.get_logger().error(
                f"[{arm}] 执行失败 (error_code.val={status.val})"
            )

    def _on_feedback(self, arm: str):
        """规划/执行中的状态反馈。"""
        def cb(feedback_msg):
            state = feedback_msg.feedback.state
            self.get_logger().debug(f"[{arm}] 状态: {state}")
        return cb

    # ── 参数读取快捷方法 ──────────────────────────────────────

    def _get_orientation_tol(self) -> float:
        return self.get_parameter("orientation_tol").get_parameter_value().double_value

    def _get_joint_tolerance(self) -> float:
        return self.get_parameter("joint_tolerance").get_parameter_value().double_value

    def _get_delta_velocity(self) -> float:
        return self.get_parameter(
            "delta_velocity_scaling").get_parameter_value().double_value

    def _get_delta_planning_time(self) -> float:
        return self.get_parameter(
            "delta_planning_time").get_parameter_value().double_value

    def _get_delta_joint_tolerance(self) -> float:
        return self.get_parameter(
            "delta_joint_tolerance").get_parameter_value().double_value


def main(args=None):
    rclpy.init(args=args)
    node = PlanNode()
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
