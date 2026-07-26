#!/usr/bin/env python3
"""轨迹执行器节点。

接收 ``planning_node`` 发布的规划轨迹，实时插值并通过
``/joint_command`` 发送给 MuJoCo 仿真执行。

此外提供 ``FollowJointTrajectory`` action server，使 MoveIt 的
``move_group`` 能直接调用本节点执行轨迹（无需 ros2_control）。
action 名称与 ``moveit_controllers.yaml`` 中配置一致:
    - ``left_arm_controller/follow_joint_trajectory``
    - ``right_arm_controller/follow_joint_trajectory``

订阅:
    /moveit/<arm>/planned_trajectory (JointTrajectory) — planning_node 发布的规划轨迹
    /display_planned_path           (DisplayTrajectory) — move_group Plan 结果的回退通道
    /sim/joint_states               (msgs/JointState)  — MuJoCo 当前关节状态

发布:
    /joint_command                  (msgs/JointState)  — 发送给 MuJoCo 的关节指令
    /moveit/<arm>/plan_status       (String)           — 执行状态反馈

参数:
    left_trajectory_topic  (string, 默认 "/moveit/left_arm/planned_trajectory")
    right_trajectory_topic (string, 默认 "/moveit/right_arm/planned_trajectory")
    display_planned_path_topic (string, 默认 "/display_planned_path")
    joint_state_topic      (string, 默认 "/sim/joint_states")
    command_topic          (string, 默认 "/joint_command")
    execution_rate         (float,  默认 50.0 Hz)
"""

from dataclasses import dataclass, field
from enum import Enum, auto

from rclpy.node import Node
from rclpy.duration import Duration
from rclpy.action import ActionServer, GoalResponse, CancelResponse
from std_msgs.msg import String
from trajectory_msgs.msg import JointTrajectory
from moveit_msgs.msg import DisplayTrajectory
from control_msgs.action import FollowJointTrajectory

import rclpy

from msgs.msg import JointState as MsgsJointState
from msgs.msg import ArmJoints

# ── 轨迹关节名 → ArmJoints 字段名映射 ────────────────────────────
# 轨迹中关节名为 "shoulder_pitch_l_joint"、"shoulder_roll_r_joint" 等。
# ArmJoints 字段名为 "shoulder_pitch"、"shoulder_roll" 等。
# 通过去掉 "_l_joint" / "_r_joint" 后缀得到字段名。

_ARM_ATTRS = [
    "shoulder_pitch", "shoulder_roll", "shoulder_yaw",
    "elbow_pitch", "elbow_yaw", "wrist_pitch", "wrist_roll",
]


def _joint_name_to_attr(joint_name: str):
    """从轨迹关节名提取 ArmJoints 属性名和侧别。

    Returns:
        (side, attr) 其中 side 为 "left" 或 "right"，attr 为字段名；
        无法识别则返回 (None, None)。
    """
    for attr in _ARM_ATTRS:
        if joint_name == f"{attr}_l_joint":
            return ("left", attr)
        if joint_name == f"{attr}_r_joint":
            return ("right", attr)
    return (None, None)


class _State(Enum):
    IDLE = auto()
    EXECUTING = auto()
    HOLD = auto()


@dataclass
class _ArmExec:
    """单臂执行状态。

    所有回调（topic / action / timer）均在 rclpy 默认单线程
    executor 中串行执行，无需加锁。
    """
    trajectory: JointTrajectory | None = None
    start_time: object | None = None  # rclpy Time
    state: _State = _State.IDLE
    # 轨迹关节名 → ArmJoints 字段名的映射 (只计算一次)
    joint_attr_map: list = field(default_factory=list)
    # FollowJointTrajectory action 的 goal handle（通过 action 触发时非 None）
    action_goal_handle: object | None = None


class TrajectoryExecutor(Node):
    """接收规划轨迹并通过 /joint_command 驱动 MuJoCo 执行。

    支持两种输入:
        1. 话题订阅（planning_node 的 /moveit/<arm>/planned_trajectory）
        2. FollowJointTrajectory action（move_group 直接调用）
    """

    def __init__(self):
        super().__init__("trajectory_executor")

        # 参数
        self.declare_parameter("left_trajectory_topic",
                               "/moveit/left_arm/planned_trajectory")
        self.declare_parameter("right_trajectory_topic",
                               "/moveit/right_arm/planned_trajectory")
        self.declare_parameter("joint_state_topic", "/sim/joint_states")
        self.declare_parameter("command_topic", "/joint_command")
        self.declare_parameter("execution_rate", 50.0)
        self.declare_parameter("display_planned_path_topic",
                               "/display_planned_path")

        left_traj_topic = self.get_parameter("left_trajectory_topic").value
        right_traj_topic = self.get_parameter("right_trajectory_topic").value
        joint_state_topic = self.get_parameter("joint_state_topic").value
        command_topic = self.get_parameter("command_topic").value
        exec_rate = self.get_parameter("execution_rate").value
        display_topic = self.get_parameter("display_planned_path_topic").value

        # ── 每臂状态 ──
        self._arms: dict[str, _ArmExec] = {
            "left": _ArmExec(),
            "right": _ArmExec(),
        }
        # 待注入的轨迹（由 topic/action 回调写入，_update 消费）
        # key: side, value: (trajectory, joint_attr_map, action_goal_handle) or None
        self._pending: dict[str, tuple | None] = {
            "left": None,
            "right": None,
        }

        # ── MuJoCo 当前状态 ──
        self._mujoco_state: MsgsJointState | None = None

        # ── 订阅 ──
        self._sub_left_traj = self.create_subscription(
            JointTrajectory, left_traj_topic,
            lambda msg: self._on_trajectory("left", msg), 10,
        )
        self._sub_right_traj = self.create_subscription(
            JointTrajectory, right_traj_topic,
            lambda msg: self._on_trajectory("right", msg), 10,
        )
        self._sub_state = self.create_subscription(
            MsgsJointState, joint_state_topic, self._on_joint_state, 10,
        )
        self._sub_display_path = self.create_subscription(
            DisplayTrajectory, display_topic, self._on_display_trajectory, 10,
        )

        # ── 发布 ──
        self._pub_cmd = self.create_publisher(MsgsJointState, command_topic, 10)
        self._pub_status: dict[str, object] = {}
        for side in ("left", "right"):
            self._pub_status[side] = self.create_publisher(
                String, f"/moveit/{side}_arm/plan_status", 10,
            )

        # ── FollowJointTrajectory action server ──
        # 使用 handle_accepted_callback 模式: 轨迹注入 _pending 队列，
        # 由 _update 定时器统一驱动执行 + 发送 feedback/result，
        # 避免 async/await 阻塞 SingleThreadedExecutor。
        for side in ("left", "right"):
            controller_name = f"{side}_arm_controller"
            action_name = f"{controller_name}/follow_joint_trajectory"
            ActionServer(
                self,
                FollowJointTrajectory,
                action_name,
                execute_callback=lambda gh: None,  # 占位，实际由 handle_accepted_callback 处理
                goal_callback=lambda goal_req, s=side: self._on_action_goal(s, goal_req),
                cancel_callback=lambda cancel_req, s=side: self._on_action_cancel(s, cancel_req),
                handle_accepted_callback=lambda gh, s=side: self._on_action_accepted(s, gh),
            )
            self.get_logger().info(f"Action server 已创建: {action_name}")

        # ── 执行定时器 ──
        period = 1.0 / exec_rate
        self._timer = self.create_timer(period, self._update)

        self.get_logger().info(
            f"轨迹执行器已就绪 | 执行频率 {exec_rate} Hz | "
            f"指令话题 {command_topic}"
        )

    # ── 回调 ──

    def _on_trajectory(self, side: str, msg: JointTrajectory):
        """接收到规划轨迹，入队等待 _update 消费。"""
        if not msg.points:
            self.get_logger().warn(f"[{side}] 收到空轨迹，已忽略")
            return

        if not msg.joint_names:
            self.get_logger().warn(f"[{side}] 轨迹无关节名，已忽略")
            return

        joint_attr_map = []
        for jname in msg.joint_names:
            s, attr = _joint_name_to_attr(jname)
            if s is None:
                self.get_logger().warn(f"[{side}] 无法映射关节 '{jname}'")
            joint_attr_map.append((s, attr))

        self._pending[side] = (msg, joint_attr_map, None)

        duration = msg.points[-1].time_from_start
        total_sec = duration.sec + duration.nanosec * 1e-9
        self.get_logger().info(
            f"[{side}] 收到轨迹 — "
            f"{len(msg.points)} 个路径点, "
            f"{len(msg.joint_names)} 个关节, "
            f"时长 {total_sec:.2f}s"
        )

    def _on_display_trajectory(self, msg: DisplayTrajectory):
        """拦截 move_group 的 Plan 结果，自动送入执行管线。"""
        if not msg.trajectory:
            self.get_logger().warn("收到空的 DisplayTrajectory，已忽略")
            return

        for robot_traj in msg.trajectory:
            jt = robot_traj.joint_trajectory
            if not jt.points or not jt.joint_names:
                self.get_logger().warn("DisplayTrajectory 中子轨迹为空，跳过")
                continue

            side = None
            for jname in jt.joint_names:
                s, _ = _joint_name_to_attr(jname)
                if s is not None:
                    side = s
                    break

            if side is None:
                self.get_logger().warn(
                    f"无法识别轨迹侧别，关节: {jt.joint_names}，已跳过")
                continue

            self.get_logger().info(
                f"[{side}] 从 /display_planned_path 拦截到轨迹")
            self._on_trajectory(side, jt)

    def _on_joint_state(self, msg: MsgsJointState):
        """缓存 MuJoCo 当前状态。"""
        self._mujoco_state = msg

    # ── FollowJointTrajectory action 回调 ──

    def _on_action_goal(self, side: str,
                        goal_req: FollowJointTrajectory.Goal) -> GoalResponse:
        """action goal 到达: 检查轨迹有效性。"""
        traj = goal_req.trajectory
        if not traj.points:
            self.get_logger().warn(f"[{side}] action: 空轨迹，拒绝")
            return GoalResponse.REJECT

        if not traj.joint_names:
            self.get_logger().warn(f"[{side}] action: 轨迹无关节名，拒绝")
            return GoalResponse.REJECT

        self.get_logger().info(
            f"[{side}] action: 接受轨迹 "
            f"({len(traj.points)} 点, {len(traj.joint_names)} 关节)")
        return GoalResponse.ACCEPT

    def _on_action_cancel(self, side: str,
                          cancel_req: object) -> CancelResponse:
        """action cancel 回调: 若轨迹尚未开始执行，直接取消。"""
        self.get_logger().info(f"[{side}] action: 收到取消请求")
        pending = self._pending.get(side)
        if pending is not None and pending[2] is not None:
            gh = pending[2]
            if gh.is_active:
                result = FollowJointTrajectory.Result()
                result.error_code = FollowJointTrajectory.Result.CANCELED
                gh.canceled(result=result)
            self._pending[side] = None
        return CancelResponse.ACCEPT

    def _on_action_accepted(self, side: str, goal_handle):
        """action goal 被接受: 将轨迹注入 _pending，等待 _update 消费。"""
        goal_req = goal_handle.request
        traj = goal_req.trajectory

        joint_attr_map = []
        for jname in traj.joint_names:
            s, attr = _joint_name_to_attr(jname)
            if s is None:
                self.get_logger().warn(f"[{side}] action: 无法映射关节 '{jname}'")
            joint_attr_map.append((s, attr))

        self._pending[side] = (traj, joint_attr_map, goal_handle)

        duration = traj.points[-1].time_from_start
        total_sec = duration.sec + duration.nanosec * 1e-9
        self.get_logger().info(
            f"[{side}] action: 轨迹已入队 — "
            f"{len(traj.points)} 点, 时长 {total_sec:.2f}s")

    # ── 主循环 ──

    def _update(self):
        """定时回调: 消费 _pending 队列、插值轨迹、发布 /joint_command。

        action feedback/result 也在此发送，保证所有状态变更均在
        同一线程中完成。
        """
        # ── 消费 pending 轨迹 ──
        for side in ("left", "right"):
            pending = self._pending.get(side)
            if pending is None:
                continue
            self._pending[side] = None

            traj, joint_attr_map, goal_handle = pending
            arm = self._arms[side]
            arm.trajectory = traj
            arm.joint_attr_map = joint_attr_map
            arm.start_time = None
            arm.action_goal_handle = goal_handle
            arm.state = _State.EXECUTING

            total_sec = (traj.points[-1].time_from_start.sec +
                         traj.points[-1].time_from_start.nanosec * 1e-9)
            self.get_logger().info(
                f"[{side}] 开始执行轨迹 — "
                f"{len(traj.points)} 点, {len(traj.joint_names)} 关节, "
                f"时长 {total_sec:.2f}s"
            )
            self._publish_status(side, "EXECUTING")

        # ── 获取 MuJoCo 状态 ──
        mujoco_state = self._mujoco_state
        if mujoco_state is None:
            return  # MuJoCo 尚未发布任何状态

        now = self.get_clock().now()

        # 构建 JointState 命令 — 默认使用 MuJoCo 当前状态
        cmd = MsgsJointState()
        cmd.body = mujoco_state.body
        cmd.left_arm = mujoco_state.left_arm
        cmd.right_arm = mujoco_state.right_arm
        cmd.left_hand = mujoco_state.left_hand
        cmd.right_hand = mujoco_state.right_hand

        for side in ("left", "right"):
            arm = self._arms[side]
            if arm.state == _State.IDLE:
                continue
            if arm.trajectory is None:
                continue

            if arm.start_time is None:
                arm.start_time = now

            elapsed = now - arm.start_time
            traj = arm.trajectory
            points = traj.points
            total_dur = Duration.from_msg(points[-1].time_from_start)

            if elapsed >= total_dur:
                positions = list(points[-1].positions)
                if arm.state != _State.HOLD:
                    arm.state = _State.HOLD
                    self.get_logger().info(f"[{side}] 轨迹执行完成")
                    if arm.action_goal_handle is not None:
                        gh = arm.action_goal_handle
                        if gh.is_active:
                            gh.succeed()
                        arm.action_goal_handle = None
                    else:
                        self._publish_status(side, "FINISHED")
            else:
                positions = self._interpolate(points, elapsed)

                if arm.action_goal_handle is not None:
                    gh = arm.action_goal_handle
                    if gh.is_active:
                        feedback = FollowJointTrajectory.Feedback()
                        feedback.joint_names = list(traj.joint_names)
                        feedback.desired.positions = [float(p) for p in positions]
                        gh.publish_feedback(feedback)

            # 覆写目标臂关节
            arm_joints = ArmJoints()
            for i, pos in enumerate(positions):
                if i < len(arm.joint_attr_map):
                    s, attr = arm.joint_attr_map[i]
                    if attr is not None:
                        setattr(arm_joints, attr, float(pos))

            if side == "left":
                cmd.left_arm = arm_joints
            else:
                cmd.right_arm = arm_joints

        self._pub_cmd.publish(cmd)

    # ── 插值 ──

    @staticmethod
    def _interpolate(points, elapsed):
        """在轨迹点之间线性插值。"""
        elapsed_sec = elapsed.nanoseconds * 1e-9
        n = len(points)

        for i in range(n - 1):
            t_prev_sec = (Duration.from_msg(points[i].time_from_start)
                          .nanoseconds * 1e-9)
            t_next_sec = (Duration.from_msg(points[i + 1].time_from_start)
                          .nanoseconds * 1e-9)

            if t_prev_sec <= elapsed_sec <= t_next_sec:
                seg_dur = t_next_sec - t_prev_sec
                if seg_dur < 1e-9:
                    t = 0.0
                else:
                    t = (elapsed_sec - t_prev_sec) / seg_dur
                t = max(0.0, min(1.0, t))

                prev = points[i].positions
                next_pos = points[i + 1].positions
                return [prev[j] + t * (next_pos[j] - prev[j])
                        for j in range(len(prev))]

        return list(points[-1].positions)

    # ── 状态发布 ──

    def _publish_status(self, side: str, text: str):
        msg = String()
        msg.data = text
        self._pub_status[side].publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = TrajectoryExecutor()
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
