#!/usr/bin/env python3
"""轨迹执行器节点。

接收 ``planning_node`` 发布的规划轨迹，实时插值并通过
``/joint_command/left_arm`` / ``/joint_command/right_arm`` 发送给 MuJoCo。

此外提供 ``FollowJointTrajectory`` action server，使 MoveIt 的
``move_group`` 能直接调用本节点执行轨迹（无需 ros2_control）。
action 名称与 ``moveit_controllers.yaml`` 中配置一致:
    - ``left_arm_controller/follow_joint_trajectory``
    - ``right_arm_controller/follow_joint_trajectory``

订阅:
    /moveit/<arm>/planned_trajectory (JointTrajectory) — planning_node 发布的规划轨迹
    /display_planned_path           (DisplayTrajectory) — move_group Plan 结果的回退通道
    /sim/joint_states/left_arm      (ArmJoints)  — MuJoCo 左臂当前角度
    /sim/joint_states/right_arm     (ArmJoints)  — MuJoCo 右臂当前角度

发布:
    /joint_command/left_arm         (ArmJoints)  — 左臂关节指令
    /joint_command/right_arm        (ArmJoints)  — 右臂关节指令
    /moveit/<arm>/plan_status       (String)     — 执行状态反馈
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

from msgs.msg import ArmJoints

# ── 轨迹关节名 → ArmJoints 字段名映射 ────────────────────────────

_ARM_ATTRS = [
    "shoulder_pitch", "shoulder_roll", "shoulder_yaw",
    "elbow_pitch", "elbow_yaw", "wrist_pitch", "wrist_roll",
]


def _joint_name_to_attr(joint_name: str):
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
    trajectory: JointTrajectory | None = None
    start_time: object | None = None
    state: _State = _State.IDLE
    joint_attr_map: list = field(default_factory=list)
    action_goal_handle: object | None = None


class TrajectoryExecutor(Node):
    """接收臂部规划轨迹，插值后独立发布左右臂关节指令。"""

    def __init__(self):
        super().__init__("trajectory_executor")

        self.declare_parameter("left_trajectory_topic",
                               "/moveit/left_arm/planned_trajectory")
        self.declare_parameter("right_trajectory_topic",
                               "/moveit/right_arm/planned_trajectory")
        self.declare_parameter("execution_rate", 50.0)
        self.declare_parameter("display_planned_path_topic",
                               "/display_planned_path")

        left_traj_topic = self.get_parameter("left_trajectory_topic").value
        right_traj_topic = self.get_parameter("right_trajectory_topic").value
        exec_rate = self.get_parameter("execution_rate").value
        display_topic = self.get_parameter("display_planned_path_topic").value

        # ── 每臂执行状态 ──
        self._arms: dict[str, _ArmExec] = {
            "left": _ArmExec(),
            "right": _ArmExec(),
        }
        self._pending: dict[str, tuple | None] = {"left": None, "right": None}

        # ── MuJoCo 当前臂部状态 ──
        self._arm_state: dict[str, ArmJoints | None] = {"left": None, "right": None}

        # ── 订阅: 规划轨迹 ──
        self._sub_left_traj = self.create_subscription(
            JointTrajectory, left_traj_topic,
            lambda msg: self._on_trajectory("left", msg), 10)
        self._sub_right_traj = self.create_subscription(
            JointTrajectory, right_traj_topic,
            lambda msg: self._on_trajectory("right", msg), 10)
        # 订阅: MuJoCo 臂部状态
        self._sub_left_state = self.create_subscription(
            ArmJoints, "/sim/joint_states/left_arm",
            lambda msg: self._on_arm_state("left", msg), 10)
        self._sub_right_state = self.create_subscription(
            ArmJoints, "/sim/joint_states/right_arm",
            lambda msg: self._on_arm_state("right", msg), 10)
        # 订阅: move_group Plan 回退
        self._sub_display_path = self.create_subscription(
            DisplayTrajectory, display_topic, self._on_display_trajectory, 10)

        # ── 发布: 臂部指令 ──
        self._pub_left_arm = self.create_publisher(
            ArmJoints, "/joint_command/left_arm", 10)
        self._pub_right_arm = self.create_publisher(
            ArmJoints, "/joint_command/right_arm", 10)
        self._pub_status: dict[str, object] = {}
        for side in ("left", "right"):
            self._pub_status[side] = self.create_publisher(
                String, f"/moveit/{side}_arm/plan_status", 10)

        # ── FollowJointTrajectory action server ──
        for side in ("left", "right"):
            controller_name = f"{side}_arm_controller"
            action_name = f"{controller_name}/follow_joint_trajectory"
            ActionServer(
                self, FollowJointTrajectory, action_name,
                execute_callback=lambda gh: None,
                goal_callback=lambda gr, s=side: self._on_action_goal(s, gr),
                cancel_callback=lambda cr, s=side: self._on_action_cancel(s, cr),
                handle_accepted_callback=lambda gh, s=side: self._on_action_accepted(s, gh),
            )
            self.get_logger().info(f"Action server: {action_name}")

        # ── 执行定时器 ──
        self._timer = self.create_timer(1.0 / exec_rate, self._update)

        self.get_logger().info(
            f"轨迹执行器已就绪 | {exec_rate} Hz | "
            f"指令: /joint_command/left_arm, /joint_command/right_arm"
        )

    # ── 回调 ──

    def _on_trajectory(self, side: str, msg: JointTrajectory):
        if not msg.points or not msg.joint_names:
            self.get_logger().warn(f"[{side}] 空轨迹，已忽略")
            return
        joint_attr_map = []
        for jname in msg.joint_names:
            s, attr = _joint_name_to_attr(jname)
            if s is None:
                self.get_logger().warn(f"[{side}] 无法映射关节 '{jname}'")
            joint_attr_map.append((s, attr))
        self._pending[side] = (msg, joint_attr_map, None)
        total_sec = (msg.points[-1].time_from_start.sec +
                     msg.points[-1].time_from_start.nanosec * 1e-9)
        self.get_logger().info(
            f"[{side}] 收到轨迹 — {len(msg.points)} 点, 时长 {total_sec:.2f}s")

    def _on_arm_state(self, side: str, msg: ArmJoints):
        self._arm_state[side] = msg

    def _on_display_trajectory(self, msg: DisplayTrajectory):
        if not msg.trajectory:
            return
        for robot_traj in msg.trajectory:
            jt = robot_traj.joint_trajectory
            if not jt.points or not jt.joint_names:
                continue
            side = None
            for jname in jt.joint_names:
                s, _ = _joint_name_to_attr(jname)
                if s is not None:
                    side = s
                    break
            if side is None:
                continue
            self._on_trajectory(side, jt)

    # ── Action 回调 ──

    def _on_action_goal(self, side: str,
                        goal_req: FollowJointTrajectory.Goal) -> GoalResponse:
        traj = goal_req.trajectory
        if not traj.points or not traj.joint_names:
            return GoalResponse.REJECT
        self.get_logger().info(
            f"[{side}] action: 接受 ({len(traj.points)} 点)")
        return GoalResponse.ACCEPT

    def _on_action_cancel(self, side: str,
                          cancel_req: object) -> CancelResponse:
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
        traj = goal_handle.request.trajectory
        joint_attr_map = []
        for jname in traj.joint_names:
            s, attr = _joint_name_to_attr(jname)
            if s is None:
                self.get_logger().warn(f"[{side}] action: 无法映射 '{jname}'")
            joint_attr_map.append((s, attr))
        self._pending[side] = (traj, joint_attr_map, goal_handle)

    # ── 主循环 ──

    def _update(self):
        try:
            self._update_impl()
        except Exception:
            self.get_logger().error("_update 异常，跳过本周期", exc_info=True)

    def _update_impl(self):
        # ── 消费 pending ──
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
                f"[{side}] 开始执行 — {len(traj.points)} 点, 时长 {total_sec:.2f}s")
            self._publish_status(side, "EXECUTING")

        now = self.get_clock().now()

        for side in ("left", "right"):
            arm = self._arms[side]
            if arm.state == _State.IDLE or arm.trajectory is None:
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
                        fb = FollowJointTrajectory.Feedback()
                        fb.joint_names = list(traj.joint_names)
                        fb.desired.positions = [float(p) for p in positions]
                        gh.publish_feedback(fb)

            # 发布臂部指令
            msg = ArmJoints()
            for i, pos in enumerate(positions):
                if i < len(arm.joint_attr_map):
                    _, attr = arm.joint_attr_map[i]
                    if attr is not None:
                        setattr(msg, attr, float(pos))

            if side == "left":
                self._pub_left_arm.publish(msg)
            else:
                self._pub_right_arm.publish(msg)

    # ── 插值 ──

    @staticmethod
    def _interpolate(points, elapsed):
        elapsed_sec = elapsed.nanoseconds * 1e-9
        n = len(points)
        for i in range(n - 1):
            t_prev = Duration.from_msg(points[i].time_from_start).nanoseconds * 1e-9
            t_next = Duration.from_msg(points[i + 1].time_from_start).nanoseconds * 1e-9
            if t_prev <= elapsed_sec <= t_next:
                seg_dur = t_next - t_prev
                t = 0.0 if seg_dur < 1e-9 else (elapsed_sec - t_prev) / seg_dur
                t = max(0.0, min(1.0, t))
                prev = points[i].positions
                nxt = points[i + 1].positions
                return [prev[j] + t * (nxt[j] - prev[j]) for j in range(len(prev))]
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
