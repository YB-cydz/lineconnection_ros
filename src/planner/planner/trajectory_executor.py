#!/usr/bin/env python3
"""轨迹执行器节点。

接收 ``planning_node`` 发布的规划轨迹，实时插值并通过
``/joint_command`` 发送给 MuJoCo 仿真执行。

订阅:
    /moveit/<arm>/planned_trajectory (JointTrajectory) — 规划出的关节轨迹
    /move_group/display_planned_path  (DisplayTrajectory) — 拦截 move_group Plan 结果
    /sim/joint_states               (msgs/JointState)  — MuJoCo 当前关节状态

发布:
    /joint_command                  (msgs/JointState)  — 发送给 MuJoCo 的关节指令
    /moveit/<arm>/plan_status       (String)           — 执行状态反馈

参数:
    left_trajectory_topic  (string, 默认 "/moveit/left_arm/planned_trajectory")
    right_trajectory_topic (string, 默认 "/moveit/right_arm/planned_trajectory")
    display_planned_path_topic (string, 默认 "/move_group/display_planned_path")
    joint_state_topic      (string, 默认 "/sim/joint_states")
    command_topic          (string, 默认 "/joint_command")
    execution_rate         (float,  默认 50.0 Hz)
"""

import threading
from dataclasses import dataclass, field
from enum import Enum, auto

from rclpy.node import Node
from rclpy.duration import Duration
from std_msgs.msg import String
from trajectory_msgs.msg import JointTrajectory
from moveit_msgs.msg import DisplayTrajectory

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
    """单臂执行状态。"""
    trajectory: JointTrajectory | None = None
    start_time: object | None = None  # rclpy Time
    state: _State = _State.IDLE
    # 轨迹关节名 → ArmJoints 字段名的映射 (只计算一次)
    joint_attr_map: list = field(default_factory=list)


class TrajectoryExecutor(Node):
    """接收规划轨迹并通过 /joint_command 驱动 MuJoCo 执行。"""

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
                               "/move_group/display_planned_path")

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

        # ── MuJoCo 当前状态 ──
        self._mujoco_lock = threading.Lock()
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

        # ── 执行定时器 ──
        period = 1.0 / exec_rate
        self._timer = self.create_timer(period, self._update)

        self.get_logger().info(
            f"轨迹执行器已就绪 | 执行频率 {exec_rate} Hz | "
            f"指令话题 {command_topic}"
        )

    # ── 回调 ──

    def _on_trajectory(self, side: str, msg: JointTrajectory):
        """接收到规划轨迹，开始执行（覆盖当前同臂轨迹）。"""
        if not msg.points:
            self.get_logger().warn(f"[{side}] 收到空轨迹，已忽略")
            return

        if not msg.joint_names:
            self.get_logger().warn(f"[{side}] 轨迹无关节名，已忽略")
            return

        # 建立关节名 → ArmJoints 字段名的映射
        joint_attr_map = []
        for jname in msg.joint_names:
            s, attr = _joint_name_to_attr(jname)
            if s is None:
                self.get_logger().warn(f"[{side}] 无法映射关节 '{jname}'")
            joint_attr_map.append((s, attr))

        arm = self._arms[side]
        arm.trajectory = msg
        arm.joint_attr_map = joint_attr_map
        arm.start_time = None  # 在第一个 _update 滴答时锁定
        arm.state = _State.EXECUTING

        duration = msg.points[-1].time_from_start
        total_sec = duration.sec + duration.nanosec * 1e-9
        self.get_logger().info(
            f"[{side}] 开始执行轨迹 — "
            f"{len(msg.points)} 个路径点, "
            f"{len(msg.joint_names)} 个关节, "
            f"时长 {total_sec:.2f}s"
        )
        self._publish_status(side, "EXECUTING")

    def _on_display_trajectory(self, msg: DisplayTrajectory):
        """拦截 move_group 的 Plan 结果，自动送入执行管线。

        DisplayTrajectory.trajectory 是 RobotTrajectory 数组，
        每个 RobotTrajectory 包含一个 JointTrajectory，
        根据关节名自动判断左右臂。一个消息中可能同时包含
        左右双臂的轨迹。
        """
        if not msg.trajectory:
            self.get_logger().warn("收到空的 DisplayTrajectory，已忽略")
            return

        for robot_traj in msg.trajectory:
            jt = robot_traj.joint_trajectory
            if not jt.points or not jt.joint_names:
                self.get_logger().warn("DisplayTrajectory 中子轨迹为空，跳过")
                continue

            # 根据关节名判断侧别
            side = None
            for jname in jt.joint_names:
                s, _ = _joint_name_to_attr(jname)
                if s is not None:
                    side = s
                    break  # 第一个可识别的关节决定侧别

            if side is None:
                self.get_logger().warn(
                    f"无法识别轨迹侧别，关节: {jt.joint_names}，已跳过")
                continue

            self.get_logger().info(
                f"[{side}] 从 /move_group/display_planned_path 拦截到轨迹")
            self._on_trajectory(side, jt)

    def _on_joint_state(self, msg: MsgsJointState):
        """缓存 MuJoCo 当前状态。"""
        with self._mujoco_lock:
            self._mujoco_state = msg

    # ── 主循环 ──

    def _update(self):
        """定时回调：插值并发布关节指令。"""
        with self._mujoco_lock:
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

        any_active = False
        for side in ("left", "right"):
            arm = self._arms[side]
            if arm.state == _State.IDLE:
                continue
            if arm.trajectory is None:
                continue

            # 锁定起始时间
            if arm.start_time is None:
                arm.start_time = now
                arm.state = _State.EXECUTING

            elapsed = now - arm.start_time
            traj = arm.trajectory
            points = traj.points
            total_dur = Duration.from_msg(points[-1].time_from_start)

            if elapsed >= total_dur:
                # 轨迹完成 — 保持最终位置
                positions = list(points[-1].positions)
                if arm.state != _State.HOLD:
                    arm.state = _State.HOLD
                    self.get_logger().info(f"[{side}] 轨迹执行完成")
                    self._publish_status(side, "FINISHED")
            else:
                # 线性插值
                positions = self._interpolate(points, elapsed)
                any_active = True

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
        """在轨迹点之间线性插值。

        Args:
            points: JointTrajectoryPoint 列表
            elapsed: 从轨迹开始到现在的 rclpy Duration

        Returns:
            list[float]: 插值后的关节位置
        """
        elapsed_sec = elapsed.nanoseconds * 1e-9
        n = len(points)

        # 找到包围区间
        for i in range(n - 1):
            t_prev_sec = (Duration.from_msg(points[i].time_from_start)
                          .nanoseconds * 1e-9)
            t_next_sec = (Duration.from_msg(points[i + 1].time_from_start)
                          .nanoseconds * 1e-9)

            if t_prev_sec <= elapsed_sec <= t_next_sec:
                # 线性插值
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

        # 超出最后一点 — 保持最终位置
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
