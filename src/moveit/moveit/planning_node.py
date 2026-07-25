#!/usr/bin/env python3
"""天一二号双臂机器人话题驱动 MoveIt 规划器。

订阅左右末端执行器的目标位姿，请求 ``move_group`` 规划（默认在模拟硬件上执行），
并将规划出的关节轨迹发布出去——供未来的仿真/真实执行桥接模块订阅。

话题（均位于 ``/moveit/`` 命名空间下，避免与仿真管线的
``/joint_command`` / ``/joint_states`` / ``/hand_state`` / ``/camera/*`` 冲突）:

  订阅:
    /moveit/left_arm/target_pose   (geometry_msgs/PoseStamped)
    /moveit/right_arm/target_pose  (geometry_msgs/PoseStamped)
  发布:
    /moveit/<arm>/planned_trajectory (trajectory_msgs/JointTrajectory)
    /moveit/<arm>/plan_status        (std_msgs/String)

起始状态来自 :class:`StateSource`（默认为 move_group 的当前状态）。
参见 ``state_source.py`` 获取仿真/真实机器人的扩展接口。
"""

from __future__ import annotations

import threading
from dataclasses import dataclass, field

from geometry_msgs.msg import PoseStamped
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import MoveItErrorCodes
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.task import Future
from std_msgs.msg import String
from trajectory_msgs.msg import JointTrajectory

from moveit.move_group_goal import build_motion_plan_request
from moveit.state_source import CurrentStateSource, StateSource


@dataclass
class _ArmState:
    """单臂规划状态：规划组、末端连杆、发布器及队列锁。"""
    group: str
    tip: str
    pub_traj: object  # rclpy Publisher
    pub_status: object  # rclpy Publisher
    lock: threading.Lock = field(default_factory=threading.Lock)
    in_flight: bool = False
    pending: PoseStamped | None = None


class PlanningNode(Node):
    """通过 MoveGroup action 规划到 PoseStamped 目标位姿。"""

    def __init__(self) -> None:
        super().__init__("moveit_planner")

        # ── 参数声明 ──
        self.declare_parameter("planning_frame", "base")
        self.declare_parameter("plan_only", False)
        self.declare_parameter("planner_id", "")
        self.declare_parameter("move_group_action", "move_action")
        self.declare_parameter("num_planning_attempts", 5)
        self.declare_parameter("allowed_planning_time", 5.0)
        self.declare_parameter("position_tolerance", 1e-3)
        self.declare_parameter("orientation_tolerance", 1e-2)
        self.declare_parameter("max_velocity_scaling", 0.5)
        self.declare_parameter("max_acceleration_scaling", 0.5)

        self.declare_parameter("left_group", "left_arm")
        self.declare_parameter("left_tip", "left_tcp_link")
        self.declare_parameter("left_target_topic", "/moveit/left_arm/target_pose")
        self.declare_parameter("right_group", "right_arm")
        self.declare_parameter("right_tip", "right_tcp_link")
        self.declare_parameter("right_target_topic", "/moveit/right_arm/target_pose")

        self._planning_frame = self.get_parameter("planning_frame").value
        self._plan_only = bool(self.get_parameter("plan_only").value)
        self._planner_id = self.get_parameter("planner_id").value
        self._num_attempts = int(self.get_parameter("num_planning_attempts").value)
        self._planning_time = float(self.get_parameter("allowed_planning_time").value)
        self._pos_tol = float(self.get_parameter("position_tolerance").value)
        self._rot_tol = float(self.get_parameter("orientation_tolerance").value)
        self._max_vel = float(self.get_parameter("max_velocity_scaling").value)
        self._max_acc = float(self.get_parameter("max_acceleration_scaling").value)

        # ── 起始状态源（扩展接口） ──
        self._state_source: StateSource = CurrentStateSource()

        # ── MoveGroup action 客户端 ──
        # MoveIt2 中 move_group 节点在 action 名称 "move_action" 下
        # 提供 moveit_msgs/action/MoveGroup（可用 ros2 node info /move_group 验证）。
        action_name = self.get_parameter("move_group_action").value
        self._ac = ActionClient(self, MoveGroup, action_name)

        # ── 单臂状态 ──
        self._arms: dict[str, _ArmState] = {}
        for side in ("left", "right"):
            group = self.get_parameter(f"{side}_group").value
            tip = self.get_parameter(f"{side}_tip").value
            topic = self.get_parameter(f"{side}_target_topic").value
            arm = _ArmState(
                group=group,
                tip=tip,
                pub_traj=self.create_publisher(
                    JointTrajectory,
                    f"/moveit/{side}_arm/planned_trajectory",
                    10,
                ),
                pub_status=self.create_publisher(
                    String,
                    f"/moveit/{side}_arm/plan_status",
                    10,
                ),
            )
            self._arms[side] = arm
            self.create_subscription(
                PoseStamped, topic,
                lambda msg, s=side: self._on_target(s, msg),
                10,
            )
            self.get_logger().info(
                f"[{side}] 规划组='{group}' 末端='{tip}' <- {topic}")

        self.get_logger().info(
            f"规划坐标系='{self._planning_frame}' 仅规划={self._plan_only} "
            f"规划器ID='{self._planner_id}'")

    # ── 目标接收 ──

    def _on_target(self, side: str, msg: PoseStamped) -> None:
        """收到目标位姿：若空闲则立即规划，否则将最新目标入队。"""
        # 若发布者未设置坐标系，则使用默认规划坐标系
        if not msg.header.frame_id:
            msg.header.frame_id = self._planning_frame
        arm = self._arms[side]
        with arm.lock:
            if arm.in_flight:
                arm.pending = msg  # 最新目标覆盖旧目标；当前规划完成后处理
                self.get_logger().info(f"[{side}] 忙碌中 — 目标已入队")
                return
            arm.in_flight = True
        self._plan(side, msg)

    # ── 规划 ──

    def _plan(self, side: str, target: PoseStamped) -> None:
        """构建规划请求并异步发送到 move_group。"""
        arm = self._arms[side]
        if not self._ac.wait_for_server(timeout_sec=2.0):
            self.get_logger().warn(
                f"[{side}] move_group action 未就绪 — 丢弃目标 "
                "（move_group 是否在运行？）")
            self._finish(side)
            return

        request = build_motion_plan_request(
            group_name=arm.group,
            tip_link=arm.tip,
            target=target,
            start_state=self._state_source.get_start_state(),
            planning_frame=self._planning_frame,
            planner_id=self._planner_id,
            num_planning_attempts=self._num_attempts,
            allowed_planning_time=self._planning_time,
            position_tolerance=self._pos_tol,
            orientation_tolerance=self._rot_tol,
            max_velocity_scaling=self._max_vel,
            max_acceleration_scaling=self._max_acc,
        )
        goal = MoveGroup.Goal()
        goal.request = request
        goal.planning_options.plan_only = self._plan_only
        goal.planning_options.replan = False

        self.get_logger().info(
            f"[{side}] 正在规划到 {arm.tip} @ "
            f"({target.pose.position.x:.3f}, {target.pose.position.y:.3f}, "
            f"{target.pose.position.z:.3f}) 坐标系 '{target.header.frame_id}'")

        future = self._ac.send_goal_async(goal)
        future.add_done_callback(
            lambda f, s=side, t=target: self._goal_response_cb(s, t, f))

    def _goal_response_cb(
        self, side: str, target: PoseStamped, future: Future
    ) -> None:
        """move_group 对目标请求的响应回调。"""
        goal_handle = future.result()
        if goal_handle is None or not goal_handle.accepted:
            self.get_logger().warn(f"[{side}] 目标被 move_group 拒绝")
            self._publish_status(side, "REJECTED")
            self._finish(side)
            return
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(
            lambda f, s=side: self._result_cb(s, f))

    def _result_cb(self, side: str, future: Future) -> None:
        """规划结果回调：发布规划的轨迹或失败状态。"""
        arm = self._arms[side]
        # future.result() 是 GetResult 服务响应；.result 是实际的
        # MoveGroup.Result（包含 error_code / planned_trajectory）。
        response = future.result()
        if response is None or response.result is None:
            self.get_logger().error(f"[{side}] move_group 未返回结果")
            self._publish_status(side, "NO_RESULT")
            self._finish(side)
            return

        result = response.result
        code = result.error_code.val
        if code == MoveItErrorCodes.SUCCESS:
            traj = result.planned_trajectory.joint_trajectory
            arm.pub_traj.publish(traj)
            self._publish_status(side, "SUCCESS")
            self.get_logger().info(
                f"[{side}] 成功 — {len(traj.points)} 个路径点, "
                f"{len(traj.joint_names)} 个关节")
        else:
            self._publish_status(side, f"FAILED:{code}")
            self.get_logger().warn(
                f"[{side}] 规划失败 (error_code={code})")
        self._finish(side)

    # ── 状态管理 ──

    def _finish(self, side: str) -> None:
        """清除 in_flight 标记并启动处理任何已入队的目标。

        注意：必须原子性地检查和设置 ``in_flight``，防止与新到达
        ``_on_target`` 调用的竞态条件（后者也会设置 ``in_flight``）。
        """
        arm = self._arms[side]
        with arm.lock:
            arm.in_flight = False
            pending = arm.pending
            arm.pending = None
        if pending is not None:
            with arm.lock:
                if arm.in_flight:
                    # 已有新目标正在处理，重新入队等待
                    arm.pending = pending
                    return
                arm.in_flight = True
            self._plan(side, pending)

    def _publish_status(self, side: str, text: str) -> None:
        """发布规划状态字符串。"""
        msg = String()
        msg.data = text
        self._arms[side].pub_status.publish(msg)


def main(args=None) -> None:
    import rclpy
    rclpy.init(args=args)
    node = PlanningNode()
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
