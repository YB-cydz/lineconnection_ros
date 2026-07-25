#!/usr/bin/env python3
"""Topic-driven MoveIt planner for the tianyi2 dual-arm robot.

Subscribes to left/right end-effector target poses and asks ``move_group`` to plan
(and, by default, execute on the mock hardware) to reach them. Publishes the
resulting joint trajectory per arm — the seam a future sim/real execution bridge
would subscribe to.

Topics (all under ``/moveit/`` to avoid clashing with the sim pipeline's
``/joint_command`` / ``/joint_states`` / ``/hand_state`` / ``/camera/*``):

  Subscribed:
    /moveit/left_arm/target_pose   (geometry_msgs/PoseStamped)
    /moveit/right_arm/target_pose  (geometry_msgs/PoseStamped)
  Published:
    /moveit/<arm>/planned_trajectory (trajectory_msgs/JointTrajectory)
    /moveit/<arm>/plan_status        (std_msgs/String)

The start state comes from a :class:`StateSource` (default: move_group's current
state). See ``state_source.py`` for the sim/real extension point.
"""

from __future__ import annotations

import threading
from dataclasses import dataclass, field

from geometry_msgs.msg import PoseStamped
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import MoveItErrorCodes
from rclpy.action import ActionClient
from rclpy.node import Node
from std_msgs.msg import String
from trajectory_msgs.msg import JointTrajectory

from moveit.move_group_goal import build_motion_plan_request
from moveit.state_source import CurrentStateSource, StateSource


@dataclass
class _ArmState:
    group: str
    tip: str
    pub_traj: object  # rclpy Publisher
    pub_status: object  # rclpy Publisher
    lock: threading.Lock = field(default_factory=threading.Lock)
    in_flight: bool = False
    pending: PoseStamped | None = None


class PlanningNode(Node):
    """Plans to PoseStamped targets via the MoveGroup action."""

    def __init__(self) -> None:
        super().__init__("moveit_planner")

        # ── Parameters ──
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

        # ── Start-state source (extension point) ──
        self._state_source: StateSource = CurrentStateSource()

        # ── MoveGroup action client ──
        # In MoveIt2 the move_group node serves moveit_msgs/action/MoveGroup at
        # action name "move_action" (verify with: ros2 node info /move_group).
        action_name = self.get_parameter("move_group_action").value
        self._ac = ActionClient(self, MoveGroup, action_name)

        # ── Per-arm state ──
        self._arms: dict[str, _ArmState] = {}
        for side in ("left", "right"):
            group = self.get_parameter(f"{side}_group").value
            tip = self.get_parameter(f"{side}_tip").value
            topic = self.get_parameter(f"{side}_target_topic").value
            arm = _ArmState(
                group=group,
                tip=tip,
                pub_traj=self.create_publisher(JointTrajectory,
                                               f"/moveit/{side}_arm/planned_trajectory", 10),
                pub_status=self.create_publisher(String,
                                                f"/moveit/{side}_arm/plan_status", 10),
            )
            self._arms[side] = arm
            self.create_subscription(PoseStamped, topic,
                                     lambda msg, s=side: self._on_target(s, msg), 10)
            self.get_logger().info(
                f"[{side}] group='{group}' tip='{tip}' <- {topic}")

        self.get_logger().info(
            f"planning_frame='{self._planning_frame}' plan_only={self._plan_only} "
            f"planner_id='{self._planner_id}'")

    # ── Target ingestion ──

    def _on_target(self, side: str, msg: PoseStamped) -> None:
        # Default the frame if the publisher left it empty.
        if not msg.header.frame_id:
            msg.header.frame_id = self._planning_frame
        arm = self._arms[side]
        with arm.lock:
            if arm.in_flight:
                arm.pending = msg  # latest target wins; processed when current finishes
                self.get_logger().info(f"[{side}] busy — target queued")
                return
            arm.in_flight = True
        self._plan(side, msg)

    # ── Planning ──

    def _plan(self, side: str, target: PoseStamped) -> None:
        arm = self._arms[side]
        if not self._ac.wait_for_server(timeout_sec=2.0):
            self.get_logger().warn(
                f"[{side}] move_group action not ready — dropping target "
                "(is move_group running?)")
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
            f"[{side}] planning to {arm.tip} @ "
            f"({target.pose.position.x:.3f}, {target.pose.position.y:.3f}, "
            f"{target.pose.position.z:.3f}) in frame '{target.header.frame_id}'")

        future = self._ac.send_goal_async(goal)
        future.add_done_callback(
            lambda f, s=side, t=target: self._goal_response_cb(s, t, f))

    def _goal_response_cb(self, side: str, target: PoseStamped, future) -> None:
        goal_handle = future.result()
        if goal_handle is None or not goal_handle.accepted:
            self.get_logger().warn(f"[{side}] goal rejected by move_group")
            self._publish_status(side, "REJECTED")
            self._finish(side)
            return
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(
            lambda f, s=side: self._result_cb(s, f))

    def _result_cb(self, side: str, future) -> None:
        arm = self._arms[side]
        # future.result() is the GetResult service response; .result is the
        # actual MoveGroup.Result (with error_code / planned_trajectory).
        response = future.result()
        if response is None or response.result is None:
            self.get_logger().error(f"[{side}] no result from move_group")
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
                f"[{side}] SUCCESS — {len(traj.points)} waypoints, "
                f"{len(traj.joint_names)} joints")
        else:
            self._publish_status(side, f"FAILED:{code}")
            self.get_logger().warn(
                f"[{side}] planning failed (error_code={code})")
        self._finish(side)

    # ── Bookkeeping ──

    def _finish(self, side: str) -> None:
        """Clear in_flight and kick off any queued target."""
        arm = self._arms[side]
        with arm.lock:
            arm.in_flight = False
            pending = arm.pending
            arm.pending = None
        if pending is not None:
            with arm.lock:
                arm.in_flight = True
            self._plan(side, pending)

    def _publish_status(self, side: str, text: str) -> None:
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
