#!/usr/bin/env python3
"""plan_node — 话题驱动的 MoveIt 规划执行节点。

订阅指定臂的末端目标位姿话题（PoseStamped），
转化为 MoveGroup action goal 发送到 ``/move_group``，
plan + execute（plan_only=false）。

话题:
    left_arm/target_pose   → 左臂末端目标位姿（``left_tcp_link``）
    right_arm/target_pose  → 右臂末端目标位姿（``right_tcp_link``）

参数:
    velocity_scaling  (double, 默认 0.1)  — 速度缩放因子
    accel_scaling     (double, 默认 0.1)  — 加速度缩放因子
    planner_id        (string, 默认 "")   — 规划器 ID（空=使用默认）
    allowed_planning_time (double, 默认 0.1) — 单次规划超时 (s)
    orientation_tol       (double, 默认 0.1) — 朝向容差 (rad)
"""

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient

from geometry_msgs.msg import PoseStamped
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import (
    BoundingVolume,
    Constraints,
    OrientationConstraint,
    PositionConstraint,
)
from shape_msgs.msg import SolidPrimitive


# 臂配置：订阅话题 → 规划组 / 末端 link
ARM_CONFIG = {
    "left_arm": {
        "topic": "left_arm/target_pose",
        "group": "left_arm",
        "link": "left_tcp_link",
    },
    "right_arm": {
        "topic": "right_arm/target_pose",
        "group": "right_arm",
        "link": "right_tcp_link",
    },
}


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


class PlanNode(Node):
    """订阅目标位姿，转化为 MoveGroup action 并发送。"""

    def __init__(self):
        super().__init__("plan_node")

        # ── 参数 ──
        self.declare_parameter("velocity_scaling", 0.1)
        self.declare_parameter("accel_scaling", 0.1)
        self.declare_parameter("planner_id", "")
        self.declare_parameter("orientation_tol", 0.01)

        # ── Action 客户端 ──
        self._action_client = ActionClient(self, MoveGroup, "/move_action")

        if not self._action_client.wait_for_server(timeout_sec=10.0):
            self.get_logger().error("move_group action server 未就绪，退出")
            raise RuntimeError("Action server not available")
        self.get_logger().info("已连接 move_group action server")
        # ── 订阅 ──
        self._subs = {}
        for arm, cfg in ARM_CONFIG.items():
            sub = self.create_subscription(
                PoseStamped,
                cfg["topic"],
                lambda msg, a=arm, c=cfg: self._on_target_pose(msg, a, c),
                10,
            )
            self._subs[arm] = sub

        self.get_logger().info(
            f"plan_node 已就绪 | "
            f"left: {ARM_CONFIG['left_arm']['topic']} | "
            f"right: {ARM_CONFIG['right_arm']['topic']}"
        )

    # ── 回调 ──

    def _on_target_pose(self, msg: PoseStamped, arm: str, cfg: dict):
        """收到目标位姿，构建 goal 并异步发送。"""
        goal = MoveGroup.Goal()

        goal.request.group_name = cfg["group"]
        goal.request.start_state.is_diff = True
        goal.request.planner_id = (
            self.get_parameter("planner_id").get_parameter_value().string_value
        )
        goal.request.max_velocity_scaling_factor = (
            self.get_parameter("velocity_scaling").get_parameter_value().double_value
        )
        goal.request.max_acceleration_scaling_factor = (
            self.get_parameter("accel_scaling").get_parameter_value().double_value
        )

        orientation_tol = (
            self.get_parameter("orientation_tol").get_parameter_value().double_value
        )

        goal.request.goal_constraints = [
            _make_goal_constraints(msg, cfg["link"], orientation_tol),
        ]

        goal.request.allowed_planning_time = 0.1

        goal.planning_options.plan_only = False
        goal.planning_options.look_around = False

        p = msg.pose.position
        self.get_logger().info(
            f"[{arm}] 目标位姿 ({p.x:.3f}, {p.y:.3f}, {p.z:.3f}) → 规划中..."
        )

        send_goal_future = self._action_client.send_goal_async(
            goal, feedback_callback=self._on_feedback(arm),
        )
        send_goal_future.add_done_callback(
            lambda f, a=arm: self._on_goal_response(f, a)
        )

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
        # MoveItErrorCodes.val: 1=SUCCESS
        if status.val == 1:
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
