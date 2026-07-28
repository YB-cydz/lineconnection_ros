#!/usr/bin/env python3
"""
手势控制节点
================
订阅手部状态话题 (0=打开, 1=闭合), 独立控制右手手指关节,
发布到 /joint_command/right_hand。

只发布右手手部指令，不影响其他组件，以后也可以扩展左手的手势。
手部关节角度从 ``config/gesture_poses.yaml`` 读取。
"""

import os
import yaml

from ament_index_python.packages import get_package_share_directory
from std_msgs.msg import Int8
import rclpy
from rclpy.node import Node

from msgs.msg import HandJoints


def _load_hand_config() -> dict:
    planner_share = get_package_share_directory("planner")
    yaml_path = os.path.join(planner_share, "config", "gesture_poses.yaml")
    with open(yaml_path, "r") as f:
        config = yaml.safe_load(f)
    return config["right_hand"]



class GestureNode(Node):
    """手势控制节点

    订阅:
      /gesture_state  (Int8) — 0=打开, 1=闭合

    发布:
      /joint_command/right_hand  (HandJoints) — 右手手指关节指令
    """

    def __init__(self):
        super().__init__("gesture_node")

        hand_config = _load_hand_config()
        self._closed_positions: dict[str, float] = hand_config["closed"]
        self._open_positions: dict[str, float] = hand_config["open"]
        self.get_logger().info(
            f"已加载手部关节配置 | "
            f"闭合 {len(self._closed_positions)} 关节, "
            f"打开 {len(self._open_positions)} 关节"
        )

        self._sub_hand = self.create_subscription(
            Int8, "/gesture_state", self._on_gesture_state, 10)
        self._pub_hand = self.create_publisher(
            HandJoints, "/joint_command/right_hand", 10)

        self.get_logger().info("手势节点已就绪, 等待手部状态...")

    def _on_gesture_state(self, msg: Int8):
        if msg.data == 0:
            self.get_logger().info("手部状态: 打开")
            self._publish_hand(closed=False)
        elif msg.data == 1:
            self.get_logger().info("手部状态: 闭合")
            self._publish_hand(closed=True)
        else:
            self.get_logger().warn(f"未知手部状态值: {msg.data} (期望 0 或 1)")

    def _publish_hand(self, closed: bool):
        msg = HandJoints()
        positions = self._closed_positions if closed else self._open_positions
        for attr, value in positions.items():
            setattr(msg, attr, value)
        self._pub_hand.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = GestureNode()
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
