#!/usr/bin/env python3
"""
抓握手部控制节点
================
订阅手部状态话题 (0=打开, 1=闭合), 控制右手手指关节到预设角度,
发布到 /joint_command。

架构:
    /hand_state (Int8) ──> 右手关节预设角度 ──> /joint_command (JointState)
    /joint_states (JointState) ──> 保持其他关节不变

预设角度 (闭合时):
    thumb1: 0.575, thumb2: 0.206, thumb3: 0.366
    index1: 0.582, index2: 0.675
    其他: 0
"""

import threading

from std_msgs.msg import Int8
import rclpy
from rclpy.node import Node

from msgs.msg import JointState, BodyJoints, ArmJoints, HandJoints


# 右手闭合时的预设关节角度 (单位: rad)
RIGHT_HAND_CLOSED_POSITIONS = {
    "thumb_1": 0.575,
    "thumb_2": 0.206,
    "thumb_3": 0.366,
    "thumb_4": 0.0,
    "index_1": 0.582,
    "index_2": 0.675,
    "middle_1": 0.0,
    "middle_2": 0.0,
    "ring_1": 0.0,
    "ring_2": 0.0,
    "little_1": 0.0,
    "little_2": 0.0,
}


class GrabNode(Node):
    """抓握手部控制节点

    订阅:
      /hand_state     (Int8)       — 手部状态 (0=打开, 1=闭合)
      /joint_states   (JointState) — 当前关节状态 (用于保持其他关节不变)

    发布:
      /joint_command  (JointState) — 目标关节角度
    """

    def __init__(self):
        super().__init__("grab_node")

        self._lock = threading.Lock()
        self._current_state: JointState | None = None

        # 订阅手部状态 (0=打开, 1=闭合)
        self._sub_hand = self.create_subscription(
            Int8, "/hand_state", self._on_hand_state, 10,
        )

        # 订阅当前关节状态 (用于保持身体/手臂/左手关节不变)
        self._sub_state = self.create_subscription(
            JointState, "/sim/joint_states", self._on_joint_state, 10,
        )

        # 发布关节指令
        self._pub_cmd = self.create_publisher(JointState, "/joint_command", 10)

        self.get_logger().info("抓握节点已就绪, 等待手部状态...")

    # ── 回调 ──

    def _on_joint_state(self, msg: JointState):
        with self._lock:
            self._current_state = msg

    def _on_hand_state(self, msg: Int8):
        """接收手部状态, 发布关节指令"""
        if msg.data == 0:
            self.get_logger().info("手部状态: 打开")
            self._publish_hand_command(closed=False)
        elif msg.data == 1:
            self.get_logger().info("手部状态: 闭合")
            self._publish_hand_command(closed=True)
        else:
            self.get_logger().warn(f"未知手部状态值: {msg.data} (期望 0 或 1)")

    # ── 指令发布 ──

    def _publish_hand_command(self, closed: bool):
        """构建 JointState 指令并发布

        保持身体、双臂、左手关节不变，仅更新右手手指关节。
        """
        with self._lock:
            state = self._current_state

        cmd = JointState()

        # Body — 保持当前值
        if state is not None:
            cmd.body = state.body
        else:
            cmd.body = BodyJoints()

        # Arms — 保持当前值
        cmd.left_arm = state.left_arm if state is not None else ArmJoints()
        cmd.right_arm = state.right_arm if state is not None else ArmJoints()

        # Left hand — 保持当前值 (左手不动)
        cmd.left_hand = state.left_hand if state is not None else HandJoints()

        # Right hand — 根据手部状态设置
        cmd.right_hand = HandJoints()
        if closed:
            for attr, value in RIGHT_HAND_CLOSED_POSITIONS.items():
                setattr(cmd.right_hand, attr, value)
        # 打开时所有关节为 0 (HandJoints 默认值)

        self._pub_cmd.publish(cmd)


# ── 入口 ──

def main(args=None):
    rclpy.init(args=args)
    node = GrabNode()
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
