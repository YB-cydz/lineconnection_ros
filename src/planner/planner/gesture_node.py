#!/usr/bin/env python3
"""
手势控制节点（6 自由度）
========================
订阅 ``GesturesMsg``，根据 gesture_id 查找 YAML 中的 min/max 配置，
按 range (0~1) 线性插值后发布到双手仿真控制话题。

6 个受控关节（按 YAML 数组顺序）:
    thumb_1, thumb_2, index_1, middle_1, ring_1, little_1

其余 6 关节固定为 0:
    thumb_3, thumb_4, index_2, middle_2, ring_2, little_2

YAML 配置从 ``planner/config/gesture_poses.yaml`` 读取。

话题:
    订阅:
        /gesture_cmd  (GesturesMsg) — 手势 ID + 幅度
    发布:
        /joint_command/left_hand   (HandJoints)
        /joint_command/right_hand  (HandJoints)

用法:
    ros2 run planner gesture_node
"""

import os
from typing import Dict, List, Optional

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from rclpy.node import Node

from msgs.msg import GesturesMsg, HandJoints


# ── 6 个受控关节（与 YAML 中 min/max 数组顺序一一对应）──────────
_ACTIVE_FIELDS: List[str] = [
    "thumb_1",
    "thumb_2",
    "index_1",
    "middle_1",
    "ring_1",
    "little_1",
]

# ── 固定为 0 的关节 ──────────────────────────────────────────
_FIXED_ZERO_FIELDS: List[str] = [
    "thumb_3",
    "thumb_4",
    "index_2",
    "middle_2",
    "ring_2",
    "little_2",
]


def _load_gesture_config() -> dict:
    """从 planner share 目录加载手势配置 YAML。

    返回以 gesture_id 为 key 的字典:
        {1: {"description": "拿捏", "min": [...], "max": [...]}, ...}
    """
    share = get_package_share_directory("planner")
    path = os.path.join(share, "config", "gesture_poses.yaml")
    with open(path, "r") as f:
        config = yaml.safe_load(f)

    gestures: dict = {}
    for entry in config.get("gestures", []):
        gid = entry["gesture_id"]
        gestures[gid] = {
            "description": entry.get("description", ""),
            "min": entry["min"],
            "max": entry["max"],
        }
    return gestures


class GestureNode(Node):
    """手势控制节点

    订阅 GesturesMsg，输出指定手势的关节角度到双手。
    """

    def __init__(self):
        super().__init__("gesture_node")

        # ── 加载手势配置 ──
        self._gestures: dict = _load_gesture_config()
        ids = sorted(self._gestures.keys())
        for gid in ids:
            g = self._gestures[gid]
            self.get_logger().info(
                f"  手势 {gid}: {g['description']}"
            )
        self.get_logger().info(f"已加载 {len(self._gestures)} 个手势配置")

        # ── 订阅 ──
        self._sub = self.create_subscription(
            GesturesMsg, "/gesture_cmd", self._on_gesture_cmd, 10)

        # ── 发布器（双手）──
        self._pub_left = self.create_publisher(
            HandJoints, "/joint_command/left_hand", 10)
        self._pub_right = self.create_publisher(
            HandJoints, "/joint_command/right_hand", 10)

        self.get_logger().info("手势节点已就绪，等待 /gesture_cmd ...")

    # ── 订阅回调 ──

    def _on_gesture_cmd(self, msg: GesturesMsg) -> None:
        """处理手势指令。"""
        # 左手
        self._process_hand("左手", msg.left_gesture, msg.left_range,
                           self._pub_left)

        # 右手
        self._process_hand("右手", msg.right_gesture, msg.right_range,
                           self._pub_right)

    def _process_hand(self, side_name: str, gesture_id: int, range_val: float,
                      publisher) -> None:
        """根据手势 ID 和幅度，构建并发布单只手的 HandJoints 消息。"""
        gesture = self._gestures.get(gesture_id)
        if gesture is None:
            if gesture_id != 0:
                self.get_logger().warn(
                    f"{side_name}: 未知手势 ID={gesture_id}",
                    throttle_duration_sec=3.0,
                )
            return

        # 钳位 range 到 [0, 1]
        t = max(0.0, min(1.0, float(range_val)))

        # 线性插值: min + (max - min) * t
        min_vals = gesture["min"]
        max_vals = gesture["max"]
        interp = [
            float(min_vals[i]) + (float(max_vals[i]) - float(min_vals[i])) * t
            for i in range(len(_ACTIVE_FIELDS))
        ]

        msg = HandJoints()
        for field, val in zip(_ACTIVE_FIELDS, interp):
            setattr(msg, field, val)
        for field in _FIXED_ZERO_FIELDS:
            setattr(msg, field, 0.0)

        publisher.publish(msg)

        self.get_logger().info(
            f"{side_name}: 手势 {gesture_id} ({gesture['description']}) "
            f"range={t:.3f}",
            throttle_duration_sec=1.0,
        )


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
