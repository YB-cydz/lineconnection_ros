#!/usr/bin/env python3
"""
G2 灵巧手控制节点（13 自由度 RH5DG2）
=====================================
订阅 ``GesturesMsg``，根据 gesture_id 查找 YAML 中的 min/max 配置，
按 range (0~1) 线性插值后钳位到关节 raw 值范围，发布 ``SetAngle1``
到 ``/left_hand/angle_set`` 和 ``/right_hand/angle_set``。

13 个关节（按 xrocs 序号 0~12）：::

    0: little_root_bend      (小拇指指根)     965  ∼ 1800
    1: ring_root_bend        (无名指指根)     965  ∼ 1800
    2: middle_root_bend      (中指指根)       965  ∼ 1800
    3: middle_side_swing     (中指侧摆)      -150 ∼  150
    4: index_root_bend       (食指指根)       965  ∼ 1800
    5: index_side_swing      (食指侧摆)      -150 ∼  150
    6: little_mid_bend       (小拇指指中)    1050  ∼ 1850
    7: ring_mid_bend         (无名指指中)    1050  ∼ 1850
    8: middle_mid_bend       (中指指中)      1050  ∼ 1850
    9: index_mid_bend        (食指指中)      1050  ∼ 1850
   10: thumb_side_swing      (大拇指侧摆)    600  ∼ 1700
   11: thumb_joint1_bend     (大拇指第一关节) 1000 ∼ 1550
   12: thumb_joint2_bend     (大拇指第二关节) 1450 ∼ 2040

YAML 配置从 ``tianyi/config/g2_gesture.yaml`` 读取。

话题:
    订阅:
        /gesture_cmd  (GesturesMsg) — 手势 ID + 幅度
    发布:
        /left_hand/angle_set   (SetAngle1, hand_id=0) — 左手 13 关节
        /right_hand/angle_set  (SetAngle1, hand_id=1) — 右手 13 关节

用法:
    ros2 run tianyi g2_ctrl_node
"""

import os
from typing import List

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from rclpy.node import Node

from msgs.msg import GesturesMsg
from rh5dg2_interfaces.msg import SetAngle1

# ── 13 个关节名称（与 YAML 数组顺序一一对应）────────────────────
_JOINT_NAMES: List[str] = [
    "little_root_bend",
    "ring_root_bend",
    "middle_root_bend",
    "middle_side_swing",
    "index_root_bend",
    "index_side_swing",
    "little_mid_bend",
    "ring_mid_bend",
    "middle_mid_bend",
    "index_mid_bend",
    "thumb_side_swing",
    "thumb_joint1_bend",
    "thumb_joint2_bend",
]

# ── 各关节 raw 值范围（闭区间）────────────────────────────────
_JOINT_LIMITS: List[List[int]] = [
    [965, 1800],    # 0: little_root_bend
    [965, 1800],    # 1: ring_root_bend
    [965, 1800],    # 2: middle_root_bend
    [-150, 150],    # 3: middle_side_swing
    [965, 1800],    # 4: index_root_bend
    [-150, 150],    # 5: index_side_swing
    [1050, 1850],   # 6: little_mid_bend
    [1050, 1850],   # 7: ring_mid_bend
    [1050, 1850],   # 8: middle_mid_bend
    [1050, 1850],   # 9: index_mid_bend
    [600, 1700],    # 10: thumb_side_swing
    [1000, 1550],   # 11: thumb_joint1_bend
    [1450, 2040],   # 12: thumb_joint2_bend
]

_NUM_JOINTS: int = 13


def _load_gesture_config() -> dict:
    """从 tianyi share 目录加载 G2 手势配置 YAML。

    返回以 gesture_id 为 key 的字典::

        {0: {"description": "默认/张开", "min": [...], "max": [...]}, ...}
    """
    share = get_package_share_directory("tianyi")
    path = os.path.join(share, "config", "g2_gesture.yaml")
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


def _interpolate_and_clamp(gesture: dict, range_val: float) -> List[int]:
    """对手势进行线性插值并钳位到关节 raw 值范围。

    Args:
        gesture: 包含 ``min`` / ``max`` 数组的字典，各 13 个 raw 值。
        range_val: 手势幅度，钳位到 [0, 1]。

    Returns:
        13 个 int 型 raw 关节值。
    """
    t = max(0.0, min(1.0, float(range_val)))
    min_vals = gesture["min"]
    max_vals = gesture["max"]

    result: List[int] = []
    for i in range(_NUM_JOINTS):
        raw = float(min_vals[i]) + (float(max_vals[i]) - float(min_vals[i])) * t
        lo, hi = _JOINT_LIMITS[i]
        raw = max(float(lo), min(float(hi), raw))
        result.append(int(round(raw)))

    return result


class G2CtrlNode(Node):
    """G2 灵巧手控制节点

    订阅 GesturesMsg，输出 13 自由度 raw 关节值到双手。
    """

    def __init__(self):
        super().__init__("g2_ctrl_node")

        # ── 加载手势配置 ──
        self._gestures: dict = _load_gesture_config()
        ids = sorted(self._gestures.keys())
        for gid in ids:
            g = self._gestures[gid]
            self.get_logger().info(
                f"  手势 {gid}: {g['description']}"
            )
        self.get_logger().info(f"已加载 {len(self._gestures)} 个 G2 手势配置")

        # ── 订阅 ──
        self._sub = self.create_subscription(
            GesturesMsg, "/gesture_cmd", self._on_gesture_cmd, 10)

        # ── 发布器（双手）──
        self._pub_left = self.create_publisher(
            SetAngle1, "/left_hand/angle_set", 10)
        self._pub_right = self.create_publisher(
            SetAngle1, "/right_hand/angle_set", 10)

        self.get_logger().info(
            "G2 手势节点已就绪，等待 /gesture_cmd ... "
            "→ /left_hand/angle_set, /right_hand/angle_set"
        )

    # ── 订阅回调 ──

    def _on_gesture_cmd(self, msg: GesturesMsg) -> None:
        """处理手势指令，分别驱动左右手。"""
        self._process_hand(
            "左手", msg.left_gesture, msg.left_range,
            self._pub_left, hand_id=0,
        )
        self._process_hand(
            "右手", msg.right_gesture, msg.right_range,
            self._pub_right, hand_id=1,
        )

    def _process_hand(self, side_name: str, gesture_id: int, range_val: float,
                      publisher, hand_id: int) -> None:
        """根据手势 ID 和幅度，构建并发布单只手的 SetAngle1 消息。"""
        gesture = self._gestures.get(gesture_id)
        if gesture is None:
            self.get_logger().warn(
                f"{side_name}: 未知手势 ID={gesture_id}",
                throttle_duration_sec=3.0,
            )
            return

        joint_values = _interpolate_and_clamp(gesture, range_val)

        msg = SetAngle1()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.hand_id = hand_id
        msg.joint_values = joint_values

        publisher.publish(msg)

        self.get_logger().info(
            f"{side_name}: 手势 {gesture_id} ({gesture['description']}) "
            f"range={max(0.0, min(1.0, float(range_val))):.3f} "
            f"→ hand_id={hand_id}",
            throttle_duration_sec=1.0,
        )


def main(args=None):
    rclpy.init(args=args)
    node = G2CtrlNode()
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
