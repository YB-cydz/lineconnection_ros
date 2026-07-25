#!/usr/bin/env python3
"""MuJoCo 关节状态中继节点。

将 MuJoCo 仿真发布的 ``msgs/JointState`` 转换为 MoveIt 和
``robot_state_publisher`` 需要的 ``sensor_msgs/JointState``。

订阅:
    /sim/joint_states (msgs/JointState) — MuJoCo 原始关节状态

发布:
    /joint_states (sensor_msgs/JointState) — 扁平化的关节名+位置数组

参数:
    input_topic   (string, 默认 "/sim/joint_states")
    output_topic  (string, 默认 "/joint_states")
    publish_rate  (float,  默认 50.0 Hz)
"""

import threading

from sensor_msgs.msg import JointState as SensorJointState
import rclpy
from rclpy.node import Node

from msgs.msg import JointState as MsgsJointState


# ── 关节消息字段 → 实际关节名称映射 ──────────────────────────────
# 与 sim/joint.py 中的映射表保持同步。
# 此处内联定义以避免 import sim.joint → 间接依赖 mujoco。

BODY_MSG_FIELDS = [  # msg attribute name → actual joint name
    ("first_leg_pitch",   "first_leg_pitch_joint"),
    ("second_leg_pitch",  "second_leg_pitch_joint"),
    ("waist_pitch",       "waist_pitch_joint"),
    ("waist_yaw",         "waist_yaw_joint"),
    ("head_yaw",          "head_yaw_joint"),
    ("head_pitch",        "head_pitch_joint"),
    ("head_roll",         "head_roll_joint"),
]

ARM_MSG_FIELDS = [
    ("shoulder_pitch", "shoulder_pitch_{side}_joint"),
    ("shoulder_roll",  "shoulder_roll_{side}_joint"),
    ("shoulder_yaw",   "shoulder_yaw_{side}_joint"),
    ("elbow_pitch",    "elbow_pitch_{side}_joint"),
    ("elbow_yaw",      "elbow_yaw_{side}_joint"),
    ("wrist_pitch",    "wrist_pitch_{side}_joint"),
    ("wrist_roll",     "wrist_roll_{side}_joint"),
]

HAND_MSG_FIELDS = [
    ("thumb_1",  "{side}_thumb_1_joint"),
    ("thumb_2",  "{side}_thumb_2_joint"),
    ("thumb_3",  "{side}_thumb_3_joint"),
    ("thumb_4",  "{side}_thumb_4_joint"),
    ("index_1",  "{side}_index_1_joint"),
    ("index_2",  "{side}_index_2_joint"),
    ("middle_1", "{side}_middle_1_joint"),
    ("middle_2", "{side}_middle_2_joint"),
    ("ring_1",   "{side}_ring_1_joint"),
    ("ring_2",   "{side}_ring_2_joint"),
    ("little_1", "{side}_little_1_joint"),
    ("little_2", "{side}_little_2_joint"),
]


def _build_joint_name_list():
    """从 sim/joint.py 的映射表构建完整的 41 关节名列表（与 MuJoCo 顺序一致）。"""
    names = []

    # Body (7)
    for _, jname in BODY_MSG_FIELDS:
        names.append(jname)

    # Left arm (7)
    for _, jname_tpl in ARM_MSG_FIELDS:
        names.append(jname_tpl.format(side="l"))

    # Right arm (7)
    for _, jname_tpl in ARM_MSG_FIELDS:
        names.append(jname_tpl.format(side="r"))

    # Left hand (12)
    for _, jname_tpl in HAND_MSG_FIELDS:
        names.append(jname_tpl.format(side="left"))

    # Right hand (12)
    for _, jname_tpl in HAND_MSG_FIELDS:
        names.append(jname_tpl.format(side="right"))

    return names


def _extract_positions(msg: MsgsJointState):
    """从 msgs/JointState 提取所有关节位置为扁平列表。"""
    positions = []

    # Body
    for attr, _ in BODY_MSG_FIELDS:
        positions.append(float(getattr(msg.body, attr, 0.0)))

    # Left arm
    for attr, _ in ARM_MSG_FIELDS:
        positions.append(float(getattr(msg.left_arm, attr, 0.0)))

    # Right arm
    for attr, _ in ARM_MSG_FIELDS:
        positions.append(float(getattr(msg.right_arm, attr, 0.0)))

    # Left hand
    for attr, _ in HAND_MSG_FIELDS:
        positions.append(float(getattr(msg.left_hand, attr, 0.0)))

    # Right hand
    for attr, _ in HAND_MSG_FIELDS:
        positions.append(float(getattr(msg.right_hand, attr, 0.0)))

    return positions


class JointStateRelay(Node):
    """将 msgs/JointState 转换为 sensor_msgs/JointState 并转发。"""

    def __init__(self):
        super().__init__("joint_state_relay")

        # 参数
        self.declare_parameter("input_topic", "/sim/joint_states")
        self.declare_parameter("output_topic", "/joint_states")
        self.declare_parameter("publish_rate", 50.0)

        input_topic = self.get_parameter("input_topic").value
        output_topic = self.get_parameter("output_topic").value
        publish_rate = self.get_parameter("publish_rate").value

        # 关节名列表（只构建一次）
        self._joint_names = _build_joint_name_list()
        self._lock = threading.Lock()
        self._latest: MsgsJointState | None = None

        # 订阅 MuJoCo 原始状态
        self._sub = self.create_subscription(
            MsgsJointState, input_topic, self._on_state, 10,
        )

        # 发布 sensor_msgs/JointState
        self._pub = self.create_publisher(SensorJointState, output_topic, 10)

        # 定时转换发布
        period = 1.0 / publish_rate
        self._timer = self.create_timer(period, self._publish)

        self.get_logger().info(
            f"关节状态中继已就绪 | {input_topic} -> {output_topic} "
            f"({publish_rate} Hz, {len(self._joint_names)} 关节)"
        )

    def _on_state(self, msg: MsgsJointState):
        """缓存最新状态。"""
        with self._lock:
            self._latest = msg

    def _publish(self):
        """定时转换并发布。"""
        with self._lock:
            msg = self._latest

        if msg is None:
            return

        out = SensorJointState()
        out.header.stamp = self.get_clock().now().to_msg()
        out.header.frame_id = ""
        out.name = self._joint_names
        out.position = _extract_positions(msg)
        # velocity 和 effort 留空，move_group/robot_state_publisher 不需要

        self._pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = JointStateRelay()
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
