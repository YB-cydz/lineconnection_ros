#!/usr/bin/env python3
"""MuJoCo 关节状态中继节点。

将 MuJoCo 仿真发布的 5 路拆分子消息聚合为 MoveIt 和
``robot_state_publisher`` 需要的 ``sensor_msgs/JointState``。

订阅:
    /sim/joint_states/body        (BodyJoints)
    /sim/joint_states/left_arm    (ArmJoints)
    /sim/joint_states/right_arm   (ArmJoints)
    /sim/joint_states/left_hand   (HandJoints)
    /sim/joint_states/right_hand  (HandJoints)

发布:
    /joint_states (sensor_msgs/JointState) — 扁平化的关节名+位置数组

参数:
    publish_rate  (float, 默认 50.0 Hz)
"""

from sensor_msgs.msg import JointState as SensorJointState
import rclpy
from rclpy.node import Node

from msgs.msg import BodyJoints, ArmJoints, HandJoints


# ── 关节消息字段 → 实际关节名称映射 ──────────────────────────────
# 与 sim/joint.py 保持同步。

BODY_MSG_FIELDS = [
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
    names = []
    for _, jname in BODY_MSG_FIELDS:
        names.append(jname)
    for _, jname_tpl in ARM_MSG_FIELDS:
        names.append(jname_tpl.format(side="l"))
    for _, jname_tpl in ARM_MSG_FIELDS:
        names.append(jname_tpl.format(side="r"))
    for _, jname_tpl in HAND_MSG_FIELDS:
        names.append(jname_tpl.format(side="left"))
    for _, jname_tpl in HAND_MSG_FIELDS:
        names.append(jname_tpl.format(side="right"))
    return names


class JointStateRelay(Node):
    """聚合 5 路拆分状态 → sensor_msgs/JointState。"""

    def __init__(self):
        super().__init__("joint_state_relay")

        self.declare_parameter("publish_rate", 50.0)
        publish_rate = self.get_parameter("publish_rate").value

        self._joint_names = _build_joint_name_list()

        # ── 缓存各组件最新状态 ──
        self._body: BodyJoints | None = None
        self._left_arm: ArmJoints | None = None
        self._right_arm: ArmJoints | None = None
        self._left_hand: HandJoints | None = None
        self._right_hand: HandJoints | None = None

        # ── 订阅 5 路 ──
        self._sub_body = self.create_subscription(
            BodyJoints, "/sim/joint_states/body",
            lambda m: setattr(self, "_body", m), 10)
        self._sub_left_arm = self.create_subscription(
            ArmJoints, "/sim/joint_states/left_arm",
            lambda m: setattr(self, "_left_arm", m), 10)
        self._sub_right_arm = self.create_subscription(
            ArmJoints, "/sim/joint_states/right_arm",
            lambda m: setattr(self, "_right_arm", m), 10)
        self._sub_left_hand = self.create_subscription(
            HandJoints, "/sim/joint_states/left_hand",
            lambda m: setattr(self, "_left_hand", m), 10)
        self._sub_right_hand = self.create_subscription(
            HandJoints, "/sim/joint_states/right_hand",
            lambda m: setattr(self, "_right_hand", m), 10)

        # ── 发布聚合状态 ──
        self._pub = self.create_publisher(SensorJointState, "/joint_states", 10)
        period = 1.0 / publish_rate
        self._timer = self.create_timer(period, self._publish)

        self.get_logger().info(
            f"关节状态中继已就绪 | 5 路 -> /joint_states "
            f"({publish_rate} Hz, {len(self._joint_names)} 关节)"
        )

    def _extract_positions(self) -> list[float] | None:
        """从 5 路缓存中提取所有关节位置。任一组件未就绪则返回 None。"""
        if any(x is None for x in (
            self._body, self._left_arm, self._right_arm,
            self._left_hand, self._right_hand,
        )):
            return None

        positions = []
        for attr, _ in BODY_MSG_FIELDS:
            positions.append(float(getattr(self._body, attr, 0.0)))
        for attr, _ in ARM_MSG_FIELDS:
            positions.append(float(getattr(self._left_arm, attr, 0.0)))
        for attr, _ in ARM_MSG_FIELDS:
            positions.append(float(getattr(self._right_arm, attr, 0.0)))
        for attr, _ in HAND_MSG_FIELDS:
            positions.append(float(getattr(self._left_hand, attr, 0.0)))
        for attr, _ in HAND_MSG_FIELDS:
            positions.append(float(getattr(self._right_hand, attr, 0.0)))
        return positions

    def _publish(self):
        positions = self._extract_positions()
        if positions is None:
            return

        out = SensorJointState()
        out.header.stamp = self.get_clock().now().to_msg()
        out.header.frame_id = ""
        out.name = self._joint_names
        out.position = positions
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
