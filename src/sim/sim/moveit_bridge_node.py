#!/usr/bin/env python3
"""moveit_bridge_node.py — 仿真关节状态 → /joint_states 桥接节点。

订阅 5 路 ``/sim/joint_states/*``，聚合成标准 ``sensor_msgs/JointState``，
发布到 ``/joint_states``，供 robot_state_publisher 更新 TF，使 RViz 中
机器人模型实时跟随仿真状态。

话题:
    /sim/joint_states/body        (BodyJoints)   → 订阅
    /sim/joint_states/left_arm    (ArmJoints)    → 订阅
    /sim/joint_states/right_arm   (ArmJoints)    → 订阅
    /sim/joint_states/left_hand   (HandJoints)   → 订阅
    /sim/joint_states/right_hand  (HandJoints)   → 订阅
    /joint_states                 (JointState)   → 发布

参数:
    publish_rate  (double, 默认 50.0) — /joint_states 发布频率 Hz
"""

import rclpy
from rclpy.node import Node

from sensor_msgs.msg import JointState

from msgs.msg import BodyJoints, ArmJoints, HandJoints


# ============================================================
# 关节名映射表（与 sim/sim/joint.py 保持同步）
# ============================================================

BODY_MSG_FIELDS: list[tuple[str, str]] = [
    ("first_leg_pitch",   "first_leg_pitch_joint"),
    ("second_leg_pitch",  "second_leg_pitch_joint"),
    ("waist_pitch",       "waist_pitch_joint"),
    ("waist_yaw",         "waist_yaw_joint"),
    ("head_yaw",          "head_yaw_joint"),
    ("head_pitch",        "head_pitch_joint"),
    ("head_roll",         "head_roll_joint"),
]

ARM_MSG_FIELDS: list[tuple[str, str]] = [
    ("shoulder_pitch", "shoulder_pitch_{side}_joint"),
    ("shoulder_roll",  "shoulder_roll_{side}_joint"),
    ("shoulder_yaw",   "shoulder_yaw_{side}_joint"),
    ("elbow_pitch",    "elbow_pitch_{side}_joint"),
    ("elbow_yaw",      "elbow_yaw_{side}_joint"),
    ("wrist_pitch",    "wrist_pitch_{side}_joint"),
    ("wrist_roll",     "wrist_roll_{side}_joint"),
]

HAND_MSG_FIELDS: list[tuple[str, str]] = [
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


def _build_joint_name_list() -> list[str]:
    """构建完整的 40 关节名称列表，顺序与 /joint_states 发布一致。"""
    names: list[str] = []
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


class MoveItBridgeNode(Node):
    """仿真状态 → /joint_states 桥接节点。"""

    def __init__(self):
        super().__init__("moveit_bridge_node")

        self.declare_parameter("publish_rate", 50.0)
        pub_rate = self.get_parameter("publish_rate").value

        # ── 状态缓存 ──
        self._body_joints: list[float] = [0.0] * len(BODY_MSG_FIELDS)
        self._left_arm_joints: list[float] = [0.0] * len(ARM_MSG_FIELDS)
        self._right_arm_joints: list[float] = [0.0] * len(ARM_MSG_FIELDS)
        self._left_hand_joints: list[float] = [0.0] * len(HAND_MSG_FIELDS)
        self._right_hand_joints: list[float] = [0.0] * len(HAND_MSG_FIELDS)

        self._joint_names = _build_joint_name_list()

        # ── 订阅 5 路仿真状态 ──
        self._sub_body = self.create_subscription(
            BodyJoints, "/sim/joint_states/body",
            self._on_body_state, 10)
        self._sub_left_arm = self.create_subscription(
            ArmJoints, "/sim/joint_states/left_arm",
            self._on_left_arm_state, 10)
        self._sub_right_arm = self.create_subscription(
            ArmJoints, "/sim/joint_states/right_arm",
            self._on_right_arm_state, 10)
        self._sub_left_hand = self.create_subscription(
            HandJoints, "/sim/joint_states/left_hand",
            self._on_left_hand_state, 10)
        self._sub_right_hand = self.create_subscription(
            HandJoints, "/sim/joint_states/right_hand",
            self._on_right_hand_state, 10)

        # ── 发布 /joint_states ──
        self._pub_joint_states = self.create_publisher(
            JointState, "/joint_states", 10)

        period = 1.0 / pub_rate
        self._timer = self.create_timer(period, self._publish_joint_states)

        self.get_logger().info(
            f"moveit_bridge_node 已就绪 | "
            f"5 路仿真状态 → /joint_states @ {pub_rate}Hz | "
            f"{len(self._joint_names)} 个关节"
        )

    # ── 状态回调 ──

    def _on_body_state(self, msg: BodyJoints):
        self._read_msg_fields(msg, BODY_MSG_FIELDS, self._body_joints)

    def _on_left_arm_state(self, msg: ArmJoints):
        self._read_msg_fields(msg, ARM_MSG_FIELDS, self._left_arm_joints)

    def _on_right_arm_state(self, msg: ArmJoints):
        self._read_msg_fields(msg, ARM_MSG_FIELDS, self._right_arm_joints)

    def _on_left_hand_state(self, msg: HandJoints):
        self._read_msg_fields(msg, HAND_MSG_FIELDS, self._left_hand_joints)

    def _on_right_hand_state(self, msg: HandJoints):
        self._read_msg_fields(msg, HAND_MSG_FIELDS, self._right_hand_joints)

    @staticmethod
    def _read_msg_fields(msg, fields: list[tuple[str, str]], arr: list[float]):
        for i, (attr, _) in enumerate(fields):
            arr[i] = getattr(msg, attr, 0.0)

    # ── 定时发布 ──

    def _publish_joint_states(self):
        """聚合 5 路缓存 → /joint_states。"""
        js = JointState()
        js.header.stamp = self.get_clock().now().to_msg()
        js.header.frame_id = ""
        js.name = self._joint_names
        js.position = (
            self._body_joints +
            self._left_arm_joints +
            self._right_arm_joints +
            self._left_hand_joints +
            self._right_hand_joints
        )
        self._pub_joint_states.publish(js)


def main(args=None):
    rclpy.init(args=args)
    node = MoveItBridgeNode()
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
