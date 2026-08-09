#!/usr/bin/env python3
"""ctrl_node.py — 仿真控制指令 → 真实机器人控制话题桥接节点。

订阅 5 路仿真控制话题（``/joint_command/*``），将 sim 消息字段反向映射为
电机 ID 或手指 motor ID，再发布到 6 路真实机器人控制指令话题，
用于将仿真/MoveIt 规划的关节轨迹发送给真实机器人执行。

电机分组和启用状态从 config/motor_groups.yaml 读取，topic 映射保留在节点内。

话题:
    订阅:
        /joint_command/body         (BodyJoints)        — 头腰部 7 关节
        /joint_command/left_arm     (ArmJoints)         — 左臂 7 关节
        /joint_command/right_arm    (ArmJoints)         — 右臂 7 关节
        /joint_command/left_hand    (HandJoints)        — 左手 12 关节
        /joint_command/right_hand   (HandJoints)        — 右手 12 关节
    发布:
        /head/cmd_ctrl              (CmdMotorCtrl)      — 头部 3 电机
        /arm/cmd_ctrl               (CmdMotorCtrl)      — 左右臂 14 电机
        /waist/cmd_pos              (CmdSetMotorPosition) — 腰部 2 电机
        /leg/cmd_pos                (CmdSetMotorPosition) — 腿部电机
        /inspire_hand/ctrl/left_hand  (JointState)      — 左手 6 手指
        /inspire_hand/ctrl/right_hand (JointState)      — 右手 6 手指

参数:
    publish_rate  (double, 默认 50.0) — 控制指令发布频率 Hz

用法:
    ros2 run tianyi ctrl_node
"""

import os
from typing import Dict, List, Tuple

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from rclpy.node import Node
from sensor_msgs.msg import JointState

from bodyctrl_msgs.msg import CmdMotorCtrl, CmdSetMotorPosition, MotorCtrl, SetMotorPosition
from msgs.msg import ArmJoints, BodyJoints, HandJoints


# ============================================================
# sim 消息字段 → URDF 关节名映射（与 sim/sim/joint.py 保持同步）
# ============================================================

BODY_MSG_FIELDS: List[Tuple[str, str]] = [
    ("first_leg_pitch",   "first_leg_pitch_joint"),
    ("second_leg_pitch",  "second_leg_pitch_joint"),
    ("waist_pitch",       "waist_pitch_joint"),
    ("waist_yaw",         "waist_yaw_joint"),
    ("head_yaw",          "head_yaw_joint"),
    ("head_pitch",        "head_pitch_joint"),
    ("head_roll",         "head_roll_joint"),
]

ARM_MSG_FIELDS: List[Tuple[str, str]] = [
    ("shoulder_pitch", "shoulder_pitch_{side}_joint"),
    ("shoulder_roll",  "shoulder_roll_{side}_joint"),
    ("shoulder_yaw",   "shoulder_yaw_{side}_joint"),
    ("elbow_pitch",    "elbow_pitch_{side}_joint"),
    ("elbow_yaw",      "elbow_yaw_{side}_joint"),
    ("wrist_pitch",    "wrist_pitch_{side}_joint"),
    ("wrist_roll",     "wrist_roll_{side}_joint"),
]

HAND_MSG_FIELDS: List[Tuple[str, str]] = [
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

# ============================================================
# 真实手 motor ID → URDF 关节名映射（因时灵巧手 6 DOF）
# ============================================================

_HAND_MOTOR_TO_URDF: Dict[int, str] = {
    1: "{side}_little_1_joint",
    2: "{side}_ring_1_joint",
    3: "{side}_middle_1_joint",
    4: "{side}_index_1_joint",
    5: "{side}_thumb_2_joint",
    6: "{side}_thumb_1_joint",
}

# ============================================================
# 电机型 group → (topic, msg_type) 映射
# ============================================================

_MOTOR_GROUP_TOPICS: Dict[str, Tuple[str, str]] = {
    "head":       ("/head/cmd_ctrl", "cmd_ctrl"),
    "left_arm":   ("/arm/cmd_ctrl",  "cmd_ctrl"),
    "right_arm":  ("/arm/cmd_ctrl",  "cmd_ctrl"),
    "waist":      ("/waist/cmd_pos", "cmd_pos"),
    "left_leg":   ("/leg/cmd_pos",   "cmd_pos"),
    "right_leg":  ("/leg/cmd_pos",   "cmd_pos"),
}


def _load_config() -> dict:
    share = get_package_share_directory("tianyi")
    path = os.path.join(share, "config", "motor_groups.yaml")
    with open(path, "r") as f:
        return yaml.safe_load(f)


def _build_mappings(groups: dict):
    """从 YAML groups 构建反向映射表。

    返回:
        joint_to_motor:  URDF 关节名 → motor_id
        motor_to_key:    motor_id → (robot_topic, msg_type)
        pub_groups:      (topic, msg_type) → [motor_id, ...]
        hand_groups:     [{"side": "left"|"right"}]
    """
    joint_to_motor: Dict[str, int] = {}
    motor_to_key: Dict[int, Tuple[str, str]] = {}
    pub_groups: Dict[Tuple[str, str], List[int]] = {}
    hand_groups: List[Dict] = []

    for gname, gconf in groups.items():
        if not gconf.get("enabled", False):
            continue

        joints = gconf.get("joints", None)
        if joints:
            topic, msg_type = _MOTOR_GROUP_TOPICS[gname]
            key = (topic, msg_type)
            pub_groups.setdefault(key, [])
            for j in joints:
                mid = j["motor_id"]
                jname = j["name"]
                joint_to_motor[jname] = mid
                motor_to_key[mid] = key
                pub_groups[key].append(mid)
        elif gname.endswith("_hand"):
            side = gname[:-5]
            hand_groups.append({"side": side})

    return joint_to_motor, motor_to_key, pub_groups, hand_groups


# ============================================================
# CtrlNode
# ============================================================


class CtrlNode(Node):
    """仿真控制指令 → 真实机器人控制话题桥接节点。"""

    def __init__(self):
        super().__init__("ctrl_node")

        self.declare_parameter("publish_rate", 50.0)
        param_rate = self.get_parameter("publish_rate").value

        config = _load_config()
        groups: dict = config.get("groups", {})
        # 控制指令发布频率：yaml 优先，launch 参数兜底
        pub_rate = float(config.get("publish_rate", param_rate))
        # 位置环 PD 参数（motor_id → {kp, kd}），未配置的电机 kp=0 kd=0
        self._pd_gains: Dict[int, Dict[str, float]] = config.get("pd_gains", {})

        # ── 反向映射 ──
        self._joint_to_motor, self._motor_to_key, pub_groups, hand_groups = \
            _build_mappings(groups)

        # ── motor 位置缓存 ──
        self._motor_pos: Dict[int, float] = {}
        self._motor_received: Dict[int, bool] = {}
        for mid in self._motor_to_key:
            self._motor_pos[mid] = 0.0
            self._motor_received[mid] = False

        # ── hand 位置缓存: side → {motor_id: pos} ──
        self._hand_pos: Dict[str, Dict[int, float]] = {}
        self._hand_received: Dict[str, bool] = {}
        for hg in hand_groups:
            self._hand_pos[hg["side"]] = {i: 0.0 for i in range(1, 7)}
            self._hand_received[hg["side"]] = False

        # ── 订阅 5 路 sim 指令 ──
        self._sub_body = self.create_subscription(
            BodyJoints, "/joint_command/body", self._on_body, 10)
        self._sub_left_arm = self.create_subscription(
            ArmJoints, "/joint_command/left_arm",
            lambda m: self._on_arm(m, "l"), 10)
        self._sub_right_arm = self.create_subscription(
            ArmJoints, "/joint_command/right_arm",
            lambda m: self._on_arm(m, "r"), 10)
        self._sub_left_hand = self.create_subscription(
            HandJoints, "/joint_command/left_hand",
            lambda m: self._on_hand(m, "left"), 10)
        self._sub_right_hand = self.create_subscription(
            HandJoints, "/joint_command/right_hand",
            lambda m: self._on_hand(m, "right"), 10)

        # ── 发布器（按 topic+msg_type 分组） ──
        self._pub_groups: List[Dict] = []
        qos = 10

        for (topic, msg_type), motor_ids in pub_groups.items():
            if msg_type == "cmd_ctrl":
                pub = self.create_publisher(CmdMotorCtrl, topic, qos)
            else:
                pub = self.create_publisher(CmdSetMotorPosition, topic, qos)
            self._pub_groups.append({
                "topic": topic,
                "msg_type": msg_type,
                "motor_ids": motor_ids,
                "pub": pub,
            })

        for hg in hand_groups:
            side = hg["side"]
            topic = f"/inspire_hand/ctrl/{side}_hand"
            pub = self.create_publisher(JointState, topic, qos)
            self._pub_groups.append({
                "topic": topic,
                "msg_type": "hand",
                "side": side,
                "pub": pub,
            })

        # ── 定时发布 ──
        period = 1.0 / pub_rate
        self._timer = self.create_timer(period, self._publish_all)

        enabled_names = [n for n, g in groups.items() if g.get("enabled")]
        self.get_logger().info(
            f"ctrl_node 已就绪 | "
            f"motor 映射 {len(self._joint_to_motor)} 个 | "
            f"enabled: {enabled_names} | "
            f"5 路 sim ← → 6 路机器人 @ {pub_rate}Hz"
        )

    # ── 订阅回调 ──

    def _on_body(self, msg: BodyJoints):
        for field, jname in BODY_MSG_FIELDS:
            mid = self._joint_to_motor.get(jname)
            if mid is not None:
                self._motor_pos[mid] = float(getattr(msg, field, 0.0))
                self._motor_received[mid] = True

    def _on_arm(self, msg: ArmJoints, side: str):
        for field, jname_tpl in ARM_MSG_FIELDS:
            jname = jname_tpl.format(side=side)
            mid = self._joint_to_motor.get(jname)
            if mid is not None:
                self._motor_pos[mid] = float(getattr(msg, field, 0.0))
                self._motor_received[mid] = True

    def _on_hand(self, msg: HandJoints, side: str):
        self._hand_received[side] = True
        for field, jname_tpl in HAND_MSG_FIELDS:
            jname = jname_tpl.format(side=side)
            # 通过 _HAND_MOTOR_TO_URDF 反向查找 motor_id
            mid = None
            for motor_id, tpl in _HAND_MOTOR_TO_URDF.items():
                if tpl.format(side=side) == jname:
                    mid = motor_id
                    break
            if mid is not None:
                self._hand_pos[side][mid] = float(getattr(msg, field, 0.0))

    # ── 定时发布 ──

    def _publish_all(self):
        now = self.get_clock().now().to_msg()

        for pg in self._pub_groups:
            msg_type = pg["msg_type"]
            pub = pg["pub"]

            if msg_type == "cmd_ctrl":
                cmds: List[MotorCtrl] = []
                for mid in pg["motor_ids"]:
                    if not self._motor_received.get(mid, False):
                        continue
                    pos = self._motor_pos.get(mid, 0.0)
                    g = self._pd_gains.get(mid, {})
                    ctrl = MotorCtrl()
                    ctrl.name = mid
                    ctrl.kp = g.get("kp", 0.0)
                    ctrl.kd = g.get("kd", 0.0)
                    ctrl.pos = float(pos)
                    ctrl.spd = 0.0
                    ctrl.tor = 0.0
                    cmds.append(ctrl)
                if cmds:
                    msg = CmdMotorCtrl()
                    msg.header.stamp = now
                    msg.cmds = cmds
                    pub.publish(msg)

            elif msg_type == "cmd_pos":
                cmds: List[SetMotorPosition] = []
                for mid in pg["motor_ids"]:
                    if not self._motor_received.get(mid, False):
                        continue
                    pos = self._motor_pos.get(mid, 0.0)
                    cmd = SetMotorPosition()
                    cmd.name = mid
                    cmd.pos = float(pos)
                    cmd.spd = 0.0
                    cmd.cur = 0.0
                    cmds.append(cmd)
                if cmds:
                    msg = CmdSetMotorPosition()
                    msg.header.stamp = now
                    msg.cmds = cmds
                    pub.publish(msg)

            elif msg_type == "hand":
                side = pg["side"]
                if not self._hand_received.get(side, False):
                    continue
                pos_dict = self._hand_pos.get(side, {})
                msg = JointState()
                msg.header.stamp = now
                msg.name = [str(i) for i in range(1, 7)]
                msg.position = [float(pos_dict.get(i, 0.0)) for i in range(1, 7)]
                pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = CtrlNode()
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
