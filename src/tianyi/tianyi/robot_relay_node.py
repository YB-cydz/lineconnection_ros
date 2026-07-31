#!/usr/bin/env python3
"""robot_relay_node.py — 真实机器人状态 → /joint_states 桥接节点。

订阅真实机器人的状态话题（头部/腰部/手臂/腿部/左右手），
将电机 ID 或手指 motor ID 映射为 URDF 关节名，聚合成标准 ``sensor_msgs/JointState``，
发布到 ``/joint_states``，供 robot_state_publisher 驱动 RViz 显示。

电机分组和启用状态从 config/motor_groups.yaml 读取。

话题:
    订阅:
        /head/status   (MotorStatusMsg)  — 头部关节 (电机 1-3)
        /waist/status  (MotorStatusMsg)  — 腰部关节 (电机 31-32)
        /arm/status    (MotorStatusMsg)  — 双臂关节 (电机 11-17, 21-27)
        /leg/status    (MotorStatusMsg)  — 双腿关节 (电机 51-52)
        /inspire_hand/state/left_hand   (JointState) — 左手 6 手指
        /inspire_hand/state/right_hand  (JointState) — 右手 6 手指
    发布:
        /joint_states  (JointState) — 聚合后的关节状态

手部映射:
    真实因时灵巧手仅 6 DOF（motor ID 1-6: little/ring/middle/fore/thumb_bend/thumb_rotation），
    映射至 URDF 对应基关节（_1/_2），其余 mimic 关节由 URDF 自动跟随。

参数:
    publish_rate  (double, 默认 50.0) — /joint_states 发布频率 Hz
"""

import os

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from rclpy.node import Node
from sensor_msgs.msg import JointState
from bodyctrl_msgs.msg import MotorStatusMsg


# ============================================================
# 真实手 motor ID → URDF 关节名映射（因时灵巧手 6 DOF）
#
# URDF 中每手指有 _1/_2 两个关节（_2 为 mimic 自动跟随），
# 拇指额外有 _3/_4 mimic 关节。此处只需映射基关节：
#   - 四个手指 → {side}_{finger}_1_joint
#   - thumb_bend → {side}_thumb_2_joint（弯曲），mimic 驱动 _3/_4
#   - thumb_rotation → {side}_thumb_1_joint（旋转）
# ============================================================

_HAND_MOTOR_TO_URDF: dict[int, str] = {
    1: "{side}_little_1_joint",
    2: "{side}_ring_1_joint",
    3: "{side}_middle_1_joint",
    4: "{side}_index_1_joint",
    5: "{side}_thumb_2_joint",
    6: "{side}_thumb_1_joint",
}

# ============================================================
# 电机型 group → status 话题映射（固定，不放入 YAML）
# ============================================================

_MOTOR_STATUS_TOPICS: dict[str, str] = {
    "head":       "/head/status",
    "left_arm":   "/arm/status",
    "right_arm":  "/arm/status",
    "waist":      "/waist/status",
    "left_leg":   "/leg/status",
    "right_leg":  "/leg/status",
}

# ============================================================
# 关节名列表 — 与 URDF 保持一致
# 手部 URDF 有 12 关节/手，其中仅 6 个基关节由真实手电机驱动，
# 其余为 mimic 关节（_2/_3/_4），由 URDF <mimic> 标签自动跟随。
# ============================================================

JOINT_NAMES: list[str] = [
    # body (7)
    "first_leg_pitch_joint",
    "second_leg_pitch_joint",
    "waist_pitch_joint",
    "waist_yaw_joint",
    "head_yaw_joint",
    "head_pitch_joint",
    "head_roll_joint",
    # left arm (7)
    "shoulder_pitch_l_joint",
    "shoulder_roll_l_joint",
    "shoulder_yaw_l_joint",
    "elbow_pitch_l_joint",
    "elbow_yaw_l_joint",
    "wrist_pitch_l_joint",
    "wrist_roll_l_joint",
    # right arm (7)
    "shoulder_pitch_r_joint",
    "shoulder_roll_r_joint",
    "shoulder_yaw_r_joint",
    "elbow_pitch_r_joint",
    "elbow_yaw_r_joint",
    "wrist_pitch_r_joint",
    "wrist_roll_r_joint",
    # left hand (12)
    "left_thumb_1_joint",
    "left_thumb_2_joint",
    "left_thumb_3_joint",
    "left_thumb_4_joint",
    "left_index_1_joint",
    "left_index_2_joint",
    "left_middle_1_joint",
    "left_middle_2_joint",
    "left_ring_1_joint",
    "left_ring_2_joint",
    "left_little_1_joint",
    "left_little_2_joint",
    # right hand (12)
    "right_thumb_1_joint",
    "right_thumb_2_joint",
    "right_thumb_3_joint",
    "right_thumb_4_joint",
    "right_index_1_joint",
    "right_index_2_joint",
    "right_middle_1_joint",
    "right_middle_2_joint",
    "right_ring_1_joint",
    "right_ring_2_joint",
    "right_little_1_joint",
    "right_little_2_joint",
]


def _load_config() -> dict:
    """从 share 目录加载 motor_groups.yaml。"""
    share = get_package_share_directory("tianyi")
    path = os.path.join(share, "config", "motor_groups.yaml")
    with open(path, "r") as f:
        return yaml.safe_load(f)


def _build_motor_id_to_joint(groups: dict) -> dict[int, str]:
    """从 YAML groups 构建 motor_id → URDF 关节名 映射（仅 enabled 的 motor 型 group）。"""
    mapping: dict[int, str] = {}
    for gname, gconf in groups.items():
        if not gconf.get("enabled", False):
            continue
        joints = gconf.get("joints", None)
        if joints:
            for j in joints:
                mapping[j["motor_id"]] = j["name"]
    return mapping


class RealRobotRelay(Node):
    """真实机器人关节状态 → /joint_states 桥接节点。"""

    def __init__(self):
        super().__init__("real_robot_relay")

        # ── 参数 ──
        self.declare_parameter("publish_rate", 50.0)
        pub_rate = self.get_parameter("publish_rate").value

        # ── 加载 YAML 配置 ──
        config = _load_config()
        groups: dict = config.get("groups", {})

        # ── motor_id → URDF 关节名 映射（从 YAML 构建）──
        self._motor_id_to_joint = _build_motor_id_to_joint(groups)

        # ── 关节名索引映射 ──
        self._name_to_idx: dict[str, int] = {
            name: i for i, name in enumerate(JOINT_NAMES)
        }

        # ── 位置缓存 ──
        self._positions: list[float] = [0.0] * len(JOINT_NAMES)

        # ── 订阅 ──
        self._create_subscriptions(groups)

        # ── 发布 ──
        self._pub = self.create_publisher(JointState, "/joint_states", 10)

        period = 1.0 / pub_rate
        self._timer = self.create_timer(period, self._publish)

        enabled_names = [n for n, g in groups.items() if g.get("enabled")]
        self.get_logger().info(
            f"real_robot_relay 已就绪 | "
            f"motor 映射 {len(self._motor_id_to_joint)} 个 | "
            f"enabled: {enabled_names} | "
            f"{len(JOINT_NAMES)} 个关节 → /joint_states @ {pub_rate}Hz"
        )

    # ================================================================
    # 订阅创建
    # ================================================================

    def _create_subscriptions(self, groups: dict):
        """根据 YAML groups 创建订阅。motor 型按 topic 去重，hand 型各自独立。"""
        qos = 10

        # 收集 motor 型订阅（按 topic 去重）
        motor_topics: set[str] = set()
        hand_groups: list[str] = []

        for gname, gconf in groups.items():
            if not gconf.get("enabled", False):
                continue

            joints = gconf.get("joints", None)
            if joints:
                topic = _MOTOR_STATUS_TOPICS[gname]
                motor_topics.add(topic)
            elif gname.endswith("_hand"):
                hand_groups.append(gname)

        # 创建 motor 型订阅
        for topic in motor_topics:
            self.create_subscription(
                MotorStatusMsg, topic,
                lambda msg: self._process_motor_status(msg), qos)

        # 创建 hand 型订阅
        for gname in hand_groups:
            side = gname[:-5]  # "left_hand" → "left"
            topic = f"/inspire_hand/state/{side}_hand"
            self.create_subscription(
                JointState, topic,
                lambda msg, s=side: self._process_hand_state(msg, s), qos)

    # ── 回调：motor 型状态 ──

    def _process_motor_status(self, msg: MotorStatusMsg):
        """遍历 MotorStatus 数组，将已映射的电机位置写入缓存。"""
        for motor in msg.status:
            motor_id = int(motor.name)
            joint_name = self._motor_id_to_joint.get(motor_id)
            if joint_name is None:
                continue
            idx = self._name_to_idx.get(joint_name)
            if idx is not None:
                self._positions[idx] = float(motor.pos)

    # ── 回调：hand 型状态 ──

    def _process_hand_state(self, msg: JointState, side: str):
        """将真实手 6 手指 motor ID 映射为 URDF 关节名，写入位置缓存。

        msg.name 为 motor ID 1-6（int 字符串），
        通过 _HAND_MOTOR_TO_URDF 查表映射到对应的 URDF 基关节。
        """
        for mid_str, pos in zip(msg.name, msg.position):
            mid = int(mid_str)
            urdf_tpl = _HAND_MOTOR_TO_URDF.get(mid)
            if urdf_tpl is None:
                continue
            joint_name = urdf_tpl.format(side=side)
            idx = self._name_to_idx.get(joint_name)
            if idx is not None:
                self._positions[idx] = float(pos)

    # ── 定时发布 ──

    def _publish(self):
        """定时器回调：发布聚合后的 /joint_states。"""
        js = JointState()
        js.header.stamp = self.get_clock().now().to_msg()
        js.header.frame_id = ""
        js.name = JOINT_NAMES
        js.position = self._positions
        self._pub.publish(js)


# ============================================================
# main
# ============================================================

def main(args=None):
    rclpy.init(args=args)
    node = RealRobotRelay()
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
