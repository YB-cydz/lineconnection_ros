#!/usr/bin/env python3
"""virtual_bridge.py — 真实机器人控制指令 → 仿真控制话题桥接节点。

订阅 6 路真实机器人控制指令话题，将电机 ID 或手指 motor ID 映射为
URDF 关节名，再路由至 5 路仿真控制话题（``BodyJoints`` / ``ArmJoints`` / ``HandJoints``），
用于将 motion_replay_node 回放的录制数据注入 MuJoCo 仿真，验证回放正确性。

电机分组和启用状态从 config/motor_groups.yaml 读取，topic 映射保留在节点内。

话题:
    订阅:
        /head/cmd_ctrl              (CmdMotorCtrl)      — 头部 3 电机
        /arm/cmd_ctrl               (CmdMotorCtrl)      — 左右臂 14 电机
        /waist/cmd_pos              (CmdSetMotorPosition) — 腰部 3 电机
        /leg/cmd_pos                (CmdSetMotorPosition) — 左右腿电机
        /inspire_hand/ctrl/left_hand  (JointState)      — 左手 6 手指电机
        /inspire_hand/ctrl/right_hand (JointState)      — 右手 6 手指电机
    发布:
        /joint_command/body         (BodyJoints)        — 头腰部 7 关节
        /joint_command/left_arm     (ArmJoints)         — 左臂 7 关节
        /joint_command/right_arm    (ArmJoints)         — 右臂 7 关节
        /joint_command/left_hand    (HandJoints)        — 左手 12 关节
        /joint_command/right_hand   (HandJoints)        — 右手 12 关节

参数:
    publish_rate  (double, 默认 50.0) — 仿真指令发布频率 Hz

用法:
    ros2 run tianyi virtual_bridge
    ros2 run tianyi virtual_bridge --ros-args -p publish_rate:=100.0
"""

import os
import re
from typing import Dict, List, Optional, Tuple

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from rclpy.node import Node
from sensor_msgs.msg import JointState

from bodyctrl_msgs.msg import CmdMotorCtrl, CmdSetMotorPosition
from msgs.msg import ArmJoints, BodyJoints, HandJoints


# ============================================================
# 真实手 motor ID → URDF 关节名映射（因时灵巧手 6 DOF）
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
# 因时灵巧手 6 个手指 motor ID 对应的手指名
# ============================================================

HAND_FINGER_NAMES = ["little", "ring", "middle", "fore", "thumb_bend", "thumb_rotation"]

# ============================================================
# 电机型 group → (topic, msg_type) 映射（固定，不放入 YAML）
# ============================================================

_MOTOR_GROUP_TOPICS: Dict[str, Tuple[str, str]] = {
    "head":       ("/head/cmd_ctrl", "cmd_ctrl"),
    "left_arm":   ("/arm/cmd_ctrl",  "cmd_ctrl"),
    "right_arm":  ("/arm/cmd_ctrl",  "cmd_ctrl"),
    "waist":      ("/waist/cmd_pos", "cmd_pos"),
    "left_leg":   ("/leg/cmd_pos",   "cmd_pos"),
    "right_leg":  ("/leg/cmd_pos",   "cmd_pos"),
}

# ============================================================
# 关节名 → (sim 目标) 路由正则
# ============================================================
# 臂: *_l_joint / *_r_joint → ArmJoints, field = 去掉 _{side}_joint
_ARM_RE = re.compile(r"^(.+)_(l|r)_joint$")
# 手: left_*_joint / right_*_joint → HandJoints, field = 去掉 {side}_ 前缀和 _joint 后缀
_HAND_RE = re.compile(r"^(left|right)_(.+)_joint$")


def _load_config() -> dict:
    """从 share 目录加载 motor_groups.yaml。"""
    share = get_package_share_directory("tianyi")
    path = os.path.join(share, "config", "motor_groups.yaml")
    with open(path, "r") as f:
        return yaml.safe_load(f)


def _build_motor_id_to_joint(groups: dict) -> dict[int, str]:
    """从 YAML groups 构建 motor_id → URDF 关节名 映射（仅 enabled 的 motor 型 group）。"""
    mapping: dict[int, str] = {}
    for _gname, gconf in groups.items():
        if not gconf.get("enabled", False):
            continue
        joints = gconf.get("joints", None)
        if joints:
            for j in joints:
                mapping[j["motor_id"]] = j["name"]
    return mapping


# ============================================================
# 关节名 → sim 路由
# ============================================================


def _route_joint(joint_name: str) -> Optional[Tuple[str, str, str]]:
    """将 URDF 关节名路由到 (sim_topic_key, sim_field, side_or_none)。

    返回:
        (topic_key, field_name, side) 其中 side 仅 hand 非空
        topic_key: "body" | "arm" | "hand"
        无法路由返回 None
    """
    # 手: left_xxx_joint / right_xxx_joint
    m = _HAND_RE.match(joint_name)
    if m:
        side = m.group(1)       # "left" / "right"
        field = m.group(2)      # e.g. "thumb_1", "index_2"
        return ("hand", field, side)

    # 臂: xxx_l_joint / xxx_r_joint
    m = _ARM_RE.match(joint_name)
    if m:
        field = m.group(1)      # e.g. "shoulder_pitch", "elbow_yaw"
        side = m.group(2)       # "l" / "r"
        return ("arm", field, side)

    # body: 其余 *_joint
    if joint_name.endswith("_joint"):
        field = joint_name[:-len("_joint")]
        return ("body", field, None)

    return None


# ============================================================
# VirtualBridge 节点
# ============================================================


class VirtualBridge(Node):
    """真实机器人控制指令 → 仿真控制话题桥接节点。"""

    def __init__(self):
        super().__init__("virtual_bridge")

        # ── 参数 ──
        self.declare_parameter("publish_rate", 50.0)
        pub_rate = self.get_parameter("publish_rate").value

        # ── 加载 YAML 配置 ──
        config = _load_config()
        groups: dict = config.get("groups", {})

        # ── motor_id → URDF 关节名 ──
        self._motor_id_to_joint = _build_motor_id_to_joint(groups)

        # ── 构建路由表: joint_name → (topic_key, field, side, cache_entry) ──
        self._route_table: dict[str, dict] = {}
        self._build_route_table(groups)

        # ── 仿真消息缓存 ──
        self._body_cache: dict[str, float] = {}          # field → value
        self._arm_cache: dict[str, dict[str, float]] = {"l": {}, "r": {}}
        self._hand_cache: dict[str, dict[str, float]] = {"left": {}, "right": {}}

        self._init_caches()

        # ── 订阅 ──
        self._create_subscriptions(groups)

        # ── 发布器 ──
        self._pub_body = self.create_publisher(BodyJoints, "/joint_command/body", 10)
        self._pub_left_arm = self.create_publisher(ArmJoints, "/joint_command/left_arm", 10)
        self._pub_right_arm = self.create_publisher(ArmJoints, "/joint_command/right_arm", 10)
        self._pub_left_hand = self.create_publisher(HandJoints, "/joint_command/left_hand", 10)
        self._pub_right_hand = self.create_publisher(HandJoints, "/joint_command/right_hand", 10)

        # ── 定时发布 ──
        period = 1.0 / pub_rate
        self._timer = self.create_timer(period, self._publish_all)

        enabled_names = [n for n, g in groups.items() if g.get("enabled")]
        self.get_logger().info(
            f"virtual_bridge 已就绪 | "
            f"motor 映射 {len(self._motor_id_to_joint)} 个 | "
            f"路由 {len(self._route_table)} 条 | "
            f"enabled: {enabled_names} | "
            f"→ 5 路 sim 指令 @ {pub_rate}Hz"
        )

    # ================================================================
    # 路由表 & 缓存初始化
    # ================================================================

    def _build_route_table(self, groups: dict):
        """从 YAML groups 构建 joint_name → 路由条目 映射。

        每条路由条目:
            - topic_key: "body" | "arm" | "hand"
            - field: sim 消息字段名
            - side: arm ("l"/"r") 或 hand ("left"/"right")
            - motor_id: 源电机 ID（hand 为 None）
        """
        for gname, gconf in groups.items():
            if not gconf.get("enabled", False):
                continue

            joints = gconf.get("joints", None)
            if joints:
                # motor 型：从 YAML 显式列出 motor_id → joint_name
                for j in joints:
                    mid = j["motor_id"]
                    jname = j["name"]
                    route = _route_joint(jname)
                    if route is None:
                        self.get_logger().warn(f"无法路由关节: {jname}")
                        continue
                    topic_key, field, side = route
                    self._route_table[jname] = {
                        "topic_key": topic_key,
                        "field": field,
                        "side": side,
                        "motor_id": mid,
                    }

    def _init_caches(self):
        """根据路由表初始化所有缓存条目为 0.0。"""
        for jname, entry in self._route_table.items():
            topic_key = entry["topic_key"]
            field = entry["field"]
            side = entry["side"]

            if topic_key == "body":
                self._body_cache[field] = 0.0
            elif topic_key == "arm":
                self._arm_cache[side][field] = 0.0
            elif topic_key == "hand":
                self._hand_cache[side][field] = 0.0

    # ================================================================
    # 订阅创建
    # ================================================================

    def _create_subscriptions(self, groups: dict):
        """根据 YAML groups 创建订阅。同 topic+msg_type 去重。"""
        qos = 10

        # 收集 motor 型订阅（按 topic+msg_type 去重）
        motor_subs: Dict[Tuple[str, str], set] = {}
        hand_groups: List[str] = []

        for gname, gconf in groups.items():
            if not gconf.get("enabled", False):
                continue

            joints = gconf.get("joints", None)
            if joints:
                topic, msg_type = _MOTOR_GROUP_TOPICS[gname]
                motor_subs.setdefault((topic, msg_type), set()).add(gname)
            elif gname.endswith("_hand"):
                hand_groups.append(gname)

        # 创建 motor 型订阅
        for (topic, msg_type) in motor_subs:
            if msg_type == "cmd_ctrl":
                self.create_subscription(
                    CmdMotorCtrl, topic, self._on_cmd_motor_ctrl, qos)
            elif msg_type == "cmd_pos":
                self.create_subscription(
                    CmdSetMotorPosition, topic, self._on_cmd_motor_pos, qos)

        # 创建 hand 型订阅
        for gname in hand_groups:
            side = gname[:-5]  # "left_hand" → "left"
            topic = f"/inspire_hand/ctrl/{side}_hand"
            self.create_subscription(
                JointState, topic,
                lambda msg, s=side: self._on_cmd_hand(msg, s), qos)

    # ================================================================
    # 订阅回调
    # ================================================================

    def _on_cmd_motor_ctrl(self, msg: CmdMotorCtrl):
        """处理 CmdMotorCtrl（head, arm）。"""
        for ctrl in msg.cmds:
            mid = int(ctrl.name)
            jname = self._motor_id_to_joint.get(mid)
            if jname is None:
                continue
            entry = self._route_table.get(jname)
            if entry is None:
                continue
            self._write_cache(entry, float(ctrl.pos))

    def _on_cmd_motor_pos(self, msg: CmdSetMotorPosition):
        """处理 CmdSetMotorPosition（waist, leg）。"""
        for cmd in msg.cmds:
            mid = int(cmd.name)
            jname = self._motor_id_to_joint.get(mid)
            if jname is None:
                continue
            entry = self._route_table.get(jname)
            if entry is None:
                continue
            self._write_cache(entry, float(cmd.pos))

    def _on_cmd_hand(self, msg: JointState, side: str):
        """处理 hand 型 JointState（left_hand, right_hand）。

        msg.name 为 motor ID 1-6（int 字符串），
        msg.position 为百分比值（0~1），
        通过 _HAND_MOTOR_TO_URDF 映射到 URDF 关节名，再路由至 hand cache。
        """
        for mid_str, pos in zip(msg.name, msg.position):
            mid = int(mid_str)
            urdf_tpl = _HAND_MOTOR_TO_URDF.get(mid)
            if urdf_tpl is None:
                continue
            jname = urdf_tpl.format(side=side)
            entry = self._route_table.get(jname)
            if entry is None:
                # hand 关节不在 YAML 中显式列出，动态创建路由
                route = _route_joint(jname)
                if route is None:
                    continue
                topic_key, field, s = route
                entry = {
                    "topic_key": topic_key,
                    "field": field,
                    "side": s,
                }
                self._route_table[jname] = entry
                # 初始化对应缓存
                if topic_key == "hand":
                    self._hand_cache.setdefault(s, {})[field] = 0.0
            self._write_cache(entry, float(pos))

    # ================================================================
    # 缓存写入
    # ================================================================

    def _write_cache(self, entry: dict, value: float):
        """根据路由条目将值写入对应缓存。"""
        topic_key = entry["topic_key"]
        field = entry["field"]
        side = entry.get("side")

        if topic_key == "body":
            self._body_cache[field] = value
        elif topic_key == "arm":
            if side:
                self._arm_cache[side][field] = value
        elif topic_key == "hand":
            if side:
                self._hand_cache[side][field] = value

    # ================================================================
    # 定时发布
    # ================================================================

    def _publish_all(self):
        """发布 5 路仿真控制话题。"""
        self._pub_body.publish(self._build_body_msg())
        self._pub_left_arm.publish(self._build_arm_msg("l"))
        self._pub_right_arm.publish(self._build_arm_msg("r"))
        self._pub_left_hand.publish(self._build_hand_msg("left"))
        self._pub_right_hand.publish(self._build_hand_msg("right"))

    def _build_body_msg(self) -> BodyJoints:
        msg = BodyJoints()
        for field, val in self._body_cache.items():
            try:
                setattr(msg, field, float(val))
            except AttributeError:
                pass
        return msg

    def _build_arm_msg(self, side: str) -> ArmJoints:
        msg = ArmJoints()
        cache = self._arm_cache.get(side, {})
        for field, val in cache.items():
            try:
                setattr(msg, field, float(val))
            except AttributeError:
                pass
        return msg

    def _build_hand_msg(self, side: str) -> HandJoints:
        msg = HandJoints()
        cache = self._hand_cache.get(side, {})
        for field, val in cache.items():
            try:
                setattr(msg, field, float(val))
            except AttributeError:
                pass
        return msg


# ============================================================
# main
# ============================================================

def main(args=None):
    rclpy.init(args=args)
    node = VirtualBridge()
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
