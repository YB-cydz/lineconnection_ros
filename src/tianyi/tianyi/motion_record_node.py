#!/usr/bin/env python3
"""
motion_record_node.py — 动作录制节点。

订阅真实机器人控制指令话题，将时间戳对齐后的关节角度保存到 CSV 文件。

电机分组和启用状态从 config/motor_groups.yaml 读取，topic 映射保留在节点内。

话题（由 motor_groups.yaml 中 enabled 的 group 决定）:
    /head/cmd_ctrl              (CmdMotorCtrl)      — 头部 3 电机
    /arm/cmd_ctrl               (CmdMotorCtrl)      — 左右臂 14 电机
    /waist/cmd_pos              (CmdSetMotorPosition) — 腰部 3 电机
    /leg/cmd_pos                (CmdSetMotorPosition) — 左右腿电机
    /inspire_hand/ctrl/left_hand  (JointState)      — 左手 6 手指电机
    /inspire_hand/ctrl/right_hand (JointState)      — 右手 6 手指电机

服务:
    /motion_record/start  (std_srvs/Trigger) — 开始录制
    /motion_record/stop   (std_srvs/Trigger) — 停止录制并写入 CSV

用法:
    ros2 run tianyi motion_record_node
"""

import csv
import os
import time
from collections import OrderedDict
from typing import Dict, List, Optional

import numpy as np
import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_srvs.srv import Trigger

from bodyctrl_msgs.msg import CmdMotorCtrl, CmdSetMotorPosition

# ============================================================
# 因时灵巧手 6 个手指电机（MotorName 枚举值 1-6）
# ============================================================
HAND_FINGER_NAMES = ["little", "ring", "middle", "fore", "thumb_bend", "thumb_rotation"]

# ============================================================
# 电机型 group → (topic, msg_type) 映射（固定，不放入 YAML）
# hand 型 group 不在其中，topic 按 /inspire_hand/ctrl/{side}_hand 生成
# ============================================================
_MOTOR_GROUP_TOPICS: Dict[str, tuple] = {
    "head":       ("/head/cmd_ctrl", "cmd_ctrl"),
    "left_arm":   ("/arm/cmd_ctrl",  "cmd_ctrl"),
    "right_arm":  ("/arm/cmd_ctrl",  "cmd_ctrl"),
    "waist":      ("/waist/cmd_pos", "cmd_pos"),
    "left_leg":   ("/leg/cmd_pos",   "cmd_pos"),
    "right_leg":  ("/leg/cmd_pos",   "cmd_pos"),
}


def _hand_csv_names(side: str) -> list:
    """构建带 side 前缀的手部 CSV 列名，如 left_little, left_ring, ..."""
    return [f"{side}_{name}" for name in HAND_FINGER_NAMES]


def _load_config() -> dict:
    """从 share 目录加载 motor_groups.yaml。"""
    share = get_package_share_directory("tianyi")
    path = os.path.join(share, "config", "motor_groups.yaml")
    with open(path, "r") as f:
        return yaml.safe_load(f)


class MotionRecordNode(Node):
    """订阅真实机器人控制指令，录制关节角度到 CSV 文件。"""

    def __init__(self):
        super().__init__("motion_record_node")

        # ── 加载 YAML 配置 ──
        config = _load_config()
        self._record_fps = config.get("record_fps", 50)
        groups: dict = config.get("groups", {})

        # ── 输出目录 ──
        recordings_dir = config.get("recordings_dir", "")
        if not recordings_dir:
            recordings_dir = self._resolve_output_dir()
        os.makedirs(recordings_dir, exist_ok=True)
        self._recordings_dir = recordings_dir

        # ── 构建关节索引 ──
        self._joint_names, self._motor_id_to_idx = self._build_joint_index(groups)
        n_total = len(self._joint_names)
        self.get_logger().info(f"关节总数: {n_total}")

        # ── 指令缓存 ──
        self._cmd_pos = np.full(n_total, np.nan, dtype=np.float32)

        # ── 录制状态 ──
        self._recording = False
        self._buffer: List[Dict[str, float]] = []
        self._start_time: Optional[float] = None

        # ── 订阅 ──
        self._create_subscriptions(groups)

        # ── 服务 ──
        self._srv_start = self.create_service(
            Trigger, "/motion_record/start", self._on_start)
        self._srv_stop = self.create_service(
            Trigger, "/motion_record/stop", self._on_stop)

        # ── 录制定时器 ──
        period = 1.0 / self._record_fps
        self._record_timer = self.create_timer(period, self._record_callback)

        enabled_names = [n for n, g in groups.items() if g.get("enabled")]
        self.get_logger().info(
            f"motion_record_node 已就绪 | "
            f"fps={self._record_fps} | "
            f"enabled: {enabled_names} | "
            f"输出: {self._recordings_dir}"
        )

    # ================================================================
    # 关节索引
    # ================================================================

    def _build_joint_index(self, groups: dict) -> tuple:
        """从 YAML groups 构建 (关节名列表, motor_id → 数组索引 映射)。"""
        names: List[str] = []
        motor_id_to_idx: Dict[int, int] = {}

        for gname, gconf in groups.items():
            if not gconf.get("enabled", False):
                continue

            joints = gconf.get("joints", None)
            if joints:
                # motor 型：显式列出 motor_id → name
                for j in joints:
                    motor_id_to_idx[j["motor_id"]] = len(names)
                    names.append(j["name"])
            elif gname.endswith("_hand"):
                # hand 型：无 joints，motor ID 1-6 隐式映射
                side = gname[:-5]  # "left_hand" → "left"
                names.extend(_hand_csv_names(side))

        return names, motor_id_to_idx

    # ================================================================
    # 订阅创建
    # ================================================================

    def _create_subscriptions(self, groups: dict):
        """根据 YAML groups 创建订阅。同 topic+msg_type 的 motor 型 group 合并为一个订阅。"""
        qos = 10

        # 收集 motor 型订阅（按 topic+msg_type 去重）
        motor_subs: Dict[tuple, set] = {}  # (topic, msg_type) → set of group names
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
    # 输出目录
    # ================================================================

    @staticmethod
    def _resolve_output_dir() -> str:
        """推算 workspace 根目录下的 recordings/。"""
        try:
            share = get_package_share_directory("tianyi")
            ws_root = os.path.abspath(
                os.path.join(share, "..", "..", "..", ".."))
            return os.path.join(ws_root, "recordings")
        except Exception:
            return os.path.join(os.path.expanduser("~"), "ros2ws", "recordings")

    # ================================================================
    # 订阅回调
    # ================================================================

    def _on_cmd_motor_ctrl(self, msg: CmdMotorCtrl):
        """处理 motor 型 CmdMotorCtrl 话题（head, arm）。"""
        for ctrl in msg.cmds:
            mid = int(ctrl.name)
            idx = self._motor_id_to_idx.get(mid)
            if idx is not None:
                self._cmd_pos[idx] = float(ctrl.pos)

    def _on_cmd_motor_pos(self, msg: CmdSetMotorPosition):
        """处理 motor 型 CmdSetMotorPosition 话题（waist, leg）。"""
        for cmd in msg.cmds:
            mid = int(cmd.name)
            idx = self._motor_id_to_idx.get(mid)
            if idx is not None:
                self._cmd_pos[idx] = float(cmd.pos)

    def _on_cmd_hand(self, msg: JointState, side: str):
        """处理 hand 型 JointState 话题（left_hand, right_hand）。

        msg.name 为 motor ID 1-6，msg.position 为百分比值（0~1）。
        通过 motor ID 映射到 CSV 标准列名 left_/right_{finger}。
        """
        for mid_str, pos in zip(msg.name, msg.position):
            mid = int(mid_str)
            if mid < 1 or mid > len(HAND_FINGER_NAMES):
                continue
            finger = HAND_FINGER_NAMES[mid - 1]
            canonical = f"{side}_{finger}"
            try:
                idx = self._joint_names.index(canonical)
            except ValueError:
                continue
            self._cmd_pos[idx] = float(pos)

    # ================================================================
    # 录制定时器
    # ================================================================

    def _record_callback(self):
        """按录制频率采样当前缓存中的关节角度。"""
        if not self._recording:
            return

        now = time.time()
        if self._start_time is None:
            self._start_time = now
        rel_time = now - self._start_time

        # 构建当前帧：NaN 点位填 0.0
        row = OrderedDict()
        row["timestamp"] = round(rel_time, 6)
        for i, name in enumerate(self._joint_names):
            val = self._cmd_pos[i]
            row[name] = 0.0 if (val is None or np.isnan(val)) else float(val)

        self._buffer.append(row)

    # ================================================================
    # 服务回调
    # ================================================================

    def _on_start(self, _request, response):
        """开始录制。"""
        if self._recording:
            response.success = False
            response.message = "已在录制中，请先调用 /motion_record/stop"
            return response

        self._recording = True
        self._buffer.clear()
        self._start_time = None
        self.get_logger().info("▶ 开始录制")
        response.success = True
        response.message = "录制已开始"
        return response

    def _on_stop(self, _request, response):
        """停止录制并写入 CSV。"""
        if not self._recording:
            response.success = False
            response.message = "当前未在录制中"
            return response

        self._recording = False
        n_frames = len(self._buffer)

        if n_frames == 0:
            self.get_logger().warn("录制缓冲区为空，未写入文件")
            response.success = True
            response.message = "停止录制（0 帧）"
            return response

        filepath = self._write_csv()
        total_time = self._buffer[-1]["timestamp"] - self._buffer[0]["timestamp"]
        self.get_logger().info(
            f"■ 停止录制 | {n_frames} 帧 | {total_time:.1f}s | → {filepath}")
        response.success = True
        response.message = f"已保存 {n_frames} 帧到 {filepath}"
        return response

    # ================================================================
    # CSV 写入
    # ================================================================

    def _write_csv(self) -> str:
        """将 buffer 写入 CSV 文件，返回文件路径。"""
        ts = time.strftime("%Y%m%d_%H%M%S")
        filename = f"motion_{ts}.csv"
        filepath = os.path.join(self._recordings_dir, filename)

        fieldnames = ["timestamp"] + self._joint_names
        with open(filepath, "w", newline="") as f:
            writer = csv.DictWriter(f, fieldnames=fieldnames)
            writer.writeheader()
            writer.writerows(self._buffer)

        return filepath

    # ================================================================
    # 生命周期
    # ================================================================

    def shutdown(self):
        """节点销毁前若在录制中则自动保存。"""
        if self._recording and self._buffer:
            self._recording = False
            filepath = self._write_csv()
            self.get_logger().info(f"自动保存: {filepath}")


def main(args=None):
    rclpy.init(args=args)
    node = MotionRecordNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
