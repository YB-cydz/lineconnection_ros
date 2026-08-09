#!/usr/bin/env python3
"""
motion_replay_node.py — 动作回放节点。

从 config/motion_replay.yaml 读取多个 CSV 文件路径，通过 /motion_replay/play
服务（msgs/srv/Replay，传入 Int8 索引）指定回放第几个文件，按原始时序将关节
角度指令发布回真实机器人的控制指令话题。回放中收到新请求时返回失败并提示阻塞。
回放完成后通过 /motion_replay/done（Int8）通知。

电机分组和启用状态从 config/motor_groups.yaml 读取，topic 映射保留在节点内。

话题（发布）:
    /head/cmd_ctrl              (CmdMotorCtrl)
    /arm/cmd_ctrl               (CmdMotorCtrl)
    /waist/cmd_pos              (CmdSetMotorPosition)
    /leg/cmd_pos                (CmdSetMotorPosition)
    /inspire_hand/ctrl/left_hand  (JointState)
    /inspire_hand/ctrl/right_hand (JointState)
    /motion_replay/done         (Int8)  — 回放完成时发布，值为 CSV 索引

服务:
    /motion_replay/play  (msgs/srv/Replay)  — 传入 CSV 索引开始回放
    /motion_replay/stop  (std_srvs/Trigger) — 停止回放

用法:
    ros2 run tianyi motion_replay_node
    # 触发回放: ros2 service call /motion_replay/play msgs/srv/Replay "{index: 0}"
"""

import csv
import os
import time
from typing import Dict, List, Optional, Tuple

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Int8
from std_srvs.srv import Trigger

from bodyctrl_msgs.msg import CmdMotorCtrl, CmdSetMotorPosition, MotorCtrl, SetMotorPosition
from msgs.srv import Replay


# ============================================================
# 因时灵巧手 6 个手指电机（MotorName 枚举值 1-6）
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


def _load_motor_groups() -> dict:
    """从 share 目录加载 motor_groups.yaml。"""
    share = get_package_share_directory("tianyi")
    path = os.path.join(share, "config", "motor_groups.yaml")
    with open(path, "r") as f:
        return yaml.safe_load(f)


def _load_replay_config() -> dict:
    """从 share 目录加载 motion_replay.yaml。"""
    share = get_package_share_directory("tianyi")
    path = os.path.join(share, "config", "motion_replay.yaml")
    with open(path, "r") as f:
        return yaml.safe_load(f)


class MotionReplayNode(Node):
    """读取 CSV 文件，按时间发布关节指令到真实机器人控制话题。"""

    def __init__(self):
        super().__init__("motion_replay_node")

        # ── 加载 YAML 配置 ──
        replay_config = _load_replay_config()
        self._csv_files: List[str] = replay_config.get("csv_files", [])
        self._loop = replay_config.get("loop", False)
        self._speed_scale = float(replay_config.get("speed_scale", 1.0))

        motor_config = _load_motor_groups()
        groups: dict = motor_config.get("groups", {})
        # 位置环 PD 参数（motor_id → {kp, kd}），未配置的电机 kp=0 kd=0
        self._pd_gains: Dict[int, Dict[str, float]] = motor_config.get("pd_gains", {})

        # ── 构建发布组（从 YAML groups，按 topic+msg_type 去重）──
        self._pub_groups = self._build_pub_groups(groups)

        # ── 回放状态 ──
        self._frames: List[Dict[str, float]] = []
        self._current_index: int = -1
        self._playing = False
        self._frame_idx = 0
        self._replay_start_wall: Optional[float] = None
        self._frame_start_offset: Optional[float] = None

        # ── 定时器 ──
        self._replay_timer = self.create_timer(0.005, self._replay_tick)  # 200 Hz

        # ── 服务: 回放指令 ──
        self._srv_play = self.create_service(
            Replay, "/motion_replay/play", self._on_play)

        # ── 发布: 完成通知 ──
        self._done_pub = self.create_publisher(Int8, "/motion_replay/done", 10)

        # ── 服务: 停止 ──
        self._srv_stop = self.create_service(
            Trigger, "/motion_replay/stop", self._on_stop)

        # ── 启动日志 ──
        enabled_names = [pg["group_names"] for pg in self._pub_groups]
        self.get_logger().info(
            f"motion_replay_node 已就绪 | "
            f"发布组: {enabled_names} | "
            f"loop={self._loop} speed_scale={self._speed_scale}"
        )
        if self._csv_files:
            self.get_logger().info(
                f"已配置 {len(self._csv_files)} 个 CSV 文件:\n" +
                "\n".join(f"  [{i}] {p}" for i, p in enumerate(self._csv_files))
            )
        else:
            self.get_logger().warn("未配置 CSV 文件，请在 motion_replay.yaml 中添加 csv_files 列表")
        self.get_logger().info("等待 /motion_replay/play (Replay) 服务调用...")

    # ================================================================
    # 发布组构建
    # ================================================================

    def _build_pub_groups(self, groups: dict) -> list:
        """从 YAML groups 构建发布组列表。

        同 topic+msg_type 的 motor 型 group 合并为一个发布组，hand 型各自独立。
        """
        motor_pub_groups: Dict[Tuple[str, str], dict] = {}
        hand_groups: List[dict] = []

        for gname, gconf in groups.items():
            if not gconf.get("enabled", False):
                continue

            joints = gconf.get("joints", None)
            if joints:
                topic, msg_type = _MOTOR_GROUP_TOPICS[gname]
                key = (topic, msg_type)
                if key not in motor_pub_groups:
                    motor_pub_groups[key] = {
                        "topic": topic,
                        "msg_type": msg_type,
                        "motor_ids": [],
                        "joint_names": [],
                        "group_names": [],
                    }
                pg = motor_pub_groups[key]
                pg["group_names"].append(gname)
                for j in joints:
                    pg["motor_ids"].append(j["motor_id"])
                    pg["joint_names"].append(j["name"])
            elif gname.endswith("_hand"):
                side = gname[:-5]
                hand_groups.append({
                    "side": side,
                    "group_names": [gname],
                })

        pub_groups: list = []
        qos = 10

        for (topic, msg_type), pg in motor_pub_groups.items():
            if msg_type == "cmd_ctrl":
                pub = self.create_publisher(CmdMotorCtrl, topic, qos)
            else:
                pub = self.create_publisher(CmdSetMotorPosition, topic, qos)
            pg["publisher"] = pub
            pub_groups.append(pg)

        for hg in hand_groups:
            side = hg["side"]
            topic = f"/inspire_hand/ctrl/{side}_hand"
            pub = self.create_publisher(JointState, topic, qos)
            hg["publisher"] = pub
            hg["msg_type"] = "hand"
            pub_groups.append(hg)

        return pub_groups

    # ================================================================
    # CSV 加载
    # ================================================================

    def _load_csv(self, path: str) -> List[Dict[str, float]]:
        """读取 CSV 文件，返回帧列表。"""
        if not os.path.isfile(path):
            raise FileNotFoundError(f"CSV 文件不存在: {path}")

        frames: List[Dict[str, float]] = []
        with open(path, "r", newline="") as f:
            reader = csv.DictReader(f)
            for row in reader:
                frame: Dict[str, float] = {}
                for key, val in row.items():
                    try:
                        frame[key] = float(val)
                    except (ValueError, TypeError):
                        frame[key] = 0.0
                if "timestamp" in frame:
                    frames.append(frame)

        return frames

    # ================================================================
    # 回放指令
    # ================================================================

    def _on_play(self, request, response):
        """服务回调：接收 CSV 索引，加载并开始回放。

        若已在回放中则返回失败，提示先调用 /motion_replay/stop。
        """
        if self._playing:
            response.success = False
            response.message = (
                f"回放中 [{self._current_index}]，请先调用 /motion_replay/stop 再试")
            self.get_logger().warn(
                f"拒绝回放请求 [{request.index}]：当前正在回放 [{self._current_index}]")
            return response

        index = request.index

        if index < 0 or index >= len(self._csv_files):
            response.success = False
            response.message = (
                f"无效索引 {index}（有效范围 0~{len(self._csv_files) - 1}）")
            self.get_logger().error(response.message)
            return response

        csv_path = self._csv_files[index]
        self.get_logger().info(f"加载 CSV [{index}]: {csv_path}")

        try:
            frames = self._load_csv(csv_path)
        except FileNotFoundError as e:
            response.success = False
            response.message = str(e)
            self.get_logger().error(str(e))
            return response

        if not frames:
            response.success = False
            response.message = f"CSV 文件为空: {csv_path}"
            self.get_logger().error(response.message)
            return response

        self._frames = frames
        self._current_index = index
        self._playing = True
        self._frame_idx = 0
        self._replay_start_wall = time.time()
        self._frame_start_offset = self._frames[0]["timestamp"]

        total_t = self._frames[-1]["timestamp"] - self._frames[0]["timestamp"]
        self.get_logger().info(
            f"▶ 开始回放 [{index}] | {len(self._frames)} 帧 | "
            f"时长 {total_t:.1f}s | speed={self._speed_scale}x"
        )

        response.success = True
        response.message = f"已开始回放 [{index}] ({len(self._frames)} 帧)"
        return response

    # ================================================================
    # 回放 tick
    # ================================================================

    def _replay_tick(self):
        """200Hz 定时器：检查是否到下一帧的发布时间。"""
        if not self._playing:
            return

        now = time.time()
        elapsed = (now - self._replay_start_wall) * self._speed_scale

        while self._frame_idx < len(self._frames):
            frame_ts = self._frames[self._frame_idx]["timestamp"]
            target_elapsed = frame_ts - self._frame_start_offset
            if elapsed < target_elapsed:
                break

            self._publish_frame(self._frames[self._frame_idx])
            self._frame_idx += 1

        # 播放完毕
        if self._frame_idx >= len(self._frames):
            if self._loop:
                self.get_logger().info(f"⟳ 循环回放 [{self._current_index}]")
                self._frame_idx = 0
                self._replay_start_wall = time.time()
                self._frame_start_offset = self._frames[0]["timestamp"]
            else:
                self._playing = False
                done_msg = Int8()
                done_msg.data = self._current_index
                self._done_pub.publish(done_msg)
                self.get_logger().info(
                    f"■ 回放结束 [{self._current_index}] → /motion_replay/done")

    # ================================================================
    # 帧发布
    # ================================================================

    def _publish_frame(self, frame: Dict[str, float]):
        """将一帧数据按所有发布组构建消息并发布。"""
        now = self.get_clock().now().to_msg()

        for pg in self._pub_groups:
            msg_type = pg["msg_type"]
            pub = pg["publisher"]

            if msg_type == "hand":
                self._publish_hand_frame(frame, pg["side"], pub, now)
            elif msg_type == "cmd_ctrl":
                cmds = self._build_motor_ctrl_cmds(
                    frame, pg["motor_ids"], pg["joint_names"])
                if cmds:
                    msg = CmdMotorCtrl()
                    msg.header.stamp = now
                    msg.cmds = cmds
                    pub.publish(msg)
            elif msg_type == "cmd_pos":
                cmds = self._build_motor_pos_cmds(
                    frame, pg["motor_ids"], pg["joint_names"])
                if cmds:
                    msg = CmdSetMotorPosition()
                    msg.header.stamp = now
                    msg.cmds = cmds
                    pub.publish(msg)

    # ================================================================
    # 消息构建辅助
    # ================================================================

    def _build_motor_ctrl_cmds(
        self,
        frame: Dict[str, float],
        motor_ids: List[int],
        joint_names: List[str],
    ) -> List[MotorCtrl]:
        """从帧数据构建 MotorCtrl 列表（用于 CmdMotorCtrl），PD 参数取自 pd_gains。"""
        cmds: List[MotorCtrl] = []
        for mid, jname in zip(motor_ids, joint_names):
            pos = frame.get(jname, 0.0)
            g = self._pd_gains.get(mid, {})
            ctrl = MotorCtrl()
            ctrl.name = mid
            ctrl.kp = g.get("kp", 0.0)
            ctrl.kd = g.get("kd", 0.0)
            ctrl.pos = float(pos)
            ctrl.spd = 0.0
            ctrl.tor = 0.0
            cmds.append(ctrl)
        return cmds

    @staticmethod
    def _build_motor_pos_cmds(
        frame: Dict[str, float],
        motor_ids: List[int],
        joint_names: List[str],
    ) -> List[SetMotorPosition]:
        """从帧数据构建 SetMotorPosition 列表（用于 CmdSetMotorPosition）。"""
        cmds: List[SetMotorPosition] = []
        for mid, jname in zip(motor_ids, joint_names):
            pos = frame.get(jname, 0.0)
            cmd = SetMotorPosition()
            cmd.name = mid
            cmd.pos = float(pos)
            cmd.spd = 0.0
            cmd.cur = 0.0
            cmds.append(cmd)
        return cmds

    @staticmethod
    def _publish_hand_frame(
        frame: Dict[str, float],
        side: str,
        publisher,
        stamp,
    ):
        """从帧数据构建 JointState 并发布到 /inspire_hand/ctrl/{side}_hand。"""
        msg = JointState()
        msg.header.stamp = stamp
        msg.name = [str(i) for i in range(1, 7)]  # motor ID 1-6
        msg.position = [
            float(frame.get(f"{side}_{name}", 0.0)) for name in HAND_FINGER_NAMES
        ]
        publisher.publish(msg)

    # ================================================================
    # 服务回调
    # ================================================================

    def _on_stop(self, request, response):
        """停止回放。"""
        if not self._playing:
            response.success = False
            response.message = "当前未在回放中"
            return response

        self._playing = False
        self.get_logger().info(
            f"■ 手动停止回放 [{self._current_index}] "
            f"(帧 {self._frame_idx}/{len(self._frames)})")
        response.success = True
        response.message = f"回放已停止 (帧 {self._frame_idx})"
        return response


def main(args=None):
    rclpy.init(args=args)
    try:
        node = MotionReplayNode()
    except (ValueError, FileNotFoundError) as e:
        print(f"[ERROR] {e}")
        if rclpy.ok():
            rclpy.shutdown()
        return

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
