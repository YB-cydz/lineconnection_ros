#!/usr/bin/env python3
"""
/arm/cmd_ctrl 指令更新频率探针
===============================
订阅 /arm/cmd_ctrl (CmdMotorCtrl)，统计:

  * 消息到达频率 (帧率)   — ctrl_node 实际发布节奏
  * pos 有效更新频率      — 各电机 pos 相比上一帧变化 ≥ 阈值 的帧数/秒
  * 更新率/帧率 占比      — 远小于 1 说明上游指令在低频变化 (链路瓶颈)

每秒打印一次窗口统计，Ctrl+C 退出时打印全程汇总 (含各电机更新次数，
便于定位哪路电机指令更新最少/卡顿)。

用法:
    ros2 run testall cmd_freq_probe                     # 阈值默认 0.0001 rad
    ros2 run testall cmd_freq_probe --ros-args -p threshold:=0.001
"""

import time

import rclpy
from rclpy.node import Node

from bodyctrl_msgs.msg import CmdMotorCtrl


class CmdFreqProbe(Node):
    """订阅 /arm/cmd_ctrl，统计 pos 实际变化的频率。"""

    def __init__(self):
        super().__init__("cmd_freq_probe")

        self.declare_parameter("threshold", 0.0001)  # rad: pos 变化超此值视为更新
        self._thr = float(self.get_parameter("threshold").value)

        self._last_pos: dict[int, float] = {}
        self._motor_updates: dict[int, int] = {}  # 各电机累计更新次数

        # 窗口统计
        self._win_frames = 0
        self._win_updates = 0
        self._win_t0 = time.monotonic()
        # 全程统计
        self._tot_frames = 0
        self._tot_updates = 0
        self._tot_t0 = time.monotonic()

        self._sub = self.create_subscription(
            CmdMotorCtrl, "/arm/cmd_ctrl", self._on_cmd, 10)
        self._timer = self.create_timer(1.0, self._report)

        self.get_logger().info(
            f"cmd_freq_probe 已就绪 | 订阅 /arm/cmd_ctrl | "
            f"pos 变化阈值 {self._thr} rad")

    def _on_cmd(self, msg: CmdMotorCtrl) -> None:
        self._win_frames += 1
        self._tot_frames += 1
        changed = False
        for c in msg.cmds:
            mid = int(c.name)
            last = self._last_pos.get(mid)
            if last is not None and abs(c.pos - last) >= self._thr:
                changed = True
                self._motor_updates[mid] = self._motor_updates.get(mid, 0) + 1
            self._last_pos[mid] = c.pos
        if changed:
            self._win_updates += 1
            self._tot_updates += 1

    def _report(self) -> None:
        now = time.monotonic()
        dt = now - self._win_t0
        if dt <= 0:
            return
        rate = self._win_frames / dt
        up = self._win_updates / dt
        pct = self._win_updates / max(self._win_frames, 1) * 100.0
        self.get_logger().info(
            f"帧率 {rate:6.1f} Hz | pos 更新率 {up:6.1f} Hz "
            f"(占比 {pct:4.1f}%) | 电机 {len(self._last_pos)} 个")
        self._win_frames = 0
        self._win_updates = 0
        self._win_t0 = now

    def _report_total(self) -> None:
        dt = time.monotonic() - self._tot_t0
        if dt <= 0 or self._tot_frames == 0:
            self.get_logger().info("未收到任何 /arm/cmd_ctrl 消息")
            return
        rate = self._tot_frames / dt
        up = self._tot_updates / dt
        self.get_logger().info(
            f"── 全程汇总 ({dt:.1f}s) ──\n"
            f"帧率 {rate:.1f} Hz | pos 更新率 {up:.1f} Hz "
            f"(占比 {self._tot_updates / self._tot_frames * 100:.1f}%)")
        # 各电机更新次数 (升序, 更新最少的排前面便于定位卡顿)
        items = sorted(self._motor_updates.items(), key=lambda kv: kv[1])
        line = "  " + "  ".join(
            f"id{mid}:{n}Hz" for mid, n in items)
        self.get_logger().info(f"各电机累计更新次数 (全程 {dt:.0f}s):\n{line}")

    def destroy_node(self) -> None:
        self._report_total()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = CmdFreqProbe()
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
