#!/usr/bin/env python3
"""
录制/回放服务交互测试
==================
终端交互式调用 motion_record / motion_replay 的服务接口。

用法:
    ros2 run testall motion_record_test

命令:
    rec start    开始录制
    rec stop     停止录制并保存 CSV
    play <n>     回放第 n 个 CSV（n 为索引，0-based）
    play stop    停止回放
    help         显示帮助
    quit         退出
"""

import sys
import threading

import rclpy
from rclpy.node import Node
from std_srvs.srv import Trigger
from msgs.srv import Replay


class MotionRecordTest(Node):
    """录制/回放服务交互测试节点。"""

    def __init__(self):
        super().__init__("motion_record_test")

        # 录制服务客户端
        self._rec_start = self.create_client(Trigger, "/motion_record/start")
        self._rec_stop = self.create_client(Trigger, "/motion_record/stop")

        # 回放服务客户端
        self._rep_play = self.create_client(Replay, "/motion_replay/play")
        self._rep_stop = self.create_client(Trigger, "/motion_replay/stop")

        self.get_logger().info("录制/回放测试已就绪, 输入 help 查看命令")

    def wait_services(self, timeout: float = 3.0) -> bool:
        """等待所有服务就绪。"""
        services = [
            ("/motion_record/start", self._rec_start),
            ("/motion_record/stop", self._rec_stop),
            ("/motion_replay/play", self._rep_play),
            ("/motion_replay/stop", self._rep_stop),
        ]
        all_ready = True
        for name, cli in services:
            ok = cli.wait_for_service(timeout)
            if ok:
                print(f"  ✓ {name}")
            else:
                print(f"  ✗ {name} — 未就绪")
                all_ready = False
        return all_ready

    # ── 录制 ──

    def record_start(self):
        """调用 /motion_record/start。"""
        if not self._rec_start.wait_for_service(1.0):
            print("  ✗ /motion_record/start 服务未就绪")
            return
        req = Trigger.Request()
        future = self._rec_start.call_async(req)
        rclpy.spin_until_future_complete(self, future, timeout_sec=3.0)
        resp = future.result()
        if resp is None:
            print("  ✗ 服务调用超时")
        elif resp.success:
            print(f"  ▶ {resp.message}")
        else:
            print(f"  ✗ {resp.message}")

    def record_stop(self):
        """调用 /motion_record/stop。"""
        if not self._rec_stop.wait_for_service(1.0):
            print("  ✗ /motion_record/stop 服务未就绪")
            return
        req = Trigger.Request()
        future = self._rec_stop.call_async(req)
        rclpy.spin_until_future_complete(self, future, timeout_sec=3.0)
        resp = future.result()
        if resp is None:
            print("  ✗ 服务调用超时")
        elif resp.success:
            print(f"  ■ {resp.message}")
        else:
            print(f"  ✗ {resp.message}")

    # ── 回放 ──

    def replay_play(self, index: int):
        """调用 /motion_replay/play。"""
        if not self._rep_play.wait_for_service(1.0):
            print("  ✗ /motion_replay/play 服务未就绪")
            return
        req = Replay.Request()
        req.index = index
        future = self._rep_play.call_async(req)
        rclpy.spin_until_future_complete(self, future, timeout_sec=3.0)
        resp = future.result()
        if resp is None:
            print("  ✗ 服务调用超时")
        elif resp.success:
            print(f"  ▶ {resp.message}")
        else:
            print(f"  ✗ {resp.message}")

    def replay_stop(self):
        """调用 /motion_replay/stop。"""
        if not self._rep_stop.wait_for_service(1.0):
            print("  ✗ /motion_replay/stop 服务未就绪")
            return
        req = Trigger.Request()
        future = self._rep_stop.call_async(req)
        rclpy.spin_until_future_complete(self, future, timeout_sec=3.0)
        resp = future.result()
        if resp is None:
            print("  ✗ 服务调用超时")
        elif resp.success:
            print(f"  ■ {resp.message}")
        else:
            print(f"  ✗ {resp.message}")

    # ── 帮助 ──

    @staticmethod
    def help():
        print("""
  命令:
    rec start    开始录制
    rec stop     停止录制并保存 CSV
    play <n>     回放第 n 个 CSV（n 为索引，0-based）
    play stop    停止回放
    help         显示帮助
    quit         退出
""")


def spin_thread(node: MotionRecordTest, stop_event: threading.Event):
    executor = rclpy.executors.SingleThreadedExecutor()
    executor.add_node(node)
    while not stop_event.is_set():
        executor.spin_once(timeout_sec=0.1)
    executor.shutdown()


def main(args=None):
    rclpy.init(args=args)
    node = MotionRecordTest()
    stop = threading.Event()
    thread = threading.Thread(target=spin_thread, args=(node, stop), daemon=True)
    thread.start()

    print("=" * 50)
    print("  录制/回放测试 — help 查看命令")
    print("=" * 50)
    print("  检查服务状态...")
    node.wait_services(timeout=2.0)
    print()

    try:
        while rclpy.ok():
            try:
                line = input("> ").strip()
            except (EOFError, KeyboardInterrupt):
                print("\n退出")
                break

            if not line:
                continue

            parts = line.lower().split(maxsplit=1)
            cmd = parts[0]
            arg = parts[1] if len(parts) > 1 else ""

            if cmd in ("quit", "exit", "q"):
                break
            elif cmd == "help":
                node.help()
            elif cmd == "rec":
                if arg == "start":
                    node.record_start()
                elif arg == "stop":
                    node.record_stop()
                else:
                    print("  用法: rec start / rec stop")
            elif cmd == "play":
                if arg == "stop":
                    node.replay_stop()
                elif arg.isdigit():
                    node.replay_play(int(arg))
                else:
                    print("  用法: play <索引> / play stop")
            else:
                print(f"  未知命令: {line}, 输入 help 查看帮助")

    finally:
        stop.set()
        thread.join(timeout=1)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
