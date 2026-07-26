#!/usr/bin/env python3
"""
手部状态交互测试
=================
终端交互式控制右手抓握，发布 /hand_state (Int8)。

用法:
    ros2 run testall hand_state_test

命令:
    open / 0      打开右手
    close / 1     闭合右手
    help          显示帮助
    quit / Ctrl+D 退出
"""

import sys
import threading

from std_msgs.msg import Int8
import rclpy
from rclpy.node import Node


class HandStateTest(Node):
    """交互式手部状态发布节点"""

    def __init__(self):
        super().__init__("hand_state_test")
        self._pub = self.create_publisher(Int8, "/hand_state", 10)
        self.get_logger().info("手部状态测试已就绪, 输入 help 查看命令")

    def publish(self, state: int):
        msg = Int8(data=state)
        self._pub.publish(msg)
        name = "闭合" if state == 1 else "打开"
        self.get_logger().info(f"/hand_state={state} ({name})")
        print(f"  右手 → {name}")

    @staticmethod
    def help():
        print("""
  命令:
    open / 0      打开右手
    close / 1     闭合右手
    help          显示帮助
    quit / Ctrl+D 退出
""")


def spin_thread(node: HandStateTest, stop_event: threading.Event):
    executor = rclpy.executors.SingleThreadedExecutor()
    executor.add_node(node)
    while not stop_event.is_set():
        executor.spin_once(timeout_sec=0.1)
    executor.shutdown()


def main(args=None):
    rclpy.init(args=args)
    node = HandStateTest()
    stop = threading.Event()
    thread = threading.Thread(target=spin_thread, args=(node, stop), daemon=True)
    thread.start()

    print("=" * 45)
    print("  手部状态测试 — open/close/quit, help 查看帮助")
    print("=" * 45)

    try:
        while rclpy.ok():
            try:
                line = input("\n> ").strip()
            except (EOFError, KeyboardInterrupt):
                print("\n退出")
                break

            if not line:
                continue

            cmd = line.lower()

            if cmd in ("quit", "exit", "q"):
                break
            elif cmd == "help":
                node.help()
            elif cmd in ("open", "0"):
                node.publish(0)
            elif cmd in ("close", "1"):
                node.publish(1)
            else:
                print(f"  未知命令: {cmd}, 输入 help 查看帮助")

    finally:
        stop.set()
        thread.join(timeout=1)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
