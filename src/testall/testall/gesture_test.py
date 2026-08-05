#!/usr/bin/env python3
"""
手势控制交互测试（6 DOF）
========================
终端交互式控制双手手势，发布 /gesture_cmd (GesturesMsg)。

每只手独立指定手势 ID 和幅度 (0~1, 0=张开, 1=闭合)。

用法:
    ros2 run testall gesture_test

命令:
    right <gesture_id> <range>   右手手势 (如 right 1 0.5)
    left  <gesture_id> <range>   左手手势 (如 left 2 1.0)
    both  <gesture_id> <range>   双手同时
    list                          列出所有手势
    help                          显示帮助
    quit / Ctrl+D                 退出

示例:
    right 1 0.0     右手手势1 打开
    right 1 1.0     右手手势1 闭合
    right 1 0.5     右手手势1 半开
    left 2 0.8      左手手势2 0.8
    both 1 0.3      双手手势1 0.3
"""

import sys
import threading

import rclpy
from rclpy.node import Node

from msgs.msg import GesturesMsg


class GestureTest(Node):
    """交互式手势指令发布节点"""

    def __init__(self):
        super().__init__("gesture_test")
        self._pub = self.create_publisher(GesturesMsg, "/gesture_cmd", 10)
        self.get_logger().info("手势测试已就绪，输入 help 查看命令")

    def publish(self, left_id: int = 0, right_id: int = 0,
                left_range: float = 0.0, right_range: float = 0.0):
        """发布 GesturesMsg。id=0 表示不操作该手。"""
        msg = GesturesMsg()
        msg.left_gesture = left_id
        msg.right_gesture = right_id
        msg.left_range = float(left_range)
        msg.right_range = float(right_range)
        self._pub.publish(msg)

        parts = []
        if left_id:
            parts.append(f"左手 手势{left_id} range={left_range:.2f}")
        if right_id:
            parts.append(f"右手 手势{right_id} range={right_range:.2f}")
        info = " / ".join(parts) if parts else "空闲"
        self.get_logger().info(info)
        print(f"  发布: {info}")

    @staticmethod
    def help():
        print("""
  命令:
    right <id> <range>   右手手势 (如 right 1 0.5)
    left  <id> <range>   左手手势 (如 left 2 1.0)
    both  <id> <range>   双手同时
    list                 列出已知手势
    help                 显示帮助
    quit                 退出

  说明:
    gesture_id: 手势编号（见 list）
    range:      0.0=张开 ~ 1.0=闭合
""")


def spin_thread(node: GestureTest, stop_event: threading.Event):
    executor = rclpy.executors.SingleThreadedExecutor()
    executor.add_node(node)
    while not stop_event.is_set():
        executor.spin_once(timeout_sec=0.1)
    executor.shutdown()


# 手势列表（与 hand 的 f2_gestures.yaml 同步维护）
GESTURE_LIST = {
    0: "拿捏",
    1: "握拳",
}


def main(args=None):
    rclpy.init(args=args)
    node = GestureTest()
    stop = threading.Event()
    thread = threading.Thread(target=spin_thread, args=(node, stop), daemon=True)
    thread.start()

    print("=" * 50)
    print("  手势控制测试 (6 DOF) — 输入 help 查看命令")
    print("=" * 50)

    try:
        while rclpy.ok():
            try:
                line = input("\n> ").strip()
            except (EOFError, KeyboardInterrupt):
                print("\n退出")
                break

            if not line:
                continue

            parts = line.lower().split()

            if parts[0] in ("quit", "exit", "q"):
                break

            elif parts[0] == "help":
                node.help()
                continue

            elif parts[0] == "list":
                print("\n  手势列表:")
                for gid, desc in GESTURE_LIST.items():
                    print(f"    {gid}: {desc}")
                continue

            # right / left / both
            hand = parts[0]
            if hand not in ("right", "left", "both"):
                print(f"  未知命令: {hand}, 输入 help 查看帮助")
                continue

            if len(parts) < 3:
                print(f"  用法: {hand} <gesture_id> <range>")
                continue

            try:
                gid = int(parts[1])
                rng = float(parts[2])
            except ValueError:
                print(f"  gesture_id 和 range 必须是数字")
                continue

            if not (0.0 <= rng <= 1.0):
                print(f"  range 必须在 0~1 之间")
                continue

            if hand == "right":
                node.publish(right_id=gid, right_range=rng)
            elif hand == "left":
                node.publish(left_id=gid, left_range=rng)
            else:  # both
                node.publish(left_id=gid, right_id=gid,
                             left_range=rng, right_range=rng)

    finally:
        stop.set()
        thread.join(timeout=1)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
