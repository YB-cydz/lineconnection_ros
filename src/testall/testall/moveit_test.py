#!/usr/bin/env python3
"""
MoveIt 规划测试
===============
终端交互式发布左右臂末端目标位姿到 left_arm/target_pose / right_arm/target_pose，
触发 plan_node → MoveGroup 规划+执行。

用法:
    ros2 run testall moveit_test

命令:
    left  <x> <y> <z> [rx ry rz rw]   发布左手目标位姿
    right <x> <y> <z> [rx ry rz rw]   发布右手目标位姿
    both  <x> <y> <z> [rx ry rz rw]   发布双臂目标位姿
    help                               显示帮助
    quit / Ctrl+D                      退出

默认方向四元数为 (0,0,0,1) — 即无旋转。
"""

import sys
import threading

from geometry_msgs.msg import PoseStamped, Point, Quaternion
import rclpy
from rclpy.node import Node


class MoveItTest(Node):
    """交互式 MoveIt 目标位姿发布节点"""

    def __init__(self):
        super().__init__("moveit_test")

        self._pub_left = self.create_publisher(
            PoseStamped, "left_arm/target_pose", 10)
        self._pub_right = self.create_publisher(
            PoseStamped, "right_arm/target_pose", 10)

        self.get_logger().info("末端位姿测试已就绪, 输入 help 查看命令")

    def publish(self, side: str, x: float, y: float, z: float,
                rx: float = 0.0, ry: float = 0.0, rz: float = 0.0, rw: float = 1.0):
        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "base"
        msg.pose.position = Point(x=x, y=y, z=z)
        msg.pose.orientation = Quaternion(x=rx, y=ry, z=rz, w=rw)

        if side == "left":
            self._pub_left.publish(msg)
        else:
            self._pub_right.publish(msg)

        self.get_logger().info(
            f"[{side}] pos=({x:.3f},{y:.3f},{z:.3f}) "
            f"rot=({rx:.3f},{ry:.3f},{rz:.3f},{rw:.3f})")
        print(f"  [{side}] 已发布 → 规划中...")

    @staticmethod
    def help():
        print("""
  命令:
    left  <x> <y> <z> [rx ry rz rw]   左手目标位姿
    right <x> <y> <z> [rx ry rz rw]   右手目标位姿
    both  <x> <y> <z> [rx ry rz rw]   双臂目标位姿
    help                               显示帮助
    quit / Ctrl+D                      退出

  方向默认为 (0,0,0,1) 表示无旋转。

  示例:
    left  0.5  0.35 0.8
    right 0.5 -0.35 0.8
    both  0.6  0.0  0.9  0 0 0 1
""")


def spin_thread(node: MoveItTest, stop_event: threading.Event):
    executor = rclpy.executors.SingleThreadedExecutor()
    executor.add_node(node)
    while not stop_event.is_set():
        executor.spin_once(timeout_sec=0.1)
    executor.shutdown()


def _parse_pose(args: list[str]):
    """解析位姿参数, 返回 (x,y,z,rx,ry,rz,rw) 或 None"""
    if len(args) < 3:
        return None
    try:
        x, y, z = float(args[0]), float(args[1]), float(args[2])
    except ValueError:
        return None
    rx = float(args[3]) if len(args) > 3 else 0.0
    ry = float(args[4]) if len(args) > 4 else 0.0
    rz = float(args[5]) if len(args) > 5 else 0.0
    rw = float(args[6]) if len(args) > 6 else 1.0
    return (x, y, z, rx, ry, rz, rw)


def main(args=None):
    rclpy.init(args=args)
    node = MoveItTest()
    stop = threading.Event()
    thread = threading.Thread(target=spin_thread, args=(node, stop), daemon=True)
    thread.start()

    print("=" * 55)
    print("  末端位姿测试 — 输入 help 查看命令, quit 退出")
    print("=" * 55)

    try:
        while rclpy.ok():
            try:
                line = input("\n> ").strip()
            except (EOFError, KeyboardInterrupt):
                print("\n退出")
                break

            if not line:
                continue

            parts = line.split()
            cmd = parts[0].lower()

            if cmd in ("quit", "exit", "q"):
                break
            elif cmd == "help":
                node.help()
            elif cmd in ("left", "right"):
                pose = _parse_pose(parts[1:])
                if pose is None:
                    print("  格式: left/right <x> <y> <z> [rx ry rz rw]")
                    continue
                node.publish(cmd, *pose)
            elif cmd == "both":
                pose = _parse_pose(parts[1:])
                if pose is None:
                    print("  格式: both <x> <y> <z> [rx ry rz rw]")
                    continue
                node.publish("left", *pose)
                node.publish("right", *pose)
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
