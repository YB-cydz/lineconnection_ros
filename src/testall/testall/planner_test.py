#!/usr/bin/env python3
"""
规划器测试工具
===============
终端交互式发送目标位姿并查看当前末端位姿。

用法:
    ros2 run testall planner_test
    或
    python3 -m testall.planner_test

命令:
    send <left|right> <x> <y> <z> <roll> <pitch> <yaw>   发送目标位姿 (角度用度)
    send <left|right> q=<qx>,<qy>,<qz>,<qw>              发送目标位姿 (四元数)
    show                                                  显示当前末端位姿
    help                                                  显示帮助
    quit / Ctrl+D                                         退出

示例:
    send left 0.15 0.25 0.43 0 28.6 0
    send right 0.15 -0.25 0.43 0 0 0
    show
"""

import math
import sys
import threading

import numpy as np
from geometry_msgs.msg import PoseStamped
import rclpy
from rclpy.node import Node


def _rpy_to_quat(roll_deg, pitch_deg, yaw_deg):
    """RPY (度) → [qx, qy, qz, qw]"""
    r = math.radians(roll_deg) * 0.5
    p = math.radians(pitch_deg) * 0.5
    y = math.radians(yaw_deg) * 0.5
    cr, sr = math.cos(r), math.sin(r)
    cp, sp = math.cos(p), math.sin(p)
    cy, sy = math.cos(y), math.sin(y)
    return np.array([
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
        cr * cp * cy + sr * sp * sy,
    ])


def _quat_to_rpy(qx, qy, qz, qw):
    """[qx, qy, qz, qw] → RPY (度)"""
    sinr_cosp = 2.0 * (qw * qx + qy * qz)
    cosr_cosp = 1.0 - 2.0 * (qx * qx + qy * qy)
    roll = math.degrees(math.atan2(sinr_cosp, cosr_cosp))
    sinp = 2.0 * (qw * qy - qz * qx)
    pitch = math.degrees(math.asin(max(-1.0, min(1.0, sinp))))
    siny_cosp = 2.0 * (qw * qz + qx * qy)
    cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz)
    yaw = math.degrees(math.atan2(siny_cosp, cosy_cosp))
    return roll, pitch, yaw


class PlannerTest(Node):
    """交互式规划器测试节点"""

    def __init__(self):
        super().__init__("planner_test")

        # ── 发布目标位姿 ──
        self._pub_left = self.create_publisher(
            PoseStamped, "/left_arm/target_pose", 10,
        )
        self._pub_right = self.create_publisher(
            PoseStamped, "/right_arm/target_pose", 10,
        )

        # ── 订阅当前位姿 ──
        self._lock = threading.Lock()
        self._left_pose: PoseStamped | None = None
        self._right_pose: PoseStamped | None = None

        self._sub_left = self.create_subscription(
            PoseStamped, "/left_arm/current_pose", self._on_left_pose, 10,
        )
        self._sub_right = self.create_subscription(
            PoseStamped, "/right_arm/current_pose", self._on_right_pose, 10,
        )

        self.get_logger().info("规划器测试已就绪, 输入 help 查看命令")

    def _on_left_pose(self, msg: PoseStamped):
        with self._lock:
            self._left_pose = msg

    def _on_right_pose(self, msg: PoseStamped):
        with self._lock:
            self._right_pose = msg

    # ── 发送 ──

    def send_target(self, side: str, x: float, y: float, z: float,
                    qx: float, qy: float, qz: float, qw: float):
        """发送目标位姿"""
        pub = self._pub_left if side == "left" else self._pub_right
        msg = PoseStamped()
        msg.header.frame_id = "base"
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.position.x = x
        msg.pose.position.y = y
        msg.pose.position.z = z
        msg.pose.orientation.x = qx
        msg.pose.orientation.y = qy
        msg.pose.orientation.z = qz
        msg.pose.orientation.w = qw
        pub.publish(msg)

        roll, pitch, yaw = _quat_to_rpy(qx, qy, qz, qw)
        print(f"  已发送 {side} 臂目标: "
              f"pos=({x:.4f}, {y:.4f}, {z:.4f}), "
              f"rpy=({roll:.1f}°, {pitch:.1f}°, {yaw:.1f}°)")

    # ── 显示 ──

    def show_current(self):
        """显示当前左右臂末端位姿"""
        with self._lock:
            left = self._left_pose
            right = self._right_pose

        def _print_pose(label: str, p: PoseStamped | None):
            if p is None:
                print(f"  [{label}] (尚未收到数据)")
                return
            pos = p.pose.position
            ori = p.pose.orientation
            roll, pitch, yaw = _quat_to_rpy(ori.x, ori.y, ori.z, ori.w)
            print(f"  [{label}]")
            print(f"    pos:  x={pos.x:8.4f}  y={pos.y:8.4f}  z={pos.z:8.4f}")
            print(f"    rpy:  roll={roll:7.1f}° pitch={pitch:7.1f}° yaw={yaw:7.1f}°")
            print(f"    quat: x={ori.x:7.4f}  y={ori.y:7.4f}  z={ori.z:7.4f}  w={ori.w:7.4f}")

        _print_pose("left_arm", left)
        _print_pose("right_arm", right)

    # ── 帮助 ──

    @staticmethod
    def help():
        print("""
  命令:
    send <left|right> <x> <y> <z> <roll> <pitch> <yaw>   发送目标位姿 (角度用度)
    send <left|right> q=<qx>,<qy>,<qz>,<qw>              发送目标位姿 (四元数)
    show                                                  显示当前末端位姿
    help                                                  显示帮助
    quit / Ctrl+D                                         退出

  坐标系: base (世界), RPY 为 xyz 固定轴欧拉角

  示例:
    send left 0.15 0.25 0.43 0 28.6 0
    send right 0.15 -0.25 0.43 0 0 0
    send left q=0,0.247,0,0.969
    show
""")


# ── 输入解析 ──

def parse_send(args: list[str]) -> dict | None:
    """解析 send 命令参数

    send left <x> <y> <z> <roll> <pitch> <yaw>
    send left q=<qx>,<qy>,<qz>,<qw>
    """
    if len(args) < 2:
        return None

    result = {"side": args[0]}

    if args[1].startswith("q="):
        # 四元数模式: q=qx,qy,qz,qw
        q_str = args[1][2:]
        parts = q_str.split(",")
        if len(parts) != 4:
            return None
        try:
            result["qx"] = float(parts[0])
            result["qy"] = float(parts[1])
            result["qz"] = float(parts[2])
            result["qw"] = float(parts[3])
        except ValueError:
            return None
        return result

    # RPY 模式: x y z roll pitch yaw
    if len(args) < 7:
        return None
    try:
        x, y, z = float(args[1]), float(args[2]), float(args[3])
        roll, pitch, yaw = float(args[4]), float(args[5]), float(args[6])
        quat = _rpy_to_quat(roll, pitch, yaw)
        result["x"] = x
        result["y"] = y
        result["z"] = z
        result["qx"] = float(quat[0])
        result["qy"] = float(quat[1])
        result["qz"] = float(quat[2])
        result["qw"] = float(quat[3])
        return result
    except ValueError:
        return None


# ── Spin 线程 ──

def spin_thread(node: PlannerTest, stop_event: threading.Event):
    executor = rclpy.executors.SingleThreadedExecutor()
    executor.add_node(node)
    while not stop_event.is_set():
        executor.spin_once(timeout_sec=0.1)
    executor.shutdown()


# ── 入口 ──

def main(args=None):
    rclpy.init(args=args)
    node = PlannerTest()
    stop = threading.Event()
    thread = threading.Thread(target=spin_thread, args=(node, stop), daemon=True)
    thread.start()

    print("=" * 55)
    print("  规划器测试 — 输入 help 查看命令, quit 退出")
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
            cmd = parts[0].lower() if parts else ""

            if cmd == "send":
                parsed = parse_send(parts[1:])
                if parsed is None:
                    print("  格式错误! 用法: send <left|right> <x> <y> <z> <roll> <pitch> <yaw>")
                    print("           或: send <left|right> q=<qx>,<qy>,<qz>,<qw>")
                    continue
                if parsed["side"] not in ("left", "right"):
                    print(f"  未知 side: {parsed['side']}, 可选: left, right")
                    continue
                node.send_target(
                    parsed["side"], parsed.get("x", 0), parsed.get("y", 0),
                    parsed.get("z", 0),
                    parsed["qx"], parsed["qy"], parsed["qz"], parsed["qw"],
                )

            elif cmd == "show":
                node.show_current()

            elif cmd == "help":
                node.help()

            elif cmd in ("quit", "exit", "q"):
                break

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
