#!/usr/bin/env python3
"""
MoveIt 规划测试
===============
终端交互式发布四种目标到 plan_node，触发 MoveGroup 规划+执行。

四种模式（每种分左右臂）:

  - 末端绝对位姿  : left/right/both <x> <y> <z> [rx ry rz rw]
  - 末端位姿增量  : dleft/dright/dboth <dx> <dy> <dz> [drx dry drz drw]
  - 目标关节角度  : jleft/jright/jboth <j1> <j2> <j3> <j4> <j5> <j6> <j7>
  - 关节角度增量  : djleft/djright/djboth <dj1> <dj2> <dj3> <dj4> <dj5> <dj6> <dj7>

用法:
    ros2 run testall moveit_test

命令:
    left  <x> <y> <z> [rx ry rz rw]    左手末端绝对位姿
    right <x> <y> <z> [rx ry rz rw]    右手末端绝对位姿
    both  <x> <y> <z> [rx ry rz rw]    双臂末端绝对位姿

    dleft  <dx> <dy> <dz> [rx ry rz rw]  左手末端位姿增量（世界坐标系）
    dright <dx> <dy> <dz> [rx ry rz rw]  右手末端位姿增量
    dboth  <dx> <dy> <dz> [rx ry rz rw]  双臂末端位姿增量

    jleft  <j1>..<j7>                   左手目标关节角度 (rad)
    jright <j1>..<j7>                   右手目标关节角度
    jboth  <j1>..<j7>                   双臂目标关节角度

    djleft  <dj1>..<dj7>                左手关节角度增量 (rad)
    djright <dj1>..<dj7>                右手关节角度增量
    djboth  <dj1>..<dj7>                双臂关节角度增量

    help                                显示帮助
    quit / Ctrl+D                       退出

默认方向四元数为 (0,0,0,1) — 即无旋转。
关节顺序: shoulder_pitch, shoulder_roll, shoulder_yaw, elbow_pitch, elbow_yaw, wrist_pitch, wrist_roll
"""

import sys
import threading

from geometry_msgs.msg import PoseStamped, Point, Quaternion
from sensor_msgs.msg import JointState
import rclpy
from rclpy.node import Node


# ═══════════════════════════════════════════════════════════════
# 关节名（与 plan_node / moveit_bridge_node 保持一致）
# ═══════════════════════════════════════════════════════════════

_ARM_JOINT_FIELDS = [
    "shoulder_pitch",
    "shoulder_roll",
    "shoulder_yaw",
    "elbow_pitch",
    "elbow_yaw",
    "wrist_pitch",
    "wrist_roll",
]

LEFT_ARM_JOINT_NAMES = [f"{name}_l_joint" for name in _ARM_JOINT_FIELDS]
RIGHT_ARM_JOINT_NAMES = [f"{name}_r_joint" for name in _ARM_JOINT_FIELDS]


class MoveItTest(Node):
    """交互式 MoveIt 测试节点 — 支持四种规划模式。"""

    def __init__(self):
        super().__init__("moveit_test")

        # ── 模式 1：末端绝对位姿 ──
        self._pub_left_pose = self.create_publisher(
            PoseStamped, "left_arm/target_pose", 10)
        self._pub_right_pose = self.create_publisher(
            PoseStamped, "right_arm/target_pose", 10)

        # ── 模式 2：末端位姿增量 ──
        self._pub_left_dpose = self.create_publisher(
            PoseStamped, "left_arm/delta_pose", 10)
        self._pub_right_dpose = self.create_publisher(
            PoseStamped, "right_arm/delta_pose", 10)

        # ── 模式 3：目标关节角度 ──
        self._pub_left_joint = self.create_publisher(
            JointState, "left_arm/joint_target", 10)
        self._pub_right_joint = self.create_publisher(
            JointState, "right_arm/joint_target", 10)

        # ── 模式 4：关节角度增量 ──
        self._pub_left_djoint = self.create_publisher(
            JointState, "left_arm/delta_joint", 10)
        self._pub_right_djoint = self.create_publisher(
            JointState, "right_arm/delta_joint", 10)

        self.get_logger().info("MoveIt 测试节点已就绪（4 模式）, 输入 help 查看命令")

    # ══════════════════════════════════════════════════════════
    # 模式 1：末端绝对位姿
    # ══════════════════════════════════════════════════════════

    def publish_pose(self, side: str, x: float, y: float, z: float,
                     rx: float = 0.0, ry: float = 0.0, rz: float = 0.0, rw: float = 1.0):
        """发布末端绝对位姿。"""
        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "base"
        msg.pose.position = Point(x=x, y=y, z=z)
        msg.pose.orientation = Quaternion(x=rx, y=ry, z=rz, w=rw)

        pub = self._pub_left_pose if side == "left" else self._pub_right_pose
        pub.publish(msg)

        self.get_logger().info(
            f"[{side}] 绝对位姿 pos=({x:.3f},{y:.3f},{z:.3f}) "
            f"rot=({rx:.3f},{ry:.3f},{rz:.3f},{rw:.3f})")
        print(f"  [{side}] 绝对位姿已发布 → 规划中...")

    # ══════════════════════════════════════════════════════════
    # 模式 2：末端位姿增量
    # ══════════════════════════════════════════════════════════

    def publish_delta_pose(self, side: str, dx: float, dy: float, dz: float,
                           drx: float = 0.0, dry: float = 0.0, drz: float = 0.0, drw: float = 1.0):
        """发布末端位姿增量（世界坐标系）。"""
        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "base"
        msg.pose.position = Point(x=dx, y=dy, z=dz)
        msg.pose.orientation = Quaternion(x=drx, y=dry, z=drz, w=drw)

        pub = self._pub_left_dpose if side == "left" else self._pub_right_dpose
        pub.publish(msg)

        self.get_logger().info(
            f"[{side}] 位姿增量 dpos=({dx:.3f},{dy:.3f},{dz:.3f}) "
            f"drot=({drx:.3f},{dry:.3f},{drz:.3f},{drw:.3f})")
        print(f"  [{side}] 位姿增量已发布 → 规划中...")

    # ══════════════════════════════════════════════════════════
    # 模式 3：目标关节角度
    # ══════════════════════════════════════════════════════════

    def publish_joint_target(self, side: str, positions: list[float]):
        """发布目标关节角度（绝对，7 个值，单位 rad）。"""
        joint_names = LEFT_ARM_JOINT_NAMES if side == "left" else RIGHT_ARM_JOINT_NAMES

        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = ""
        msg.name = joint_names
        msg.position = list(positions)

        pub = self._pub_left_joint if side == "left" else self._pub_right_joint
        pub.publish(msg)

        names_str = ", ".join(
            f"{n.split('_', 1)[1] if '_' in n else n}={p:.3f}"
            for n, p in zip(joint_names, positions)
        )
        self.get_logger().info(f"[{side}] 关节目标: {names_str}")
        print(f"  [{side}] 关节目标已发布 → 规划中...")

    # ══════════════════════════════════════════════════════════
    # 模式 4：关节角度增量
    # ══════════════════════════════════════════════════════════

    def publish_delta_joint(self, side: str, deltas: list[float]):
        """发布关节角度增量（7 个值，单位 rad）。"""
        joint_names = LEFT_ARM_JOINT_NAMES if side == "left" else RIGHT_ARM_JOINT_NAMES

        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = ""
        msg.name = joint_names
        msg.position = list(deltas)

        pub = self._pub_left_djoint if side == "left" else self._pub_right_djoint
        pub.publish(msg)

        names_str = ", ".join(
            f"{n.split('_', 1)[1] if '_' in n else n}=+{d:.3f}"
            for n, d in zip(joint_names, deltas)
        )
        self.get_logger().info(f"[{side}] 关节增量: {names_str}")
        print(f"  [{side}] 关节增量已发布 → 规划中...")

    # ══════════════════════════════════════════════════════════

    @staticmethod
    def help():
        print("""
  四种模式（每种分左右臂）:

  [模式1] 末端绝对位姿
    left  <x> <y> <z> [rx ry rz rw]    左手
    right <x> <y> <z> [rx ry rz rw]    右手
    both  <x> <y> <z> [rx ry rz rw]    双臂

  [模式2] 末端位姿增量（世界坐标系）
    dleft  <dx> <dy> <dz> [rx ry rz rw]  左手
    dright <dx> <dy> <dz> [rx ry rz rw]  右手
    dboth  <dx> <dy> <dz> [rx ry rz rw]  双臂

  [模式3] 目标关节角度 (rad)
    7 个值，顺序: shoulder_pitch, shoulder_roll, shoulder_yaw,
    elbow_pitch, elbow_yaw, wrist_pitch, wrist_roll
    jleft  <j1>..<j7>     左手
    jright <j1>..<j7>     右手
    jboth  <j1>..<j7>     双臂

  [模式4] 关节角度增量 (rad)
    djleft  <dj1>..<dj7>   左手
    djright <dj1>..<dj7>   右手
    djboth  <dj1>..<dj7>   双臂

  help                      显示帮助
  quit / Ctrl+D             退出

  示例:
    left  0.5  0.35 0.8
    dleft 0.0  0.0  0.05                # 左末端沿 z 前进 5cm
    jleft  0.0 -0.5 0.0 1.2 0.0 0.8 0.0   # 左手 7 个关节绝对角度
    djleft 0.0  0.0 0.0 0.1 0.0 0.0 0.0  # 左手肘部 +0.1rad
""")


# ═══════════════════════════════════════════════════════════════
# 输入解析
# ═══════════════════════════════════════════════════════════════

def _parse_pose(args: list[str]):
    """解析位姿参数，返回 (x,y,z,rx,ry,rz,rw) 或 None。最少 3 个值。"""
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


def _parse_joints(args: list[str]):
    """解析关节角度参数，返回 7 个 float 的 list 或 None。必须是 7 个值。"""
    if len(args) != 7:
        return None
    try:
        return [float(a) for a in args]
    except ValueError:
        return None


# ═══════════════════════════════════════════════════════════════
# 主循环
# ═══════════════════════════════════════════════════════════════

def spin_thread(node: MoveItTest, stop_event: threading.Event):
    executor = rclpy.executors.SingleThreadedExecutor()
    executor.add_node(node)
    while not stop_event.is_set():
        executor.spin_once(timeout_sec=0.1)
    executor.shutdown()


def main(args=None):
    rclpy.init(args=args)
    node = MoveItTest()
    stop = threading.Event()
    thread = threading.Thread(target=spin_thread, args=(node, stop), daemon=True)
    thread.start()

    print("=" * 60)
    print("  MoveIt 规划测试 — 4 种模式 | help 查看命令, quit 退出")
    print("=" * 60)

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

            # ── 模式 1：绝对位姿 ──
            elif cmd in ("left", "right"):
                pose = _parse_pose(parts[1:])
                if pose is None:
                    print("  格式: left/right <x> <y> <z> [rx ry rz rw]")
                    continue
                node.publish_pose(cmd, *pose)

            elif cmd == "both":
                pose = _parse_pose(parts[1:])
                if pose is None:
                    print("  格式: both <x> <y> <z> [rx ry rz rw]")
                    continue
                node.publish_pose("left", *pose)
                node.publish_pose("right", *pose)

            # ── 模式 2：位姿增量 ──
            elif cmd in ("dleft", "dright"):
                pose = _parse_pose(parts[1:])
                if pose is None:
                    print("  格式: dleft/dright <dx> <dy> <dz> [drx dry drz drw]")
                    continue
                side = "left" if cmd == "dleft" else "right"
                node.publish_delta_pose(side, *pose)

            elif cmd == "dboth":
                pose = _parse_pose(parts[1:])
                if pose is None:
                    print("  格式: dboth <dx> <dy> <dz> [drx dry drz drw]")
                    continue
                node.publish_delta_pose("left", *pose)
                node.publish_delta_pose("right", *pose)

            # ── 模式 3：目标关节角度 ──
            elif cmd in ("jleft", "jright"):
                joints = _parse_joints(parts[1:])
                if joints is None:
                    print("  格式: jleft/jright <j1>..<j7> (需要 7 个值)")
                    print("  顺序: shoulder_pitch shoulder_roll shoulder_yaw elbow_pitch elbow_yaw wrist_pitch wrist_roll")
                    continue
                side = "left" if cmd == "jleft" else "right"
                node.publish_joint_target(side, joints)

            elif cmd == "jboth":
                joints = _parse_joints(parts[1:])
                if joints is None:
                    print("  格式: jboth <j1>..<j7> (需要 7 个值)")
                    continue
                node.publish_joint_target("left", joints)
                node.publish_joint_target("right", joints)

            # ── 模式 4：关节角度增量 ──
            elif cmd in ("djleft", "djright"):
                joints = _parse_joints(parts[1:])
                if joints is None:
                    print("  格式: djleft/djright <dj1>..<dj7> (需要 7 个值)")
                    print("  顺序: shoulder_pitch shoulder_roll shoulder_yaw elbow_pitch elbow_yaw wrist_pitch wrist_roll")
                    continue
                side = "left" if cmd == "djleft" else "right"
                node.publish_delta_joint(side, joints)

            elif cmd == "djboth":
                joints = _parse_joints(parts[1:])
                if joints is None:
                    print("  格式: djboth <dj1>..<dj7> (需要 7 个值)")
                    continue
                node.publish_delta_joint("left", joints)
                node.publish_delta_joint("right", joints)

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
