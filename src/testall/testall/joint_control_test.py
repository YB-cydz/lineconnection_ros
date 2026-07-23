#!/usr/bin/env python3
"""
关节控制测试工具
=================
终端交互式关节控制，发布 /joint_command，订阅 /joint_states。

用法:
    ros2 run sim joint_control_test
    或
    python3 -m sim.joint_control_test

命令:
    <group>.<joint> <value>     设置关节角度  例: body.head_yaw 0.5
    list [group]                列出关节       例: list left_arm
    show                        显示当前角度
    reset                       全部归零
    help                        显示帮助
    quit / Ctrl+D               退出

group: body, left_arm, right_arm, left_hand, right_hand
"""

import sys
import threading

import rclpy
from rclpy.node import Node

try:
    from msgs.msg import JointState, BodyJoints, ArmJoints, HandJoints
except ImportError:
    JointState = None

# ── 关节名称 ──────────────────────────────────────────
BODY_JOINTS = [
    "first_leg_pitch", "second_leg_pitch", "waist_pitch", "waist_yaw",
    "head_yaw", "head_pitch", "head_roll",
]
ARM_JOINTS = [
    "shoulder_pitch", "shoulder_roll", "shoulder_yaw",
    "elbow_pitch", "elbow_yaw", "wrist_pitch", "wrist_roll",
]
HAND_JOINTS = [
    "thumb_1", "thumb_2", "thumb_3", "thumb_4",
    "index_1", "index_2", "middle_1", "middle_2",
    "ring_1", "ring_2", "little_1", "little_2",
]

GROUPS = {
    "body":        ("body",        BODY_JOINTS),
    "left_arm":    ("left_arm",    ARM_JOINTS),
    "right_arm":   ("right_arm",   ARM_JOINTS),
    "left_hand":   ("left_hand",   HAND_JOINTS),
    "right_hand":  ("right_hand",  HAND_JOINTS),
}


class JointControlTest(Node):
    """交互式关节控制节点"""

    def __init__(self):
        super().__init__("joint_control_test")

        if JointState is None:
            self.get_logger().error("msgs 未安装! 请先 colcon build --packages-select msgs")
            raise ImportError("msgs")

        self._pub = self.create_publisher(JointState, "/joint_command", 10)
        self._sub = self.create_subscription(
            JointState, "/joint_states", self._on_state, 10,
        )
        self._latest_state: JointState | None = None
        self._lock = threading.Lock()

        # 当前指令值 (只保留用户最后设置的)
        self._cmd = JointState()
        self._cmd.body = BodyJoints()
        self._cmd.left_arm = ArmJoints()
        self._cmd.right_arm = ArmJoints()
        self._cmd.left_hand = HandJoints()
        self._cmd.right_hand = HandJoints()

        self.get_logger().info("关节控制测试已就绪, 输入 help 查看命令")

    def _on_state(self, msg: JointState):
        with self._lock:
            self._latest_state = msg

    def publish_command(self):
        """发布当前指令"""
        self._pub.publish(self._cmd)

    def set_joint(self, group: str, joint: str, value: float):
        """设置单个关节角度"""
        if group not in GROUPS:
            print(f"未知 group: {group}, 可选: {list(GROUPS.keys())}")
            return
        msg_attr, joint_list = GROUPS[group]
        if joint not in joint_list:
            print(f"未知关节: {joint}, {group} 可选: {joint_list}")
            return
        sub_msg = getattr(self._cmd, msg_attr)
        setattr(sub_msg, joint, float(value))
        setattr(self._cmd, msg_attr, sub_msg)
        self.publish_command()
        print(f"  {group}.{joint} -> {float(value):.4f}")

    def reset(self):
        """全部归零"""
        self._cmd = JointState()
        self._cmd.body = BodyJoints()
        self._cmd.left_arm = ArmJoints()
        self._cmd.right_arm = ArmJoints()
        self._cmd.left_hand = HandJoints()
        self._cmd.right_hand = HandJoints()
        self.publish_command()
        print("  已归零")

    def show_state(self):
        """显示当前关节角度"""
        with self._lock:
            state = self._latest_state
        if state is None:
            print("  (尚未收到关节状态)")
            return

        def _show(group_label, sub_msg, joint_list):
            print(f"  [{group_label}]")
            for j in joint_list:
                val = getattr(sub_msg, j, 0.0)
                bar = _bar(val, -3.14, 3.14)
                print(f"    {j:20s} {val: 8.4f} {bar}")

        _show("body",       state.body,       BODY_JOINTS)
        _show("left_arm",   state.left_arm,   ARM_JOINTS)
        _show("right_arm",  state.right_arm,  ARM_JOINTS)
        _show("left_hand",  state.left_hand,  HAND_JOINTS)
        _show("right_hand", state.right_hand, HAND_JOINTS)

    def list_joints(self, group: str | None = None):
        """列出关节名"""
        if group:
            if group not in GROUPS:
                print(f"未知 group: {group}")
                return
            _, joints = GROUPS[group]
            print(f"  [{group}] {', '.join(joints)}")
        else:
            for g, (_, joints) in GROUPS.items():
                print(f"  [{g}] {', '.join(joints)}")

    @staticmethod
    def help():
        print("""
  命令:
    <group>.<joint> <value>     设置关节角度 (弧度)
    list [group]                列出关节名
    show                        显示当前关节角度
    reset                       全部归零
    help                        显示帮助
    quit / Ctrl+D               退出

  group: body, left_arm, right_arm, left_hand, right_hand

  示例:
    body.head_yaw 0.5
    left_arm.shoulder_pitch 0.3
    right_hand.thumb_1 0.1
    list left_hand
    show
""")


def _bar(val, lo, hi, width=20):
    """简易 ASCII 条形图"""
    if hi == lo:
        return ""
    pct = (val - lo) / (hi - lo)
    pct = max(0.0, min(1.0, pct))
    mid = width // 2
    if val < 0:
        fill = int(abs(val) / abs(lo) * mid) if lo < 0 else 0
        return " " * (mid - fill) + "█" * fill + "│" + " " * (width - mid - 1)
    else:
        fill = int(val / hi * (width - mid - 1)) if hi > 0 else 0
        return " " * mid + "│" + "█" * fill + " " * (width - mid - 1 - fill)


def parse_input(line: str):
    """解析输入: group.joint value 或 命令"""
    line = line.strip()
    if not line:
        return None, None, None

    parts = line.split()
    if len(parts) == 1:
        return parts[0], None, None  # 命令
    if len(parts) >= 2:
        target = parts[0]
        if "." in target:
            group, joint = target.split(".", 1)
            try:
                value = float(parts[1])
            except ValueError:
                return None, None, None
            return "set", (group, joint, value), None
        else:
            return parts[0], parts[1], None  # 带参数命令
    return None, None, None


def spin_thread(node: JointControlTest, stop_event: threading.Event):
    """在后台线程 spin"""
    executor = rclpy.executors.SingleThreadedExecutor()
    executor.add_node(node)
    while not stop_event.is_set():
        executor.spin_once(timeout_sec=0.1)
    executor.shutdown()


def main(args=None):
    rclpy.init(args=args)
    node = JointControlTest()
    stop = threading.Event()
    thread = threading.Thread(target=spin_thread, args=(node, stop), daemon=True)
    thread.start()

    print("=" * 55)
    print("  关节控制测试 — 输入 help 查看命令, quit 退出")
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

            cmd, arg, _ = parse_input(line)

            if cmd is None:
                print("  格式错误, 输入 help 查看帮助")
            elif cmd == "set":
                group, joint, value = arg
                node.set_joint(group, joint, value)
            elif cmd == "list":
                node.list_joints(arg)
            elif cmd == "show":
                node.show_state()
            elif cmd == "reset":
                node.reset()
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
