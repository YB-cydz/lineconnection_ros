#!/usr/bin/env python3
"""
MoveIt2 运动规划测试
====================
通过 pymoveit2 直接调用 MoveIt2 进行关节空间/笛卡尔空间运动规划。

执行路径：走 MoveGroup action（与 RViz 中 Plan&Execute 一致），
规划+执行均由 move_group 统一处理。

用法:
    ros2 run testall moveit_test

命令:
    joint <arm> <j1> <j2> ... <j7>    关节空间目标（7 个弧度值）
    pose  <arm> <x> <y> <z> [rx ry rz rw]  笛卡尔空间目标
    named <arm> <name>                预设位姿 (zero/home/tpose)
    help                              显示帮助
    quit / Ctrl+D                     退出

arm: left, right
frame_id: 默认为 waist_yaw_link（臂部规划链的基座）
"""

import sys
import threading

from geometry_msgs.msg import PoseStamped, Point, Quaternion
from rclpy.node import Node
from rclpy.action import ActionClient
from moveit_msgs.action import MoveGroup
import rclpy
from pymoveit2 import MoveIt2

# ── 关节名列表（与 URDF 一致）────────────────────────────────
LEFT_ARM_JOINTS = [
    "shoulder_pitch_l_joint",
    "shoulder_roll_l_joint",
    "shoulder_yaw_l_joint",
    "elbow_pitch_l_joint",
    "elbow_yaw_l_joint",
    "wrist_pitch_l_joint",
    "wrist_roll_l_joint",
]

RIGHT_ARM_JOINTS = [
    "shoulder_pitch_r_joint",
    "shoulder_roll_r_joint",
    "shoulder_yaw_r_joint",
    "elbow_pitch_r_joint",
    "elbow_yaw_r_joint",
    "wrist_pitch_r_joint",
    "wrist_roll_r_joint",
]

# SRDF: left_arm/right_arm 的 chain base_link="waist_yaw_link"
ARM_CONFIG = {
    "left":  ("left_arm",  LEFT_ARM_JOINTS,  "waist_yaw_link", "left_tcp_link"),
    "right": ("right_arm", RIGHT_ARM_JOINTS, "waist_yaw_link", "right_tcp_link"),
}

# ── 预设姿态（关节空间）─────────────────────────────────────
# 注意：关节值必须在 URDF 定义的限位范围内！
# shoulder_roll:  [-0.262, 2.618]
# shoulder_pitch: [-2.967, 2.967]
# shoulder_yaw:   [-2.967, 2.967]
# elbow_pitch:    [-2.618, 0.262]
# elbow_yaw:      [-2.967, 2.967]
# wrist_pitch:    [-0.785, 1.047]
# wrist_roll:     [-1.658, 1.309]
NAMED_POSES = {
    "left": {
        "zero":  [0.0] * 7,
        "home":  [0.0, -0.26, 0.0, -1.57, 0.0, 0.0, 0.0],
        "tpose": [0.0, 1.4, 0.0, 0.0, 0.0, 0.0, 0.0],
    },
    "right": {
        "zero":  [0.0] * 7,
        "home":  [0.0, -0.26, 0.0, -1.57, 0.0, 0.0, 0.0],
        "tpose": [0.0, 1.4, 0.0, 0.0, 0.0, 0.0, 0.0],
    },
}


class MoveItTest(Node):
    """交互式 MoveIt2 运动规划测试节点"""

    def __init__(self):
        super().__init__("moveit_test")

        # ── 等待 move_group 的 move_action 就绪 ──
        self._move_group_ready = False
        self._move_action_client = ActionClient(
            self, MoveGroup, "move_action")
        self._wait_timer = self.create_timer(1.0, self._check_move_group)
        self.get_logger().info("等待 move_group 的 move_action 就绪...")

        # ── 为左右臂各创建一个 MoveIt2 实例 ──
        # use_move_group_action=True: 走 MoveGroup action（与 RViz Plan&Execute 同路径）
        self._moveit: dict[str, MoveIt2] = {}
        for side, (group, joints, base_link, ee_link) in ARM_CONFIG.items():
            self._moveit[side] = MoveIt2(
                node=self,
                joint_names=joints,
                base_link_name=base_link,
                end_effector_name=ee_link,
                group_name=group,
                use_move_group_action=True,
                ignore_new_calls_while_executing=True,
            )
            self._moveit[side].max_velocity = 0.5
            self._moveit[side].max_acceleration = 0.5
            self._moveit[side].pipeline_id = "ompl"
            self._moveit[side].planner_id = "RRTConnectkConfigDefault"
            self._moveit[side].cartesian_jump_threshold = 0.0
            self._moveit[side].cartesian_avoid_collisions = False

    def _check_move_group(self):
        """定时检查 move_action action server 是否就绪"""
        if self._move_group_ready:
            return
        if self._move_action_client.wait_for_server(timeout_sec=0.0):
            self._move_group_ready = True
            self._wait_timer.cancel()
            self.get_logger().info(
                "move_group 已就绪，MoveIt2 测试节点启动完成，输入 help 查看命令")
        else:
            self.get_logger().info(
                "仍在等待 move_group...", throttle_duration_sec=5.0)

    def move_joint(self, side: str, joint_positions: list[float]):
        """关节空间运动"""
        if side not in self._moveit:
            print(f"  未知 arm: {side}, 可选: left, right")
            return
        if len(joint_positions) != 7:
            print(f"  需要 7 个关节值, 收到 {len(joint_positions)} 个")
            return

        self.get_logger().info(
            f"[{side}] 关节目标: {[f'{v:.3f}' for v in joint_positions]}")
        print(f"  [{side}] 规划+执行中...")

        self._moveit[side].move_to_configuration(
            joint_positions=joint_positions,
            tolerance=0.01,
        )

    def move_pose(self, side: str, x: float, y: float, z: float,
                  rx: float = 0.0, ry: float = 0.0, rz: float = 0.0,
                  rw: float = 1.0):
        """笛卡尔空间运动（frame_id 使用规划链基座 waist_yaw_link）"""
        if side not in self._moveit:
            print(f"  未知 arm: {side}, 可选: left, right")
            return

        pose = PoseStamped()
        pose.header.frame_id = "waist_yaw_link"
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position = Point(x=x, y=y, z=z)
        pose.pose.orientation = Quaternion(x=rx, y=ry, z=rz, w=rw)

        self.get_logger().info(
            f"[{side}] 位姿目标 (waist_yaw_link): "
            f"pos=({x:.3f},{y:.3f},{z:.3f}) "
            f"rot=({rx:.3f},{ry:.3f},{rz:.3f},{rw:.3f})")
        print(f"  [{side}] 规划+执行中...")

        self._moveit[side].move_to_pose(
            pose=pose,
            tolerance_position=0.005,
            tolerance_orientation=0.01,
        )

    def move_named(self, side: str, name: str):
        """使用预设姿态"""
        if side not in NAMED_POSES:
            print(f"  未知 arm: {side}, 可选: left, right")
            return
        poses = NAMED_POSES[side]
        if name not in poses:
            print(f"  未知姿态: {name}, {side} 可选: {list(poses.keys())}")
            return
        self.move_joint(side, poses[name])

    @staticmethod
    def help():
        print("""
  命令:
    joint <arm> <j1> ... <j7>      关节空间目标（7 个弧度）
    pose  <arm> <x> <y> <z> [rx ry rz rw]  笛卡尔位姿
    named <arm> <name>              预设姿态 (zero/home/tpose)
    help                            显示帮助
    quit / Ctrl+D                   退出

  arm: left, right
  frame_id: waist_yaw_link（臂部规划链基座）
  所有预设关节值已确保在 URDF 限位范围内。

  四元数默认为 (0,0,0,1) — 无旋转。

  示例:
    named left  tpose
    named right home
    joint left  0.0 -0.26 0.0 -1.57 0.0 0.0 0.0
    pose  right 0.25 -0.25 0.3  0 0 0 1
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


def _parse_joints(args: list[str]):
    """解析关节参数, 返回 7 个 float 列表或 None"""
    if len(args) < 7:
        return None
    try:
        return [float(v) for v in args[:7]]
    except ValueError:
        return None


def main(args=None):
    rclpy.init(args=args)
    node = MoveItTest()
    stop = threading.Event()
    thread = threading.Thread(target=spin_thread, args=(node, stop), daemon=True)
    thread.start()

    print("=" * 55)
    print("  MoveIt2 运动规划测试 — 输入 help 查看命令, quit 退出")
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
            elif cmd == "joint":
                if len(parts) < 3:
                    print("  格式: joint <left|right> <j1> ... <j7>")
                    continue
                side = parts[1].lower()
                joints = _parse_joints(parts[2:])
                if joints is None:
                    print("  格式: joint <left|right> <j1> ... <j7> (7 个弧度值)")
                    continue
                node.move_joint(side, joints)
            elif cmd == "pose":
                if len(parts) < 5:
                    print("  格式: pose <left|right> <x> <y> <z> [rx ry rz rw]")
                    continue
                side = parts[1].lower()
                pose = _parse_pose(parts[2:])
                if pose is None:
                    print("  格式: pose <left|right> <x> <y> <z> [rx ry rz rw]")
                    continue
                node.move_pose(side, *pose)
            elif cmd == "named":
                if len(parts) < 3:
                    print("  格式: named <left|right> <name>")
                    continue
                side = parts[1].lower()
                name = parts[2].lower()
                node.move_named(side, name)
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
