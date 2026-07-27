#!/usr/bin/env python3
"""
Reward 测试工具
===============
手动操作机器人时实时计算并显示所有奖励分量。
用于验证 reward 函数逻辑是否正确。

用法:
    # 先启动仿真+moveit（需要 move_group + ik_solver）
    ros2 launch planner moveit_sim.launch.py
    ros2 run planner ik_solver
    ros2 run planner grab_node

    # 再运行本工具
    ros2 run testall reward_tester

控制键:
    w/s       EE 前/后移动 (±X)
    a/d       EE 左/右移动 (±Y)
    q/e       EE 上/下移动 (±Z)
    j/l       偏航旋转
    i/k       俯仰旋转
    u/o       横滚旋转
    Space     切换手部开/合
    r         重置场景
    p         暂停/恢复
    R         热加载 reward 配置
    h         显示帮助
    Ctrl+C    退出

显示内容:
    实时彩色终端输出各 reward 分量 + 总奖励
    键盘状态 + 抓取/插入进度
"""

import os
import sys
import math
import threading
import time
import csv
import termios
import tty

import numpy as np

from geometry_msgs.msg import PoseStamped, Point, Quaternion
from std_msgs.msg import Int8
from sensor_msgs.msg import Image
import rclpy
from rclpy.node import Node


# ── 导入 reward 模块（从 rl 包）──
from rl.rewards import RewardComputer


# ── 简单的键盘输入（非阻塞） ──
def _getch():
    """读取单个按键（非阻塞，返回空字符串如果无输入）。"""
    fd = sys.stdin.fileno()
    old = termios.tcgetattr(fd)
    try:
        tty.setraw(fd)
        import select
        if select.select([sys.stdin], [], [], 0)[0]:
            return sys.stdin.read(1)
        return ""
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, old)


class RewardTester(Node):
    """手动操作 + 实时 reward 显示。"""

    def __init__(self):
        super().__init__("reward_tester")

        # ── 加载 reward 配置（从 rl 包 share 目录）──
        try:
            from ament_index_python.packages import get_package_share_directory
            share = get_package_share_directory("rl")
            config_path = os.path.join(share, "config", "reward_params.yaml")
        except Exception:
            config_path = os.path.join(
                os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
                "..", "rl", "config", "reward_params.yaml",
            )
        self._rc = RewardComputer(config_path)

        # ── 观测缓存 ──
        self._obs: dict = {
            "tcp_pos": np.zeros(3),
            "cable_pos": np.zeros(3),
            "charger_pos": np.zeros(3),
            "tip_pos": np.zeros(3),
            "face_pos": np.zeros(3),
            "deep_pos": np.zeros(3),
            "plug_dir": np.array([1.0, 0.0, 0.0]),
            "port_dir": np.array([1.0, 0.0, 0.0]),
            "hand_closed": 0.0,
            "hand_cable_force": 0.0,
            "hand_table_force": 0.0,
        }

        # ── 订阅 ──
        from msgs.msg import SceneObjects, ContactForces
        self._obj_sub = self.create_subscription(
            SceneObjects, "/sim/object_poses", self._on_objects, 10)
        self._contact_sub = self.create_subscription(
            ContactForces, "/sim/contacts", self._on_contacts, 10)

        # ── 发布 ──
        self._pub_ik = self.create_publisher(
            PoseStamped, "/rl/right_arm/ik_target", 10)
        self._pub_hand = self.create_publisher(
            Int8, "/hand_state", 10)

        # ── 状态 ──
        from std_srvs.srv import Trigger
        self._reset_cli = self.create_client(Trigger, "/sim/reset")
        self._ee_pos = np.array([0.6, -0.35, 0.9], dtype=float)
        self._ee_rot = np.array([0.0, 0.0, 0.0, 1.0], dtype=float)
        self._hand_state = 0  # 0=打开
        self._prev_action = np.zeros(7)
        self._action = np.zeros(7)
        self._is_grasped = False
        self._progress = 0.0
        self._paused = False
        self._step = 0

        # ── CSV 日志（存到当前工作目录）──
        log_dir = os.path.join(os.getcwd(), "reward_logs")
        os.makedirs(log_dir, exist_ok=True)
        ts = time.strftime("%Y%m%d_%H%M%S")
        self._csv_file = open(os.path.join(log_dir, f"reward_log_{ts}.csv"), "w")
        self._csv = csv.writer(self._csv_file)
        self._csv.writerow([
            "step", "total", "r_approach", "r_grasp", "r_alignment",
            "r_insertion", "r_smooth", "r_drop", "r_collision",
            "dist_tcp_cable", "tip_to_face", "angle_error", "progress",
            "is_grasped", "inserted", "dropped",
        ])

    def _on_objects(self, msg):
        """解析 SceneObjects 消息，提取关键位姿。"""
        names = list(msg.names)
        try:
            # cable_00
            idx = names.index("cable_00")
            base = idx * 3
            self._obs["cable_pos"] = np.array(
                [msg.positions[base], msg.positions[base+1], msg.positions[base+2]])
            self._obs["cable_orien"] = np.array(
                [msg.orientations[base*4//3+0], msg.orientations[base*4//3+1],
                 msg.orientations[base*4//3+2], msg.orientations[base*4//3+3]])
        except (ValueError, IndexError):
            pass
        try:
            # charger_00
            idx = names.index("charger_00")
            base = idx * 3
            self._obs["charger_pos"] = np.array(
                [msg.positions[base], msg.positions[base+1], msg.positions[base+2]])
        except (ValueError, IndexError):
            pass
        try:
            # wrist_roll_r_link
            idx = names.index("wrist_roll_r_link")
            base = idx * 3
            self._obs["tcp_pos"] = np.array(
                [msg.positions[base], msg.positions[base+1], msg.positions[base+2]])
            self._obs["tcp_quat"] = np.array(
                [msg.orientations[idx*4], msg.orientations[idx*4+1],
                 msg.orientations[idx*4+2], msg.orientations[idx*4+3]])
        except (ValueError, IndexError):
            pass
        try:
            # Sites
            idx = names.index("port_center_00")
            base = idx * 3
            # charger_face is near the port opening
        except (ValueError, IndexError):
            pass
        # 读取 sites
        for site_name, obs_key in [
            ("male_tip_00", "tip_pos"),
            ("charger_face_00", "face_pos"),
            ("charger_deep_00", "deep_pos"),
        ]:
            try:
                idx = names.index(site_name)
                base = idx * 3
                self._obs[obs_key] = np.array(
                    [msg.positions[base], msg.positions[base+1], msg.positions[base+2]])
            except (ValueError, IndexError):
                pass
        # 计算方向向量
        try:
            idx_mt = names.index("male_tip_00")
            idx_mb = names.index("male_base_00")
            mt = np.array([msg.positions[idx_mt*3], msg.positions[idx_mt*3+1],
                           msg.positions[idx_mt*3+2]])
            mb = np.array([msg.positions[idx_mb*3], msg.positions[idx_mb*3+1],
                           msg.positions[idx_mb*3+2]])
            diff = mt - mb
            norm = float(np.linalg.norm(diff))
            if norm > 1e-9:
                self._obs["plug_dir"] = diff / norm
        except (ValueError, IndexError):
            pass
        try:
            idx_cf = names.index("charger_face_00")
            idx_cd = names.index("charger_deep_00")
            cf = np.array([msg.positions[idx_cf*3], msg.positions[idx_cf*3+1],
                           msg.positions[idx_cf*3+2]])
            cd = np.array([msg.positions[idx_cd*3], msg.positions[idx_cd*3+1],
                           msg.positions[idx_cd*3+2]])
            diff = cd - cf
            norm = float(np.linalg.norm(diff))
            if norm > 1e-9:
                self._obs["port_dir"] = diff / norm
        except (ValueError, IndexError):
            pass

    def _on_contacts(self, msg):
        self._obs["hand_cable_force"] = float(msg.hand_cable_force)
        self._obs["hand_table_force"] = float(msg.hand_table_force)

    # ── 发送命令 ──
    def _send_ee_target(self):
        msg = PoseStamped()
        msg.header.frame_id = "base"
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.position = Point(
            x=float(self._ee_pos[0]), y=float(self._ee_pos[1]),
            z=float(self._ee_pos[2]))
        msg.pose.orientation = Quaternion(
            x=float(self._ee_rot[0]), y=float(self._ee_rot[1]),
            z=float(self._ee_rot[2]), w=float(self._ee_rot[3]))
        self._pub_ik.publish(msg)

    def _send_hand(self):
        msg = Int8(data=self._hand_state)
        self._pub_hand.publish(msg)

    def _reset_scene(self):
        from std_srvs.srv import Trigger
        req = Trigger.Request()
        if self._reset_cli.wait_for_service(timeout_sec=2.0):
            self._reset_cli.call_async(req)
            self._is_grasped = False
            self._progress = 0.0
            self._step = 0
            self.get_logger().info("场景已重置")

    # ── 显示 ──
    def _render(self, total, info):
        """彩色终端显示。"""
        # ANSI 颜色
        GREEN = "\033[92m"
        RED = "\033[91m"
        YELLOW = "\033[93m"
        CYAN = "\033[96m"
        BOLD = "\033[1m"
        RST = "\033[0m"

        def _sign(v, prec=2):
            s = f"{v:+.{prec}f}"
            if v > 0:
                return f"{GREEN}{s}{RST}"
            elif v < 0:
                return f"{RED}{s}{RST}"
            return s

        print("\033[2J\033[H")  # 清屏
        print(f"{BOLD}═══ Reward 测试工具 | Step: {self._step} "
              f"{'⏸ 暂停' if self._paused else '▶ 运行'} {RST}")

        # 状态
        gs = f"{GREEN}YES{RST}" if self._is_grasped else f"{RED}NO{RST}"
        ins = f"{GREEN}YES{RST}" if info.get("inserted") else f"{RED}NO{RST}"
        prog = info.get("progress", 0.0)
        print(f"抓取: {gs}  插入进度: {prog*100:.0f}%  插入完成: {ins}")

        # EE 位置
        print(f"\n{CYAN}EE 位姿:{RST} "
              f"({self._ee_pos[0]:.3f}, {self._ee_pos[1]:.3f}, {self._ee_pos[2]:.3f}) "
              f"手: {'闭合' if self._hand_state else '打开'}")

        # Reward 分量
        print(f"\n{BOLD}奖励分量:{RST}")
        print(f"  1. 接近:    {_sign(info['r_approach']):>8s}  "
              f"(TCP→线缆: {info.get('dist_tcp_cable', 0)*100:.1f}cm)")
        print(f"  2. 抓取:    {_sign(info['r_grasp']):>8s}  "
              f"(手指闭合: {self._obs['hand_closed']*100:.0f}%, "
              f"接触力: {self._obs['hand_cable_force']:.2f}N)")
        print(f"  3. 对齐:    {_sign(info['r_alignment']):>8s}  "
              f"(尖端→面: {info.get('tip_to_face',0)*100:.1f}cm, "
              f"角度: {info.get('angle_error',0)*180/math.pi:.1f}°)")
        print(f"  4. 插入:    {_sign(info['r_insertion']):>8s}  "
              f"(进度: {prog*100:.0f}%)")
        print(f"  5. 平滑:    {_sign(info['r_smooth']):>8s}")
        print(f"  6. 掉落:    {_sign(info['r_drop']):>8s}")
        print(f"  7. 碰撞:    {_sign(info['r_collision']):>8s}  "
              f"(手-桌面: {self._obs['hand_table_force']:.2f}N)")
        print(f"  {BOLD}─── 总奖励: {_sign(total):>8s}{RST}")

        print(f"\n{YELLOW}控制: wasd/平移 jlikuo/旋转 Space/手 r/重置 p/暂停 h/帮助 q/退出{RST}")

    # ── 键盘处理 ──
    def _handle_key(self, key: str):
        step = 0.02  # 平移步长 2cm
        rot_step = 0.1  # 旋转步长 0.1rad
        moved = False

        if key == 'w':
            self._ee_pos[0] += step; moved = True
        elif key == 's':
            self._ee_pos[0] -= step; moved = True
        elif key == 'a':
            self._ee_pos[1] += step; moved = True
        elif key == 'd':
            self._ee_pos[1] -= step; moved = True
        elif key == 'q':
            self._ee_pos[2] += step; moved = True
        elif key == 'e':
            self._ee_pos[2] -= step; moved = True
        elif key == 'j':
            self._ee_rot[2] += rot_step; moved = True
        elif key == 'l':
            self._ee_rot[2] -= rot_step; moved = True
        elif key == 'i':
            self._ee_rot[1] += rot_step; moved = True
        elif key == 'k':
            self._ee_rot[1] -= rot_step; moved = True
        elif key == 'u':
            self._ee_rot[0] += rot_step; moved = True
        elif key == 'o':
            self._ee_rot[0] -= rot_step; moved = True
        elif key == ' ':
            self._hand_state = 1 - self._hand_state
            self._send_hand()
            self._obs["hand_closed"] = float(self._hand_state)
        elif key == 'r':
            self._reset_scene()
        elif key == 'p':
            self._paused = not self._paused
        elif key == '\x12':  # Ctrl+R → 热加载
            self._rc.reload()
            print("\n✓ Reward 配置已热加载")
        elif key == 'h':
            self._print_help()
        elif key in ('\x03', '\x1b'):  # Ctrl+C / Esc
            return False  # 退出

        if moved:
            self._send_ee_target()
            self._prev_action = self._action.copy()
            self._action = np.array([
                self._ee_pos[0], self._ee_pos[1], self._ee_pos[2],
                self._ee_rot[0], self._ee_rot[1], self._ee_rot[2],
                float(self._hand_state),
            ])
            if not self._paused:
                total, info = self._rc.compute(
                    self._obs, self._action, self._prev_action,
                    self._is_grasped, self._progress,
                )
                self._is_grasped = info["is_grasped"]
                self._progress = info["progress"]
                self._step += 1
                self._render(total, info)
                # 写 CSV
                self._csv.writerow([
                    self._step,
                    info["total"], info["r_approach"], info["r_grasp"],
                    info["r_alignment"], info["r_insertion"],
                    info["r_smooth"], info["r_drop"], info["r_collision"],
                    info.get("dist_tcp_cable", 0), info.get("tip_to_face", 0),
                    info.get("angle_error", 0), info["progress"],
                    int(info["is_grasped"]), int(info["inserted"]),
                    int(info["dropped"]),
                ])
        return True

    def _print_help(self):
        print("""
═══ Reward Tester 帮助 ═══
控制:
  w/s     EE 前/后 (X±)
  a/d     EE 左/右 (Y±)
  q/e     EE 上/下 (Z±)
  j/l     偏航旋转
  i/k     俯仰旋转
  u/o     横滚旋转
  Space   切换手部开/合
  r       重置场景
  p       暂停/恢复
  R       (Ctrl+R) 热加载 reward 配置
  h       显示帮助
  Ctrl+C  退出

验证步骤:
  1. 用 wasd/qe 移动 EE 靠近线缆 → 观察接近 reward 变化
  2. 按 Space 闭合手指 → 观察抓取 reward 是否触发
  3. 抓取后移动线缆对齐充电头 → 观察对齐+插入 reward
  4. 故意把线缆推到桌面下 → 观察掉落惩罚
  5. 手臂碰到桌面 → 观察碰撞惩罚
        """)


def main(args=None):
    rclpy.init(args=args)
    node = RewardTester()

    spin_thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spin_thread.start()

    time.sleep(1.0)
    node._send_ee_target()
    node._print_help()
    print("\n按 h 重新显示帮助。开始操作...")

    try:
        while rclpy.ok():
            key = _getch()
            if key:
                if not node._handle_key(key):
                    break
            time.sleep(0.02)  # 50Hz 键盘轮询
    except KeyboardInterrupt:
        pass
    finally:
        node._csv_file.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        print("\nReward 测试工具已退出。")


if __name__ == "__main__":
    main()
