#!/usr/bin/env python3
"""
诊断脚本：运行 1 个 episode，记录所有详细数据。
================================================
用法:
    ros2 launch rl rl_train.launch.py  # 先启动仿真环境
    ros2 run rl diagnose               # 再运行诊断
或:
    ros2 launch rl rl_vis.launch.py    # 带 GUI
    ros2 run rl diagnose
"""

import os, csv, time, sys, argparse
from collections import deque
import numpy as np
import yaml
import rclpy

from geometry_msgs.msg import PoseStamped, Point, Quaternion
from std_msgs.msg import Int8, String
from sensor_msgs.msg import Image
from trajectory_msgs.msg import JointTrajectory
from std_srvs.srv import Trigger
from msgs.msg import ArmJoints, SceneObjects, ContactForces

# ── reward 模块 ──
from rl.rewards import RewardComputer


def _get_pkg_dir():
    try:
        from ament_index_python.packages import get_package_share_directory
        return get_package_share_directory("rl")
    except Exception:
        return os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")


class DiagnoseNode:
    """单 episode 详细诊断记录。"""

    def __init__(self, config_path: str | None = None):
        if config_path is None:
            config_path = os.path.join(_get_pkg_dir(), "config", "rl_config.yaml")
        with open(config_path) as f:
            self._cfg = yaml.safe_load(f)
        self._env_cfg = self._cfg["env"]
        reward_path = os.path.join(_get_pkg_dir(), "config", "reward_params.yaml")
        self._reward = RewardComputer(reward_path)

        self._node = rclpy.create_node("diagnose_node")

        # ── 缓存 ──
        self._cache = {
            "object_poses": None, "contacts": None,
            "plan_status": {"left": None, "right": None},
            "right_arm_joints": None,
        }
        # 订阅
        self._node.create_subscription(
            SceneObjects, "/sim/object_poses",
            lambda m: self._cache.__setitem__("object_poses", m), 10)
        self._node.create_subscription(
            ContactForces, "/sim/contacts",
            lambda m: self._cache.__setitem__("contacts", m), 10)
        self._node.create_subscription(
            ArmJoints, "/sim/joint_states/right_arm",
            lambda m: self._cache.__setitem__("right_arm_joints", m), 10)
        for side in ("left", "right"):
            self._node.create_subscription(
                String, f"/moveit/{side}_arm/plan_status",
                lambda m, s=side: self._cache["plan_status"].__setitem__(s, m.data), 10)

        # 发布
        self._pub_target = self._node.create_publisher(
            PoseStamped, "/moveit/right_arm/target_pose", 10)
        self._pub_hand = self._node.create_publisher(
            Int8, "/hand_state", 10)

        # 服务
        self._reset_cli = self._node.create_client(Trigger, "/sim/reset")
        self._arm_init_cli = self._node.create_client(Trigger, "/arm_init/trigger")

        # 状态
        self._current_ee_pos = np.zeros(3)
        self._obs_state = {
            "tcp_pos": np.zeros(3), "cable_pos": np.zeros(3),
            "charger_pos": np.zeros(3), "tip_pos": np.zeros(3),
            "face_pos": np.zeros(3), "deep_pos": np.zeros(3),
            "plug_dir": np.array([1., 0., 0.]),
            "port_dir": np.array([1., 0., 0.]),
            "hand_closed": 0.0, "hand_cable_force": 0.0,
            "hand_table_force": 0.0,
        }

        # ── CSV 输出 ──
        self._csv_path = os.path.join(
            _get_pkg_dir(), "..", "models",
            f"diagnose_{time.strftime('%Y%m%d_%H%M%S')}.csv")
        self._csv_file = open(self._csv_path, "w", newline="")
        self._csv = csv.writer(self._csv_file)
        self._csv.writerow([
            "step",
            # 位姿
            "tcp_x", "tcp_y", "tcp_z",
            "cable_x", "cable_y", "cable_z",
            "charger_x", "charger_y", "charger_z",
            "tip_x", "tip_y", "tip_z",
            "face_x", "face_y", "face_z",
            "deep_x", "deep_y", "deep_z",
            # 距离
            "dist_tcp_cable", "dist_tip_face", "dist_tip_deep",
            # 动作
            "act_dx", "act_dy", "act_dz",
            "act_rx", "act_ry", "act_rz",
            "act_hand",
            # 规划
            "plan_ok", "plan_status",
            # 手部
            "hand_cmd", "hand_closed",
            # 接触力
            "force_hand_table", "force_hand_cable", "force_hand_charger",
            # 奖励
            "r_approach", "r_grasp", "r_alignment", "r_insertion",
            "r_smooth", "r_drop", "r_collision", "r_total",
            # 标志
            "grasped", "inserted", "dropped",
            # 关节
            "j0", "j1", "j2", "j3", "j4", "j5", "j6",
        ])
        print(f"数据保存到: {self._csv_path}")

    def _spin(self, n=5):
        for _ in range(n):
            rclpy.spin_once(self._node, timeout_sec=0.01)

    def _parse_objects(self):
        msg = self._cache.get("object_poses")
        if msg is None:
            return
        names = list(msg.names)
        for name, key in [("cable_00", "cable_pos"), ("charger_00", "charger_pos"),
                          ("wrist_roll_r_link", "tcp_pos")]:
            try:
                idx = names.index(name)
                self._obs_state[key] = np.array(
                    [msg.positions[idx*3], msg.positions[idx*3+1], msg.positions[idx*3+2]])
            except (ValueError, IndexError):
                pass
        for name, key in [("male_tip_00", "tip_pos"), ("charger_face_00", "face_pos"),
                          ("charger_deep_00", "deep_pos")]:
            try:
                idx = names.index(name)
                self._obs_state[key] = np.array(
                    [msg.positions[idx*3], msg.positions[idx*3+1], msg.positions[idx*3+2]])
            except (ValueError, IndexError):
                pass
        self._current_ee_pos = self._obs_state["tcp_pos"].copy()
        # 方向
        try:
            mt = self._obs_state["tip_pos"]; idx = names.index("male_base_00")
            mb = np.array([msg.positions[idx*3], msg.positions[idx*3+1], msg.positions[idx*3+2]])
            diff = mt - mb
            if np.linalg.norm(diff) > 1e-9: self._obs_state["plug_dir"] = diff / np.linalg.norm(diff)
        except: pass
        try:
            cf = self._obs_state["face_pos"]; cd = self._obs_state["deep_pos"]
            diff = cd - cf
            if np.linalg.norm(diff) > 1e-9: self._obs_state["port_dir"] = diff / np.linalg.norm(diff)
        except: pass

    def _parse_contacts(self):
        msg = self._cache.get("contacts")
        if msg is None:
            return
        self._obs_state["hand_cable_force"] = float(msg.hand_cable_force)
        self._obs_state["hand_table_force"] = float(msg.hand_table_force)

    def _get_joints(self):
        arm_msg = self._cache.get("right_arm_joints")
        if arm_msg is None:
            return np.zeros(7)
        return np.array([getattr(arm_msg, a) for a in [
            "shoulder_pitch","shoulder_roll","shoulder_yaw",
            "elbow_pitch","elbow_yaw","wrist_pitch","wrist_roll"]])

    def _send_action(self, target_pos):
        self._cache["plan_status"]["right"] = None
        msg = PoseStamped()
        msg.header.frame_id = "base"
        msg.header.stamp = self._node.get_clock().now().to_msg()
        msg.pose.position = Point(x=float(target_pos[0]), y=float(target_pos[1]),
                                  z=float(target_pos[2]))
        msg.pose.orientation = Quaternion(x=0.0, y=0.0, z=0.0, w=1.0)
        self._pub_target.publish(msg)

    def _wait_plan(self, timeout_s=2.0):
        waited = 0
        while waited < timeout_s:
            self._spin(1)
            status = self._cache["plan_status"].get("right")
            if status in ("SUCCESS", "FINISHED"): return True, status
            if status and status not in ("EXECUTING", None): return False, status
            waited += 0.02
        return False, "TIMEOUT"

    def _init_arms(self):
        if not self._arm_init_cli.wait_for_service(timeout_sec=3.0):
            print("  [WARN] arm_init 服务不可用")
            return False
        req = Trigger.Request()
        future = self._arm_init_cli.call_async(req)
        rclpy.spin_until_future_complete(self._node, future, timeout_sec=1.0)
        self._spin(10)
        ok_r = False; ok_l = False
        for side in ("left", "right"):
            for _ in range(100):
                self._spin(1)
                st = self._cache["plan_status"].get(side)
                if st in ("SUCCESS", "FINISHED"):
                    setattr(self, f"_{side}_ok", True)
                    break
                if st and st not in ("EXECUTING", None): break
                time.sleep(0.03)
        # 等执行
        time.sleep(1.0)
        self._spin(20)
        return True

    def run(self):
        print("=" * 60)
        print("  诊断模式：1 episode，记录全部数据")
        print("=" * 60)

        # Reset
        print("[1] 重置场景...")
        if self._reset_cli.wait_for_service(timeout_sec=2.0):
            req = Trigger.Request()
            future = self._reset_cli.call_async(req)
            rclpy.spin_until_future_complete(self._node, future, timeout_sec=2.0)
        self._spin(20)
        self._parse_objects(); self._parse_contacts()
        print(f"    TCP: {self._current_ee_pos}")

        # Arm init
        print("[2] 手臂初始化...")
        self._init_arms()
        self._spin(20); self._parse_objects()
        print(f"    TCP after init: {self._current_ee_pos}")
        tcp_init = self._current_ee_pos.copy()
        print(f"    TCP 移动量: {np.linalg.norm(tcp_init - np.array([0.264, -0.75, 0.50])):.3f}m")

        # 1 episode of random actions
        print("[3] 开始 episode (30 步随机动作)...")
        prev_action = np.zeros(7)
        is_grasped = False; progress = 0.0; hand_cmd = 0

        for step in range(30):
            # 随机动作（小范围）
            if step < 5:
                action = np.zeros(7)  # 前5步不动，观察基线
            else:
                action = np.random.uniform(-0.5, 0.5, 7)

            hand_cmd = 1 if action[6] > 0.5 else 0
            ee_delta = action[:3] * self._env_cfg["action_scale_pos"]
            target_pos = self._current_ee_pos + ee_delta

            # 发送规划
            self._send_action(target_pos)
            self._pub_hand.publish(Int8(data=hand_cmd))
            self._obs_state["hand_closed"] = float(hand_cmd)

            # 等待规划
            plan_ok, plan_status = self._wait_plan(timeout_s=2.0)
            time.sleep(0.3)  # 等执行
            self._spin(10); self._parse_objects(); self._parse_contacts()

            # 奖励
            reward, info = self._reward.compute(
                self._obs_state, action, prev_action, is_grasped, progress)
            prev_action = action.copy()
            is_grasped = info["is_grasped"]
            progress = info["progress"]

            # 写 CSV
            joints = self._get_joints()
            self._csv.writerow([
                step,
                *self._obs_state["tcp_pos"],
                *self._obs_state["cable_pos"],
                *self._obs_state["charger_pos"],
                *self._obs_state["tip_pos"],
                *self._obs_state["face_pos"],
                *self._obs_state["deep_pos"],
                np.linalg.norm(self._obs_state["tcp_pos"] - self._obs_state["cable_pos"]),
                np.linalg.norm(self._obs_state["tip_pos"] - self._obs_state["face_pos"]),
                np.linalg.norm(self._obs_state["tip_pos"] - self._obs_state["deep_pos"]),
                *action,
                int(plan_ok), plan_status,
                hand_cmd, self._obs_state["hand_closed"],
                self._obs_state["hand_table_force"],
                self._obs_state["hand_cable_force"],
                self._obs_state.get("hand_charger_force", 0.0),
                info["r_approach"], info["r_grasp"], info["r_alignment"],
                info["r_insertion"], info["r_smooth"], info["r_drop"],
                info["r_collision"], info["total"],
                int(info["is_grasped"]), int(info["inserted"]),
                int(info["dropped"]),
                *joints,
            ])
            self._csv_file.flush()

            # 终端输出
            plan_mark = "OK" if plan_ok else "FAIL"
            print(f"  [{step:2d}] | act=({action[0]:+.2f},{action[1]:+.2f},{action[2]:+.2f}) "
                  f"| plan={plan_mark}({plan_status[:8]:8s}) "
                  f"| tcp=({self._current_ee_pos[0]:.3f},{self._current_ee_pos[1]:.3f},{self._current_ee_pos[2]:.3f}) "
                  f"| r={info['total']:+.1f} | col={self._obs_state['hand_table_force']:.1f}N "
                  f"| dist_tcp_cable={np.linalg.norm(self._obs_state['tcp_pos']-self._obs_state['cable_pos']):.3f}")

        self._csv_file.close()
        print(f"\n数据已保存: {self._csv_path}")
        self._node.destroy_node()


def main():
    _argv = sys.argv[1:]
    if "--ros-args" in _argv:
        _argv = _argv[:_argv.index("--ros-args")]
    parser = argparse.ArgumentParser()
    parser.add_argument("--config", type=str, default=None)
    args = parser.parse_args(_argv)

    rclpy.init(args=[])
    node = DiagnoseNode(config_path=args.config)
    try:
        node.run()
    except KeyboardInterrupt:
        pass
    finally:
        rclpy.shutdown()


if __name__ == "__main__":
    main()
