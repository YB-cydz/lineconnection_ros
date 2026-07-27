#!/usr/bin/env python3
"""
USB 插入任务 Gymnasium 环境
============================
RL 通过现有 MoveIt 规划管道控制机器人：发布 PoseStamped 目标位姿，
由 planning_node 做 IK+规划，trajectory_executor 执行，grab_node 控制手部。

观测:
    Dict{'image': (3,84,84), 'low_dim': (55,)}
动作:
    Box(7,) — [ee_dx, ee_dy, ee_dz, rot_dx, rot_dy, rot_dz, hand_cmd]

依赖（需先启动）:
    ros2 launch planner moveit_sim.launch.py
    ros2 run planner grab_node
"""

import os
import time
from typing import Dict, Tuple, Any

import numpy as np
import yaml

import gymnasium as gym
from gymnasium import spaces

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped, Point, Quaternion
from std_msgs.msg import Int8, String
from sensor_msgs.msg import Image
from trajectory_msgs.msg import JointTrajectory
from std_srvs.srv import Trigger

from msgs.msg import SceneObjects, ContactForces
from rl.rewards import RewardComputer


def _get_pkg_config_dir():
    try:
        from ament_index_python.packages import get_package_share_directory
        return os.path.join(get_package_share_directory("rl"), "config")
    except Exception:
        return os.path.join(os.path.dirname(os.path.abspath(__file__)),
                            "..", "config")


def _load_arm_init_poses():
    """从 planner 包的 arm_init_poses.yaml 加载双臂初始位姿。"""
    try:
        from ament_index_python.packages import get_package_share_directory
        share = get_package_share_directory("planner")
        path = os.path.join(share, "config", "arm_init_poses.yaml")
    except Exception:
        path = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                            "..", "..", "planner", "config", "arm_init_poses.yaml")
    with open(path, "r") as f:
        cfg = yaml.safe_load(f)
    p = cfg["arm_init"]["ros__parameters"]
    return {
        "left": (p["left_pos_x"], p["left_pos_y"], p["left_pos_z"],
                 p["left_rot_x"], p["left_rot_y"], p["left_rot_z"], p["left_rot_w"]),
        "right": (p["right_pos_x"], p["right_pos_y"], p["right_pos_z"],
                  p["right_rot_x"], p["right_rot_y"], p["right_rot_z"], p["right_rot_w"]),
    }


class USBInsertEnv(gym.Env):
    """通过 MoveIt 规划管道控制机器人的 USB 插入 RL 环境。"""

    metadata = {"render_modes": []}

    def __init__(self, config_path: str | None = None):
        super().__init__()

        if config_path is None:
            config_path = os.path.join(_get_pkg_config_dir(), "rl_config.yaml")
        with open(config_path, "r") as f:
            self._cfg = yaml.safe_load(f)
        self._env_cfg = self._cfg["env"]

        reward_path = os.path.join(_get_pkg_config_dir(), "reward_params.yaml")
        self._reward = RewardComputer(reward_path)

        # ── 观测空间（实际维度由 _build_obs 决定，多留余量）──
        low_dim_size = 64
        self.observation_space = spaces.Dict({
            "image": spaces.Box(0, 255,
                                (3, self._env_cfg["camera_height"],
                                 self._env_cfg["camera_width"]),
                                dtype=np.uint8),
            "low_dim": spaces.Box(-np.inf, np.inf,
                                  (low_dim_size,), dtype=np.float32),
        })

        # ── 动作空间 ──
        self.action_space = spaces.Box(-1.0, 1.0, (7,), dtype=np.float32)

        # ── ROS 2 ──
        if not rclpy.ok():
            rclpy.init(args=[])
        self._node = Node("rl_env_node",
                           parameter_overrides=[],
                           namespace="")
        self._node.get_logger().set_level(rclpy.logging.LoggingSeverity.WARN)

        # ── 订阅 ──
        self._cache: dict = {
            "object_poses": None, "contacts": None,
            "plan_status": {"left": None, "right": None},
            "camera_rgb": None,
        }
        self._sub_obj = self._node.create_subscription(
            SceneObjects, "/sim/object_poses",
            lambda m: self._cache.__setitem__("object_poses", m), 10)
        self._sub_contact = self._node.create_subscription(
            ContactForces, "/sim/contacts",
            lambda m: self._cache.__setitem__("contacts", m), 10)
        self._sub_camera = self._node.create_subscription(
            Image, "/camera/rgb", lambda m: self._on_camera(m), 10)
        # 监听左右臂规划状态
        for side in ("left", "right"):
            self._node.create_subscription(
                String, f"/moveit/{side}_arm/plan_status",
                lambda m, s=side: self._cache["plan_status"].__setitem__(s, m.data), 10)

        # ── 发布（step 中用）──
        self._pub_target = self._node.create_publisher(
            PoseStamped, "/moveit/right_arm/target_pose", 10)
        self._pub_hand = self._node.create_publisher(
            Int8, "/hand_state", 10)

        # ── 服务 ──
        self._reset_cli = self._node.create_client(Trigger, "/sim/reset")
        self._arm_init_cli = self._node.create_client(Trigger, "/arm_init/trigger")

        # ── 状态 ──
        self._rate = self._node.create_rate(self._env_cfg["control_rate"])
        self._step_count = 0
        self._max_steps = self._env_cfg["max_episode_steps"]
        self._prev_action: np.ndarray | None = None
        self._is_grasped = False
        self._progress = 0.0
        self._current_ee_pos = np.zeros(3)

        # 观测状态
        self._obs_state = {
            "tcp_pos": np.zeros(3), "cable_pos": np.zeros(3),
            "charger_pos": np.zeros(3), "tip_pos": np.zeros(3),
            "face_pos": np.zeros(3), "deep_pos": np.zeros(3),
            "plug_dir": np.array([1., 0., 0.]),
            "port_dir": np.array([1., 0., 0.]),
            "hand_closed": 0.0, "hand_cable_force": 0.0,
            "hand_table_force": 0.0,
        }

    # ── ROS 回调 ──────────────────────────────────────

    def _on_camera(self, msg: Image):
        try:
            raw = np.frombuffer(msg.data, dtype=np.uint8).reshape(
                msg.height, msg.width, 3)
            import cv2
            th, tw = self._env_cfg["camera_height"], self._env_cfg["camera_width"]
            self._cache["camera_rgb"] = cv2.resize(raw, (tw, th))
        except Exception:
            pass

    def _parse_object_poses(self):
        msg = self._cache.get("object_poses")
        if msg is None:
            return
        names = list(msg.names)
        # body
        for name, key in [("cable_00", "cable_pos"), ("charger_00", "charger_pos")]:
            try:
                idx = names.index(name)
                self._obs_state[key] = np.array(
                    [msg.positions[idx*3], msg.positions[idx*3+1], msg.positions[idx*3+2]])
            except (ValueError, IndexError):
                pass
        # sites
        for name, key in [("male_tip_00", "tip_pos"), ("charger_face_00", "face_pos"),
                          ("charger_deep_00", "deep_pos")]:
            try:
                idx = names.index(name)
                self._obs_state[key] = np.array(
                    [msg.positions[idx*3], msg.positions[idx*3+1], msg.positions[idx*3+2]])
            except (ValueError, IndexError):
                pass
        # TCP
        try:
            idx = names.index("wrist_roll_r_link")
            self._current_ee_pos = np.array(
                [msg.positions[idx*3], msg.positions[idx*3+1], msg.positions[idx*3+2]])
            self._obs_state["tcp_pos"] = self._current_ee_pos.copy()
        except (ValueError, IndexError):
            pass
        # direction vectors
        try:
            mt = self._obs_state["tip_pos"]
            idx = names.index("male_base_00")
            mb = np.array([msg.positions[idx*3], msg.positions[idx*3+1], msg.positions[idx*3+2]])
            diff = mt - mb
            if np.linalg.norm(diff) > 1e-9:
                self._obs_state["plug_dir"] = diff / np.linalg.norm(diff)
        except (ValueError, IndexError):
            pass
        try:
            cf = self._obs_state["face_pos"]
            cd = self._obs_state["deep_pos"]
            diff = cd - cf
            if np.linalg.norm(diff) > 1e-9:
                self._obs_state["port_dir"] = diff / np.linalg.norm(diff)
        except (ValueError, IndexError):
            pass

    def _parse_contacts(self):
        msg = self._cache.get("contacts")
        if msg is None:
            return
        self._obs_state["hand_cable_force"] = float(msg.hand_cable_force)
        self._obs_state["hand_table_force"] = float(msg.hand_table_force)

    def _build_obs(self) -> Dict[str, np.ndarray]:
        self._parse_object_poses()
        self._parse_contacts()
        s = self._obs_state
        low_dim = np.concatenate([
            np.zeros(7, dtype=float),                # 右臂关节（不可用，填零）
            np.zeros(7, dtype=float),                # 左臂关节
            np.zeros(12, dtype=float),               # 手指
            s["tcp_pos"], s["cable_pos"], s["charger_pos"],
            s["tip_pos"], s["face_pos"], s["deep_pos"],
            s["tcp_pos"] - s["cable_pos"],
            s["tip_pos"] - s["face_pos"],
            s["plug_dir"], s["port_dir"],
            [s["hand_closed"]], [s["hand_cable_force"]],
            [s["hand_table_force"]],
            [float(self._is_grasped)], [self._progress],
        ]).astype(np.float32)
        target_dim = 64
        if len(low_dim) < target_dim:
            low_dim = np.pad(low_dim, (0, target_dim - len(low_dim)))
        elif len(low_dim) > target_dim:
            low_dim = low_dim[:target_dim]
        image = self._cache.get("camera_rgb")
        if image is None:
            image = np.zeros((self._env_cfg["camera_height"],
                              self._env_cfg["camera_width"], 3), dtype=np.uint8)
        image = np.transpose(image, (2, 0, 1))
        return {"image": image.copy(), "low_dim": low_dim.astype(np.float32)}

    # ── 动作执行 ──────────────────────────────────────

    def _send_action(self, target_pos):
        """发送右臂 EE 目标给 MoveIt planning_node。"""
        self._cache["plan_status"]["right"] = None
        msg = PoseStamped()
        msg.header.frame_id = "base"
        msg.header.stamp = self._node.get_clock().now().to_msg()
        msg.pose.position = Point(
            x=float(target_pos[0]), y=float(target_pos[1]),
            z=float(target_pos[2]))
        msg.pose.orientation = Quaternion(x=0.0, y=0.0, z=0.0, w=1.0)
        self._pub_target.publish(msg)

    def _wait_for_planning(self, side="right", timeout_s=2.0):
        """等待指定手臂的 MoveIt 规划完成。"""
        waited = 0
        step = 0.02
        while waited < timeout_s:
            rclpy.spin_once(self._node, timeout_sec=step)
            status = self._cache["plan_status"].get(side)
            if status in ("SUCCESS", "FINISHED"):
                return True
            elif status and status not in ("EXECUTING", None):
                return False
            waited += step
        return False

    def _init_arms(self):
        """调用 arm_init_node 服务初始化双臂位姿，等待规划执行完成。"""
        if not self._arm_init_cli.wait_for_service(timeout_sec=3.0):
            self._node.get_logger().error("_init_arms: /arm_init/trigger 服务不可用!")
            return
        req = Trigger.Request()
        future = self._arm_init_cli.call_async(req)
        rclpy.spin_until_future_complete(self._node, future, timeout_sec=1.0)
        resp = future.result()
        if resp is not None:
            self._node.get_logger().info(
                f"_init_arms: arm_init 返回 success={resp.success}")
        # 等待双臂规划完成
        import time as _time
        for side in ("left", "right"):
            self._node.get_logger().info(f"_init_arms: 等待 [{side}] 规划...")
            ok = self._wait_for_planning(side, timeout_s=4.0)
            status = self._cache["plan_status"].get(side, "?")
            self._node.get_logger().info(
                f"_init_arms: [{side}] 规划 status={status} ok={ok}")
        _time.sleep(0.5)

    # ── Gym API ──────────────────────────────────────

    def reset(self, seed=None, options=None) -> Tuple[Dict, Dict]:
        super().reset(seed=seed)
        self._node.get_logger().info("reset: 开始...")
        # 1. 重置 MuJoCo 场景
        if self._reset_cli.wait_for_service(timeout_sec=2.0):
            req = Trigger.Request()
            future = self._reset_cli.call_async(req)
            rclpy.spin_until_future_complete(self._node, future, timeout_sec=2.0)
            self._node.get_logger().info("reset: /sim/reset 完成")
        # 2. 初始化手臂位姿（等待轨迹执行完成）
        self._node.get_logger().info("reset: 调用 arm_init...")
        self._init_arms()
        # 轮询 TCP 直到真正移动（最长等 5 秒）
        import time as _time
        init_target = np.array([0.6, -0.37, 0.9])
        moved = False
        for i in range(50):
            _time.sleep(0.1)
            for _ in range(5):
                rclpy.spin_once(self._node, timeout_sec=0.01)
            dist_to_init = np.linalg.norm(self._current_ee_pos - init_target)
            if dist_to_init < 0.15:  # 距离目标 15cm 以内认为到位
                moved = True
                break
        if not moved:
            self._node.get_logger().warn(
                f"reset: 手臂可能未移动到初始化位姿! tcp={self._current_ee_pos}")
        # 4. 清空回合状态
        self._step_count = 0
        self._prev_action = None
        self._is_grasped = False
        self._progress = 0.0
        # 5. 收集初始观测
        for _ in range(10):
            rclpy.spin_once(self._node, timeout_sec=0.01)
        obs = self._build_obs()
        self._node.get_logger().info(
            f"reset: 完成. image={'OK' if obs['image'].max()>0 else 'EMPTY'}, "
            f"tcp={self._current_ee_pos}")
        return obs, {}

    def step(self, action: np.ndarray) -> Tuple[Dict, float, bool, bool, Dict]:
        action = np.clip(action, -1.0, 1.0)
        pos_scale = self._env_cfg["action_scale_pos"]
        hand_cmd = 1 if action[6] > 0.5 else 0

        # 计算目标 EE 位姿
        ee_delta = action[:3] * pos_scale
        target_pos = self._current_ee_pos + ee_delta

        # 1. 发送 MoveIt 规划请求
        self._send_action(target_pos)

        # 2. 发送手部指令
        self._pub_hand.publish(Int8(data=hand_cmd))
        self._obs_state["hand_closed"] = float(hand_cmd)

        # 3. 等待规划与执行完成
        ok = self._wait_for_planning(timeout_s=1.0)
        if ok:
            import time as _time
            _time.sleep(0.2)

        # 4. 收集观测
        for _ in range(10):
            rclpy.spin_once(self._node, timeout_sec=0.01)
        obs = self._build_obs()

        # 5. 计算奖励
        reward, info = self._reward.compute(
            self._obs_state, action, self._prev_action,
            self._is_grasped, self._progress,
        )
        if not ok:
            reward += self._env_cfg.get("plan_fail_penalty", -5.0)
            info["plan_failed"] = True

        self._prev_action = action.copy()
        self._is_grasped = info["is_grasped"]
        self._progress = info["progress"]
        self._step_count += 1

        # 6. 终止
        terminated = info["inserted"] or info["dropped"]
        truncated = self._step_count >= self._max_steps
        return obs, reward, terminated, truncated, info

    def close(self):
        self._node.destroy_node()
