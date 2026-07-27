#!/usr/bin/env python3
"""
奖励函数模块
============
提供 7 个奖励分量的计算函数和一个总奖励计算入口。
所有参数从 ``config/reward_params.yaml`` 加载，方便调参。

用法:
    from rl.rewards import RewardComputer
    rc = RewardComputer("config/reward_params.yaml")
    total, info = rc.compute(obs, action, prev_action, is_grasped, prev_progress)
"""

import os
import math
from typing import Tuple, Dict, Any

import numpy as np
import yaml

# 从 ament_index 获取 share 目录
try:
    from ament_index_python.packages import get_package_share_directory
    def _get_config_path():
        share = get_package_share_directory("rl")
        return os.path.join(share, "config", "reward_params.yaml")
except Exception:
    def _get_config_path():
        # 回退：基于本文件的相对路径
        return os.path.join(
            os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
            "config", "reward_params.yaml",
        )


class RewardComputer:
    """奖励计算器。

    obs 字典应包含:
        tcp_pos        — (3,) TCP 世界坐标
        cable_pos      — (3,) 线缆根 body 世界坐标
        tip_pos        — (3,) USB 公头尖端 (male_tip) 世界坐标
        face_pos       — (3,) 充电口面 (charger_face) 世界坐标
        deep_pos       — (3,) 充电口深处 (charger_deep) 世界坐标
        plug_dir       — (3,) 插头方向单位向量 (male_tip - male_base)
        port_dir       — (3,) 端口方向单位向量 (charger_face - charger_deep)
        hand_closed    — float 手部闭合比例 (0~1)
        hand_cable_force — float 手-线缆接触力 (N)
        hand_table_force — float 手-桌面接触力 (N)
    """

    def __init__(self, config_path: str | None = None):
        if config_path is None:
            config_path = _get_config_path()
        with open(config_path, "r") as f:
            self._cfg = yaml.safe_load(f)

    def reload(self, config_path: str | None = None):
        """热加载配置（reward_tester 用）。"""
        if config_path is None:
            config_path = _get_config_path()
        with open(config_path, "r") as f:
            self._cfg = yaml.safe_load(f)

    # ── 1. 接近奖励 ──────────────────────────────────────
    def approach(self, tcp_pos: np.ndarray, cable_pos: np.ndarray) -> Tuple[float, dict]:
        cfg = self._cfg["approach"]
        dist = float(np.linalg.norm(tcp_pos - cable_pos))
        reward = -cfg["weight"] * dist

        if dist < cfg["very_close_threshold"]:
            reward += cfg["very_close_bonus"]
        elif dist < cfg["close_threshold"]:
            reward += cfg["close_bonus"]

        return reward, {"dist_tcp_cable": dist, "r_approach": reward}

    # ── 2. 抓取奖励 ──────────────────────────────────────
    def grasp(self, hand_closed: float, hand_cable_force: float,
              was_grasped: bool) -> Tuple[float, bool, dict]:
        cfg = self._cfg["grasp"]
        just_grasped = (hand_closed >= cfg["close_ratio"] and
                        hand_cable_force >= cfg["force_threshold"] and
                        not was_grasped)
        reward = 0.0
        is_grasped = was_grasped or just_grasped

        if just_grasped:
            reward += cfg["bonus"]
        if is_grasped:
            reward += cfg["sustain_reward"]

        return reward, is_grasped, {
            "just_grasped": just_grasped, "r_grasp": reward}

    # ── 3. 对齐奖励 ──────────────────────────────────────
    def alignment(self, tip_pos: np.ndarray, face_pos: np.ndarray,
                  plug_dir: np.ndarray, port_dir: np.ndarray,
                  is_grasped: bool) -> Tuple[float, dict]:
        if not is_grasped:
            return 0.0, {"r_alignment": 0.0}

        cfg = self._cfg["alignment"]
        tip_dist = float(np.linalg.norm(tip_pos - face_pos))
        dot = float(np.clip(np.dot(plug_dir, port_dir), -1.0, 1.0))
        angle = float(math.acos(dot))

        reward = (-cfg["dist_weight"] * tip_dist
                  - cfg["angle_weight"] * (1.0 - dot))

        if tip_dist < cfg["perfect_dist_threshold"] and angle < cfg["perfect_angle_threshold"]:
            reward += cfg["perfect_bonus"]

        return reward, {"tip_to_face": tip_dist, "angle_error": angle,
                        "r_alignment": reward}

    # ── 4. 插入奖励 ──────────────────────────────────────
    def insertion(self, tip_pos: np.ndarray, face_pos: np.ndarray,
                  deep_pos: np.ndarray, is_grasped: bool,
                  prev_progress: float) -> Tuple[float, float, bool, dict]:
        if not is_grasped:
            return 0.0, prev_progress, False, {"r_insertion": 0.0, "progress": 0.0}

        cfg = self._cfg["insertion"]
        # 端口方向向量
        port_vec = deep_pos - face_pos
        port_len = float(np.linalg.norm(port_vec))
        if port_len < 1e-9:
            return 0.0, 0.0, False, {"r_insertion": 0.0, "progress": 0.0}

        port_dir = port_vec / port_len
        # 尖端沿端口方向的投影
        tip_to_face = tip_pos - face_pos
        proj = float(np.dot(tip_to_face, port_dir))
        # 进度：尖端从 face 向 deep 的移动比例
        progress = float(np.clip(proj / port_len, 0.0, 1.0))

        delta = progress - prev_progress
        reward = cfg["progress_weight"] * max(0.0, delta)

        inserted = progress >= cfg["complete_threshold"]
        if inserted:
            reward += cfg["complete_bonus"]

        return reward, progress, inserted, {
            "r_insertion": reward, "progress": progress, "inserted": inserted}

    # ── 5. 动作平滑 ──────────────────────────────────────
    def smoothness(self, action: np.ndarray, prev_action: np.ndarray) -> Tuple[float, dict]:
        cfg = self._cfg["smooth"]
        if prev_action is None:
            return 0.0, {"r_smooth": 0.0}
        delta = float(np.sum((action - prev_action) ** 2))
        reward = -cfg["weight"] * delta
        return reward, {"r_smooth": reward}

    # ── 6. 掉落判定 ──────────────────────────────────────
    def drop_check(self, cable_pos: np.ndarray,
                   charger_pos: np.ndarray) -> Tuple[float, bool, dict]:
        cfg = self._cfg["drop"]
        cable_z = float(cable_pos[2])
        charger_z = float(charger_pos[2])
        cable_xy = float(np.linalg.norm(cable_pos[:2]))
        charger_xy = float(np.linalg.norm(charger_pos[:2]))

        dropped = (cable_z < cfg["z_threshold"] or
                   charger_z < cfg["z_threshold"] or
                   cable_xy > cfg["fly_radius"] or
                   charger_xy > cfg["fly_radius"])

        reward = cfg["penalty"] if dropped else 0.0
        return reward, dropped, {"dropped": dropped, "r_drop": reward}

    # ── 7. 碰撞惩罚 ──────────────────────────────────────
    def collision(self, hand_table_force: float) -> Tuple[float, dict]:
        cfg = self._cfg["collision"]
        reward = -cfg["weight"] * hand_table_force
        return reward, {"r_collision": reward}

    # ── 总奖励 ──────────────────────────────────────────
    def compute(self, obs: Dict[str, Any], action: np.ndarray,
                prev_action: np.ndarray | None, was_grasped: bool,
                prev_progress: float) -> Tuple[float, dict]:
        """计算总奖励。

        Args:
            obs: 观测字典，包含 tcp_pos, cable_pos, tip_pos, face_pos,
                 deep_pos, plug_dir, port_dir, hand_closed,
                 hand_cable_force, hand_table_force
            action: 当前动作 (7,) 或 (13,)
            prev_action: 上一动作（首次为 None）
            was_grasped: 是否已处于抓取状态
            prev_progress: 上一插入进度 (0~1)

        Returns:
            (total_reward, info_dict)
        """
        r1, i1 = self.approach(obs["tcp_pos"], obs["cable_pos"])
        r2, is_grasped, i2 = self.grasp(
            obs["hand_closed"], obs["hand_cable_force"], was_grasped)
        r3, i3 = self.alignment(
            obs["tip_pos"], obs["face_pos"],
            obs["plug_dir"], obs["port_dir"], is_grasped)
        r4, progress, inserted, i4 = self.insertion(
            obs["tip_pos"], obs["face_pos"], obs["deep_pos"],
            is_grasped, prev_progress)
        r5, i5 = self.smoothness(action, prev_action)
        r6, dropped, i6 = self.drop_check(obs["cable_pos"], obs["charger_pos"])
        r7, i7 = self.collision(obs["hand_table_force"])

        total = r1 + r2 + r3 + r4 + r5 + r6 + r7

        info = {
            **i1, **i2, **i3, **i4, **i5, **i6, **i7,
            "total": total,
            "is_grasped": is_grasped,
            "progress": progress,
            "inserted": inserted,
            "dropped": dropped,
        }
        return total, info
