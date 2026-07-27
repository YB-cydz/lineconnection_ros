#!/usr/bin/env python3
"""
训练监控回调
============
    - DashboardCallback:  独立窗口：进度、位姿、动作、reward
    - CheckpointCallback: 定时保存模型
    - MetricsCallback:    记录指标到 TensorBoard + CSV
"""

import os, csv, time, sys
from collections import deque

import numpy as np
from stable_baselines3.common.callbacks import BaseCallback


class DashboardCallback(BaseCallback):
    """独立 GUI 窗口显示训练状态。"""

    def __init__(self, total_steps: int):
        super().__init__(0)
        self._total = total_steps
        self._dash = None
        self._start_time = None
        self._ep = 0
        self._ep_r = 0.0
        self._ep_g = False; self._ep_i = False
        self._ep_pf = 0; self._ep_s = 0
        self._action = np.zeros(7)
        self._tcp = np.zeros(3)
        self._hand = 0

    def _on_training_start(self):
        from rl.dashboard import Dashboard
        self._dash = Dashboard(self._total)
        self._start_time = time.time()

    def _on_step(self) -> bool:
        r = float(self.locals.get("rewards", [0])[0])
        dones = self.locals.get("dones", [False])
        infos = self.locals.get("infos", [{}])
        info = infos[0] if isinstance(infos, list) else infos
        actions = self.locals.get("actions", None)

        self._ep_r += r; self._ep_s += 1
        if actions is not None:
            self._action = np.array(actions[0])
        if isinstance(info, dict):
            self._ep_g = self._ep_g or info.get("is_grasped", False)
            self._ep_i = self._ep_i or info.get("inserted", False)
            if info.get("plan_failed"): self._ep_pf += 1
            # 提取 reward 分量
            rp = np.array([info.get(k, 0.0) for k in [
                "r_approach","r_grasp","r_alignment","r_insertion",
                "r_smooth","r_drop","r_collision"]])
        else:
            rp = np.zeros(7)

        if dones[0]:
            self._ep += 1

        # 每 5 步刷新仪表盘
        if self._dash and self.num_timesteps % 5 == 0:
            elapsed = time.strftime("%H:%M:%S",
                                    time.gmtime(time.time() - self._start_time))
            if self.num_timesteps > 0:
                eta = (time.time() - self._start_time) / self.num_timesteps \
                      * (self._total - self.num_timesteps)
                remaining = time.strftime("%H:%M:%S", time.gmtime(eta))
            else:
                remaining = "?"
            pf = self._ep_pf / max(1, self._ep_s)
            self._dash.update(
                self.num_timesteps, self._ep, self._action,
                self._ep_r, rp, self._tcp, self._hand,
                self._ep_g, self._ep_i, pf,
                elapsed, remaining)

        if dones[0]:
            self._ep_r = 0.0; self._ep_s = 0
            self._ep_g = False; self._ep_i = False; self._ep_pf = 0
        return True


class CheckpointCallback(BaseCallback):
    """每隔 save_freq 步保存模型。"""

    def __init__(self, save_dir: str, save_freq: int = 50000,
                 name_prefix: str = "sac_ckpt"):
        super().__init__(0)
        self._d = save_dir; self._f = save_freq; self._p = name_prefix
        self._last = 0

    def _on_step(self) -> bool:
        if self.num_timesteps - self._last >= self._f:
            path = os.path.join(self._d, f"{self._p}_{self.num_timesteps}")
            self.model.save(path)
            self._last = self.num_timesteps
        return True


class MetricsCallback(BaseCallback):
    """记录指标到 TensorBoard + CSV。"""

    def __init__(self, log_dir: str, csv_prefix: str = "metrics"):
        super().__init__(0)
        self._csv = None; self._csv_f = None
        self._path = os.path.join(
            log_dir, f"{csv_prefix}_{time.strftime('%Y%m%d_%H%M%S')}.csv")
        self._ep_r = 0.0; self._ep_s = 0
        self._ep_g = False; self._ep_i = False
        self._ep_pf = 0; self._ep_p = np.zeros(7); self._ep_n = 0

    def _on_training_start(self):
        self._csv_f = open(self._path, "w", newline="")
        self._csv = csv.writer(self._csv_f)
        self._csv.writerow([
            "episode", "steps", "reward",
            "grasped", "inserted", "plan_fail_rate",
            "r_approach", "r_grasp", "r_alignment", "r_insertion",
            "r_smooth", "r_drop", "r_collision",
        ])

    def _on_step(self) -> bool:
        r = float(self.locals.get("rewards", [0])[0])
        dones = self.locals.get("dones", [False])
        info = (self.locals.get("infos", [{}]) or [{}])[0]

        self._ep_r += r; self._ep_s += 1
        if isinstance(info, dict):
            self._ep_g = self._ep_g or info.get("is_grasped", False)
            self._ep_i = self._ep_i or info.get("inserted", False)
            if info.get("plan_failed"): self._ep_pf += 1
            keys = ["r_approach","r_grasp","r_alignment","r_insertion",
                    "r_smooth","r_drop","r_collision"]
            for j, k in enumerate(keys):
                self._ep_p[j] += info.get(k, 0.0)

        if dones[0]:
            self._ep_n += 1
            self._csv.writerow([
                self._ep_n, self._ep_s, f"{self._ep_r:.2f}",
                int(self._ep_g), int(self._ep_i),
                f"{self._ep_pf / max(1, self._ep_s):.3f}",
                *[f"{v:.2f}" for v in self._ep_p],
            ])
            self._csv_f.flush()
            if self.model and self.model.logger:
                for k, v in [("ep/reward", self._ep_r),
                             ("ep/grasped", int(self._ep_g)),
                             ("ep/inserted", int(self._ep_i))]:
                    self.model.logger.record(k, v)
            self._ep_r = 0.0; self._ep_s = 0
            self._ep_g = False; self._ep_i = False
            self._ep_pf = 0; self._ep_p = np.zeros(7)
        return True

    def _on_training_end(self):
        if self._csv_f: self._csv_f.close()
