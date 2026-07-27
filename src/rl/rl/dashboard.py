#!/usr/bin/env python3
"""
训练仪表盘
==========
独立 matplotlib 窗口，实时显示：
    - 训练进度条 + ETA
    - 当前 TCP 位姿 (xyz)
    - 手部状态 (开/合)
    - 当前动作 (EE delta)
    - 各 reward 分量柱状图
    - 抓取/插入/规划失败统计
"""

from collections import deque

import numpy as np
import matplotlib
matplotlib.use("TkAgg")
import matplotlib.pyplot as plt

_REWARD_NAMES = ["Appr", "Grasp", "Align", "Insert", "Smooth", "Drop", "Coll"]


class Dashboard:
    """实时训练仪表盘窗口。"""

    def __init__(self, total_steps: int):
        self._total = total_steps
        self._step = 0
        self._ep = 0

        # 滑动窗口
        self._rw_hist = deque(maxlen=100)
        self._gr_hist = deque(maxlen=100)
        self._in_hist = deque(maxlen=100)

        # 当前帧数据
        self._action = np.zeros(7)
        self._reward_parts = np.zeros(7)
        self._total_r = 0.0
        self._tcp_pos = np.zeros(3)
        self._hand = 0
        self._grasped = False
        self._inserted = False
        self._plan_fail = 0.0
        self._elapsed = "0:00"
        self._remaining = "?"

        plt.ion()
        self._fig = plt.figure("RL Training Dashboard", figsize=(14, 9))
        gs = self._fig.add_gridspec(4, 3, hspace=0.4, wspace=0.35)

        # ── 左上: 进度 + 统计 ──
        self._ax_info = self._fig.add_subplot(gs[0, :])
        self._ax_info.axis("off")
        self._info_text = self._ax_info.text(
            0.01, 0.5, "", transform=self._ax_info.transAxes,
            fontfamily="monospace", fontsize=11, va="center")

        # ── 左中: Reward 分量柱状图 ──
        self._ax_reward = self._fig.add_subplot(gs[1:, 0])
        colors = ["#4c72b0", "#55a868", "#c44e52", "#8172b2",
                  "#ccb974", "#64b5cd", "#8c8c8c"]
        self._rew_bars = self._ax_reward.bar(_REWARD_NAMES, np.zeros(7), color=colors)
        self._ax_reward.set_title("Reward Breakdown")
        self._ax_reward.axhline(y=0, color="gray", linewidth=0.5)
        self._ax_reward.set_ylabel("Value")

        # ── 中: 动作 ──
        self._ax_act = self._fig.add_subplot(gs[1:, 1])
        act_names = ["dX", "dY", "dZ", "rX", "rY", "rZ", "Hand"]
        self._act_bars = self._ax_act.bar(act_names, np.zeros(7), color="steelblue")
        self._ax_act.set_title("Current Action")
        self._ax_act.set_ylim(-1.1, 1.1)
        self._ax_act.axhline(y=0, color="gray", linewidth=0.5)

        # ── 右列: Reward 曲线 ──
        self._ax_hist = self._fig.add_subplot(gs[1:, 2])
        self._ax_hist.set_title("Episode Reward (green=MA)")
        (self._ln_r,) = self._ax_hist.plot([], [], "b-", alpha=0.3)
        (self._ln_ma,) = self._ax_hist.plot([], [], "g-", linewidth=2)
        self._ax_hist.axhline(y=0, color="gray", linewidth=0.5)
        self._ax_hist.set_xlabel("Episode"); self._ax_hist.set_ylabel("Reward")

        plt.tight_layout()
        plt.pause(0.01)

    def update(self, total_steps, ep, action, reward, reward_parts,
               tcp_pos, hand, grasped, inserted, plan_fail,
               elapsed="", remaining=""):
        self._step = total_steps
        self._ep = ep
        self._action = np.array(action)
        self._total_r = reward
        self._reward_parts = np.array(reward_parts)
        self._tcp_pos = np.array(tcp_pos)
        self._hand = hand
        self._grasped = grasped
        self._inserted = inserted
        self._plan_fail = plan_fail
        self._elapsed = elapsed or ""
        self._remaining = remaining or ""

        self._rw_hist.append((ep, reward))
        self._gr_hist.append(1.0 if grasped else 0.0)
        self._in_hist.append(1.0 if inserted else 0.0)

        # 进度文本
        pct = self._step / self._total * 100
        gr = np.mean(self._gr_hist) if self._gr_hist else 0
        ir = np.mean(self._in_hist) if self._in_hist else 0
        self._info_text.set_text(
            f"Step: {self._step:,} / {self._total:,} ({pct:.1f}%)  |  "
            f"Ep: {self._ep}  |  "
            f"Elapsed: {self._elapsed}  Remaining: {self._remaining}\n"
            f"TCP: ({self._tcp_pos[0]:.3f}, {self._tcp_pos[1]:.3f}, {self._tcp_pos[2]:.3f})  |  "
            f"Hand: {'CLOSE' if self._hand else 'OPEN'}  |  "
            f"Grasped: {'YES' if self._grasped else 'NO'}  "
            f"Inserted: {'YES' if self._inserted else 'NO'}\n"
            f"Total Reward (ep): {self._total_r:+.1f}  |  "
            f"Grasp Rate: {gr:.0%}  |  Insert Rate: {ir:.0%}  |  "
            f"Plan Fail: {self._plan_fail:.0%}"
        )

        # Reward bars
        for bar, v in zip(self._rew_bars, self._reward_parts):
            bar.set_height(v)
            bar.set_color("#55a868" if v > 0 else "#c44e52" if v < 0 else "#8c8c8c")
        max_abs = max(1.0, abs(self._reward_parts).max())
        self._ax_reward.set_ylim(-max_abs * 1.3, max_abs * 1.3)

        # Action bars
        act = np.clip(self._action, -1, 1)
        for bar, v in zip(self._act_bars, act):
            bar.set_height(v)
            bar.set_color("darkorange" if abs(v) > 0.5 else "steelblue")

        # Reward history
        if len(self._rw_hist) > 1:
            xs, ys = zip(*self._rw_hist)
            self._ln_r.set_data(range(len(ys)), ys)
            w = min(10, len(ys))
            if len(ys) > w:
                ma = np.convolve(ys, np.ones(w)/w, mode="valid")
                self._ln_ma.set_data(range(w-1, len(ys)), ma)
            self._ax_hist.relim(); self._ax_hist.autoscale_view()

        self._fig.canvas.draw_idle()
        self._fig.canvas.flush_events()
        plt.pause(0.001)


class DashboardCallback:
    """非 SB3 回调的简单包装，供训练循环调用。"""

    def __init__(self, total_steps: int):
        self.dashboard = Dashboard(total_steps)
        self._start_time = None
        self._total = total_steps

    def on_step(self, total_steps, ep, action, reward, reward_parts,
                tcp_pos, hand, grasped, inserted, plan_fail):
        import time
        if self._start_time is None:
            self._start_time = time.time()
        elapsed_s = time.time() - self._start_time
        elapsed = time.strftime("%H:%M:%S", time.gmtime(elapsed_s))
        if total_steps > 0:
            eta_s = elapsed_s / total_steps * (self._total - total_steps)
            remaining = time.strftime("%H:%M:%S", time.gmtime(eta_s))
        else:
            remaining = "?"
        self.dashboard.update(
            total_steps, ep, action, reward, reward_parts,
            tcp_pos, hand, grasped, inserted, plan_fail,
            elapsed, remaining)
