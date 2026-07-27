#!/usr/bin/env python3
"""
可视化训练脚本（含详细诊断数据记录）
======================================
- MuJoCo GUI（仿真画面）
- Episode Reward 曲线
- 动作/奖励实时面板
- 每步详细数据保存到 CSV

用法:
    ros2 launch rl rl_vis.launch.py
"""

import os, csv, time, argparse
from collections import deque
import numpy as np
import yaml
import matplotlib
matplotlib.use("TkAgg")
import matplotlib.pyplot as plt

import rclpy
from stable_baselines3.common.callbacks import BaseCallback
from rl.env import USBInsertEnv
from rl.sac_agent import create_sac_agent


def _get_pkg_dir():
    try:
        from ament_index_python.packages import get_package_share_directory
        return get_package_share_directory("rl")
    except Exception:
        return os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")


_REWARD_KEYS = ["r_approach","r_grasp","r_alignment","r_insertion",
                "r_smooth","r_drop","r_collision"]
_REWARD_LABELS = ["Approach","Grasp","Alignment","Insertion","Smooth","Drop","Coll"]
_ACTION_LABELS = ["dX","dY","dZ","RotX","RotY","RotZ","Hand"]

# ── 全局 CSV writer（在 _on_step 中使用）──
_csv_writer = None


class RewardCurveWindow:
    def __init__(self, window=200):
        self._rewards = deque(maxlen=window)
        self._ep_nums = deque(maxlen=window)
        self._fig, self._ax = plt.subplots(figsize=(10, 5))
        self._fig.canvas.manager.set_window_title("Episode Reward")
        self._ax.set_title("Episode Reward (red=MA10)")
        self._ax.set_xlabel("Episode"); self._ax.set_ylabel("Reward")
        (self._lr,) = self._ax.plot([],[],"b-",alpha=0.3,label="Raw")
        (self._lm,) = self._ax.plot([],[],"r-",linewidth=2,label="MA10")
        self._ax.legend(); self._ax.axhline(y=0,color="gray",ls="--",alpha=0.5)
        plt.tight_layout(); plt.pause(0.01)

    def add(self, ep, reward):
        self._ep_nums.append(ep); self._rewards.append(reward)
        xs = list(self._ep_nums)
        if len(xs) < 2: return
        self._lr.set_data(xs, list(self._rewards))
        w = min(10, len(xs))
        if len(xs) > w:
            ma = np.convolve(list(self._rewards), np.ones(w)/w, mode="valid")
            self._lm.set_data(xs[w-1:], ma)
        self._ax.relim(); self._ax.autoscale_view()
        self._fig.canvas.draw_idle(); self._fig.canvas.flush_events()
        plt.pause(0.001)


class ActionRewardPanel:
    def __init__(self):
        self._fig, (self._aa, self._ar) = plt.subplots(2,1,figsize=(8,6))
        self._fig.canvas.manager.set_window_title("Action & Reward")
        self._ab = self._aa.bar(_ACTION_LABELS, np.zeros(7), color="steelblue")
        self._aa.set_title("Action"); self._aa.set_ylim(-1.1,1.1)
        self._aa.axhline(y=0,color="gray",lw=0.5)
        colors = ["#4c72b0","#55a868","#c44e52","#8172b2","#ccb974","#64b5cd","#8c8c8c"]
        self._rb = self._ar.bar(_REWARD_LABELS, np.zeros(7), color=colors)
        self._ar.set_title("Reward"); self._ar.axhline(y=0,color="gray",lw=0.5)
        self._tt = self._ar.text(0.02,0.95,"",transform=self._ar.transAxes,
                                  fontsize=12,fontweight="bold",va="top")
        plt.tight_layout(); plt.pause(0.01)

    def update(self, action, reward_info):
        for b,h in zip(self._ab, np.clip(action,-1,1)):
            b.set_height(h); b.set_color("steelblue" if abs(h)<0.5 else "darkorange")
        self._aa.set_title(f"Action | Hand {'CLOSE' if action[6]>0.5 else 'OPEN'}")
        vals = [reward_info.get(k,0.0) for k in _REWARD_KEYS]
        for b,v in zip(self._rb, vals):
            b.set_height(v); b.set_color("#55a868" if v>0 else "#c44e52" if v<0 else "#8c8c8c")
        ma = max(abs(min(vals)), abs(max(vals)), 1.0)
        self._ar.set_ylim(-ma*1.3, ma*1.3)
        total = reward_info.get("total", sum(vals))
        self._tt.set_text(f"Total: {total:+.2f}")
        self._tt.set_color("green" if total>0 else "red")
        self._fig.canvas.draw_idle(); self._fig.canvas.flush_events(); plt.pause(0.001)


class VisCallback(BaseCallback):
    """SB3 回调：更新可视化 + 每步写 CSV 详细数据。"""

    def __init__(self, reward_win, panel, csv_writer, update_every=5):
        super().__init__(0)
        self._rw = reward_win; self._panel = panel
        self._csv = csv_writer; self._upd = update_every
        self._ep_r = 0.0; self._ep_n = 0; self._si = 0
        self._ep_avg = deque(maxlen=20)
        self._ep_step = 0

    def _on_step(self) -> bool:
        rewards = self.locals.get("rewards", [0])
        infos   = self.locals.get("infos", [{}])
        dones   = self.locals.get("dones", [False])
        actions = self.locals.get("actions", None)
        r = float(rewards[0])
        self._ep_r += r; self._si += 1; self._ep_step += 1
        info = infos[0] if isinstance(infos, list) else infos
        action = np.array(actions[0]) if actions is not None else np.zeros(7)

        # ── 每步写 CSV ──
        if self._csv:
            self._csv.writerow([
                self.num_timesteps, self._ep_n + 1, self._ep_step,
                int(action[0]*1000), int(action[1]*1000), int(action[2]*1000),
                int(action[3]*1000), int(action[4]*1000), int(action[5]*1000),
                int(action[6]*1000),
                int(info.get("plan_failed",False)),  # 1=规划失败
                info.get("r_approach",0), info.get("r_grasp",0),
                info.get("r_alignment",0), info.get("r_insertion",0),
                info.get("r_smooth",0), info.get("r_drop",0),
                info.get("r_collision",0), info.get("total",0),
                info.get("dist_tcp_cable",0), info.get("tip_to_face",0),
                info.get("angle_error",0), info.get("progress",0),
                int(info.get("is_grasped",False)),
                int(info.get("inserted",False)),
            ])

        # ── 更新面板 ──
        if self._panel and self._ep_step % self._upd == 0:
            self._panel.update(action, info if isinstance(info,dict) else {})

        # ── episode 结束 ──
        if dones[0]:
            self._ep_n += 1
            self._ep_avg.append(self._ep_r)
            avg = np.mean(self._ep_avg) if self._ep_avg else 0
            print(f"[Ep {self._ep_n:4d}] steps={self._ep_step:3d} "
                  f"reward={self._ep_r:+.1f} avg20={avg:+.1f}")
            self._rw.add(self._ep_n, self._ep_r)
            self._ep_r = 0.0; self._ep_step = 0
        return True


def main():
    import sys as _sys
    _argv = _sys.argv[1:]
    if "--ros-args" in _argv: _argv = _argv[:_argv.index("--ros-args")]
    parser = argparse.ArgumentParser(description="可视化 SAC 训练（含详细诊断）")
    parser.add_argument("--config", type=str, default=None)
    parser.add_argument("--timesteps", type=int, default=None)
    parser.add_argument("--load", type=str, default=None)
    parser.add_argument("--no-panel", action="store_true")
    args = parser.parse_args(_argv)

    if args.config is None:
        args.config = os.path.join(_get_pkg_dir(), "config", "rl_config.yaml")
    with open(args.config) as f:
        config = yaml.safe_load(f)

    total = args.timesteps or config["train"]["total_timesteps"]
    log_dir = os.path.join(_get_pkg_dir(), "..", config["train"]["log_dir"])
    model_dir = os.path.join(_get_pkg_dir(), "..", "models")
    os.makedirs(log_dir, exist_ok=True); os.makedirs(model_dir, exist_ok=True)

    # ── CSV 文件 ──
    csv_path = os.path.join(
        log_dir, f"vis_detail_{time.strftime('%Y%m%d_%H%M%S')}.csv")
    csv_f = open(csv_path, "w", newline="")
    csv_w = csv.writer(csv_f)
    csv_w.writerow([
        "total_step", "episode", "ep_step",
        "act_dx_1e3", "act_dy_1e3", "act_dz_1e3",
        "act_rx_1e3", "act_ry_1e3", "act_rz_1e3", "act_hand_1e3",
        "plan_failed",
        "r_approach", "r_grasp", "r_alignment", "r_insertion",
        "r_smooth", "r_drop", "r_collision", "r_total",
        "dist_tcp_cable", "tip_to_face", "angle_error", "progress",
        "grasped", "inserted",
    ])

    print("=" * 60)
    print("  可视化训练 + 详细数据记录")
    print(f"  CSV: {csv_path}")
    print(f"  总步数: {total:,}")
    print("=" * 60)

    rclpy.init(args=[])
    env = USBInsertEnv()
    obs, _ = env.reset()
    print(f"[train_vis] Reset OK. image={obs['image'].shape}, low_dim={obs['low_dim'].shape}")

    rw = RewardCurveWindow(window=200)
    panel = ActionRewardPanel() if not args.no_panel else None

    if args.load and os.path.exists(args.load):
        from stable_baselines3 import SAC
        model = SAC.load(args.load, env=env, device=config.get("device","cpu"))
    else:
        model = create_sac_agent(env, config, tensorboard_log=log_dir)

    cb = VisCallback(rw, panel, csv_w, update_every=5)
    try:
        model.learn(total_timesteps=total, tb_log_name="sac_vis",
                    callback=cb, progress_bar=True)
    except KeyboardInterrupt:
        print("\n用户中断")

    final = os.path.join(model_dir, "sac_usb_insert_final")
    model.save(final); csv_f.close()
    print(f"模型: {final}\nCSV: {csv_path}")
    env.close(); rclpy.shutdown()


if __name__ == "__main__":
    main()
