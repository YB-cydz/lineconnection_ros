#!/usr/bin/env python3
"""
SAC 训练入口（简洁版）
======================
只显示 tqdm 进度条 + 定期训练摘要，隐藏 SB3 内部输出。
每 checkpoint_freq 步自动保存模型，指标记录到 TensorBoard + CSV。

用法:
    ros2 launch rl rl_train.launch.py
"""

import os, sys, argparse
import yaml, rclpy

from rl.env import USBInsertEnv
from rl.sac_agent import create_sac_agent
from rl.callbacks import DashboardCallback, CheckpointCallback, MetricsCallback


def _get_pkg_dir():
    try:
        from ament_index_python.packages import get_package_share_directory
        return get_package_share_directory("rl")
    except Exception:
        return os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")


def main():
    _argv = sys.argv[1:]
    if "--ros-args" in _argv:
        _argv = _argv[:_argv.index("--ros-args")]
    parser = argparse.ArgumentParser(description="SAC 训练")
    parser.add_argument("--config", type=str, default=None)
    parser.add_argument("--timesteps", type=int, default=None)
    parser.add_argument("--load", type=str, default=None)
    parser.add_argument("--device", type=str, default=None)
    args = parser.parse_args(_argv)

    if args.config is None:
        args.config = os.path.join(_get_pkg_dir(), "config", "rl_config.yaml")
    with open(args.config) as f:
        config = yaml.safe_load(f)

    if args.timesteps: config["train"]["total_timesteps"] = args.timesteps
    if args.device:    config["device"] = args.device

    train_cfg = config["train"]
    total = train_cfg["total_timesteps"]
    model_dir = os.path.join(_get_pkg_dir(), "..", "models")
    log_dir = os.path.join(_get_pkg_dir(), "..", train_cfg["log_dir"])
    os.makedirs(model_dir, exist_ok=True)
    os.makedirs(log_dir, exist_ok=True)

    rclpy.init(args=[])
    env = USBInsertEnv(config_path=args.config)

    if args.load and os.path.exists(args.load):
        from stable_baselines3 import SAC
        model = SAC.load(args.load, env=env, device=config.get("device", "cpu"))
    else:
        model = create_sac_agent(env, config, tensorboard_log=log_dir)

    dash_cb = DashboardCallback(total)
    ckpt_cb = CheckpointCallback(model_dir, save_freq=train_cfg["checkpoint_freq"])
    metrics_cb = MetricsCallback(log_dir, csv_prefix="sac_train")

    try:
        model.learn(
            total_timesteps=total,
            tb_log_name="sac_usb_insert",
            callback=[dash_cb, ckpt_cb, metrics_cb],
            progress_bar=False,
        )
    except KeyboardInterrupt:
        pass

    final = os.path.join(model_dir, "sac_usb_insert_final")
    model.save(final)
    env.close()
    try:
        rclpy.shutdown()
    except Exception:
        pass


if __name__ == "__main__":
    main()
