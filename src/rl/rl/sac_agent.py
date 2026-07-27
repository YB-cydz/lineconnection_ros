#!/usr/bin/env python3
"""
SAC 代理创建
============
封装 Stable-Baselines3 SAC 的创建，使用自定义特征提取器。
"""

import os
from typing import Optional

import torch.nn as nn
from stable_baselines3 import SAC
from stable_baselines3.sac.policies import MultiInputPolicy

from rl.networks import USBInsertFeatureExtractor


def create_sac_agent(
    env,
    config: dict,
    tensorboard_log: str = "./models/tensorboard",
    seed: int = 42,
) -> SAC:
    """创建带自定义特征提取器的 SAC 代理。

    Args:
        env: Gymnasium 环境
        config: rl_config.yaml 中的配置字典
        tensorboard_log: TensorBoard 日志路径
        seed: 随机种子

    Returns:
        配置好的 SAC 模型
    """
    sac_cfg = config["sac"]
    device = config.get("device", "cpu")

    policy_kwargs = dict(
        features_extractor_class=USBInsertFeatureExtractor,
        features_extractor_kwargs=dict(
            features_dim=sac_cfg["policy_kwargs"]["features_dim"],
            image_latent_dim=sac_cfg["policy_kwargs"]["image_latent_dim"],
        ),
        net_arch=sac_cfg["policy_kwargs"]["net_arch"],
        activation_fn=nn.ReLU,
        share_features_extractor=True,
    )

    model = SAC(
        MultiInputPolicy,
        env,
        learning_rate=sac_cfg["learning_rate"],
        buffer_size=sac_cfg["buffer_size"],
        learning_starts=sac_cfg["learning_starts"],
        batch_size=sac_cfg["batch_size"],
        tau=sac_cfg["tau"],
        gamma=sac_cfg["gamma"],
        train_freq=sac_cfg["train_freq"],
        gradient_steps=sac_cfg["gradient_steps"],
        ent_coef=sac_cfg["ent_coef"] if sac_cfg["ent_coef"] != "auto" else "auto",
        target_entropy=sac_cfg["target_entropy"] if sac_cfg["target_entropy"] != "auto" else "auto",
        policy_kwargs=policy_kwargs,
        tensorboard_log=tensorboard_log,
        verbose=1,
        seed=seed,
        device=device,
    )

    return model
