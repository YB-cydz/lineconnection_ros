#!/usr/bin/env python3
"""
SAC 网络模块
============
自定义 Stable-Baselines3 特征提取器，融合图像 CNN 编码和低维状态 MLP。
"""

import gymnasium as gym
import numpy as np
import torch
import torch.nn as nn
from stable_baselines3.common.torch_layers import BaseFeaturesExtractor


class ImageEncoder(nn.Module):
    """将 RGB 图像编码为潜在特征向量。

    Args:
        input_channels: 输入通道数（3 表示 RGB）
        latent_dim: 输出潜在向量维度
    """

    def __init__(self, input_channels=3, latent_dim=512):
        super().__init__()
        # 输入: (C, 84, 84)
        self.cnn = nn.Sequential(
            nn.Conv2d(input_channels, 32, kernel_size=8, stride=4),  # 32×20×20
            nn.ReLU(),
            nn.Conv2d(32, 64, kernel_size=4, stride=2),              # 64×9×9
            nn.ReLU(),
            nn.Conv2d(64, 64, kernel_size=3, stride=1),              # 64×7×7
            nn.ReLU(),
            nn.Flatten(),
            nn.Linear(64 * 7 * 7, latent_dim),
            nn.ReLU(),
        )

    def forward(self, x):
        # x: (B, C, H, W) in [0, 255]
        return self.cnn(x)


class USBInsertFeatureExtractor(BaseFeaturesExtractor):
    """融合图像编码器和低维状态 MLP 的特征提取器。

    用于 SB3 SAC 的 ``features_extractor_class``。

    Args:
        observation_space: Dict 观测空间
        features_dim: 输出融合特征维度（默认 256）
    """

    def __init__(self, observation_space: gym.spaces.Dict,
                 features_dim: int = 256,
                 image_latent_dim: int = 512):
        super().__init__(observation_space, features_dim)

        # 提取子空间
        img_space = observation_space["image"]
        low_dim_space = observation_space["low_dim"]

        n_input_channels = img_space.shape[0]
        self._low_dim_size = low_dim_space.shape[0]

        # 图像编码器
        self.image_encoder = ImageEncoder(
            input_channels=n_input_channels,
            latent_dim=image_latent_dim,
        )

        # 低维状态编码器
        self.low_dim_encoder = nn.Sequential(
            nn.Linear(self._low_dim_size, 128),
            nn.ReLU(),
            nn.Linear(128, 64),
            nn.ReLU(),
        )

        # 融合
        self.fusion = nn.Sequential(
            nn.Linear(image_latent_dim + 64, 256),
            nn.ReLU(),
            nn.Linear(256, features_dim),
            nn.ReLU(),
        )

    def forward(self, observations):
        # SB3 传入 dict 或 tensor
        if isinstance(observations, dict):
            image = observations["image"]
            low_dim = observations["low_dim"]
        else:
            # 兼容 CnnPolicy 的 C×H×W 输入
            image = observations
            low_dim = torch.zeros((image.shape[0], self._low_dim_size),
                                  device=image.device)

        img_feat = self.image_encoder(image)
        low_feat = self.low_dim_encoder(low_dim)
        combined = torch.cat([img_feat, low_feat], dim=-1)
        return self.fusion(combined)
