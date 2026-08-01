#!/usr/bin/env python3
"""
天索遥操作 + 仿真联合启动文件
=============================
启动 zmq_node → sim_ctrl_node → sim_node，形成完整遥操作链路。

节点:
    zmq_node      — ZMQ 接收 → /master_device/state
    sim_ctrl_node — 遥操作数据 → 仿真控制话题 + 手势指令
    sim_node      — MuJoCo 物理仿真

用法:
    ros2 launch tiansuo teleop_sim.launch.py
"""

import os
import sys

from launch import LaunchDescription
from launch_ros.actions import Node


def _find_python():
    """返回当前 conda 环境的 python3 路径。"""
    conda_prefix = os.environ.get("CONDA_PREFIX", "")
    if conda_prefix:
        python = os.path.join(conda_prefix, "bin", "python3")
        if os.path.isfile(python):
            return python
    return sys.executable


def generate_launch_description():
    zmq_node = Node(
        package="tiansuo",
        executable="zmq_node",
        name="zmq_receiver",
        output="screen",
        prefix=_find_python(),
    )

    sim_ctrl_node = Node(
        package="tiansuo",
        executable="sim_ctrl_node",
        name="sim_ctrl_node",
        output="screen",
        prefix=_find_python(),
    )

    ctrl_node = Node(
        package="tianyi",
        executable="ctrl_node",
        name="ctrl_node",
        output="screen",
        prefix=_find_python(),
    )

    gesture_node = Node(
        package="planner",
        executable="gesture_node",
        name="gesture_node",
        output="screen",
        prefix=_find_python(),
    )

    return LaunchDescription([zmq_node, sim_ctrl_node, ctrl_node, gesture_node])
