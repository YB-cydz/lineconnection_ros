#!/usr/bin/env python3
"""
天索遥操作手势启动文件
=============================

节点:
    zmq_node            — ZMQ 接收 → /master_device/state
    teleop_simple_node  — 遥操作数据 → 仿真控制话题 + 手势指令（简化版，直控）
    ctrl_node           — 仿真控制话题 → 机器控制话题
    g2_gesture_node     — 手势指令 → G2 手角度话题
    f2_gesture_node     — 手势指令 → F2 手仿真控制话题
用法:
    ros2 launch tiansuo teleop_all.launch.py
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

    teleop_simple_node = Node(
        package="tiansuo",
        executable="teleop_simple_node",
        name="teleop_simple_node",
        output="screen",
        prefix=_find_python(),
    )

    g2_gesture_node = Node(
        package="hand",
        executable="g2_gesture_node",
        name="g2_gesture_node",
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
    
    f2_gesture_node = Node(
        package="hand",
        executable="f2_gesture_node",
        name="f2_gesture_node",
        output="screen",
        prefix=_find_python(),
    )

    return LaunchDescription([zmq_node, teleop_simple_node, g2_gesture_node, ctrl_node, f2_gesture_node])
