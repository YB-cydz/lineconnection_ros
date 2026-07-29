#!/usr/bin/env python3
"""
sim 仿真启动文件

启动 sim_node，加载 MJCF 模型并开始物理仿真。
所有参数由节点自行从 ``config/sim_params.yaml`` 读取，不由 launch 传入。

用法:
    ros2 launch sim sim.launch.py
"""

import os
import sys

from launch import LaunchDescription
from launch_ros.actions import Node


def _find_python():
    """返回当前 conda 环境的 python3 路径 (用于跳过 entry_point 的错误 shebang)"""
    conda_prefix = os.environ.get("CONDA_PREFIX", "")
    if conda_prefix:
        python = os.path.join(conda_prefix, "bin", "python3")
        if os.path.isfile(python):
            return python
    return sys.executable


def generate_launch_description():
    sim_node = Node(
        package="sim",
        executable="sim_node",
        name="sim_node",
        output="log",
        prefix=_find_python(),
    )

    ik_node = Node(
        package="planner",
        executable="ik_node",
        name="ik_node",
        output="log",
        prefix=_find_python(),
    )

    return LaunchDescription([sim_node, ik_node])
