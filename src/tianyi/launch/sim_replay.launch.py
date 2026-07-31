"""sim_replay.launch.py — 回放驱动仿真一键启动文件。

启动流程:
  1. sim_node             — MuJoCo 仿真引擎
  2. virtual_bridge       — 6 路回放指令 → 5 路仿真控制话题
  3. motion_replay_node   — CSV 回放节点（等待 /motion_replay/play 指令）

用法:
    ros2 launch tianyi sim_replay.launch.py
    ros2 launch tianyi sim_replay.launch.py publish_rate:=100.0

启动后，发布 Int8 选择回放第几个 CSV:
    ros2 topic pub /motion_replay/play std_msgs/Int8 "data: 0"
"""

import os
import sys

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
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
    publish_rate_arg = DeclareLaunchArgument(
        "publish_rate", default_value="50.0",
        description="bridge 发布频率 Hz")

    ld = LaunchDescription()
    ld.add_action(publish_rate_arg)

    # ============================================================
    # sim_node — MuJoCo 仿真引擎
    # ============================================================

    sim_node = Node(
        package="sim",
        executable="sim_node",
        name="sim_node",
        output="screen",
        prefix=_find_python(),
    )
    ld.add_action(sim_node)

    # ============================================================
    # sim_bridge_node — 回放指令 → 仿真
    # ============================================================

    bridge_node = Node(
        package="tianyi",
        executable="sim_bridge_node",
        name="sim_bridge_node",
        output="screen",
        prefix=_find_python(),
        parameters=[{"publish_rate": LaunchConfiguration("publish_rate")}],
    )
    ld.add_action(bridge_node)

    # ============================================================
    # motion_replay_node — CSV 回放（YAML 配置，等待 play 指令）
    # ============================================================

    replay_node = Node(
        package="tianyi",
        executable="motion_replay_node",
        name="motion_replay_node",
        output="screen",
        prefix=_find_python(),
    )
    ld.add_action(replay_node)

    return ld
