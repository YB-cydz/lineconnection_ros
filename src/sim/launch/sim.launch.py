#!/usr/bin/env python3
"""
sim 仿真启动文件

启动 sim_node，加载指定 MJCF 模型并开始物理仿真。

用法:
    ros2 launch sim sim.launch.py
    ros2 launch sim sim.launch.py model_path:=/path/to/model.xml
"""

import os
import sys

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _find_python():
    """返回当前 conda 环境的 python3 路径 (用于跳过 entry_point 的错误 shebang)"""
    # 优先取当前 Python (若已激活 conda env)
    conda_prefix = os.environ.get("CONDA_PREFIX", "")
    if conda_prefix:
        python = os.path.join(conda_prefix, "bin", "python3")
        if os.path.isfile(python):
            return python
    # 兜底: sys.executable
    return sys.executable


def generate_launch_description():
    # 模型路径：默认在 workspace 根目录的 robot_model/ 下
    ws_root = os.path.join(
        get_package_share_directory("sim"), "..", "..", "..", ".."
    )
    default_model = os.path.abspath(
        os.path.join(ws_root, "robot_model", "scene_with_robot.xml")
    )

    model_path_arg = DeclareLaunchArgument(
        "model_path",
        default_value=default_model,
        description="MJCF 模型文件路径",
    )

    physics_rate_arg = DeclareLaunchArgument(
        "physics_rate",
        default_value="500",
        description="物理仿真频率 Hz",
    )

    camera_name_arg = DeclareLaunchArgument(
        "camera_name",
        default_value="head_rgbd",
        description="MuJoCo 相机名",
    )

    camera_width_arg = DeclareLaunchArgument(
        "camera_width",
        default_value="640",
        description="渲染宽度",
    )

    camera_height_arg = DeclareLaunchArgument(
        "camera_height",
        default_value="480",
        description="渲染高度",
    )

    depth_near_arg = DeclareLaunchArgument(
        "depth_near",
        default_value="0.2",
        description="深度近平面 m",
    )

    depth_far_arg = DeclareLaunchArgument(
        "depth_far",
        default_value="3.0",
        description="深度远平面 m",
    )

    publish_rate_arg = DeclareLaunchArgument(
        "publish_rate",
        default_value="30",
        description="摄像头发布频率 Hz",
    )

    joint_state_rate_arg = DeclareLaunchArgument(
        "joint_state_rate",
        default_value="50",
        description="关节状态发布频率 Hz",
    )

    gui_arg = DeclareLaunchArgument(
        "gui",
        default_value="true",
        description="启用 MuJoCo 图形界面",
    )

    display_arg = DeclareLaunchArgument(
        "display",
        default_value="true",
        description="启用 OpenCV 摄像头显示",
    )

    sim_node = Node(
        package="sim",
        executable="sim_node",
        name="sim_node",
        output="screen",
        prefix=_find_python(),
        parameters=[{
            "model_path": LaunchConfiguration("model_path"),
            "physics_rate": LaunchConfiguration("physics_rate"),
            "camera_name": LaunchConfiguration("camera_name"),
            "camera_width": LaunchConfiguration("camera_width"),
            "camera_height": LaunchConfiguration("camera_height"),
            "depth_near": LaunchConfiguration("depth_near"),
            "depth_far": LaunchConfiguration("depth_far"),
            "publish_rate": LaunchConfiguration("publish_rate"),
            "joint_state_rate": LaunchConfiguration("joint_state_rate"),
            "gui": LaunchConfiguration("gui"),
            "display": LaunchConfiguration("display"),
        }],
    )

    return LaunchDescription([
        model_path_arg,
        physics_rate_arg,
        camera_name_arg,
        camera_width_arg,
        camera_height_arg,
        depth_near_arg,
        depth_far_arg,
        publish_rate_arg,
        joint_state_rate_arg,
        gui_arg,
        display_arg,
        sim_node,
    ])
