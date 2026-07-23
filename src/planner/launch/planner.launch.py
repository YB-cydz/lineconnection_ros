#!/usr/bin/env python3
"""
规划 + 仿真一体化启动文件
==========================
同时启动 sim 仿真节点与 planner 规划节点。

用法:
    ros2 launch planner planner.launch.py
    ros2 launch planner planner.launch.py gui:=false
    ros2 launch planner planner.launch.py model_path:=/path/to/scene.xml

Sim 参数:
    model_path         - MJCF 模型文件路径
    physics_rate       - 物理仿真频率 Hz (默认: 500)
    camera_name        - MuJoCo 相机名 (默认: head_rgbd)
    camera_width       - 渲染宽度 (默认: 640)
    camera_height      - 渲染高度 (默认: 480)
    depth_near         - 深度近平面 m (默认: 0.2)
    depth_far          - 深度远平面 m (默认: 3.0)
    publish_rate       - 摄像头发布频率 Hz (默认: 30)
    joint_state_rate   - 关节状态发布频率 Hz (默认: 50)
    gui                - 启用 MuJoCo 图形界面 (默认: true)
    display            - 启用 OpenCV 显示 (默认: true)

Planner 参数:
    urdf_path          - URDF 模型文件路径
    ik_max_iter        - IK 最大迭代次数 (默认: 500)
    ik_tolerance       - IK 收敛容差 (默认: 1e-12)
    pose_publish_rate  - 末端位姿发布频率 Hz (默认: 50)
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
    conda_prefix = os.environ.get("CONDA_PREFIX", "")
    if conda_prefix:
        python = os.path.join(conda_prefix, "bin", "python3")
        if os.path.isfile(python):
            return python
    return sys.executable


def generate_launch_description():
    ws_root = os.path.join(
        get_package_share_directory("planner"), "..", "..", "..", ".."
    )

    # ── Sim 参数 ──────────────────────────────────────────
    default_model = os.path.abspath(
        os.path.join(ws_root, "robot_model", "scene_with_robot.xml")
    )

    model_path_arg = DeclareLaunchArgument(
        "model_path", default_value=default_model,
        description="MJCF 模型文件路径",
    )
    physics_rate_arg = DeclareLaunchArgument(
        "physics_rate", default_value="500",
        description="物理仿真频率 Hz",
    )
    camera_name_arg = DeclareLaunchArgument(
        "camera_name", default_value="head_rgbd",
        description="MuJoCo 相机名",
    )
    camera_width_arg = DeclareLaunchArgument(
        "camera_width", default_value="640",
        description="渲染宽度",
    )
    camera_height_arg = DeclareLaunchArgument(
        "camera_height", default_value="480",
        description="渲染高度",
    )
    depth_near_arg = DeclareLaunchArgument(
        "depth_near", default_value="0.2",
        description="深度近平面 m",
    )
    depth_far_arg = DeclareLaunchArgument(
        "depth_far", default_value="3.0",
        description="深度远平面 m",
    )
    publish_rate_arg = DeclareLaunchArgument(
        "publish_rate", default_value="30",
        description="摄像头发布频率 Hz",
    )
    joint_state_rate_arg = DeclareLaunchArgument(
        "joint_state_rate", default_value="50",
        description="关节状态发布频率 Hz",
    )
    gui_arg = DeclareLaunchArgument(
        "gui", default_value="true",
        description="启用 MuJoCo 图形界面",
    )
    display_arg = DeclareLaunchArgument(
        "display", default_value="true",
        description="启用 OpenCV 摄像头显示",
    )

    # ── Planner 参数 ──────────────────────────────────────
    default_urdf = os.path.abspath(
        os.path.join(ws_root, "robot_model", "tianyi2.0_urdf_with_hands.urdf")
    )

    urdf_arg = DeclareLaunchArgument(
        "urdf_path", default_value=default_urdf,
        description="URDF 模型文件路径",
    )
    ik_iter_arg = DeclareLaunchArgument(
        "ik_max_iter", default_value="500",
        description="IK 最大迭代次数",
    )
    ik_tol_arg = DeclareLaunchArgument(
        "ik_tolerance", default_value="1e-12",
        description="IK 收敛容差",
    )
    pose_rate_arg = DeclareLaunchArgument(
        "pose_publish_rate", default_value="50",
        description="末端位姿发布频率 Hz",
    )

    # ── 节点 ──────────────────────────────────────────────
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

    planner_node = Node(
        package="planner",
        executable="planner_node",
        name="planner_node",
        output="screen",
        parameters=[{
            "urdf_path": LaunchConfiguration("urdf_path"),
            "ik_max_iter": LaunchConfiguration("ik_max_iter"),
            "ik_tolerance": LaunchConfiguration("ik_tolerance"),
            "pose_publish_rate": LaunchConfiguration("pose_publish_rate"),
        }],
    )

    return LaunchDescription([
        # Sim 参数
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
        # Planner 参数
        urdf_arg,
        ik_iter_arg,
        ik_tol_arg,
        pose_rate_arg,
        # 节点
        sim_node,
        planner_node,
    ])
