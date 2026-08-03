#!/usr/bin/env python3
"""
pointcloud_view.launch.py
打开 Orbbec 相机 → 发布 PointCloud2 + Image → RViz 显示点云。
"""

import os
import sys
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from ament_index_python.packages import get_package_share_directory


def _find_python():
    """返回当前 conda 环境的 python3 路径（用于跳过 entry_point 的错误 shebang）。"""
    conda_prefix = os.environ.get("CONDA_PREFIX", "")
    if conda_prefix:
        python = os.path.join(conda_prefix, "bin", "python3")
        if os.path.isfile(python):
            return python
    return sys.executable


def generate_launch_description():
    rviz_config = os.path.join(
        get_package_share_directory("camera"), "rviz", "pointcloud.rviz")

    return LaunchDescription([
        DeclareLaunchArgument("resize", default_value="640x480"),

        # ── 点云发布（直连 Orbbec） ────────────────
        Node(
            package="camera",
            executable="pointcloud_node",
            name="pointcloud_node",
            parameters=[{"resize": LaunchConfiguration("resize")}],
            prefix=_find_python(),
            output="screen",
        ),

        # ── 静态 TF（让 camera_depth_frame 存在于 TF 树中）──
        Node(
            package="tf2_ros",
            executable="static_transform_publisher",
            name="camera_tf",
            arguments=["0", "0", "0", "0", "0", "0", "1",
                       "world", "camera_depth_frame"],
        ),

        # ── 桌面检测 ────────────────────────────────
        Node(
            package="camera",
            executable="table_detector",
            name="table_detector",
            prefix=_find_python(),
            output="screen",
        ),

        # ── RViz ────────────────────────────────────
        Node(
            package="rviz2",
            executable="rviz2",
            name="rviz2",
            arguments=["-d", rviz_config],
            output="screen",
        ),
    ])
