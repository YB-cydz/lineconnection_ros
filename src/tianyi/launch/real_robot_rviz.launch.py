"""real_robot_rviz.launch.py — 真实机器人 RViz 可视化启动文件。

启动流程:
  1. static_tf             — world → base 静态变换
  2. robot_state_publisher — 加载 URDF，发布 TF 树
  3. real_robot_relay     — 订阅 6 路真实机器人话题，发布 /joint_states
  4. RViz                  — 可视化机器人模型

用法:
    ros2 launch tianyi real_robot_rviz.launch.py
    ros2 launch tianyi real_robot_rviz.launch.py rviz:=false
    ros2 launch tianyi real_robot_rviz.launch.py publish_rate:=30.0
"""

import os
import sys

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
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
    # ── 参数 ──
    rviz_arg = DeclareLaunchArgument(
        "rviz", default_value="true",
        description="是否启动 RViz2 可视化")

    publish_rate_arg = DeclareLaunchArgument(
        "publish_rate", default_value="50.0",
        description="relay 节点 /joint_states 发布频率 Hz")

    ld = LaunchDescription()
    ld.add_action(rviz_arg)
    ld.add_action(publish_rate_arg)

    # ============================================================
    # 静态 TF: world → base
    # ============================================================

    static_tf = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="world_base_tf",
        arguments=["0", "0", "0", "0", "0", "0", "world", "base"],
    )
    ld.add_action(static_tf)

    # ============================================================
    # robot_state_publisher — 加载带手 URDF
    # ============================================================

    # 从 tianyi 包的安装路径推算 workspace 根目录下的 robot_model
    from ament_index_python.packages import get_package_share_directory
    tianyi_share = get_package_share_directory("tianyi")
    ws_root = os.path.abspath(
        os.path.join(tianyi_share, "..", "..", "..", ".."))
    urdf_path = os.path.join(
        ws_root, "robot_model", "tianyi2.0_urdf_with_hands.urdf")

    if not os.path.isfile(urdf_path):
        raise FileNotFoundError(
            f"找不到 URDF 文件: {urdf_path}\n"
            f"请确认 robot_model/tianyi2.0_urdf_with_hands.urdf 存在。")

    with open(urdf_path, "r") as f:
        robot_description = f.read()

    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        output="log",
        parameters=[{"robot_description": robot_description}],
    )
    ld.add_action(robot_state_publisher)

    # ============================================================
    # real_robot_relay — 真实机器人状态 → /joint_states
    # ============================================================

    relay_node = Node(
        package="tianyi",
        executable="real_robot_relay",
        name="real_robot_relay",
        output="screen",
        prefix=_find_python(),
        parameters=[{"publish_rate": LaunchConfiguration("publish_rate")}],
    )
    ld.add_action(relay_node)

    # ============================================================
    # RViz
    # ============================================================

    rviz_config = os.path.join(tianyi_share, "config", "real_robot.rviz")
    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="log",
        arguments=["-d", rviz_config],
        condition=IfCondition(LaunchConfiguration("rviz")),
    )
    ld.add_action(rviz_node)

    return ld
