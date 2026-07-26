#!/usr/bin/env python3
"""天一二号双臂机器人 MoveIt2 演示启动文件。

启动以下节点:
  * ``move_group``（规划 + 模拟硬件执行）
  * ``ros2_control_node``（mock_components/GenericSystem）+ 控制器加载器
  * ``robot_state_publisher``（从 /joint_states 发布 TF）
  * ``rviz2``（机器人模型 + 规划场景 + 规划轨迹）
  * ``planning_node``（话题驱动规划器：/moveit/<arm>/target_pose -> move_group）

用法:
    ros2 launch moveit moveit_demo.launch.py

前提：先构建 tianyi2_urdf（通过 package:// 提供 URDF + 网格文件）和 moveit。
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():
    moveit_share = get_package_share_directory("moveit")

    moveit_config = (
        MoveItConfigsBuilder("tianyi2", package_name="moveit")
        .robot_description(
            file_path=os.path.join(moveit_share, "config", "tianyi2.urdf.xacro"))
        .robot_description_semantic(
            file_path=os.path.join(moveit_share, "config", "tianyi2.srdf"))
        .trajectory_execution(
            file_path=os.path.join(moveit_share, "config", "moveit_controllers.yaml"))
        .planning_pipelines(pipelines=["ompl"])
        .to_moveit_configs()
    )

    rviz_arg = DeclareLaunchArgument(
        "rviz", default_value="true", description="是否启动 RViz"
    )
    plan_only_arg = DeclareLaunchArgument(
        "plan_only", default_value="false",
        description="planning_node: true=仅规划, false=规划+模拟执行",
    )

    # ── move_group ──
    move_group_node = Node(
        package="moveit_ros_move_group",
        executable="move_group",
        output="screen",
        parameters=[moveit_config.to_dict()],
        arguments=["--ros-args", "--log-level", "info"],
    )

    # ── robot_state_publisher（TF 发布） ──
    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        output="both",
        parameters=[moveit_config.robot_description],
    )

    # ── ros2_control（模拟硬件） ──
    ros2_controllers_path = os.path.join(moveit_share, "config", "ros2_controllers.yaml")
    ros2_control_node = Node(
        package="controller_manager",
        executable="ros2_control_node",
        parameters=[moveit_config.robot_description, ros2_controllers_path],
        remappings=[("/controller_manager/robot_description", "/robot_description")],
        output="screen",
    )
    joint_state_broadcaster_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["joint_state_broadcaster", "-c", "/controller_manager"],
    )
    left_arm_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["left_arm_controller", "-c", "/controller_manager"],
    )
    right_arm_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["right_arm_controller", "-c", "/controller_manager"],
    )

    # ── 静态 world -> base 变换（单位变换），使 RViz 有稳定的固定坐标系 ──
    static_tf = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="world_base_tf",
        arguments=["0", "0", "0", "0", "0", "0", "world", "base"],
    )

    # ── RViz ──
    rviz_config = os.path.join(moveit_share, "config", "moveit.rviz")
    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="log",
        arguments=["-d", rviz_config],
        parameters=[
            moveit_config.robot_description,
            moveit_config.robot_description_semantic,
            moveit_config.planning_pipelines,
            moveit_config.robot_description_kinematics,
        ],
        condition=IfCondition(LaunchConfiguration("rviz")),
    )

    # ── 场景障碍物（桌子等） ──
    scene_setup = Node(
        package="moveit",
        executable="scene_setup",
        name="scene_setup",
        output="screen",
    )

    # ── 话题驱动规划器 ──
    planning_node = Node(
        package="moveit",
        executable="planning_node",
        name="moveit_planner",
        output="screen",
        parameters=[{"plan_only": LaunchConfiguration("plan_only")}],
    )

    return LaunchDescription([
        rviz_arg, plan_only_arg,
        move_group_node,
        robot_state_publisher,
        ros2_control_node,
        joint_state_broadcaster_spawner,
        left_arm_controller_spawner,
        right_arm_controller_spawner,
        static_tf,
        scene_setup,
        rviz_node,
        planning_node,
    ])
