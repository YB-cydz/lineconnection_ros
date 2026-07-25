#!/usr/bin/env python3
"""MoveIt2 demo launch for the tianyi2 dual-arm robot.

Brings up:
  * ``move_group`` (planning + execution on mock hardware)
  * ``ros2_control_node`` (mock_components/GenericSystem) + controller spawners
  * ``robot_state_publisher`` (TF from /joint_states)
  * ``rviz2`` (robot model + planning scene + planned trajectory)
  * ``planning_node`` (topic-driven planner: /moveit/<arm>/target_pose -> move_group)

Usage:
    ros2 launch moveit moveit_demo.launch.py

Prerequisite: build tianyi2_urdf (provides URDF + meshes via package://) and moveit.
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
        .robot_description(file_path="config/tianyi2.urdf.xacro")
        .robot_description_semantic(file_path="config/tianyi2.srdf")
        .trajectory_execution(file_path="config/moveit_controllers.yaml")
        .planning_pipelines(pipelines=["ompl"])
        .to_moveit_configs()
    )

    rviz_arg = DeclareLaunchArgument(
        "rviz", default_value="true", description="Launch RViz"
    )
    plan_only_arg = DeclareLaunchArgument(
        "plan_only", default_value="false",
        description="planning_node: plan-only (true) or plan+execute on mock (false)",
    )

    # ── move_group ──
    move_group_node = Node(
        package="moveit_ros_move_group",
        executable="move_group",
        output="screen",
        parameters=[moveit_config.to_dict()],
        arguments=["--ros-args", "--log-level", "info"],
    )

    # ── robot_state_publisher (TF) ──
    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        output="both",
        parameters=[moveit_config.robot_description],
    )

    # ── ros2_control (mock hardware) ──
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

    # ── static world -> base (identity), so RViz has a stable fixed frame ──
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

    # ── topic-driven planner ──
    # The entry point's shebang is /usr/bin/python3 (ROS python 3.10), which can
    # import rclpy/moveit_msgs when ROS is sourced — no prefix needed.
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
        rviz_node,
        planning_node,
    ])
