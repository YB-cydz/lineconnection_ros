#!/usr/bin/env python3
"""
RL 可视化训练启动文件
=====================
启动 MuJoCo 仿真（带 GUI）+ MoveIt 规划 + 可视化训练。
MuJoCo 窗口显示机器人实时姿态，matplotlib 显示 reward 曲线。

用法:
    ros2 launch rl rl_vis.launch.py
"""

import os, sys
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, TimerAction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _find_python():
    conda_prefix = os.environ.get("CONDA_PREFIX", "")
    if conda_prefix:
        python = os.path.join(conda_prefix, "bin", "python3")
        if os.path.isfile(python):
            return python
    return sys.executable


def generate_launch_description():
    moveit_share = get_package_share_directory("moveit")
    ws_root = os.path.join(get_package_share_directory("sim"),
                           "..", "..", "..", "..")
    default_model = os.path.abspath(
        os.path.join(ws_root, "robot_model", "scene_with_robot.xml"))

    from moveit_configs_utils import MoveItConfigsBuilder
    moveit_config = (
        MoveItConfigsBuilder("tianyi2", package_name="moveit")
        .robot_description(file_path=os.path.join(
            moveit_share, "config", "tianyi2.urdf.xacro"))
        .robot_description_semantic(file_path=os.path.join(
            moveit_share, "config", "tianyi2.srdf"))
        .trajectory_execution(file_path=os.path.join(
            moveit_share, "config", "moveit_controllers.yaml"))
        .planning_pipelines(pipelines=["ompl"])
        .to_moveit_configs()
    )

    return LaunchDescription([
        DeclareLaunchArgument("model_path", default_value=default_model),
        # sim (GUI enabled, display enabled)
        Node(package="sim", executable="sim_node", name="sim_node",
             output="screen", prefix=_find_python(),
             parameters=[{"model_path": LaunchConfiguration("model_path"),
                          "physics_rate": 500, "gui": True,
                          "camera_width": 640, "camera_height": 480,
                          "publish_rate": 30, "joint_state_rate": 50,
                          "object_pose_rate": 50, "contact_rate": 50,
                          "display": True}]),
        # move_group
        Node(package="moveit_ros_move_group", executable="move_group",
             output="screen", parameters=[moveit_config.to_dict()]),
        # bridges
        Node(package="planner", executable="joint_state_relay",
             name="joint_state_relay", output="screen", prefix=_find_python()),
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             output="both", parameters=[moveit_config.robot_description]),
        Node(package="tf2_ros", executable="static_transform_publisher",
             name="world_base_tf",
             arguments=["0", "0", "0", "0", "0", "0", "world", "base"]),
        # MoveIt plan + execute + scene
        Node(package="moveit", executable="scene_setup",
             name="scene_setup", output="screen"),
        Node(package="moveit", executable="planning_node",
             name="moveit_planner", output="screen",
             parameters=[{"plan_only": True,
                          "allowed_planning_time": 0.3,
                          "num_planning_attempts": 1}]),
        Node(package="planner", executable="trajectory_executor",
             name="trajectory_executor", output="screen", prefix=_find_python(),
             parameters=[{"execution_rate": 50.0}]),
        # arm init + hand
        TimerAction(period=4.0, actions=[
            Node(package="planner", executable="arm_init_node",
                 name="arm_init", output="screen", prefix=_find_python(),
                 parameters=[{"config_file": os.path.join(
                     get_package_share_directory("planner"),
                     "config", "arm_init_poses.yaml")}]),
        ]),
        Node(package="planner", executable="grab_node",
             name="grab_node", output="screen", prefix=_find_python()),
        # 可视化训练
        TimerAction(period=6.0, actions=[
            Node(package="rl", executable="train_vis",
                 name="rl_train_vis", output="screen", prefix=_find_python()),
        ]),
    ])
