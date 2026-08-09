#!/usr/bin/env python3
"""
天索遥操作 + 仿真 + MoveIt 联合启动文件
====================================
启动 zmq_node → teleop_node → sim_node 完整遥操作链路，并加入
MoveIt 规划组件：每次遥操数据流开始，双臂先由 MoveIt 规划一条缓慢
轨迹接近当前遥操值（APPROACH），到达后 teleop_node 切换为直接
以遥操值控制（DIRECT）。

节点:
    zmq_node          — ZMQ 接收 → /master_device/state
    teleop_node       — 遥操作数据 → 仿真控制话题 + 手势指令（含状态机）
    sim_node          — MuJoCo 物理仿真
    move_group        — MoveIt2 规划器核心
    robot_state_publisher — 发布 TF 树
    moveit_bridge_node    — 仿真状态 → /joint_states
    trac_node         — 轨迹执行: FollowJointTrajectory → /joint_command
    plan_node         — 订阅 joint_target → MoveGroup action 规划+执行
    scene_objects_node    — 向 MoveIt 发布场景障碍物
    rviz2             — 可视化（可选）

用法:
    ros2 launch tiansuo teleop_sim.launch.py                  # 默认无 RViz
    ros2 launch tiansuo teleop_sim.launch.py rviz:=true       # 开启 RViz
    ros2 launch tiansuo teleop_sim.launch.py approach_velocity:=0.05  # 更慢接近
    ros2 launch tiansuo teleop_sim.launch.py delta_velocity:=0.2     # 增量模式速度
"""

import os
import sys

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder
from ament_index_python.packages import get_package_share_directory


def _find_python():
    """返回当前 conda 环境的 python3 路径，跳过 entry_point 的错误 shebang。"""
    conda_prefix = os.environ.get("CONDA_PREFIX", "")
    if conda_prefix:
        python = os.path.join(conda_prefix, "bin", "python3")
        if os.path.isfile(python):
            return python
    return sys.executable


def generate_launch_description():
    # ── 参数 ──
    rviz_arg = DeclareLaunchArgument(
        "rviz", default_value="false",
        description="是否启动 RViz2 可视化")

    approach_velocity_arg = DeclareLaunchArgument(
        "approach_velocity", default_value="0.08",
        description="APPROACH 阶段 MoveIt 速度缩放因子（越小越慢）")

    delta_velocity_arg = DeclareLaunchArgument(
        "delta_velocity", default_value="0.3",
        description="按钮增量模式（mode 1/2）MoveIt 速度缩放因子")

    log_path = "log"  # "screen" 调试时改为 screen

    # ── MoveIt 配置 ──
    moveit_share = get_package_share_directory("moveit")

    moveit_config = (
        MoveItConfigsBuilder("tianyi2.0_complete", package_name="moveit")
        .robot_description(
            file_path=os.path.join(moveit_share, "config", "tianyi2.urdf.xacro"))
        .robot_description_semantic(
            file_path=os.path.join(moveit_share, "config", "tianyi2.0_complete.srdf"))
        .trajectory_execution(
            file_path=os.path.join(moveit_share, "config", "moveit_controllers.yaml"))
        .planning_pipelines(pipelines=["ompl"])
        .to_moveit_configs()
    )

    ld = LaunchDescription()
    ld.add_action(rviz_arg)
    ld.add_action(approach_velocity_arg)
    ld.add_action(delta_velocity_arg)

    # ================================================================
    # 遥操作链路
    # ================================================================

    zmq_node = Node(
        package="tiansuo",
        executable="teleop_read_node",
        name="zmq_receiver",
        output="screen",
        prefix=_find_python(),
    )
    ld.add_action(zmq_node)

    teleop_node = Node(
        package="tiansuo",
        executable="teleop_node",
        name="teleop_node",
        output="screen",
        prefix=_find_python(),
    )
    ld.add_action(teleop_node)

    # ================================================================
    # 仿真
    # ================================================================

    sim_node = Node(
        package="sim",
        executable="sim_node",
        name="sim_node",
        output="screen",
        prefix=_find_python(),
        parameters=[{
            "enable_camera": False,  # 遥操模式不需要仿真摄像头
        }],
    )
    ld.add_action(sim_node)

    # ================================================================
    # TF
    # ================================================================

    static_tf = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="world_base_tf",
        arguments=["0", "0", "0", "0", "0", "0", "world", "base"],
    )
    ld.add_action(static_tf)

    # ================================================================
    # MoveIt 核心
    # ================================================================

    move_group_node = Node(
        package="moveit_ros_move_group",
        executable="move_group",
        name="move_group",
        output=log_path,
        parameters=[moveit_config.to_dict()],
    )
    ld.add_action(move_group_node)

    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        output=log_path,
        parameters=[moveit_config.robot_description],
    )
    ld.add_action(robot_state_publisher)

    # ================================================================
    # 状态桥接节点（仿真 → /joint_states）
    # ================================================================

    moveit_bridge_node = Node(
        package="sim",
        executable="moveit_bridge_node",
        name="moveit_bridge_node",
        output="screen",
        prefix=_find_python(),
    )
    ld.add_action(moveit_bridge_node)

    # ================================================================
    # 轨迹执行节点（替代 ros2_control trajectory controller）
    # ================================================================

    trac_node = Node(
        package="moveit",
        executable="trac_node.py",
        name="trac_node",
        output="screen",
        prefix=_find_python(),
    )
    ld.add_action(trac_node)

    # ================================================================
    # 规划节点（APPROACH 阶段接收 joint_target，缓慢规划执行）
    # ================================================================

    plan_node = Node(
        package="moveit",
        executable="plan_node.py",
        name="plan_node",
        output=log_path,
        prefix=_find_python(),
        parameters=[{
            "velocity_scaling": LaunchConfiguration("approach_velocity"),
            "delta_velocity_scaling": LaunchConfiguration("delta_velocity"),
            "accel_scaling": 0.1,
        }],
    )
    ld.add_action(plan_node)

    # ================================================================
    # IK 节点（遥操增量模式 mode 1/2 接收 delta_pose_joint → IK → 关节指令）
    # ================================================================

    ik_node = Node(
        package="moveit",
        executable="ik_node.py",
        name="ik_node",
        output=log_path,
        prefix=_find_python(),
    )
    ld.add_action(ik_node)

    scene_objects_node = Node(
        package="moveit",
        executable="scene_objects_node.py",
        name="scene_objects_node",
        output=log_path,
        prefix=_find_python(),
    )
    ld.add_action(scene_objects_node)

    # ================================================================
    # RViz
    # ================================================================

    rviz_config = os.path.join(moveit_share, "config", "moveit.rviz")
    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output=log_path,
        arguments=["-d", rviz_config],
        parameters=[
            moveit_config.robot_description,
            moveit_config.robot_description_semantic,
            moveit_config.planning_pipelines,
            moveit_config.robot_description_kinematics,
        ],
        condition=IfCondition(LaunchConfiguration("rviz")),
    )
    ld.add_action(rviz_node)

    return ld
