#!/usr/bin/env python3
"""
天索遥操作（舵机直读）+ 真实机器人 + MoveIt 联合启动文件
=====================================================
在 teleop_sim_direct.launch.py 基础上，将"控制仿真"改为"控制真实机器"：
主端舵机经 teleop_read_node 直读（代替 zmq_node），遥操作指令经
ctrl_node 桥接到真实机器人控制话题（代替 sim_node），真实机器人状态经
robot_relay_node 聚合成 /joint_states 供 MoveIt 使用（代替 moveit_bridge_node）。

MoveIt 组件保留：teleop_node 的 APPROACH 状态机（先缓慢接近再直控）与
增量模式（ik_node）在真实机器上同样可用。

节点:
    teleop_read_node  — 主端舵机直读 (Dynamixel 2.0) → /master_device/state
    teleop_node       — 遥操作数据 → 仿真控制话题 + 手势指令（含状态机）
    ctrl_node         — /joint_command/* → 真实机器人 6 路控制话题
    robot_relay_node  — 真实机器人状态 → /joint_states
    f2_gesture_node   — 手势指令 → F2 手 /joint_command/{left,right}_hand
    move_group        — MoveIt2 规划器核心
    robot_state_publisher — 发布 TF 树
    trac_node         — 轨迹执行: FollowJointTrajectory → /joint_command
    plan_node         — 订阅 joint_target → MoveGroup action 规划+执行
    ik_node           — 增量模式: delta_pose_joint → IK → 关节指令
    scene_objects_node    — 向 MoveIt 发布场景障碍物
    rviz2             — 可视化（可选）

用法:
    ros2 launch tiansuo teleop_real_direct.launch.py              # 默认无 RViz
    ros2 launch tiansuo teleop_real_direct.launch.py rviz:=true   # 开启 RViz
    ros2 launch tiansuo teleop_real_direct.launch.py approach_velocity:=0.05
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
    # 遥操作链路（主端舵机直读）
    # ================================================================

    teleop_read_node = Node(
        package="tiansuo",
        executable="teleop_read_node",
        name="zmq_receiver",
        output="screen",
        prefix=_find_python(),
    )
    ld.add_action(teleop_read_node)

    teleop_node = Node(
        package="tiansuo",
        executable="teleop_node",
        name="teleop_node",
        output="screen",
        prefix=_find_python(),
    )
    ld.add_action(teleop_node)

    # ================================================================
    # 真实机器人控制桥接（/joint_command/* → 机器 6 路控制话题）
    # ================================================================

    ctrl_node = Node(
        package="tianyi",
        executable="ctrl_node",
        name="ctrl_node",
        output="screen",
        prefix=_find_python(),
    )
    ld.add_action(ctrl_node)

    # 真实机器人状态 → /joint_states（供 MoveIt / RViz 使用）
    robot_relay_node = Node(
        package="tianyi",
        executable="robot_relay_node",
        name="robot_relay_node",
        output="screen",
        prefix=_find_python(),
    )
    ld.add_action(robot_relay_node)

    # F2 手势 → 手部关节指令（→ ctrl_node → /inspire_hand/ctrl/*）
    f2_gesture_node = Node(
        package="hand",
        executable="f2_gesture_node",
        name="f2_gesture_node",
        output="screen",
        prefix=_find_python(),
    )
    #ld.add_action(f2_gesture_node)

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
