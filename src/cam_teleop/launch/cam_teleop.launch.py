#!/usr/bin/env python3
"""
深度相机遥操作 + 仿真 + MoveIt 联合启动
====================================
Orbbec Gemini335 深度相机 + MediaPipe 人体姿态 → 双臂末端差值 → ik_node
逆解 → MuJoCo 仿真完整链路：

    orbbec_node     — 相机采集（软件 D2C 对齐，RGB + 深度窗口）
    arm_track_node  — mediapipe 人体姿态 → 目标位姿 → 差值 → delta_pose_joint
                      （三图并排窗口：RGB | 深度伪彩 | RGB+深度+关键点）
    ik_node         — 差值 + 锚点 → /compute_ik 逆解 → FK 校验 → 插值关节指令
    sim_node        — MuJoCo 仿真（默认开仿真窗口）
    move_group / robot_state_publisher / moveit_bridge_node / trac_node /
    plan_node / scene_objects_node — MoveIt 规划与轨迹执行链路
    arm_init_node   — 启动延时后先摆双臂预设位姿（等待 move_group 就绪）
    rviz2           — 可视化（可选）

用法:
    ros2 launch cam_teleop cam_teleop.launch.py              # 完整启动
    ros2 launch cam_teleop cam_teleop.launch.py rviz:=false  # 无 RViz
    ros2 launch cam_teleop cam_teleop.launch.py display:=false   # 无相机/可视化窗口
"""

import os
import sys

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, TimerAction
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
        "rviz", default_value="true",
        description="是否启动 RViz2 可视化")

    display_arg = DeclareLaunchArgument(
        "display", default_value="true",
        description="是否开启相机 RGB/深度可视化窗口")

    arm_init_delay_arg = DeclareLaunchArgument(
        "arm_init_delay", default_value="5.0",
        description="手臂初始化节点启动延时（秒），等待 move_group / bridge 就绪")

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
    ld.add_action(display_arg)
    ld.add_action(arm_init_delay_arg)

    # ================================================================
    # 仿真（MuJoCo，默认开仿真窗口）
    # ================================================================

    sim_node = Node(
        package="sim",
        executable="sim_node",
        name="sim_node",
        output="screen",
        prefix=_find_python(),
        parameters=[{
            "gui": True,           # MuJoCo 仿真可视化窗口
            "enable_camera": False,  # 遥操用真实相机，关仿真头部相机渲染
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
    # 规划节点 + 场景障碍物 + 手臂初始化
    # ================================================================

    plan_node = Node(
        package="moveit",
        executable="plan_node.py",
        name="plan_node",
        output=log_path,
        prefix=_find_python(),
    )
    ld.add_action(plan_node)

    scene_objects_node = Node(
        package="moveit",
        executable="scene_objects_node.py",
        name="scene_objects_node",
        output=log_path,
        prefix=_find_python(),
    )
    # ld.add_action(scene_objects_node)

    arm_init_node = Node(
        package="moveit",
        executable="arm_init_node.py",
        name="arm_init_node",
        output="screen",
        prefix=_find_python(),
    )
    arm_init_delayed = TimerAction(
        period=LaunchConfiguration("arm_init_delay"),
        actions=[arm_init_node],
    )
    # ld.add_action(arm_init_delayed)

    # ================================================================
    # 逆解节点（现有增量模式，接收差值 → IK → 插值关节指令）
    # ================================================================

    ik_node = Node(
        package="moveit",
        executable="ik_node.py",
        name="ik_node",
        output=log_path,
        prefix=_find_python(),
    )
    ld.add_action(ik_node)

    # ================================================================
    # 深度相机遥操作链路
    # ================================================================

    orbbec_node = Node(
        package="cam_teleop",
        executable="orbbec_node",
        name="orbbec_node",
        output="screen",
        prefix=_find_python(),
        parameters=[{
            "display": LaunchConfiguration("display"),
        }],
    )
    ld.add_action(orbbec_node)

    arm_track_node = Node(
        package="cam_teleop",
        executable="arm_track_node",
        name="arm_track_node",
        output="screen",
        prefix=_find_python(),
        parameters=[{
            "display": LaunchConfiguration("display"),
        }],
    )
    ld.add_action(arm_track_node)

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
