#!/usr/bin/env python3
"""天一二号双臂机器人 MoveIt + MuJoCo 联合启动文件。

同时启动 MuJoCo 物理仿真和 MoveIt2 规划器，通过桥接节点实现:
    MoveIt 规划 -> 轨迹执行器 -> MuJoCo 执行 -> 关节状态反馈 -> MoveIt

启动的节点:
    * sim_node            — MuJoCo 物理引擎（加载场景 + 机器人）
    * move_group          — MoveIt2 规划器（仅规划，不通过 ros2_control 执行）
    * robot_state_publisher — 从 /joint_states 发布 TF
    * planning_node       — 话题驱动规划器
    * joint_state_relay   — msgs/JointState -> sensor_msgs/JointState 桥接
    * trajectory_executor — 轨迹插值 -> /joint_command 桥接
    * rviz2               — 可视化（可选）

不启动（与 moveit_demo.launch.py 的区别）:
    * ros2_control_node   — MuJoCo 替代 mock 硬件
    * controller_manager spawners — 不需要 joint_trajectory_controller

用法:
    ros2 launch planner moveit_sim.launch.py
    ros2 launch planner moveit_sim.launch.py rviz:=false gui:=false
"""

import os
import sys

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def _find_python():
    """返回当前 Python 解释器路径（用于 sim_node 的前缀修正）。"""
    conda_prefix = os.environ.get("CONDA_PREFIX", "")
    if conda_prefix:
        python = os.path.join(conda_prefix, "bin", "python3")
        if os.path.isfile(python):
            return python
    return sys.executable


def generate_launch_description():
    # ── 路径 ──────────────────────────────────────────────────────────
    moveit_share = get_package_share_directory("moveit")
    ws_root = os.path.join(
        get_package_share_directory("sim"), "..", "..", "..", ".."
    )
    default_model = os.path.abspath(
        os.path.join(ws_root, "robot_model", "scene_with_robot.xml")
    )

    # ── MoveIt 配置 ───────────────────────────────────────────────────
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

    # ── 启动参数 ──────────────────────────────────────────────────────
    rviz_arg = DeclareLaunchArgument(
        "rviz", default_value="true", description="启动 RViz"
    )
    gui_arg = DeclareLaunchArgument(
        "gui", default_value="true", description="启用 MuJoCo 图形界面"
    )
    model_path_arg = DeclareLaunchArgument(
        "model_path", default_value=default_model,
        description="MJCF 模型文件路径",
    )
    physics_rate_arg = DeclareLaunchArgument(
        "physics_rate", default_value="500",
        description="MuJoCo 物理仿真频率 Hz",
    )
    execution_rate_arg = DeclareLaunchArgument(
        "execution_rate", default_value="50.0",
        description="轨迹执行控制频率 Hz",
    )

    # ── 1. MuJoCo 仿真引擎 ───────────────────────────────────────────
    # 将 /joint_states 重映射到 /sim/joint_states，避免与
    # sensor_msgs/JointState 类型冲突。
    sim_node = Node(
        package="sim",
        executable="sim_node",
        name="sim_node",
        output="screen",
        prefix=_find_python(),
        parameters=[{
            "model_path": LaunchConfiguration("model_path"),
            "physics_rate": LaunchConfiguration("physics_rate"),
            "camera_name": "head_rgbd",
            "camera_width": 640,
            "camera_height": 480,
            "depth_near": 0.2,
            "depth_far": 3.0,
            "publish_rate": 30,
            "joint_state_rate": 50,
            "gui": LaunchConfiguration("gui"),
            "display": False,
        }],
    )

    # ── 2. move_group 规划器 ─────────────────────────────────────────
    move_group_node = Node(
        package="moveit_ros_move_group",
        executable="move_group",
        output="screen",
        parameters=[moveit_config.to_dict()],
        arguments=["--ros-args", "--log-level", "info"],
    )

    # ── 3. robot_state_publisher（TF 发布） ──────────────────────────
    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        output="both",
        parameters=[moveit_config.robot_description],
    )

    # ── 4. 静态 world -> base 变换 ──────────────────────────────────
    static_tf = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="world_base_tf",
        arguments=["0", "0", "0", "0", "0", "0", "world", "base"],
    )

    # ── 5. 关节状态中继 ─────────────────────────────────────────────
    joint_state_relay = Node(
        package="planner",
        executable="joint_state_relay",
        name="joint_state_relay",
        output="screen",
        parameters=[{
            "input_topic": "/sim/joint_states",
            "output_topic": "/joint_states",
            "publish_rate": 50.0,
        }],
    )

    # ── 6. 轨迹执行器 ───────────────────────────────────────────────
    trajectory_executor = Node(
        package="planner",
        executable="trajectory_executor",
        name="trajectory_executor",
        output="screen",
        parameters=[{
            "left_trajectory_topic": "/moveit/left_arm/planned_trajectory",
            "right_trajectory_topic": "/moveit/right_arm/planned_trajectory",
            "joint_state_topic": "/sim/joint_states",
            "command_topic": "/joint_command",
            "execution_rate": LaunchConfiguration("execution_rate"),
        }],
    )

    # ── 7. 场景障碍物（桌子等） ───────────────────────────────────────
    scene_setup = Node(
        package="moveit",
        executable="scene_setup",
        name="scene_setup",
        output="screen",
    )

    # ── 8. 话题驱动规划器 ───────────────────────────────────────────
    planning_node = Node(
        package="moveit",
        executable="planning_node",
        name="moveit_planner",
        output="screen",
        parameters=[{"plan_only": True}],
    )

    # ── 9. 手臂位姿初始化 ───────────────────────────────────────────
    planner_share = get_package_share_directory("planner")
    arm_init_node = Node(
        package="planner",
        executable="arm_init_node",
        name="arm_init",
        output="screen",
    )

    # ── 10. RViz ──────────────────────────────────────────────────────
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

    return LaunchDescription([
        # args
        rviz_arg, gui_arg, model_path_arg, physics_rate_arg, execution_rate_arg,
        # nodes
        sim_node,
        move_group_node,
        robot_state_publisher,
        static_tf,
        joint_state_relay,
        trajectory_executor,
        scene_setup,
        planning_node,
        arm_init_node,
        rviz_node,
    ])
