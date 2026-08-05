"""moveit_sim.launch.py — MuJoCo 仿真 + MoveIt2 联合启动。

启动流程:
  1. sim_node        — MuJoCo 物理仿真（含关节控制、相机、物体/接触力发布）
  2. move_group      — MoveIt2 规划器核心
  3. robot_state_publisher — 发布 TF 树
  4. moveit_bridge_node — 状态同步: /sim/joint_states → /joint_states
  5. trac_node       — 轨迹执行: FollowJointTrajectory action → /joint_command
  6. plan_node       — 订阅目标位姿 → MoveGroup action 规划+执行
  7. scene_objects_node — 向 MoveIt 发布场景障碍物
  8. arm_init_node   — 双臂初始化（发布预设末端位姿）
  9. f2_gesture_node — F2 手手势控制
  10. RViz           — 可视化（可关闭）

用法:
    ros2 launch sim moveit_sim.launch.py                    # 完整启动
    ros2 launch sim moveit_sim.launch.py rviz:=false       # 无 RViz
    ros2 launch sim moveit_sim.launch.py arm_init_delay:=5.0  # 自定义初始化延时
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
    ld.add_action(arm_init_delay_arg)

    # ================================================================
    # 仿真
    # ================================================================

    sim_node = Node(
        package="sim",
        executable="sim_node",
        name="sim_node",
        output="screen",
        prefix=_find_python(),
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
    # 规划节点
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
    ld.add_action(scene_objects_node)

    # ================================================================
    # 初始化 & 手势
    # ================================================================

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
    ld.add_action(arm_init_delayed)

    f2_gesture_node = Node(
        package="hand",
        executable="f2_gesture_node",
        name="f2_gesture_node",
        output="screen",
        prefix=_find_python(),
    )
    ld.add_action(f2_gesture_node)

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
