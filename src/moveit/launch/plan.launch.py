"""plan_test.launch.py — 纯 MoveIt 规划测试（无 MuJoCo，无 ros2_control）。

仅启动 move_group + RViz + TF，不依赖任何执行基础设施。
用于在 RViz 中测试规划结果，不执行到实体/仿真机器人。

用法:
    ros2 launch moveit plan_test.launch.py
"""

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder
from moveit_configs_utils.launches import generate_demo_launch
from ament_index_python.packages import get_package_share_directory
import os

log_path = "log" # "screen" or "log"

def generate_launch_description():
    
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
    
    # ld = generate_demo_launch(moveit_config)        
    ld = LaunchDescription()

    # 静态TF补充
    static_tf = Node(
            package="tf2_ros",
            executable="static_transform_publisher",
            name="world_base_tf",
            arguments=["0", "0", "0", "0", "0", "0", "world", "base"],
        )
    
    ld.add_action(static_tf)

    # move_group: MoveIt 核心节点  加上这个后才能用plan
    move_group_node = Node(
        package="moveit_ros_move_group",
        executable="move_group",
        output=log_path,
        parameters=[moveit_config.to_dict()],
    )
    ld.add_action(move_group_node)

    # robot_state_publisher: 发布 TF 树
    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        output=log_path,
        parameters=[moveit_config.robot_description],
    )
    ld.add_action(robot_state_publisher)

    # ros2_control: 模拟硬件
    ros2_controllers_path = os.path.join(moveit_share, "config", "ros2_controllers.yaml")
    ros2_control_node = Node(
        package="controller_manager",
        executable="ros2_control_node",
        parameters=[moveit_config.robot_description, ros2_controllers_path],
        remappings=[("/controller_manager/robot_description", "/robot_description")],
        output=log_path,
    )
    ld.add_action(ros2_control_node)
    # 控制器启动器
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

    ld.add_action(joint_state_broadcaster_spawner)
    ld.add_action(left_arm_controller_spawner)
    ld.add_action(right_arm_controller_spawner)

    scene_objects_node = Node(
        package="moveit",
        executable="scene_objects_node.py",
        name="scene_objects_node",
        output=log_path,
    )
    ld.add_action(scene_objects_node)

    # RViz: 可视化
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
    )
    ld.add_action(rviz_node)

    # plan_node: 订阅目标位姿，转化为 MoveGroup action 并发送
    plan_node = Node(
        package="moveit",
        executable="plan_node.py",
        name="plan_node",
        output=log_path,
        # parameters=[moveit_config.to_dict()],
    )
    ld.add_action(plan_node)
    
    return ld
