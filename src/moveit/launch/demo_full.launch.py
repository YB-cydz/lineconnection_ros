"""demo_full.launch.py — 在 demo 基础上加入 joint_state_publisher，发布默认关节状态，
使 robot_state_publisher 能发布完整 TF 树，RobotModel 显示恢复正常。"""

from launch import LaunchDescription
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder
from moveit_configs_utils.launches import generate_demo_launch


def generate_launch_description():
    moveit_config = (
        MoveItConfigsBuilder("tianyi2.0_complete", package_name="moveit")
        .to_moveit_configs()
    )

    ld = generate_demo_launch(moveit_config)

    # 发布所有非固定关节的默认零位状态到 /joint_states，补全 TF 树
    joint_state_publisher = Node(
        package="joint_state_publisher",
        executable="joint_state_publisher",
        name="joint_state_publisher",
        parameters=[moveit_config.robot_description],
    )

    ld.add_action(joint_state_publisher)
    return ld
