"""在moveit官方demo的基础上，发布一个；world->base的静态TF，rviz里就不会报错了"""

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

    static_tf = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="world_base_tf",
        arguments=["0", "0", "0", "0", "0", "0", "world", "base"],
    )

    ld.add_action(static_tf)
    return ld
