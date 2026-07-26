#!/usr/bin/env python3
"""向 MoveIt 规划场景添加静态障碍物。

在 move_group 启动后，将桌子等固定障碍物一次性添加到规划场景中，
使运动规划自动避开这些障碍物。
"""

from __future__ import annotations

from geometry_msgs.msg import Pose
from moveit_msgs.msg import CollisionObject
from rclpy.node import Node
from shape_msgs.msg import SolidPrimitive


class SceneSetup(Node):
    """发布静态碰撞对象到 move_group 规划场景。"""

    def __init__(self) -> None:
        super().__init__("scene_setup")

        # 声明参数，方便后续调整桌子尺寸/位置
        self.declare_parameter("planning_frame", "base")
        self.declare_parameter("table_x", 0.8)
        self.declare_parameter("table_y", 1.2)
        self.declare_parameter("table_z", 0.75)
        self.declare_parameter("table_pos_x", 0.8)
        self.declare_parameter("table_pos_y", 0.0)
        self.declare_parameter("table_pos_z", 0.375)  # 底边在地面 z=0

        # 碰撞对象发布器：move_group 订阅 /collision_object 话题
        self._pub = self.create_publisher(CollisionObject, "/collision_object", 10)

        # 启动后短暂延迟，确保 move_group 已完成初始化再发布
        self._timer = self.create_timer(2.0, self._add_table)

    def _add_table(self) -> None:
        """将桌子作为 BOX 碰撞体添加到规划场景中。

        桌子尺寸 1.2m(x) × 0.8m(y) × 0.75m(z)，视为实心立方体，
        底边落在 z=0 地面上，顶面高度 0.75m。
        """
        table_x = float(self.get_parameter("table_x").value)
        table_y = float(self.get_parameter("table_y").value)
        table_z = float(self.get_parameter("table_z").value)
        pos_x = float(self.get_parameter("table_pos_x").value)
        pos_y = float(self.get_parameter("table_pos_y").value)
        pos_z = float(self.get_parameter("table_pos_z").value)

        co = CollisionObject()
        co.id = "table"
        co.header.frame_id = self.get_parameter("planning_frame").value
        co.operation = CollisionObject.ADD

        box = SolidPrimitive()
        box.type = SolidPrimitive.BOX
        box.dimensions = [table_x, table_y, table_z]

        pose = Pose()
        pose.position.x = pos_x
        pose.position.y = pos_y
        pose.position.z = pos_z
        pose.orientation.w = 1.0  # 单位四元数，无旋转

        co.primitives = [box]
        co.primitive_poses = [pose]

        self._pub.publish(co)
        self.get_logger().info(
            f"桌子障碍物已发布: {table_x:.2f}×{table_y:.2f}×{table_z:.2f} m "
            f"@ ({pos_x:.2f}, {pos_y:.2f}, {pos_z:.2f}) "
            f"坐标系 '{co.header.frame_id}'"
        )

        # 只发布一次，取消定时器
        self._timer.cancel()


def main(args=None) -> None:
    import rclpy
    rclpy.init(args=args)
    node = SceneSetup()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
