#!/usr/bin/env python3
"""向 MoveIt 规划场景添加静态障碍物与允许碰撞矩阵。

在 move_group 启动后，从 YAML 配置文件读取障碍物定义，
一次性添加到规划场景中，使运动规划自动避开这些障碍物；
同时根据 ``allowed_contacts`` 配置发布 PlanningScene（diff），
允许指定 link 与指定障碍物接触（如插线任务中指尖贴桌面）。

配置: ``config/scene_objects.yaml``
"""

from __future__ import annotations

import os

from geometry_msgs.msg import Pose, Point, Quaternion
from moveit_msgs.msg import (AllowedCollisionEntry, AllowedCollisionMatrix,
                             CollisionObject, PlanningScene)
from rclpy.node import Node
from shape_msgs.msg import SolidPrimitive
import yaml


def _find_config() -> str:
    """通过 ament index 定位 scene_objects.yaml。"""
    from ament_index_python.packages import get_package_share_directory
    return os.path.join(
        get_package_share_directory("moveit"), "config", "scene_objects.yaml")


def _make_box(dims: list, pos: list, ori: list, frame_id: str, obj_id: str) -> CollisionObject:
    """构建一个 BOX 碰撞对象。"""
    co = CollisionObject()
    co.id = obj_id
    co.header.frame_id = frame_id
    co.operation = CollisionObject.ADD

    box = SolidPrimitive()
    box.type = SolidPrimitive.BOX
    box.dimensions = [float(d) for d in dims]

    pose = Pose()
    pose.position = Point(x=float(pos[0]), y=float(pos[1]), z=float(pos[2]))
    pose.orientation = Quaternion(
        x=float(ori[0]), y=float(ori[1]), z=float(ori[2]), w=float(ori[3]),
    )

    co.primitives = [box]
    co.primitive_poses = [pose]
    return co


def _build_allowed_collision_matrix(
        allowed_contacts: dict) -> AllowedCollisionMatrix:
    """构建允许碰撞矩阵：allowed_contacts {object_id: [link, ...]}。

    entry 包含所有出现的物体 id 与 link 名；对应 pair 的 enabled=True
    （不检查该 pair 的碰撞），其余 pair 保持检查。
    """
    names: list[str] = []
    for obj_id, links in allowed_contacts.items():
        if obj_id not in names:
            names.append(obj_id)
        for link in links:
            if link not in names:
                names.append(link)

    acm = AllowedCollisionMatrix()
    acm.entry_names = names
    for _ in names:
        row = AllowedCollisionEntry()
        row.enabled = [False] * len(names)
        acm.entry_values.append(row)

    for obj_id, links in allowed_contacts.items():
        oi = names.index(obj_id)
        for link in links:
            li = names.index(link)
            acm.entry_values[oi].enabled[li] = True
            acm.entry_values[li].enabled[oi] = True
    return acm


class SceneSetup(Node):
    """发布静态碰撞对象到 move_group 规划场景。"""

    def __init__(self) -> None:
        super().__init__("scene_setup")

        # 从 YAML 读取配置
        config_path = _find_config()
        self.get_logger().info(f"加载场景配置: {config_path}")
        with open(config_path, "r") as f:
            config = yaml.safe_load(f)

        self._frame_id = config.get("planning_frame", "base")
        self._objects_config = config.get("objects", {})
        self._allowed_contacts = config.get("allowed_contacts", {})

        # 碰撞对象发布器：move_group 订阅 /collision_object 话题
        self._pub = self.create_publisher(CollisionObject, "/collision_object", 10)
        # 允许碰撞矩阵发布器：move_group 订阅 /planning_scene 话题（diff）
        self._scene_pub = self.create_publisher(PlanningScene, "/planning_scene", 10)

        # 启动后延迟，确保 move_group 已就绪
        self._timer = self.create_timer(2.0, self._publish_objects)

    def _publish_objects(self) -> None:
        """读取 YAML 中的对象并发布为碰撞体。"""
        for obj_id, obj_cfg in self._objects_config.items():
            obj_type = obj_cfg.get("type", "box")
            dims = obj_cfg.get("dimensions", [1.0, 1.0, 1.0])
            pos = obj_cfg.get("position", [0.0, 0.0, 0.0])
            ori = obj_cfg.get("orientation", [0.0, 0.0, 0.0, 1.0])

            if obj_type == "box":
                co = _make_box(dims, pos, ori, self._frame_id, obj_id)
            else:
                self.get_logger().warn(f"未知类型 '{obj_type}'，跳过 '{obj_id}'")
                continue

            self._pub.publish(co)
            self.get_logger().info(
                f"障碍物已发布: '{obj_id}' ({obj_type} "
                f"{dims[0]:.2f}×{dims[1]:.2f}×{dims[2]:.2f} m "
                f"@ ({pos[0]:.2f}, {pos[1]:.2f}, {pos[2]:.2f}))"
            )

        # 发布允许碰撞矩阵（允许指尖 link 与 table 接触）
        if self._allowed_contacts:
            acm = _build_allowed_collision_matrix(self._allowed_contacts)
            scene = PlanningScene()
            scene.is_diff = True
            scene.allowed_collision_matrix = acm
            self._scene_pub.publish(scene)
            pairs = sum(len(links) for links in self._allowed_contacts.values())
            self.get_logger().info(
                f"允许碰撞矩阵已发布: {pairs} 对 link↔障碍物 "
                f"(entries: {', '.join(acm.entry_names)})"
            )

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
