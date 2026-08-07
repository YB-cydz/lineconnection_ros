#!/usr/bin/env python3
"""向 MoveIt 规划场景添加静态障碍物与允许碰撞矩阵。

在 move_group 启动后，从 YAML 配置文件读取障碍物定义，
一次性添加到规划场景中，使运动规划自动避开这些障碍物；
同时根据 ``allowed_contacts`` 配置发布 PlanningScene（diff），
允许指定 link 与指定障碍物接触（如插线任务中指尖贴桌面）。

配置: ``config/scene_objects.yaml``
"""

from __future__ import annotations

import copy
import os

from geometry_msgs.msg import Pose, Point, Quaternion
from moveit_msgs.msg import (AllowedCollisionEntry, AllowedCollisionMatrix,
                             CollisionObject, PlanningScene)
from moveit_msgs.msg import PlanningSceneComponents
from moveit_msgs.srv import GetPlanningScene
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


def _merge_allowed_contacts(
        base: AllowedCollisionMatrix,
        allowed_contacts: dict) -> AllowedCollisionMatrix:
    """在 base ACM 上合并 allowed_contacts {object_id: [link, ...]}。

    在 move_group 当前完整 ACM（含 SRDF 默认条目）基础上，把允许接触的
    object↔link pair 设为 enabled=True。缺失的 entry（物体 id / link 名）
    以全 False 行补入，保证发布后 ACM 完整——绝不能只发一个包含少量
    entry 的 diff：实测 Humble 下该 diff 会整体替换 move_group 的 ACM，
    导致 SRDF 的 900+ 条默认条目（手内部 Adjacent 对、base↔手指等）
    全部失效，遥操 start state 碰撞误报（-26）。
    """
    names = list(base.entry_names)
    rows = [list(row.enabled) for row in base.entry_values]

    # 补齐缺失 entry（全 False = 保持检查）
    needed: list[str] = []
    for obj_id, links in allowed_contacts.items():
        if obj_id not in names:
            needed.append(obj_id)
        for link in links:
            if link not in names:
                needed.append(link)
    for name in needed:
        names.append(name)
        for r in rows:
            r.append(False)
        rows.append([False] * len(names))

    # 设置允许接触对（对称）
    for obj_id, links in allowed_contacts.items():
        oi = names.index(obj_id)
        for link in links:
            li = names.index(link)
            rows[oi][li] = True
            rows[li][oi] = True

    acm = AllowedCollisionMatrix()
    acm.entry_names = names
    for r in rows:
        row = AllowedCollisionEntry()
        row.enabled = r
        acm.entry_values.append(row)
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
        # ACM 查询客户端：发布前取 move_group 当前完整 ACM（含 SRDF 条目）
        self._scene_cli = self.create_client(GetPlanningScene, "/get_planning_scene")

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
            # 查询流程内部管理 timer：发出查询后 cancel，
            # 失败路径（服务未就绪 / 查询失败）reset 重试——不能在这里
            # 无条件 cancel，否则会把刚 reset 的重试定时器立刻取消
            self._request_full_acm()
            return

        # 无 allowed_contacts 配置：定时器任务完成
        self._timer.cancel()

    def _request_full_acm(self) -> None:
        """异步查询 move_group 当前完整 ACM（含 SRDF 条目），查询完成后合并发布。

        不用嵌套 spin_once（timer 回调内会超时），用 add_done_callback
        异步处理；wait_for_service 保证 move_group 就绪后消息不丢失。
        """
        if not self._scene_cli.wait_for_service(timeout_sec=1.0):
            self.get_logger().warn("move_group /get_planning_scene 服务未就绪，2s 后重试")
            self._timer.reset()
            return
        # 查询已发出：关闭周期定时器，由回调收尾（失败分支 reset 重试）
        self._timer.cancel()
        req = GetPlanningScene.Request()
        req.components.components = PlanningSceneComponents.ALLOWED_COLLISION_MATRIX
        fut = self._scene_cli.call_async(req)
        fut.add_done_callback(self._on_acm_fetched)

    def _on_acm_fetched(self, fut) -> None:
        """查询完成：合并 allowed_contacts 并发布完整 ACM。"""
        if fut.result() is None:
            self.get_logger().error(
                "获取 move_group 完整 ACM 失败，2s 后重试")
            self._timer.reset()
            return
        acm = copy.deepcopy(fut.result().scene.allowed_collision_matrix)
        self.get_logger().info(
            f"已获取 move_group 当前 ACM（{len(acm.entry_names)} 个 entry）")
        acm = _merge_allowed_contacts(acm, self._allowed_contacts)
        scene = PlanningScene()
        scene.is_diff = True
        scene.allowed_collision_matrix = acm
        self._scene_pub.publish(scene)
        pairs = sum(len(links) for links in self._allowed_contacts.values())
        self.get_logger().info(
            f"允许碰撞矩阵已发布: {pairs} 对 link↔障碍物，"
            f"ACM 共 {len(acm.entry_names)} 个 entry "
            f"(新增: {', '.join(acm.entry_names[-len(self._allowed_contacts):])})"
        )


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
