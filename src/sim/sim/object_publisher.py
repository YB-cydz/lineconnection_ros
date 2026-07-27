#!/usr/bin/env python3
"""
场景物体位姿发布器（由 SimNode 持有）
======================================
读取 MuJoCo data 中的物体 body/site 位姿，发布到 /sim/object_poses，
供 RL 环境订阅作为观测的一部分。

发布的话题:
    /sim/object_poses  (msgs/SceneObjects)
"""

import mujoco
import numpy as np

from msgs.msg import SceneObjects


class ObjectPublisher:
    """定时读取 MuJoCo 物体位姿并发布。"""

    def __init__(self, model, data, node):
        self._model = model
        self._data = data
        self._node = node

        # 参数
        node.declare_parameter("object_pose_rate", 50)
        rate = node.get_parameter("object_pose_rate").value

        # — 需要读取的 body 名称 —
        self._body_names: list[str] = []
        # 充电头 body
        for i in range(8):
            self._body_names.append(f"charger_{i:02d}")
        # 线缆 body
        for i in range(8):
            self._body_names.append(f"cable_{i:02d}")

        # — 需要读取的 site 名称 —
        self._site_names: list[str] = []
        for i in range(8):
            for prefix in ("port_center", "charger_deep", "charger_face",
                           "male_tip", "male_base"):
                self._site_names.append(f"{prefix}_{i:02d}")

        # — 预缓存 body/site ID —
        self._body_ids: dict[str, int] = {}
        for name in self._body_names:
            bid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, name)
            if bid >= 0:
                self._body_ids[name] = bid
            else:
                node.get_logger().warn(f"ObjectPublisher: 找不到 body '{name}'")

        self._site_ids: dict[str, int] = {}
        for name in self._site_names:
            sid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE, name)
            if sid >= 0:
                self._site_ids[name] = sid
            else:
                node.get_logger().warn(f"ObjectPublisher: 找不到 site '{name}'")

        # — 预缓存身体关节 body ID（用于 TCP 位姿）—
        self._tcp_body_names = ["wrist_roll_r_link", "wrist_roll_l_link"]
        self._tcp_body_ids: dict[str, int] = {}
        for name in self._tcp_body_names:
            bid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, name)
            if bid >= 0:
                self._tcp_body_ids[name] = bid
            else:
                node.get_logger().warn(f"ObjectPublisher: 找不到 TCP body '{name}'")

        # — 发布者 —
        self._pub = node.create_publisher(SceneObjects, "/sim/object_poses", 10)
        self._timer = node.create_timer(1.0 / rate, self._publish)

        node.get_logger().info(
            f"ObjectPublisher: {len(self._body_ids)} body + "
            f"{len(self._site_ids)} site + "
            f"{len(self._tcp_body_ids)} TCP @ {rate} Hz"
        )

    def _publish(self):
        """定时回调：读取所有位姿并发布。"""
        msg = SceneObjects()
        names: list[str] = []
        positions: list[float] = []
        orientations: list[float] = []

        # — body 位姿 —
        for name, bid in self._body_ids.items():
            names.append(name)
            xpos = self._data.xpos[bid]
            xquat = self._data.xquat[bid]
            positions.extend([float(xpos[0]), float(xpos[1]), float(xpos[2])])
            orientations.extend([float(xquat[0]), float(xquat[1]),
                                 float(xquat[2]), float(xquat[3])])

        # — site 位姿 —
        for name, sid in self._site_ids.items():
            names.append(name)
            xpos = self._data.site_xpos[sid]
            # site 没有 xquat，使用 site_xmat 转为四元数
            xmat = self._data.site_xmat[sid].reshape(3, 3)
            xquat = np.empty(4)
            mujoco.mju_mat2Quat(xquat, xmat.flatten())
            positions.extend([float(xpos[0]), float(xpos[1]), float(xpos[2])])
            orientations.extend([float(xquat[0]), float(xquat[1]),
                                 float(xquat[2]), float(xquat[3])])

        # — TCP body 位姿（右腕、左腕）—
        for name, bid in self._tcp_body_ids.items():
            names.append(name)
            xpos = self._data.xpos[bid]
            xquat = self._data.xquat[bid]
            positions.extend([float(xpos[0]), float(xpos[1]), float(xpos[2])])
            orientations.extend([float(xquat[0]), float(xquat[1]),
                                 float(xquat[2]), float(xquat[3])])

        msg.names = names
        msg.positions = positions
        msg.orientations = orientations
        self._pub.publish(msg)
