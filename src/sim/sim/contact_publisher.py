#!/usr/bin/env python3
"""
接触力发布器（由 SimNode 持有）
==============================
遍历 MuJoCo contact 数组，识别手部与桌面/线缆/充电头的接触，
提取力幅值后发布到 /sim/contacts，供 RL 做抓取判定和碰撞惩罚。

发布的话题:
    /sim/contacts  (msgs/ContactForces)
"""

import mujoco
import numpy as np

from msgs.msg import ContactForces


# ── 手部相关的 body 名称片段 ─────────────────────────────
_HAND_KEYWORDS = [
    "thumb_", "index_", "middle_", "ring_", "little_",
    "wrist_roll",
]

# ── 桌面相关的 body 名称 ─────────────────────────────────
_TABLE_BODIES = {"table"}

# ── 线缆相关的 body 名称片段 ──────────────────────────────
_CABLE_KEYWORDS = ["cable_", "seg_"]

# ── 充电头相关的 body 名称片段 ─────────────────────────────
_CHARGER_KEYWORDS = ["charger_"]


def _body_has_keyword(body_name: str, keywords: tuple[str, ...]) -> bool:
    """检查 body 名称是否包含任意关键词。"""
    if body_name is None:
        return False
    for kw in keywords:
        if kw in body_name:
            return True
    return False


class ContactPublisher:
    """定时读取 MuJoCo contact 数据并发布分类接触力。"""

    def __init__(self, model, data, node):
        self._model = model
        self._data = data
        self._node = node

        node.declare_parameter("contact_rate", 50)
        rate = node.get_parameter("contact_rate").value

        # — 预缓存 body ID → 名称—
        self._body_names: dict[int, str] = {}
        for bid in range(model.nbody):
            name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_BODY, bid)
            self._body_names[bid] = name if name else ""

        # — 预缓存 geom ID → 所属 body ID —
        self._geom_body_ids: list[int] = [-1] * model.ngeom
        for gid in range(model.ngeom):
            self._geom_body_ids[gid] = model.geom_bodyid[gid]

        # 发布
        self._pub = node.create_publisher(ContactForces, "/sim/contacts", 10)
        self._timer = node.create_timer(1.0 / rate, self._publish)

        node.get_logger().info(f"ContactPublisher @ {rate} Hz")

    def _publish(self):
        """定时回调：分析接触并发布。"""
        msg = ContactForces()
        msg.hand_table_force = 0.0
        msg.hand_cable_force = 0.0
        msg.hand_charger_force = 0.0
        msg.max_contact_force = 0.0

        for i in range(self._data.ncon):
            contact = self._data.contact[i]
            g1 = contact.geom1
            g2 = contact.geom2

            # 获取接触力 (3D 接触力向量)
            force_raw = np.zeros(6)
            mujoco.mj_contactForce(self._model, self._data, i, force_raw)
            force_mag = float(np.linalg.norm(force_raw[:3]))

            if force_mag > msg.max_contact_force:
                msg.max_contact_force = force_mag

            # 确定双端 geom 所属的 body
            b1 = self._geom_body_ids[g1] if g1 < len(self._geom_body_ids) else -1
            b2 = self._geom_body_ids[g2] if g2 < len(self._geom_body_ids) else -1

            name1 = self._body_names.get(b1, "")
            name2 = self._body_names.get(b2, "")

            # 判断接触类型
            is_hand1 = _body_has_keyword(name1, tuple(_HAND_KEYWORDS))
            is_hand2 = _body_has_keyword(name2, tuple(_HAND_KEYWORDS))
            is_table1 = name1 in _TABLE_BODIES
            is_table2 = name2 in _TABLE_BODIES
            is_cable1 = _body_has_keyword(name1, tuple(_CABLE_KEYWORDS))
            is_cable2 = _body_has_keyword(name2, tuple(_CABLE_KEYWORDS))
            is_charger1 = _body_has_keyword(name1, tuple(_CHARGER_KEYWORDS))
            is_charger2 = _body_has_keyword(name2, tuple(_CHARGER_KEYWORDS))

            # 手 vs 桌面（碰撞惩罚用）
            if (is_hand1 and is_table2) or (is_hand2 and is_table1):
                if force_mag > msg.hand_table_force:
                    msg.hand_table_force = force_mag

            # 手 vs 线缆（抓取判定用）
            if (is_hand1 and is_cable2) or (is_hand2 and is_cable1):
                if force_mag > msg.hand_cable_force:
                    msg.hand_cable_force = force_mag

            # 手 vs 充电头
            if (is_hand1 and is_charger2) or (is_hand2 and is_charger1):
                if force_mag > msg.hand_charger_force:
                    msg.hand_charger_force = force_mag

        self._pub.publish(msg)
