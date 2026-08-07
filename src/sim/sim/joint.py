#!/usr/bin/env python3
"""
关节控制器（由 SimNode 持有的普通类，不再是独立 ROS 2 节点）
============================================================

将指令和状态拆分为 5 个独立话题，各组件可独立控制/监听。

指令（→ MuJoCo data.qpos）:
    /joint_command/body        (BodyJoints)
    /joint_command/left_arm    (ArmJoints)
    /joint_command/right_arm   (ArmJoints)
    /joint_command/left_hand   (HandJoints)
    /joint_command/right_hand  (HandJoints)

状态（← MuJoCo data.qpos）:
    /sim/joint_states/body        (BodyJoints)
    /sim/joint_states/left_arm    (ArmJoints)
    /sim/joint_states/right_arm   (ArmJoints)
    /sim/joint_states/left_hand   (HandJoints)
    /sim/joint_states/right_hand  (HandJoints)
"""

import time

import numpy as np
import mujoco

from msgs.msg import BodyJoints, ArmJoints, HandJoints


# ============================================================
# 消息字段 → 实际关节名称映射
# ============================================================

BODY_MSG_FIELDS = [
    ("first_leg_pitch",   "first_leg_pitch_joint"),
    ("second_leg_pitch",  "second_leg_pitch_joint"),
    ("waist_pitch",       "waist_pitch_joint"),
    ("waist_yaw",         "waist_yaw_joint"),
    ("head_yaw",          "head_yaw_joint"),
    ("head_pitch",        "head_pitch_joint"),
    ("head_roll",         "head_roll_joint"),
]

ARM_MSG_FIELDS = [
    ("shoulder_pitch", "shoulder_pitch_{side}_joint"),
    ("shoulder_roll",  "shoulder_roll_{side}_joint"),
    ("shoulder_yaw",   "shoulder_yaw_{side}_joint"),
    ("elbow_pitch",    "elbow_pitch_{side}_joint"),
    ("elbow_yaw",      "elbow_yaw_{side}_joint"),
    ("wrist_pitch",    "wrist_pitch_{side}_joint"),
    ("wrist_roll",     "wrist_roll_{side}_joint"),
]

HAND_MSG_FIELDS = [
    ("thumb_1",  "{side}_thumb_1_joint"),
    ("thumb_2",  "{side}_thumb_2_joint"),
    ("thumb_3",  "{side}_thumb_3_joint"),
    ("thumb_4",  "{side}_thumb_4_joint"),
    ("index_1",  "{side}_index_1_joint"),
    ("index_2",  "{side}_index_2_joint"),
    ("middle_1", "{side}_middle_1_joint"),
    ("middle_2", "{side}_middle_2_joint"),
    ("ring_1",   "{side}_ring_1_joint"),
    ("ring_2",   "{side}_ring_2_joint"),
    ("little_1", "{side}_little_1_joint"),
    ("little_2", "{side}_little_2_joint"),
]

# body 写入跳过阈值 (rad)：目标与上一帧目标差小于该值视为"保持"，跳过瞬移。
# 遥操节点仅控制 body 中的腰 yaw，其余 6 轴填 0 占位；若每帧全写，被反作用力
# 推离 0 的 head/legs 会被高频瞬移拉回 0，冲击经刚体耦合传导致双臂漂移。
BODY_WRITE_EPS = 0.005


class JointController:
    """订阅 5 路指令 → 写入 MuJoCo qpos；读取 qpos → 发布 5 路状态。"""

    def __init__(self, model, data, node):
        self._model = model
        self._data  = data
        self._node  = node

        # 关节映射 (name → (qpos_addr, dof_addr, lo, hi))
        self._joint_info: dict[str, tuple[int, int, float, float]] = {}
        self._build_joint_map()

        # body 上一帧目标（变化检测，跳过占位 0 轴的重复瞬移）
        self._last_body_target: list[float] | None = None

        # 参数（已由 SimNode 统一从 YAML 声明，此处直接读取）
        state_rate = node.get_parameter("joint_state_rate").value

        # ── 指令订阅 (5 路) ──
        self._sub_body = node.create_subscription(
            BodyJoints, "/joint_command/body",
            self._write_body, 10)
        self._sub_left_arm = node.create_subscription(
            ArmJoints, "/joint_command/left_arm",
            lambda m: self._write_arm(m, "l"), 10)
        self._sub_right_arm = node.create_subscription(
            ArmJoints, "/joint_command/right_arm",
            lambda m: self._write_arm(m, "r"), 10)
        self._sub_left_hand = node.create_subscription(
            HandJoints, "/joint_command/left_hand",
            lambda m: self._write_hand(m, "left"), 10)
        self._sub_right_hand = node.create_subscription(
            HandJoints, "/joint_command/right_hand",
            lambda m: self._write_hand(m, "right"), 10)

        # ── 状态发布 (5 路) ──
        self._pub_body = node.create_publisher(
            BodyJoints, "/sim/joint_states/body", 10)
        self._pub_left_arm = node.create_publisher(
            ArmJoints, "/sim/joint_states/left_arm", 10)
        self._pub_right_arm = node.create_publisher(
            ArmJoints, "/sim/joint_states/right_arm", 10)
        self._pub_left_hand = node.create_publisher(
            HandJoints, "/sim/joint_states/left_hand", 10)
        self._pub_right_hand = node.create_publisher(
            HandJoints, "/sim/joint_states/right_hand", 10)

        # 定时发布
        period = 1.0 / state_rate
        self._timer = node.create_timer(period, self._publish_joint_state)

        node.get_logger().info(
            f"关节控制器已就绪 | 5 路指令入, 5 路状态出 ({state_rate} Hz)"
        )

    # ── 关节映射 ──

    def _build_joint_map(self):
        for jnt_id in range(self._model.njnt):
            name = mujoco.mj_id2name(self._model, mujoco.mjtObj.mjOBJ_JOINT, jnt_id)
            if name is None:
                continue
            if self._model.jnt_type[jnt_id] != mujoco.mjtJoint.mjJNT_HINGE:
                continue
            qpos_addr = self._model.jnt_qposadr[jnt_id]
            dof_addr  = self._model.jnt_dofadr[jnt_id]
            lo = float(self._model.jnt_range[jnt_id][0])
            hi = float(self._model.jnt_range[jnt_id][1])
            self._joint_info[name] = (qpos_addr, dof_addr, lo, hi)

    # ── 读写 data.qpos ──

    def _read_joint(self, name: str) -> float:
        info = self._joint_info.get(name)
        if info is None:
            return 0.0
        return float(self._data.qpos[info[0]])

    def _write_joint(self, name: str, angle: float):
        info = self._joint_info.get(name)
        if info is None:
            return
        qpos_addr, dof_addr, lo, hi = info
        clamped = float(np.clip(angle, lo, hi))
        self._data.qpos[qpos_addr] = clamped
        self._data.qvel[dof_addr]  = 0.0
        act_id = mujoco.mj_name2id(self._model, mujoco.mjtObj.mjOBJ_ACTUATOR, name)
        if act_id >= 0:
            self._data.ctrl[act_id] = clamped

    # ── 指令写入 ──

    def _write_body(self, msg: BodyJoints):
        values = [getattr(msg, attr, 0.0) for attr, _ in BODY_MSG_FIELDS]
        if self._last_body_target is None:
            # 首帧：与当前 qpos 对比，已到位的位置无需瞬移
            for (attr, jname), v in zip(BODY_MSG_FIELDS, values):
                if abs(v - self._read_joint(jname)) > BODY_WRITE_EPS:
                    self._write_joint(jname, v)
        else:
            # 变化检测：目标与上帧目标差小于阈值视为保持（含占位 0 轴），跳过
            for (attr, jname), v, prev in zip(
                    BODY_MSG_FIELDS, values, self._last_body_target):
                if abs(v - prev) > BODY_WRITE_EPS:
                    self._write_joint(jname, v)
        self._last_body_target = values

    def _write_arm(self, msg: ArmJoints, side: str):
        for attr, jname_tpl in ARM_MSG_FIELDS:
            self._write_joint(
                jname_tpl.format(side=side),
                getattr(msg, attr, 0.0),
            )

    def _write_hand(self, msg: HandJoints, side: str):
        for attr, jname_tpl in HAND_MSG_FIELDS:
            self._write_joint(
                jname_tpl.format(side=side),
                getattr(msg, attr, 0.0),
            )

    # ── 状态发布 ──

    def _publish_joint_state(self):
        self._pub_body.publish(self._build_body_msg())
        self._pub_left_arm.publish(self._build_arm_msg("l"))
        self._pub_right_arm.publish(self._build_arm_msg("r"))
        self._pub_left_hand.publish(self._build_hand_msg("left"))
        self._pub_right_hand.publish(self._build_hand_msg("right"))

    def _build_body_msg(self) -> BodyJoints:
        msg = BodyJoints()
        for attr, jname in BODY_MSG_FIELDS:
            setattr(msg, attr, self._read_joint(jname))
        return msg

    def _build_arm_msg(self, side: str) -> ArmJoints:
        msg = ArmJoints()
        for attr, jname_tpl in ARM_MSG_FIELDS:
            setattr(msg, attr, self._read_joint(jname_tpl.format(side=side)))
        return msg

    def _build_hand_msg(self, side: str) -> HandJoints:
        msg = HandJoints()
        for attr, jname_tpl in HAND_MSG_FIELDS:
            setattr(msg, attr, self._read_joint(jname_tpl.format(side=side)))
        return msg
