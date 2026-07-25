#!/usr/bin/env python3
"""
关节控制器（由 SimNode 持有的普通类，不再是独立 ROS 2 节点）
============================================================
订阅 /joint_command (msgs/JointState)，写入 MuJoCo data.qpos。
发布 /joint_states  (msgs/JointState)，读取当前 data.qpos。

消息共用 msgs/JointState:
    JointState
     ├─ body        (BodyJoints)  — 头腰部 7 关节
     ├─ left_arm    (ArmJoints)   — 左臂 7 关节
     ├─ right_arm   (ArmJoints)   — 右臂 7 关节
     ├─ left_hand   (HandJoints)  — 左手 12 关节
     └─ right_hand  (HandJoints)  — 右手 12 关节

参数 (通过 SimNode 声明):
    joint_state_rate  - 关节状态发布频率 Hz (默认: 50)
"""

import numpy as np
import mujoco

# ── 自定义消息 (需先 colcon build msgs) ──────────────
try:
    from msgs.msg import JointState, BodyJoints, ArmJoints, HandJoints
except ImportError:
    JointState = None  # type: ignore


# ============================================================
# 消息字段 → 实际关节名称映射
# ============================================================

BODY_MSG_FIELDS = [  # msg attribute name → actual joint name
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


class JointController:
    """关节指令接收 + 状态发布器（普通类，由 SimNode 持有）

    订阅 /joint_command → 写入 MuJoCo data.qpos
    发布 /joint_states  ← 读取 MuJoCo data.qpos
    不持有锁 —— 约定只通过本类的订阅回调写入角度。
    """

    def __init__(self, model, data, node):
        """
        Args:
            model: MuJoCo MjModel
            data:  MuJoCo MjData
            node:  rclpy.node.Node — 用于创建 sub / pub / timer
        """
        if JointState is None:
            node.get_logger().error(
                "msgs 未安装! 请先编译:\n"
                "  cd ~/ros2ws && colcon build --packages-select msgs\n"
                "  source install/setup.bash"
            )
            raise ImportError("msgs")

        self._model = model
        self._data  = data
        self._node  = node

        # 构建 joint name → (qpos_addr, dof_addr, range) 映射 (只做一次)
        self._joint_info: dict[str, tuple[int, int, float, float]] = {}
        self._build_joint_map()

        # 参数: 关节状态发布频率
        node.declare_parameter("joint_state_rate", 50)
        state_rate = node.get_parameter("joint_state_rate").value

        # 订阅 /joint_command
        self._sub = node.create_subscription(
            JointState, "/joint_command", self._on_joint_command, 10,
        )

        # 发布 /joint_states
        self._pub = node.create_publisher(JointState, "/sim/joint_states", 10)
        period = 1.0 / state_rate
        self._timer = node.create_timer(period, self._publish_joint_state)

        node.get_logger().info(
            f"关节控制器已就绪 | "
            f"订阅: /joint_command | 发布: /joint_states ({state_rate} Hz)"
        )

    # ---- 关节映射 ----

    def _build_joint_map(self):
        """遍历 model 中所有铰链关节，建立 name → (qpos_addr, dof_addr, lo, hi)"""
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

    # ---- 读写 data.qpos ----

    def _read_joint(self, name: str) -> float:
        """读取 data.qpos 中指定关节的当前角度"""
        info = self._joint_info.get(name)
        if info is None:
            return 0.0
        qpos_addr = info[0]
        return float(self._data.qpos[qpos_addr])

    def _write_joint(self, name: str, angle: float):
        """直接写入 data.qpos"""
        info = self._joint_info.get(name)
        if info is None:
            return
        qpos_addr, dof_addr, lo, hi = info
        clamped = float(np.clip(angle, lo, hi))
        self._data.qpos[qpos_addr] = clamped
        self._data.qvel[dof_addr]  = 0.0
        # 同步 ctrl 防止 actuator 反驱
        act_id = mujoco.mj_name2id(self._model, mujoco.mjtObj.mjOBJ_ACTUATOR, name)
        if act_id >= 0:
            self._data.ctrl[act_id] = clamped

    # ---- 构造消息 ----

    def _build_joint_state_msg(self):
        """从当前 data.qpos 构造 JointState 消息"""
        msg = JointState()

        # Body
        msg.body = BodyJoints()
        for attr, jname in BODY_MSG_FIELDS:
            setattr(msg.body, attr, self._read_joint(jname))

        # Left arm
        msg.left_arm = ArmJoints()
        for attr, jname_tpl in ARM_MSG_FIELDS:
            setattr(msg.left_arm, attr,
                    self._read_joint(jname_tpl.format(side="l")))

        # Right arm
        msg.right_arm = ArmJoints()
        for attr, jname_tpl in ARM_MSG_FIELDS:
            setattr(msg.right_arm, attr,
                    self._read_joint(jname_tpl.format(side="r")))

        # Left hand
        msg.left_hand = HandJoints()
        for attr, jname_tpl in HAND_MSG_FIELDS:
            setattr(msg.left_hand, attr,
                    self._read_joint(jname_tpl.format(side="left")))

        # Right hand
        msg.right_hand = HandJoints()
        for attr, jname_tpl in HAND_MSG_FIELDS:
            setattr(msg.right_hand, attr,
                    self._read_joint(jname_tpl.format(side="right")))

        return msg

    # ---- 回调 ----

    def _on_joint_command(self, msg):
        """收到 JointState 指令 → 直接写入 data.qpos"""
        # Body (头腰部)
        for attr, jname in BODY_MSG_FIELDS:
            self._write_joint(jname, getattr(msg.body, attr, 0.0))

        # Left arm
        for attr, jname_tpl in ARM_MSG_FIELDS:
            self._write_joint(
                jname_tpl.format(side="l"),
                getattr(msg.left_arm, attr, 0.0),
            )

        # Right arm
        for attr, jname_tpl in ARM_MSG_FIELDS:
            self._write_joint(
                jname_tpl.format(side="r"),
                getattr(msg.right_arm, attr, 0.0),
            )

        # Left hand
        for attr, jname_tpl in HAND_MSG_FIELDS:
            self._write_joint(
                jname_tpl.format(side="left"),
                getattr(msg.left_hand, attr, 0.0),
            )

        # Right hand
        for attr, jname_tpl in HAND_MSG_FIELDS:
            self._write_joint(
                jname_tpl.format(side="right"),
                getattr(msg.right_hand, attr, 0.0),
            )

    def _publish_joint_state(self):
        """定时发布当前关节角度到 /joint_states"""
        msg = self._build_joint_state_msg()
        self._pub.publish(msg)