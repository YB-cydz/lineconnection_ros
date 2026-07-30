#!/usr/bin/env python3
"""real_robot_relay.py — 真实机器人状态 → /joint_states 桥接节点。

订阅真实机器人的 6 个状态话题（头部/腰部/手臂/腿部/左右手），
将电机 ID 映射为 URDF 关节名，聚合成标准 ``sensor_msgs/JointState``，
发布到 ``/joint_states``，供 robot_state_publisher 驱动 RViz 显示。

话题:
    订阅:
        /head/status   (MotorStatusMsg)  — 头部关节 (电机 1-3)
        /waist/status  (MotorStatusMsg)  — 腰部关节 (电机 31-33)
        /arm/status    (MotorStatusMsg)  — 双臂关节 (电机 11-17, 21-27)
        /leg/status    (MotorStatusMsg)  — 双腿关节 (电机 51-56, 61-66)
        /inspire_hand/state/left_hand   (JointState) — 左手关节
        /inspire_hand/state/right_hand  (JointState) — 右手关节
    发布:
        /joint_states  (JointState) — 聚合后的 40 关节状态

参数:
    publish_rate  (double, 默认 50.0) — /joint_states 发布频率 Hz
"""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from bodyctrl_msgs.msg import MotorStatusMsg


# ============================================================
# 电机 ID → URDF 关节名 映射表
# ============================================================
# MotorName 枚举值（来自 bodyctrl_msg 原始 IDL 定义）:
#   头部: 1-3    左臂: 11-17   右臂: 21-27
#   腰部: 31-33  左腿: 51-56   右腿: 61-66

MOTOR_ID_TO_JOINT: dict[int, str] = {
    # ── 头部 (3 电机) ──
    1:  "head_yaw_joint",
    2:  "head_pitch_joint",
    3:  "head_roll_joint",

    # ── 左臂 (7 电机) ──
    11: "shoulder_pitch_l_joint",
    12: "shoulder_roll_l_joint",
    13: "shoulder_yaw_l_joint",
    14: "elbow_pitch_l_joint",
    15: "elbow_yaw_l_joint",
    16: "wrist_pitch_l_joint",
    17: "wrist_roll_l_joint",

    # ── 右臂 (7 电机) ──
    21: "shoulder_pitch_r_joint",
    22: "shoulder_roll_r_joint",
    23: "shoulder_yaw_r_joint",
    24: "elbow_pitch_r_joint",
    25: "elbow_yaw_r_joint",
    26: "wrist_pitch_r_joint",
    27: "wrist_roll_r_joint",

    # ── 腰部 (3 电机) ──
    31: "waist_pitch_joint",
    32: "waist_yaw_joint",
    33: "first_leg_pitch_joint",

    # ── 左腿 (6 电机) — URDF 仅含 first_leg/second_leg_pitch，
    #     此处仅映射能对应到 URDF 关节的电机，其余跳过
    51: "second_leg_pitch_joint",
    # 52-56: 无对应 URDF 关节，跳过

    # ── 右腿 (6 电机) — URDF 无独立右腿关节，跳过全部
    # 61-66: 无对应 URDF 关节，跳过
}


# ============================================================
# 关节名列表 — 与 bridge_node 保持严格一致（40 关节）
# ============================================================

JOINT_NAMES: list[str] = [
    # body (7)
    "first_leg_pitch_joint",
    "second_leg_pitch_joint",
    "waist_pitch_joint",
    "waist_yaw_joint",
    "head_yaw_joint",
    "head_pitch_joint",
    "head_roll_joint",
    # left arm (7)
    "shoulder_pitch_l_joint",
    "shoulder_roll_l_joint",
    "shoulder_yaw_l_joint",
    "elbow_pitch_l_joint",
    "elbow_yaw_l_joint",
    "wrist_pitch_l_joint",
    "wrist_roll_l_joint",
    # right arm (7)
    "shoulder_pitch_r_joint",
    "shoulder_roll_r_joint",
    "shoulder_yaw_r_joint",
    "elbow_pitch_r_joint",
    "elbow_yaw_r_joint",
    "wrist_pitch_r_joint",
    "wrist_roll_r_joint",
    # left hand (12)
    "left_thumb_1_joint",
    "left_thumb_2_joint",
    "left_thumb_3_joint",
    "left_thumb_4_joint",
    "left_index_1_joint",
    "left_index_2_joint",
    "left_middle_1_joint",
    "left_middle_2_joint",
    "left_ring_1_joint",
    "left_ring_2_joint",
    "left_little_1_joint",
    "left_little_2_joint",
    # right hand (12)
    "right_thumb_1_joint",
    "right_thumb_2_joint",
    "right_thumb_3_joint",
    "right_thumb_4_joint",
    "right_index_1_joint",
    "right_index_2_joint",
    "right_middle_1_joint",
    "right_middle_2_joint",
    "right_ring_1_joint",
    "right_ring_2_joint",
    "right_little_1_joint",
    "right_little_2_joint",
]


class RealRobotRelay(Node):
    """真实机器人关节状态 → /joint_states 桥接节点。"""

    def __init__(self):
        super().__init__("real_robot_relay")

        # ── 参数 ──
        self.declare_parameter("publish_rate", 50.0)
        pub_rate = self.get_parameter("publish_rate").value

        # ── 关节名索引映射 ──
        # joint_name → index in JOINT_NAMES (快速查找)
        self._name_to_idx: dict[str, int] = {
            name: i for i, name in enumerate(JOINT_NAMES)
        }

        # ── 位置缓存（40 关节，初始为 0）──
        self._positions: list[float] = [0.0] * len(JOINT_NAMES)

        # ── 记录已映射的电机 ID（用于 arm/leg 消息中按需提取）──
        self._mapped_motor_ids: set[int] = set(MOTOR_ID_TO_JOINT.keys())

        # ===== 订阅 =====

        self._sub_head = self.create_subscription(
            MotorStatusMsg, "/head/status", self._on_head_status, 10)

        self._sub_waist = self.create_subscription(
            MotorStatusMsg, "/waist/status", self._on_waist_status, 10)

        self._sub_arm = self.create_subscription(
            MotorStatusMsg, "/arm/status", self._on_arm_status, 10)

        self._sub_leg = self.create_subscription(
            MotorStatusMsg, "/leg/status", self._on_leg_status, 10)

        self._sub_left_hand = self.create_subscription(
            JointState, "/inspire_hand/state/left_hand",
            self._on_left_hand_state, 10)

        self._sub_right_hand = self.create_subscription(
            JointState, "/inspire_hand/state/right_hand",
            self._on_right_hand_state, 10)

        # ===== 发布 =====

        self._pub = self.create_publisher(JointState, "/joint_states", 10)

        period = 1.0 / pub_rate
        self._timer = self.create_timer(period, self._publish)

        self.get_logger().info(
            f"real_robot_relay 已就绪 | "
            f"订阅 6 路真实机器人话题 → /joint_states @ {pub_rate}Hz | "
            f"{len(JOINT_NAMES)} 个关节"
        )

    # ── 回调：头部 ──

    def _on_head_status(self, msg: MotorStatusMsg):
        self._process_motor_status(msg.status)

    def _on_waist_status(self, msg: MotorStatusMsg):
        self._process_motor_status(msg.status)

    def _on_arm_status(self, msg: MotorStatusMsg):
        self._process_motor_status(msg.status)

    def _on_leg_status(self, msg: MotorStatusMsg):
        self._process_motor_status(msg.status)

    def _process_motor_status(self, status_list):
        """遍历 MotorStatus 数组，将已映射的电机位置写入缓存。"""
        for motor in status_list:
            motor_id = int(motor.name)
            joint_name = MOTOR_ID_TO_JOINT.get(motor_id)
            if joint_name is None:
                continue
            idx = self._name_to_idx.get(joint_name)
            if idx is not None:
                self._positions[idx] = float(motor.pos)

    # ── 回调：手部（sensor_msgs/JointState，按关节名匹配）──

    def _on_left_hand_state(self, msg: JointState):
        self._process_hand_state(msg, "left")

    def _on_right_hand_state(self, msg: JointState):
        self._process_hand_state(msg, "right")

    def _process_hand_state(self, msg: JointState, side: str):
        """按关节名匹配更新手部关节位置。

        灵巧手可能使用不同于 URDF 的关节名，此处尝试两种匹配：
        1. 直接匹配 URDF 关节名
        2. 从灵巧手关节名推断（如 "index_1" → "{side}_index_1_joint"）
        """
        for j_name, pos in zip(msg.name, msg.position):
            idx = self._name_to_idx.get(j_name)
            if idx is not None:
                self._positions[idx] = float(pos)
                continue

            # 尝试推断：移除前缀/后缀，补全为 URDF 命名
            inferred = self._infer_hand_joint_name(j_name, side)
            if inferred is not None:
                idx2 = self._name_to_idx.get(inferred)
                if idx2 is not None:
                    self._positions[idx2] = float(pos)

    @staticmethod
    def _infer_hand_joint_name(name: str, side: str) -> str | None:
        """从灵巧手关节名推断 URDF 关节名。

        常见模式：
            - "index_1" → "left_index_1_joint"
            - "lh_index_1" → "left_index_1_joint"
            - "left_index_1" → "left_index_1_joint" (补 _joint)
        """
        # 去掉常见前缀
        cleaned = name
        for prefix in ["lh_", "rh_", "left_", "right_", "l_", "r_"]:
            if cleaned.startswith(prefix):
                cleaned = cleaned[len(prefix):]
                break

        # 去掉 _joint 后缀（后续统一添加）
        if cleaned.endswith("_joint"):
            cleaned = cleaned[:-6]

        # 已知手指关节名
        known_fingers = [
            "thumb_1", "thumb_2", "thumb_3", "thumb_4",
            "index_1", "index_2",
            "middle_1", "middle_2",
            "ring_1", "ring_2",
            "little_1", "little_2",
        ]
        if cleaned in known_fingers:
            return f"{side}_{cleaned}_joint"

        return None

    # ── 定时发布 ──

    def _publish(self):
        """定时器回调：发布聚合后的 /joint_states。"""
        js = JointState()
        js.header.stamp = self.get_clock().now().to_msg()
        js.header.frame_id = ""
        js.name = JOINT_NAMES
        js.position = self._positions
        self._pub.publish(js)


# ============================================================
# main
# ============================================================

def main(args=None):
    rclpy.init(args=args)
    node = RealRobotRelay()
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
