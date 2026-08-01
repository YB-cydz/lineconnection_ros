#!/usr/bin/env python3
"""
遥操作数据 → 仿真控制桥接节点
=============================
订阅 ``/master_device/state`` (TiansuoTeleop)，将遥操作数据映射为
仿真控制话题和手势指令。

映射规则:
    left_arm[7]   → /joint_command/left_arm   (ArmJoints)
    right_arm[7]  → /joint_command/right_arm  (ArmJoints)
    waist         → /joint_command/body        (BodyJoints, waist_yaw)
    scroll + trigger → /gesture_cmd            (GesturesMsg)
        scroll 值 % num_gestures + 1 → gesture_id
        trigger 值 (0~1)             → range

配置从 ``tiansuo/config/sim_ctrl.yaml`` 读取。

话题:
    订阅:
        /master_device/state  (TiansuoTeleop) — 主端设备完整状态
    发布:
        /joint_command/left_arm   (ArmJoints)   — 左臂 7 关节
        /joint_command/right_arm  (ArmJoints)   — 右臂 7 关节
        /joint_command/body       (BodyJoints)  — 腰部 (waist_yaw)
        /gesture_cmd             (GesturesMsg)  — 手势指令

用法:
    ros2 run tiansuo sim_ctrl_node
"""

import os

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from rclpy.node import Node

from msgs.msg import ArmJoints, BodyJoints, GesturesMsg, TiansuoTeleop


# ── 臂关节字段顺序（与 ArmJoints.msg 定义、sim/sim/joint.py 一致）────
ARM_FIELDS = [
    "shoulder_pitch",
    "shoulder_roll",
    "shoulder_yaw",
    "elbow_pitch",
    "elbow_yaw",
    "wrist_pitch",
    "wrist_roll",
]


def _load_config() -> dict:
    """从 tiansuo share 目录加载 sim_ctrl.yaml。"""
    share = get_package_share_directory("tiansuo")
    path = os.path.join(share, "config", "sim_ctrl.yaml")
    with open(path, "r") as f:
        config = yaml.safe_load(f)
    return config.get("sim_ctrl", {})


class SimCtrlNode(Node):
    """遥操作数据 → 仿真控制桥接节点。"""

    def __init__(self):
        super().__init__("sim_ctrl_node")

        # ── 从 YAML 加载配置 ──
        config = _load_config()
        pub_rate = float(config.get("publish_rate", 50.0))
        self._num_gestures = int(config.get("num_gestures", 2))
        if self._num_gestures < 1:
            self._num_gestures = 1

        # ── 最新数据缓存 ──
        self._latest: TiansuoTeleop | None = None

        # ── 订阅 ──
        self._sub = self.create_subscription(
            TiansuoTeleop, "/master_device/state", self._on_teleop, 10)

        # ── 发布器 ──
        self._pub_left_arm = self.create_publisher(
            ArmJoints, "/joint_command/left_arm", 10)
        self._pub_right_arm = self.create_publisher(
            ArmJoints, "/joint_command/right_arm", 10)
        self._pub_body = self.create_publisher(
            BodyJoints, "/joint_command/body", 10)
        self._pub_gesture = self.create_publisher(
            GesturesMsg, "/gesture_cmd", 10)

        # ── 定时发布 ──
        period = 1.0 / pub_rate
        self._timer = self.create_timer(period, self._publish_all)

        self.get_logger().info(
            f"sim_ctrl_node 已就绪 | "
            f"/master_device/state → 3 路 sim 指令 + 手势 @ {pub_rate} Hz | "
            f"手势数={self._num_gestures}"
        )

    # ── 订阅回调 ──

    def _on_teleop(self, msg: TiansuoTeleop) -> None:
        """缓存最新遥操作数据。"""
        self._latest = msg

    # ── 定时发布 ──

    def _publish_all(self) -> None:
        latest = self._latest
        if latest is None:
            return

        # 左臂
        self._pub_left_arm.publish(self._build_arm_msg(latest.left_arm))

        # 右臂
        self._pub_right_arm.publish(self._build_arm_msg(latest.right_arm))

        # 身体（仅腰部 yaw）
        self._pub_body.publish(self._build_body_msg(latest.waist))

        # 手势（scroll → ID, trigger → range）
        self._pub_gesture.publish(self._build_gesture_msg(
            latest.left_scroll, latest.right_scroll,
            (latest.left_joystick[0] + 1.0) / 2.0, (latest.right_joystick[0] + 1.0) / 2.0,
        ))

    # ── 消息构建 ──

    def _build_arm_msg(self, joints: list[float]) -> ArmJoints:
        """从 7 元素数组构建 ArmJoints 消息。"""
        msg = ArmJoints()
        for i, field in enumerate(ARM_FIELDS):
            setattr(msg, field, float(joints[i]) if i < len(joints) else 0.0)
        return msg

    def _build_body_msg(self, waist: float) -> BodyJoints:
        """构建 BodyJoints 消息，仅填充 waist_yaw。"""
        msg = BodyJoints()
        msg.waist_yaw = float(waist)
        return msg

    def _build_gesture_msg(self, left_scroll: int, right_scroll: int,
                           left_trigger: float, right_trigger: float
                           ) -> GesturesMsg:
        """从 scroll 和 trigger 构建 GesturesMsg。

        scroll → gesture_id: 限制在 1 ~ num_gestures 范围内
        trigger (0~1) → range
        """
        msg = GesturesMsg()

        msg.left_gesture = self._scroll_to_gesture_id(left_scroll)
        msg.right_gesture = self._scroll_to_gesture_id(right_scroll)
        msg.left_range = float(left_trigger)
        msg.right_range = float(right_trigger)

        return msg

    def _scroll_to_gesture_id(self, scroll: int) -> int:
        """将 scroll 值映射到手势 ID (0 ~ num_gestures-1)。"""
        return int(scroll) % self._num_gestures


def main(args=None):
    rclpy.init(args=args)
    node = SimCtrlNode()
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
