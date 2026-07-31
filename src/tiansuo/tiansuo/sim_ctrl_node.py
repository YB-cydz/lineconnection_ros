#!/usr/bin/env python3
"""
遥操作数据 → 仿真控制桥接节点
=============================
订阅 ``/master_device/state`` (TiansuoTeleop)，
将臂部关节和腰部数据映射为仿真控制话题。

映射规则:
    left_arm[7]  → /joint_command/left_arm   (ArmJoints)
    right_arm[7] → /joint_command/right_arm  (ArmJoints)
    waist        → /joint_command/body        (BodyJoints, waist_yaw)

暂不处理:
    - 手部 (left_hand/right_hand)，后续扩展
    - 按钮/滚轮/摇杆/扳机，后续扩展

话题:
    订阅:
        /master_device/state  (TiansuoTeleop) — 主端设备完整状态
    发布:
        /joint_command/left_arm   (ArmJoints)  — 左臂 7 关节
        /joint_command/right_arm  (ArmJoints)  — 右臂 7 关节
        /joint_command/body       (BodyJoints) — 腰部 (waist_yaw)

参数:
    publish_rate  (float, 默认 50.0) — 仿真指令发布频率 Hz
"""

import rclpy
from rclpy.node import Node

from msgs.msg import ArmJoints, BodyJoints, TiansuoTeleop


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


class SimCtrlNode(Node):
    """遥操作数据 → 仿真控制桥接节点。"""

    def __init__(self):
        super().__init__("sim_ctrl_node")

        # ── 参数 ──
        self.declare_parameter("publish_rate", 50.0)
        pub_rate = self.get_parameter("publish_rate").value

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

        # ── 定时发布 ──
        period = 1.0 / pub_rate
        self._timer = self.create_timer(period, self._publish_all)

        self.get_logger().info(
            f"sim_ctrl_node 已就绪 | "
            f"/master_device/state → 3 路 sim 指令 @ {pub_rate} Hz"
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

    def _build_arm_msg(self, joints: list[float]) -> ArmJoints:
        """从 7 元素数组构建 ArmJoints 消息。"""
        msg = ArmJoints()
        for i, field in enumerate(ARM_FIELDS):
            setattr(msg, field, float(joints[i]) if i < len(joints) else 0.0)
        return msg

    def _build_body_msg(self, waist: float) -> BodyJoints:
        """构建 BodyJoints 消息，仅填充 waist_yaw。"""
        msg = BodyJoints()
        # 其他字段保持默认值 0.0
        msg.waist_yaw = float(waist)
        return msg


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
