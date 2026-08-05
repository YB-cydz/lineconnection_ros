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

控制状态机（approach.enabled 时生效）:
    WAIT      — 等待遥操数据
    APPROACH  — MoveIt 缓慢接近当前遥操臂值（目标跟随操作者移动）
    DIRECT    — 直接以遥操臂值控制
    每次遥操数据中断超过 gap_timeout 后重新开始，都先 APPROACH。
    approach.enabled = false 时与旧的纯直控行为一致。

配置从 ``tiansuo/config/sim_ctrl.yaml`` 读取。

话题:
    订阅:
        /master_device/state  (TiansuoTeleop) — 主端设备完整状态
        /joint_states         (JointState)    — 仿真当前状态（到达判定）
    发布:
        /joint_command/left_arm   (ArmJoints)   — 左臂 7 关节（DIRECT 阶段）
        /joint_command/right_arm  (ArmJoints)   — 右臂 7 关节（DIRECT 阶段）
        /joint_command/body       (BodyJoints)  — 腰部 (waist_yaw)
        /gesture_cmd             (GesturesMsg)  — 手势指令
        left_arm/joint_target    (JointState)   — 左臂遥操关节目标（APPROACH 阶段 → plan_node）
        right_arm/joint_target   (JointState)   — 右臂遥操关节目标（APPROACH 阶段 → plan_node）

用法:
    ros2 run tiansuo sim_ctrl_node
"""

import os
import time

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from rclpy.node import Node

from msgs.msg import ArmJoints, BodyJoints, GesturesMsg, TiansuoTeleop
from sensor_msgs.msg import JointState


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

# ── MoveIt 关节名（与 plan_node.py 的 LEFT/RIGHT_ARM_JOINTS 一致）────
MOVEIT_ARM_JOINTS = {
    "l": [f"{name}_l_joint" for name in ARM_FIELDS],
    "r": [f"{name}_r_joint" for name in ARM_FIELDS],
}

# ── 控制状态 ──
ST_WAIT = "WAIT"           # 等待遥操数据
ST_APPROACH = "APPROACH"   # MoveIt 缓慢接近遥操目标
ST_DIRECT = "DIRECT"       # 直接以遥操值控制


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

        # ── approach（先 MoveIt 缓慢接近再直控）配置 ──
        ap = config.get("approach", {})
        self._approach_enabled = bool(ap.get("enabled", True))
        self._tolerance = float(ap.get("tolerance", 0.05))
        self._retarget_dev = float(ap.get("retarget_deviation", 0.15))
        self._check_period = float(ap.get("check_period", 0.5))
        self._approach_timeout = float(ap.get("timeout", 120.0))
        self._gap_timeout = float(ap.get("gap_timeout", 2.0))

        # ── 状态机 ──
        self._state = ST_WAIT if self._approach_enabled else ST_DIRECT
        self._approach_start: float = 0.0
        self._last_teleop_time: float = 0.0
        self._last_sent_target: list[float] | None = None
        self._delivered: bool = False  # joint_target 是否已确认送达 plan_node

        # ── 最新数据缓存 ──
        self._latest: TiansuoTeleop | None = None
        self._joint_positions: dict[str, float] = {}

        # ── 订阅 ──
        self._sub = self.create_subscription(
            TiansuoTeleop, "/master_device/state", self._on_teleop, 10)
        self._sub_joint_state = self.create_subscription(
            JointState, "/joint_states", self._on_joint_state, 10)

        # ── 发布器 ──
        self._pub_left_arm = self.create_publisher(
            ArmJoints, "/joint_command/left_arm", 10)
        self._pub_right_arm = self.create_publisher(
            ArmJoints, "/joint_command/right_arm", 10)
        self._pub_body = self.create_publisher(
            BodyJoints, "/joint_command/body", 10)
        self._pub_gesture = self.create_publisher(
            GesturesMsg, "/gesture_cmd", 10)
        self._pub_left_target = self.create_publisher(
            JointState, "left_arm/joint_target", 10)
        self._pub_right_target = self.create_publisher(
            JointState, "right_arm/joint_target", 10)

        # ── 定时发布 ──
        period = 1.0 / pub_rate
        self._timer = self.create_timer(period, self._publish_all)

        # ── approach 检查定时器（到达判定 / 目标跟随 / 超时 / 中断检测）──
        if self._approach_enabled:
            self._check_timer = self.create_timer(
                self._check_period, self._check_approach)

        self.get_logger().info(
            f"sim_ctrl_node 已就绪 | "
            f"/master_device/state → 3 路 sim 指令 + 手势 @ {pub_rate} Hz | "
            f"手势数={self._num_gestures} | "
            f"approach={self._approach_enabled}"
        )

    # ── 订阅回调 ──

    def _on_teleop(self, msg: TiansuoTeleop) -> None:
        """缓存最新遥操作数据；中断后重新开始时进入 APPROACH。"""
        self._latest = msg
        self._last_teleop_time = time.monotonic()

        if self._state == ST_WAIT:
            self._enter_approach()

    def _on_joint_state(self, msg: JointState) -> None:
        """缓存 /joint_states 当前值，供 APPROACH 到达判定使用。"""
        for name, pos in zip(msg.name, msg.position):
            self._joint_positions[name] = pos

    # ── 状态机 ──

    def _enter_approach(self) -> None:
        """进入 APPROACH：停止直控臂指令，将遥操值作为 MoveIt 目标发布。"""
        self._state = ST_APPROACH
        self._approach_start = time.monotonic()
        self._last_sent_target = None
        self._delivered = False
        self.get_logger().info("遥操开始 → APPROACH：MoveIt 缓慢接近遥操值…")
        self._send_joint_targets()

    def _enter_direct(self) -> None:
        """进入 DIRECT：恢复以遥操值直接控制。"""
        self._state = ST_DIRECT
        self.get_logger().info("已到达遥操值 → DIRECT 直控")

    def _send_joint_targets(self) -> None:
        """把当前遥操双臂关节值发布为 joint_target（供 plan_node 规划）。"""
        latest = self._latest
        if latest is None:
            return

        left, right = self._teleop_arm_values(latest)
        msg_l = JointState()
        msg_l.name = MOVEIT_ARM_JOINTS["l"]
        msg_l.position = left
        msg_r = JointState()
        msg_r.name = MOVEIT_ARM_JOINTS["r"]
        msg_r.position = right
        self._pub_left_target.publish(msg_l)
        self._pub_right_target.publish(msg_r)
        self._last_sent_target = left + right

    def _check_approach(self) -> None:
        """检查定时器：跟随重发 / 到达判定 / 超时兜底 / 数据中断检测。"""
        now = time.monotonic()

        if self._state == ST_APPROACH:
            latest = self._latest
            if latest is None:
                return
            left, right = self._teleop_arm_values(latest)
            target = left + right

            # 1) 超时兜底：规划不可达/无规划方时强制切换直控
            if now - self._approach_start > self._approach_timeout:
                self.get_logger().warn(
                    f"APPROACH 超过 {self._approach_timeout}s 未到达，"
                    f"强制切换 DIRECT（当前偏差可能较大，注意观察）")
                self._state = ST_DIRECT
                return

            # 2) 目标送达与跟随：
            #    - 首帧丢失（plan_node 未就绪的启动竞态）→ 持续补发直到发现订阅者
            #    - 已发现订阅者但未确认送达 → 再补发一帧（reliable QoS 下
            #      已连接的帧不丢失，此后可放心只按阈值重发）
            #    - 已送达 → 仅当操作者移动超阈值时重发（跟随）
            subs = self._pub_left_target.get_subscription_count()
            if self._last_sent_target is None or subs == 0 or not self._delivered:
                self._send_joint_targets()
                if subs > 0:
                    self._delivered = True
            else:
                deviation = max(
                    abs(t - s)
                    for t, s in zip(target, self._last_sent_target))
                if deviation > self._retarget_dev:
                    self._send_joint_targets()

            # 3) 到达判定：双臂 14 关节均接近遥操目标
            names = MOVEIT_ARM_JOINTS["l"] + MOVEIT_ARM_JOINTS["r"]
            if all(n in self._joint_positions for n in names):
                error = max(
                    abs(self._joint_positions[n] - t)
                    for n, t in zip(names, target))
                if error < self._tolerance:
                    self._enter_direct()

        elif self._state == ST_DIRECT:
            # 遥操数据中断 → 回到 WAIT，下次数据重新 APPROACH
            if now - self._last_teleop_time > self._gap_timeout:
                self.get_logger().info("遥操数据中断 → WAIT")
                self._state = ST_WAIT
                self._last_sent_target = None

    # ── 定时发布 ──

    def _publish_all(self) -> None:
        latest = self._latest
        if latest is None:
            return

        # 臂指令：APPROACH 阶段不发布（由 trac_node 独占执行 MoveIt 轨迹）
        if self._state != ST_APPROACH:
            self._pub_left_arm.publish(self._build_arm_msg(latest.left_arm))
            self._pub_right_arm.publish(self._build_arm_msg(latest.right_arm))

        # 身体（仅腰部 yaw）
        self._pub_body.publish(self._build_body_msg(latest.waist))

        # 手势（scroll → ID, trigger → range）
        self._pub_gesture.publish(self._build_gesture_msg(
            latest.left_scroll, latest.right_scroll,
            abs(latest.left_joystick[0]), abs(latest.right_joystick[0]),
        ))

    # ── 工具方法 ──

    @staticmethod
    def _teleop_arm_values(msg: TiansuoTeleop) -> tuple[list[float], list[float]]:
        """提取左/右臂 7 元素关节数组（转为纯 float）。

        float32[] 数组元素是 numpy.float32，而 JointState.position
        断言要求 Python float，故统一转换。
        """
        return ([float(v) for v in msg.left_arm],
                [float(v) for v in msg.right_arm])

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
