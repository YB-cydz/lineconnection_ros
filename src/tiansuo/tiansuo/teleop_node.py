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
        scroll 值 % 手势数（读 hand 包 f2_gestures.yaml）→ gesture_id
        trigger 值 (0~1)          → range

按钮模式（左右手独立，button[0:3] 上升沿切换，最新按下者胜）:
    button[0] → 正常遥操作（默认，DIRECT 直控主端臂值）
    button[1] → 摇杆控制末端位姿 x、y 增量（速度式，基于当前位姿）
    button[2] → 摇杆控制末端位姿 z 增量和最后一个关节（wrist_roll）增量
    增量目标经 ``left_arm/delta_pose_joint`` 发往 plan_node 走 MoveIt 规划；
    从增量模式切回 button[0] 时重新 APPROACH 平滑接近。

控制状态机（approach.enabled 时生效）:
    WAIT      — 等待遥操数据
    APPROACH  — MoveIt 缓慢接近当前遥操臂值（目标跟随操作者移动，
                 仅对 mode==0 的臂发送目标；delta 臂保持增量控制）
    DIRECT    — 直接以遥操臂值控制
    每次遥操数据中断超过 gap_timeout 后重新开始，都先 APPROACH。
    approach.enabled = false 时与旧的纯直控行为一致。

配置从 ``tiansuo/config/sim_ctrl.yaml`` 读取。

话题:
    订阅:
        /master_device/state  (TiansuoTeleop) — 主端设备完整状态
        /joint_states         (JointState)    — 仿真当前状态（到达判定）
    发布:
        /joint_command/left_arm   (ArmJoints)   — 左臂 7 关节（DIRECT 且 mode==0）
        /joint_command/right_arm  (ArmJoints)   — 右臂 7 关节（DIRECT 且 mode==0）
        /joint_command/body       (BodyJoints)  — 腰部 (waist_yaw)
        /gesture_cmd             (GesturesMsg)  — 手势指令
        left_arm/joint_target    (JointState)   — 左臂遥操关节目标（APPROACH 阶段 → plan_node）
        right_arm/joint_target   (JointState)   — 右臂遥操关节目标（APPROACH 阶段 → plan_node）
        left_arm/delta_pose_joint (DeltaPoseJoint) — 左臂增量目标（mode 1/2 → plan_node）
        right_arm/delta_pose_joint (DeltaPoseJoint) — 右臂增量目标（mode 1/2 → plan_node）

用法:
    ros2 run tiansuo teleop_node
"""

import os
import select
import sys
import termios
import threading
import time
import tty

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from rclpy.node import Node

from msgs.msg import (
    ArmJoints, BodyJoints, DeltaPoseJoint, GesturesMsg, TiansuoTeleop,
)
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


class TeleopNode(Node):
    """遥操作数据 → 仿真控制桥接节点。"""

    def __init__(self):
        super().__init__("teleop_node")

        # ── 从 YAML 加载配置 ──
        config = _load_config()
        pub_rate = float(config.get("publish_rate", 50.0))
        # 手势数直接读 hand 包 f2_gestures.yaml 的 gestures 列表长度
        hand_share = get_package_share_directory("hand")
        f2_path = os.path.join(hand_share, "config", "f2_gestures.yaml")
        with open(f2_path, "r") as f:
            f2_config = yaml.safe_load(f)
        self._num_gestures = len(f2_config.get("gestures", []))
        if self._num_gestures < 1:
            self._num_gestures = 1

        # ── 手势数据来源参数: "teleop"（默认）或 "keyboard" ──
        self.declare_parameter("gesture_source", "teleop")
        self._gesture_source = self.get_parameter(
            "gesture_source").get_parameter_value().string_value
        if self._gesture_source not in ("teleop", "keyboard"):
            self.get_logger().warn(
                f"未知 gesture_source='{self._gesture_source}'，回退为 'teleop'")
            self._gesture_source = "teleop"

        # ── 键盘手势状态 ──
        self._key_gesture_id: dict[str, int] = {"left": 0, "right": 0}
        self._key_grip: dict[str, float] = {"left": 0.0, "right": 0.0}
        self._key_map: dict[str, tuple[str, str]] = {}  # char → (side, action)
        self._key_thread_running = False

        if self._gesture_source == "keyboard":
            self._init_keyboard()

        # ── approach（先 MoveIt 缓慢接近再直控）配置 ──
        ap = config.get("approach", {})
        self._approach_enabled = bool(ap.get("enabled", True))
        self._tolerance = float(ap.get("tolerance", 0.05))
        self._retarget_dev = float(ap.get("retarget_deviation", 0.15))
        self._check_period = float(ap.get("check_period", 0.5))
        self._approach_timeout = float(ap.get("timeout", 120.0))
        self._gap_timeout = float(ap.get("gap_timeout", 2.0))

        # ── 按钮增量模式（mode 1/2）配置 ──
        md = config.get("mode", {})
        self._delta_rate = float(md.get("delta_rate", 5.0))
        self._scale_pose = float(md.get("scale_pose", 0.02))
        self._scale_joint = float(md.get("scale_joint", 0.1))
        self._joy_deadzone = float(md.get("joystick_deadzone", 0.05))
        self._pub_deadzone = float(md.get("pub_deadzone", 0.001))
        if self._delta_rate <= 0:
            self._delta_rate = 5.0

        # ── 状态机 ──
        self._state = ST_WAIT if self._approach_enabled else ST_DIRECT
        self._approach_start: float = 0.0
        self._last_teleop_time: float = 0.0

        # ── 每臂按钮模式: 0=正常遥操(直控) 1=摇杆xy增量 2=摇杆z+wrist_roll增量 ──
        self._arm_mode = {"l": 0, "r": 0}
        self._btn_prev = {"l": [False] * 5, "r": [False] * 5}  # 上升沿缓存
        self._last_subs_log: float = 0.0  # 订阅者缺失提示节流

        # ── APPROACH 按臂化状态（仅 mode==0 的臂进入接近）──
        self._last_sent_target = {"l": None, "r": None}   # 每臂 7 元素列表或 None
        self._delivered = {"l": False, "r": False}        # 每臂 joint_target 送达标志
        self._active_approach_arms: set[str] = set()      # 正在接近的臂（必为 mode==0）

        # ── delta 发布节流状态 ──
        self._delta_last_pub = {"l": None, "r": None}     # (dx,dy,dz,djoint) 或 None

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
        self._pub_delta = {
            "l": self.create_publisher(
                DeltaPoseJoint, "left_arm/delta_pose_joint", 10),
            "r": self.create_publisher(
                DeltaPoseJoint, "right_arm/delta_pose_joint", 10),
        }

        # ── 定时发布 ──
        period = 1.0 / pub_rate
        self._timer = self.create_timer(period, self._publish_all)

        # ── 增量模式发布定时器 ──
        self._delta_timer = self.create_timer(
            1.0 / self._delta_rate, self._publish_delta_all)

        # ── approach 检查定时器（到达判定 / 目标跟随 / 超时 / 中断检测）──
        if self._approach_enabled:
            self._check_timer = self.create_timer(
                self._check_period, self._check_approach)

        self.get_logger().info(
            f"teleop_node 已就绪 | "
            f"手势来源={self._gesture_source} | "
            f"手势数={self._num_gestures} | "
            f"/master_device/state → 3 路 sim 指令 + 手势 @ {pub_rate} Hz | "
            f"approach={self._approach_enabled} | "
            f"mode_delta={self._delta_rate}Hz"
        )

    # ── 订阅回调 ──

    def _on_teleop(self, msg: TiansuoTeleop) -> None:
        """缓存最新遥操作数据；检测按钮模式；中断后重新开始时进入 APPROACH。"""
        self._latest = msg
        self._last_teleop_time = time.monotonic()

        self._detect_button_modes(msg)

        if self._state == ST_WAIT:
            self._enter_approach()

    def _on_joint_state(self, msg: JointState) -> None:
        """缓存 /joint_states 当前值，供 APPROACH 到达判定使用。"""
        for name, pos in zip(msg.name, msg.position):
            self._joint_positions[name] = pos

    # ── 按钮模式检测 ──

    def _detect_button_modes(self, msg: TiansuoTeleop) -> None:
        """上升沿检测左右手 button[0:3]（索引 0/1/2），最新按下者胜。"""
        for side, btn in (("l", msg.left_button), ("r", msg.right_button)):
            for i in range(3):
                if bool(btn[i]) and not self._btn_prev[side][i]:
                    self._on_mode_button(side, i)
            self._btn_prev[side] = [bool(b) for b in btn]

    def _on_mode_button(self, side: str, mode: int) -> None:
        """按钮切换该臂控制模式；从增量切回 0 时重新 APPROACH 平滑接近。"""
        if self._arm_mode[side] == mode:
            return  # 已在该模式，忽略重复按键

        self.get_logger().info(
            f"button[{mode}] → {side} 臂模式 {self._arm_mode[side]} → {mode}")
        self._arm_mode[side] = mode
        self._delta_last_pub[side] = None  # 切换瞬间重置节流，保证首帧必发

        if mode == 0:
            # 增量 → 正常：重新 MoveIt 平滑接近主端关节值
            self._enter_approach()
        else:
            # 正常/增量 → 增量：该臂退出 APPROACH（增量目标接管）
            self._active_approach_arms.discard(side)
            if self._state == ST_APPROACH and not self._active_approach_arms:
                self._enter_direct()

    # ── 状态机 ──

    def _enter_approach(self) -> None:
        """进入 APPROACH：停止直控臂指令，将遥操值作为 MoveIt 目标发布。

        仅 mode==0 的臂进入接近（delta 臂保持增量控制，不参与接近）。
        """
        self._state = ST_APPROACH
        self._approach_start = time.monotonic()
        self._last_sent_target = {"l": None, "r": None}
        self._delivered = {"l": False, "r": False}
        self._active_approach_arms = {
            s for s, m in self._arm_mode.items() if m == 0}

        if not self._active_approach_arms:
            # 双臂均为增量模式 → 无需接近任何人
            self._enter_direct()
            return

        self.get_logger().info(
            f"遥操开始 → APPROACH（臂 {sorted(self._active_approach_arms)} 接近中）")
        self._send_joint_targets()

    def _enter_direct(self) -> None:
        """进入 DIRECT：恢复以遥操值直接控制。"""
        self._state = ST_DIRECT
        self._active_approach_arms.clear()
        self.get_logger().info("已到达遥操值 → DIRECT 直控")

    def _send_joint_targets(self) -> None:
        """把当前遥操关节值发布为 joint_target（仅 APPROACH 中的臂，供 plan_node 规划）。"""
        latest = self._latest
        if latest is None:
            return

        left, right = self._teleop_arm_values(latest)
        for side, values in (("l", left), ("r", right)):
            if side in self._active_approach_arms:
                self._send_arm_target(side, values)

    def _send_arm_target(self, side: str, values: list[float]) -> None:
        """发布单臂遥操关节目标，并记录发送值（供跟随/到达判定）。"""
        msg = JointState()
        msg.name = MOVEIT_ARM_JOINTS[side]
        msg.position = list(values)
        (self._pub_left_target if side == "l"
         else self._pub_right_target).publish(msg)
        self._last_sent_target[side] = list(values)

    def _check_approach(self) -> None:
        """检查定时器：跟随重发 / 到达判定 / 超时兜底 / 数据中断检测。"""
        now = time.monotonic()

        if self._state == ST_APPROACH:
            latest = self._latest
            if latest is None:
                return
            if not self._active_approach_arms:
                self._enter_direct()
                return
            left, right = self._teleop_arm_values(latest)
            values = {"l": left, "r": right}

            # 1) 超时兜底：规划不可达/无规划方时强制切换直控
            if now - self._approach_start > self._approach_timeout:
                self.get_logger().warn(
                    f"APPROACH 超过 {self._approach_timeout}s 未到达，"
                    f"强制切换 DIRECT（当前偏差可能较大，注意观察）")
                self._enter_direct()
                return

            # 2) 目标送达与跟随（逐臂）：
            #    - 首帧丢失（plan_node 未就绪的启动竞态）→ 持续补发直到发现订阅者
            #    - 已发现订阅者但未确认送达 → 再补发一帧（reliable QoS 下
            #      已连接的帧不丢失，此后可放心只按阈值重发）
            #    - 已送达 → 仅当操作者移动超阈值时重发（跟随）
            for side in list(self._active_approach_arms):
                pub = self._pub_left_target if side == "l" else self._pub_right_target
                subs = pub.get_subscription_count()
                if (self._last_sent_target[side] is None
                        or subs == 0 or not self._delivered[side]):
                    self._send_arm_target(side, values[side])
                    if subs > 0:
                        self._delivered[side] = True
                if subs == 0 and \
                        time.monotonic() - self._last_subs_log > 3.0:
                    self._last_subs_log = time.monotonic()
                    self.get_logger().warn(
                        f"[{side}] joint_target 订阅者数=0（持续补发）")
                else:
                    deviation = max(
                        abs(t - s)
                        for t, s in zip(values[side], self._last_sent_target[side]))
                    if deviation > self._retarget_dev:
                        self._send_arm_target(side, values[side])

            # 3) 到达判定：每臂 7 关节均接近"已发送目标"（接近期间主端
            #    移动时，判定用最新遥操值会永远追不上导致无法切 DIRECT，
            #    故比较轨迹实际执行的目标 _last_sent_target；主端跟随由
            #    上面的重发逻辑负责，切 DIRECT 后由直控接管）
            if all(self._arm_arrived(side, self._last_sent_target[side])
                   for side in self._active_approach_arms):
                self._enter_direct()

        elif self._state == ST_DIRECT:
            # 遥操数据中断 → 回到 WAIT，下次数据重新 APPROACH
            if now - self._last_teleop_time > self._gap_timeout:
                self.get_logger().info("遥操数据中断 → WAIT")
                self._state = ST_WAIT
                self._last_sent_target = {"l": None, "r": None}
                self._active_approach_arms.clear()
                self._delta_last_pub = {"l": None, "r": None}  # 恢复后首帧必发

    def _arm_arrived(self, side: str, target_values: list[float]) -> bool:
        """单臂 7 关节是否均接近目标（到达判定）。"""
        names = MOVEIT_ARM_JOINTS[side]
        if not all(n in self._joint_positions for n in names):
            return False
        return max(
            abs(self._joint_positions[n] - t)
            for n, t in zip(names, target_values)) < self._tolerance

    # ── 定时发布 ──

    def _publish_all(self) -> None:
        latest = self._latest

        # 键盘模式：即使遥操设备未连接，仍可发布手势
        if self._gesture_source == "keyboard":
            self._pub_gesture.publish(self._build_keyboard_gesture_msg())

        if latest is None:
            return

        # 臂指令：APPROACH 期间不发布（由 trac_node 独占执行 MoveIt 轨迹）；
        # delta 臂（mode!=0）不发布直控（由 trac_node 执行增量轨迹）
        if self._state != ST_APPROACH:
            if self._arm_mode["l"] == 0:
                self._pub_left_arm.publish(self._build_arm_msg(latest.left_arm))
            if self._arm_mode["r"] == 0:
                self._pub_right_arm.publish(self._build_arm_msg(latest.right_arm))

        # 身体（仅腰部 yaw）
        self._pub_body.publish(self._build_body_msg(latest.waist))

        # 手势（scroll → ID, trigger → range，仅遥操模式）
        if self._gesture_source != "keyboard":
            self._pub_gesture.publish(self._build_gesture_msg(
                latest.left_scroll, latest.right_scroll,
                float(latest.left_trigger), float(latest.right_trigger),
            ))

    # ── 增量模式发布（mode 1/2）──

    def _publish_delta_all(self) -> None:
        """delta 定时器：为增量模式臂发布组合增量目标（节流+死区）。"""
        latest = self._latest
        if latest is None or self._state == ST_WAIT:
            return

        for side in ("l", "r"):
            if self._arm_mode[side] in (1, 2) and side not in self._active_approach_arms:
                self._publish_delta_arm(side, self._arm_mode[side], latest)

    def _publish_delta_arm(self, side: str, mode: int, latest: TiansuoTeleop) -> None:
        """发布单臂增量目标；与上次发布之差小于死区则不发（回中必发一次零）。"""
        joystick = latest.left_joystick if side == "l" else latest.right_joystick
        raw_x = float(joystick[0])  # 死区处理前原始轴值（供串扰排查日志）
        raw_y = float(joystick[1])
        jx = 0.0 if abs(raw_x) < self._joy_deadzone else raw_x
        jy = 0.0 if abs(raw_y) < self._joy_deadzone else raw_y

        if mode == 1:
            # 摇杆[0] → x 增量, 摇杆[1] → y 增量
            dx, dy, dz, djoint = (
                jx * self._scale_pose, jy * self._scale_pose, 0.0, 0.0)
            joint_name = ""
        else:  # mode == 2
            # 摇杆[0] → z 增量, 摇杆[1] → 最后一个关节 (wrist_roll) 增量
            dx, dy, dz, djoint = (
                0.0, 0.0, jx * self._scale_pose, jy * self._scale_joint)
            joint_name = f"wrist_roll_{side}_joint"

        prev = self._delta_last_pub[side]
        if prev is not None and max(
                abs(dx - prev[0]), abs(dy - prev[1]),
                abs(dz - prev[2]), abs(djoint - prev[3])) < self._pub_deadzone:
            return  # 节流；回中时上次非零 → 差大 → 必发一次零增量停住

        msg = DeltaPoseJoint()
        msg.pose.header.stamp = self.get_clock().now().to_msg()
        msg.pose.header.frame_id = "base"
        msg.pose.pose.position.x = dx
        msg.pose.pose.position.y = dy
        msg.pose.pose.position.z = dz
        msg.pose.pose.orientation.w = 1.0  # 单位四元数 = 无旋转增量
        if joint_name:
            msg.joints.name = [joint_name]
            msg.joints.position = [float(djoint)]

        self._pub_delta[side].publish(msg)
        self._delta_last_pub[side] = (dx, dy, dz, djoint)

        if mode == 2:
            # 排查摇杆串扰：打印原始轴值（z 增量由摇杆[0]驱动，wrist_roll 由摇杆[1]）
            self.get_logger().info(
                f"[{side}] mode2 摇杆 raw=({raw_x:.3f}, {raw_y:.3f}) "
                f"→ dz={dz:.3f} djoint={djoint:.3f}")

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

        scroll → gesture_id: 0 ~ N-1（N 为 f2_gestures.yaml 手势数）
        trigger (0~1) → range
        """
        msg = GesturesMsg()

        msg.left_gesture = self._scroll_to_gesture_id(left_scroll)
        msg.right_gesture = self._scroll_to_gesture_id(right_scroll)
        msg.left_range = float(left_trigger)
        msg.right_range = float(right_trigger)

        return msg

    def _scroll_to_gesture_id(self, scroll: int) -> int:
        """将 scroll 值映射到手势 ID (0 ~ N-1)。"""
        return int(scroll) % self._num_gestures


    # ── 键盘手势方法 ──

    def _init_keyboard(self) -> None:
        """加载键盘键位配置，构建反向映射表，启动后台输入线程。"""
        hand_share = get_package_share_directory("hand")
        kb_path = os.path.join(hand_share, "config", "keyboard_gesture.yaml")
        with open(kb_path, "r") as f:
            kb_config = yaml.safe_load(f)
        kb = kb_config.get("keyboard_gesture", {})

        for side in ("left", "right"):
            side_cfg = kb.get(side, {})
            for action in ("prev_gesture", "next_gesture", "toggle_grip"):
                char = side_cfg.get(action)
                if char is not None:
                    self._key_map[str(char)] = (side, action)

        self.get_logger().info(
            f"键盘手势已启用 | {len(self._key_map)} 个按键映射: "
            f"{dict(self._key_map)}")

        self._key_thread_running = True
        threading.Thread(target=self._keyboard_thread, daemon=True).start()

    def _keyboard_thread(self) -> None:
        """后台线程：非阻塞读取 stdin 单字符，分发给 _on_keypress。"""
        fd = sys.stdin.fileno()
        old_settings = termios.tcgetattr(fd)
        try:
            tty.setraw(fd)
            while self._key_thread_running and rclpy.ok():
                r, _, _ = select.select([sys.stdin], [], [], 0.1)
                if r:
                    char = sys.stdin.read(1)
                    if char == '\x03':  # Ctrl-C
                        raise KeyboardInterrupt
                    self._on_keypress(char)
        except (KeyboardInterrupt, EOFError):
            pass
        finally:
            termios.tcsetattr(fd, termios.TCSADRAIN, old_settings)

    def _on_keypress(self, char: str) -> None:
        """处理单个按键：查询 key_map，更新手势 ID 或开合状态。"""
        entry = self._key_map.get(char)
        if entry is None:
            return
        side, action = entry

        if action == "prev_gesture":
            self._key_gesture_id[side] = (
                self._key_gesture_id[side] - 1) % self._num_gestures
            self.get_logger().info(
                f"[键盘] {side} 手势 → {self._key_gesture_id[side]}",
                throttle_duration_sec=0.5)
        elif action == "next_gesture":
            self._key_gesture_id[side] = (
                self._key_gesture_id[side] + 1) % self._num_gestures
            self.get_logger().info(
                f"[键盘] {side} 手势 → {self._key_gesture_id[side]}",
                throttle_duration_sec=0.5)
        elif action == "toggle_grip":
            old = self._key_grip[side]
            self._key_grip[side] = 1.0 if old < 0.5 else 0.0
            self.get_logger().info(
                f"[键盘] {side} grip {old:.0f} → {self._key_grip[side]:.0f}",
                throttle_duration_sec=0.5)

    def _build_keyboard_gesture_msg(self) -> GesturesMsg:
        """从键盘状态构建 GesturesMsg。"""
        msg = GesturesMsg()
        msg.left_gesture = self._key_gesture_id["left"]
        msg.right_gesture = self._key_gesture_id["right"]
        msg.left_range = self._key_grip["left"]
        msg.right_range = self._key_grip["right"]
        return msg


def main(args=None):
    rclpy.init(args=args)
    node = TeleopNode()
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
