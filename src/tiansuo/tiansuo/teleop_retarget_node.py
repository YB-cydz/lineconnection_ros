#!/usr/bin/env python3
"""
teleop_retarget_node — 固定方位角遥操作节点
=============================================
订阅 ``/master_device/state`` (TiansuoTeleop)，将遥操作数据映射为仿真
控制话题和手势指令。与 teleop_node 的区别：支持"固定方位角"重定向模式
（左右臂独立，最新按下者胜）。

两种控制模式（每臂独立）:
    button[3] 或程序启动 → 正常遥操作（DIRECT）：主臂 7 关节值直控
    button[0]           → 固定方位角（RETARGET）：
        主臂关节值 → 本地 MuJoCo 正解（从臂 MJCF 同构近似，无服务往返）
        → 末端位置 + yaml 固定四元数 → MoveIt /compute_ik (KDL) 逆解
        → FK 校验（/compute_fk，位置超差补偿重试一次）
        → 插值逐拍发布 /joint_command/<arm>

遥操作开始前（含数据中断后重连、模式切换）:
    APPROACH — 双臂先经 MoveIt 规划（joint_target → plan_node）缓慢接近
    主臂关节值，到达后进入控制态，避免瞬移 snap 撞到障碍物。

节流策略（RETARGET 跟随）:
    主端末端位置变化 < pos_change_threshold 或上次 IK 请求未返回时跳过
    本帧；IK 求解失败保持当前目标，下帧重试。

配置从 ``tiansuo/config/sim_ctrl.yaml`` 读取（retarget 段 + approach 段）。

话题:
    订阅:
        /master_device/state  (TiansuoTeleop) — 主端设备完整状态
        /joint_states         (JointState)    — 仿真当前状态（到达判定）
    发布:
        /joint_command/left_arm   (ArmJoints)  — 左臂 7 关节
        /joint_command/right_arm  (ArmJoints)  — 右臂 7 关节
        /joint_command/body       (BodyJoints) — 腰部 (waist_yaw)
        /gesture_cmd              (GesturesMsg) — 手势指令
        left_arm/joint_target     (JointState)  — 左臂遥操关节目标（APPROACH → plan_node）
        right_arm/joint_target    (JointState)  — 右臂遥操关节目标（APPROACH → plan_node）

用法:
    ros2 run tiansuo teleop_retarget_node
"""

import math
import os
import time
import xml.etree.ElementTree as ET

import mujoco
import numpy as np
import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from rclpy.node import Node

from msgs.msg import ArmJoints, BodyJoints, GesturesMsg, TiansuoTeleop
from sensor_msgs.msg import JointState
from moveit_msgs.srv import GetPositionFK, GetPositionIK
from geometry_msgs.msg import PoseStamped, Point, Quaternion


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

# ── MoveIt / MJCF 关节名（与 plan_node.py 的 LEFT/RIGHT_ARM_JOINTS 一致）──
MOVEIT_ARM_JOINTS = {
    "l": [f"{name}_l_joint" for name in ARM_FIELDS],
    "r": [f"{name}_r_joint" for name in ARM_FIELDS],
}

# ── 每臂控制模式 ──
MODE_DIRECT = 0    # 正常遥操作（主臂值直控）
MODE_RETARGET = 1  # 固定方位角（FK → IK）

# ── 按钮映射 ──
BTN_RETARGET = 0   # button[0] → 固定方位角模式
BTN_DIRECT = 3     # button[3] → 正常遥操作

# ── 控制状态 ──
ST_WAIT = "WAIT"           # 等待遥操数据
ST_APPROACH = "APPROACH"   # MoveIt 缓慢接近遥操目标
ST_CTRL = "CTRL"           # 控制态（按各臂模式直控 / retarget）


def _load_config() -> dict:
    """从 tiansuo share 目录加载 sim_ctrl.yaml。"""
    share = get_package_share_directory("tiansuo")
    path = os.path.join(share, "config", "sim_ctrl.yaml")
    with open(path, "r") as f:
        config = yaml.safe_load(f)
    return config.get("sim_ctrl", {})


def _default_orientation(fixed: list[float]) -> Quaternion:
    """从配置读取固定四元数 [x,y,z,w]，缺失/非法时回退单位四元数。"""
    if len(fixed) >= 4:
        q = Quaternion(
            x=float(fixed[0]), y=float(fixed[1]),
            z=float(fixed[2]), w=float(fixed[3]))
        norm = math.sqrt(q.x ** 2 + q.y ** 2 + q.z ** 2 + q.w ** 2)
        if norm > 1e-9:
            q.x /= norm
            q.y /= norm
            q.z /= norm
            q.w /= norm
            return q
    return Quaternion(x=0.0, y=0.0, z=0.0, w=1.0)


# ═══════════════════════════════════════════════════════════════
# MasterArmFK — 主端遥操臂正解（从臂 MJCF 同构近似）
# ═══════════════════════════════════════════════════════════════

class MasterArmFK:
    """主端遥操臂正解。

    仓库中无主端臂运动学模型文件，主从 7 轴同构（直控一一对应），
    故用从臂 MJCF（tianyi2_with_camera.xml）本地计算主端末端位置：
    将主臂 14 关节值写入 qpos → mj_forward → 读 tcp_link 位置。
    纯本地计算（微秒级），不依赖 MoveIt 服务往返，可随 50 Hz 遥操流实时跟随。
    """

    def __init__(self, xml_path: str):
        self._model = mujoco.MjModel.from_xml_path(xml_path)
        self._data = mujoco.MjData(self._model)

        # 关节 id 缓存（14 个臂关节；找不到即模型不匹配，启动时报错）
        self._jnt_ids: dict[str, int] = {}
        for side in ("l", "r"):
            for name in MOVEIT_ARM_JOINTS[side]:
                jid = mujoco.mj_name2id(
                    self._model, mujoco.mjtObj.mjOBJ_JOINT, name)
                if jid < 0:
                    raise ValueError(f"MJCF 缺少关节 {name}")
                self._jnt_ids[name] = jid

        # 末端参考 body id：MJCF 中 tcp_link 是 fixed joint 子 link，已折叠进
        # wrist_roll_{side}_link body（tcp mesh geom 挂在其中）
        self._body_ids: dict[str, int] = {}
        for side, link in (("l", "wrist_roll_l_link"), ("r", "wrist_roll_r_link")):
            bid = mujoco.mj_name2id(
                self._model, mujoco.mjtObj.mjOBJ_BODY, link)
            if bid < 0:
                raise ValueError(f"MJCF 缺少腕部 body {link}")
            self._body_ids[side] = bid

        # tcp_link 相对 wrist_roll 的偏移：从 MJCF 中 tcp mesh geom 的 pos 解析
        # （即 URDF left/right_tcp_joint 的 fixed origin）
        self._tcp_offsets: dict[str, np.ndarray] = {}
        root = ET.parse(xml_path).getroot()
        for side, mesh in (("l", "left_tcp_link"), ("r", "right_tcp_link")):
            for geom in root.iter("geom"):
                if geom.get("mesh") == mesh:
                    pos = geom.get("pos", "0 0 0").split()
                    self._tcp_offsets[side] = np.array(
                        [float(v) for v in pos], dtype=float)
                    break
            if side not in self._tcp_offsets:
                raise ValueError(f"MJCF 缺少 tcp mesh geom {mesh}")

    def forward(self, left_joints: list[float],
                right_joints: list[float]) -> dict[str, tuple[float, float, float]]:
        """主臂关节角 → 双臂末端位置（base 系，MJCF world 系 = MoveIt base 系）。

        MJCF 中 world ↔ base 为单位变换（sim 场景 world 原点即机器人基座），
        与 MoveIt 的 frame_id="base" 一致，位置可直接作为 IK 目标。
        """
        for side, joints in (("l", left_joints), ("r", right_joints)):
            for name, val in zip(MOVEIT_ARM_JOINTS[side], joints):
                jid = self._jnt_ids[name]
                self._data.qpos[self._model.jnt_qposadr[jid]] = float(val)
        mujoco.mj_forward(self._model, self._data)

        out: dict[str, tuple[float, float, float]] = {}
        for side, bid in self._body_ids.items():
            # tcp = wrist_roll body 位置 + 姿态旋转 × tcp 偏移
            tcp = self._data.xpos[bid] + \
                self._data.xmat[bid].reshape(3, 3) @ self._tcp_offsets[side]
            out[side] = (float(tcp[0]), float(tcp[1]), float(tcp[2]))
        return out


# ═══════════════════════════════════════════════════════════════
# TeleopRetargetNode
# ═══════════════════════════════════════════════════════════════

class TeleopRetargetNode(Node):
    """遥操作数据 → 仿真控制桥接节点（含固定方位角重定向模式）。"""

    def __init__(self):
        super().__init__("teleop_retarget_node")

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

        # ── approach（先 MoveIt 缓慢接近再进入控制态）配置（同 teleop_node）──
        ap = config.get("approach", {})
        self._approach_enabled = bool(ap.get("enabled", True))
        self._tolerance = float(ap.get("tolerance", 0.05))
        self._retarget_dev = float(ap.get("retarget_deviation", 0.15))
        self._check_period = float(ap.get("check_period", 0.5))
        self._approach_timeout = float(ap.get("timeout", 120.0))
        self._gap_timeout = float(ap.get("gap_timeout", 2.0))

        # ── retarget（固定方位角模式）配置 ──
        rt = config.get("retarget", {})
        self._fixed_orientation = _default_orientation(
            rt.get("fixed_orientation", []))
        self._pos_change_threshold = float(rt.get("pos_change_threshold", 0.005))
        self._ik_request_timeout = float(rt.get("ik_request_timeout", 0.5))
        self._pose_tolerance = float(rt.get("pose_tolerance", 0.005))
        self._interp_step_rad = float(rt.get("interp_step_rad", 0.05))
        self._interp_interval = float(rt.get("interp_interval", 0.02))

        # ── 主端 FK（本地 MuJoCo，从臂 MJCF 同构近似）──
        self._fk = self._load_fk()

        # ── 状态机 ──
        self._state = ST_WAIT if self._approach_enabled else ST_CTRL
        self._approach_start: float = 0.0
        self._last_teleop_time: float = 0.0

        # ── 每臂模式: MODE_DIRECT / MODE_RETARGET（启动为正常遥操作）──
        self._arm_mode = {"l": MODE_DIRECT, "r": MODE_DIRECT}
        self._btn_prev = {"l": [False] * 5, "r": [False] * 5}  # 上升沿缓存

        # ── APPROACH 状态（双臂均接近主臂关节值）──
        self._last_sent_target = {"l": None, "r": None}   # 每臂 7 元素列表或 None
        self._delivered = {"l": False, "r": False}        # 每臂 joint_target 送达标志
        self._active_approach_arms: set[str] = set()

        # ── RETARGET IK 状态（每臂）──
        self._ik_pending = {"l": False, "r": False}       # 在途 IK 请求
        self._last_req_pos = {"l": None, "r": None}       # 上次请求 IK 时的主端末端位置
        self._last_sol_pos = {"l": None, "r": None}       # 上次成功 IK 解的末端位置（跟随判定）
        self._interp_timer: dict[str, rclpy.timer.Timer] = {}
        self._interp_base: dict[str, list[float]] = {}
        self._interp_target: dict[str, list[float]] = {}
        self._interp_step: dict[str, int] = {}
        self._interp_total: dict[str, int] = {}

        # ── 最新数据缓存 ──
        self._latest: TiansuoTeleop | None = None
        self._joint_positions: dict[str, float] = {}

        # ── 订阅 ──
        self._sub = self.create_subscription(
            TiansuoTeleop, "/master_device/state", self._on_teleop, 10)
        self._sub_joint_state = self.create_subscription(
            JointState, "/joint_states", self._on_joint_state, 10)

        # ── IK / FK 服务客户端 ──
        self._ik_client = self.create_client(GetPositionIK, "/compute_ik")
        self._fk_client = self.create_client(GetPositionFK, "/compute_fk")

        # ── 发布器 ──
        self._pub_left_arm = self.create_publisher(
            ArmJoints, "/joint_command/left_arm", 10)
        self._pub_right_arm = self.create_publisher(
            ArmJoints, "/joint_command/right_arm", 10)
        self._pub_body = self.create_publisher(
            BodyJoints, "/joint_command/body", 10)
        self._pub_gesture = self.create_publisher(
            GesturesMsg, "/gesture_cmd", 10)
        self._pub_target = {
            "l": self.create_publisher(
                JointState, "left_arm/joint_target", 10),
            "r": self.create_publisher(
                JointState, "right_arm/joint_target", 10),
        }

        # ── 定时发布 ──
        period = 1.0 / pub_rate
        self._timer = self.create_timer(period, self._publish_all)

        # ── approach 检查定时器（到达判定 / 目标跟随 / 超时 / 中断检测）──
        if self._approach_enabled:
            self._check_timer = self.create_timer(
                self._check_period, self._check_approach)

        self.get_logger().info(
            f"teleop_retarget_node 已就绪 | "
            f"/master_device/state → 3 路 sim 指令 + 手势 @ {pub_rate} Hz | "
            f"手势数={self._num_gestures} | "
            f"approach={self._approach_enabled} | "
            f"固定方位=({self._fixed_orientation.x:.3f}, "
            f"{self._fixed_orientation.y:.3f}, "
            f"{self._fixed_orientation.z:.3f}, "
            f"{self._fixed_orientation.w:.3f})"
        )

    def _load_fk(self) -> MasterArmFK:
        """加载主端 FK 模型：workspace 根 robot_model/tianyi2_with_camera.xml。

        与 sim_node 默认路径算法一致（share 目录上溯 4 级到工作空间根），
        不依赖绝对路径。
        """
        share = get_package_share_directory("tiansuo")
        ws_root = os.path.abspath(os.path.join(share, "..", "..", "..", ".."))
        xml_path = os.path.join(ws_root, "robot_model", "tianyi2_with_camera.xml")
        if not os.path.exists(xml_path):
            raise FileNotFoundError(f"主端 FK 模型不存在: {xml_path}")
        self.get_logger().info(f"主端 FK 模型: {xml_path}")
        return MasterArmFK(xml_path)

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
        """上升沿检测左右手 button[0]/button[3]（索引 0/3），最新按下者胜。"""
        for side, btn in (("l", msg.left_button), ("r", msg.right_button)):
            for i in (BTN_RETARGET, BTN_DIRECT):
                if bool(btn[i]) and not self._btn_prev[side][i]:
                    self._on_mode_button(side, i)
            self._btn_prev[side] = [bool(b) for b in btn]

    def _on_mode_button(self, side: str, btn_idx: int) -> None:
        """按钮切换该臂控制模式；模式切换后重新 APPROACH 平滑接近主臂值。"""
        new_mode = (MODE_RETARGET if btn_idx == BTN_RETARGET
                    else MODE_DIRECT)
        if self._arm_mode[side] == new_mode:
            return  # 已在该模式，忽略重复按键

        mode_name = "固定方位角" if new_mode == MODE_RETARGET else "正常遥操作"
        self.get_logger().info(
            f"button[{btn_idx}] → {side} 臂 {mode_name}（{self._arm_mode[side]} → {new_mode}）")
        self._arm_mode[side] = new_mode
        self._last_req_pos[side] = None  # 切换后首帧必发

        if self._state != ST_WAIT:
            self._enter_approach()  # 双臂重新接近主臂关节值，避免 snap

    # ── 状态机 ──

    def _enter_approach(self) -> None:
        """进入 APPROACH：停止臂指令直发，将遥操值作为 MoveIt 目标发布。"""
        self._state = ST_APPROACH
        self._approach_start = time.monotonic()
        self._last_sent_target = {"l": None, "r": None}
        self._delivered = {"l": False, "r": False}
        self._active_approach_arms = {"l", "r"}  # 双臂均先复位至主臂值

        self.get_logger().info("遥操开始/模式切换 → APPROACH（双臂接近主臂值）")
        self._send_joint_targets()

    def _enter_ctrl(self) -> None:
        """进入控制态：各臂按自身模式（直控 / 固定方位角）发布。"""
        self._state = ST_CTRL
        self._active_approach_arms.clear()
        modes = {s: "直控" if m == MODE_DIRECT else "固定方位角"
                 for s, m in self._arm_mode.items()}
        self.get_logger().info(f"已到达遥操值 → CTRL（{modes}）")

    def _send_joint_targets(self) -> None:
        """把当前遥操关节值发布为 joint_target（供 plan_node 规划）。"""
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
        self._pub_target[side].publish(msg)
        self._last_sent_target[side] = list(values)

    def _check_approach(self) -> None:
        """检查定时器：跟随重发 / 到达判定 / 超时兜底 / 数据中断检测。"""
        now = time.monotonic()

        if self._state == ST_APPROACH:
            latest = self._latest
            if latest is None:
                return
            if not self._active_approach_arms:
                self._enter_ctrl()
                return
            left, right = self._teleop_arm_values(latest)
            values = {"l": left, "r": right}

            # 1) 超时兜底：规划不可达/无规划方时强制切换控制态
            if now - self._approach_start > self._approach_timeout:
                self.get_logger().warn(
                    f"APPROACH 超过 {self._approach_timeout}s 未到达，"
                    f"强制切换 CTRL（当前偏差可能较大，注意观察）")
                self._enter_ctrl()
                return

            # 2) 目标送达与跟随（逐臂）：
            #    - 首帧丢失（plan_node 未就绪的启动竞态）→ 持续补发直到发现订阅者
            #    - 已发现订阅者但未确认送达 → 再补发一帧（reliable QoS 下
            #      已连接的帧不丢失，此后可放心只按阈值重发）
            #    - 已送达 → 仅当操作者移动超阈值时重发（跟随）
            for side in list(self._active_approach_arms):
                pub = self._pub_target[side]
                subs = pub.get_subscription_count()
                if (self._last_sent_target[side] is None
                        or subs == 0 or not self._delivered[side]):
                    self._send_arm_target(side, values[side])
                    if subs > 0:
                        self._delivered[side] = True
                else:
                    deviation = max(
                        abs(t - s)
                        for t, s in zip(values[side], self._last_sent_target[side]))
                    if deviation > self._retarget_dev:
                        self._send_arm_target(side, values[side])

            # 3) 到达判定：每臂 7 关节均接近"已发送目标"（接近期间主端
            #    移动时，判定用最新遥操值会永远追不上导致无法切 CTRL，
            #    故比较轨迹实际执行的目标 _last_sent_target；主端跟随由
            #    上面的重发逻辑负责，切 CTRL 后由各臂模式控制接管）
            if all(self._arm_arrived(side, self._last_sent_target[side])
                   for side in self._active_approach_arms):
                self._enter_ctrl()

        elif self._state == ST_CTRL:
            # 遥操数据中断 → 回到 WAIT，下次数据重新 APPROACH
            if now - self._last_teleop_time > self._gap_timeout:
                self.get_logger().info("遥操数据中断 → WAIT")
                self._state = ST_WAIT
                self._last_sent_target = {"l": None, "r": None}
                self._active_approach_arms.clear()
                self._last_req_pos = {"l": None, "r": None}  # 恢复后首帧必发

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
        if latest is None:
            return

        # 臂指令：APPROACH 期间不发布（由 trac_node 独占执行 MoveIt 轨迹）
        if self._state != ST_APPROACH:
            for side, joints in (("l", latest.left_arm), ("r", latest.right_arm)):
                if self._arm_mode[side] == MODE_DIRECT:
                    (self._pub_left_arm if side == "l"
                     else self._pub_right_arm).publish(
                        self._build_arm_msg(joints))
                else:
                    self._maybe_request_retarget(side, latest)

        # 身体（仅腰部 yaw）
        self._pub_body.publish(self._build_body_msg(latest.waist))

        # 手势（scroll → ID, trigger → range）
        self._pub_gesture.publish(self._build_gesture_msg(
            latest.left_scroll, latest.right_scroll,
            float(latest.left_trigger), float(latest.right_trigger),
        ))

    # ── RETARGET：FK → IK → FK 校验 → 插值发布 ──

    def _maybe_request_retarget(self, side: str, latest: TiansuoTeleop) -> None:
        """固定方位角模式主流程（节流）：主臂关节 → FK → 位置变化超阈值
        且无在途请求时发起 IK。
        """
        if self._ik_pending[side]:
            return  # 上次请求未返回，跳过本帧

        # 主端 FK：一次 forward 算双臂，另一臂位置顺带缓存（供其下次使用）
        left_joints, right_joints = self._teleop_arm_values(latest)
        positions = self._fk.forward(left_joints, right_joints)
        pos = positions[side]

        # 节流：位置未变化超阈值（且已有成功解）→ 跳过
        last = self._last_req_pos[side]
        if last is not None and self._last_sol_pos[side] is not None:
            if math.dist(last, pos) < self._pos_change_threshold:
                return

        target = PoseStamped()
        target.header.stamp = self.get_clock().now().to_msg()
        target.header.frame_id = "base"
        target.pose.position = Point(x=pos[0], y=pos[1], z=pos[2])
        target.pose.orientation = self._fixed_orientation
        self._last_req_pos[side] = pos

        self._request_ik(side, target)

    def _request_ik(self, side: str, target: PoseStamped,
                    retried: bool = False) -> None:
        """异步调用 /compute_ik（目标位姿 → 关节解）。"""
        if not self._ik_client.wait_for_service(timeout_sec=0.5):
            self.get_logger().warn(f"[{side}] /compute_ik 服务不可用，跳过")
            return

        req = GetPositionIK.Request()
        req.ik_request.group_name = "left_arm" if side == "l" else "right_arm"
        req.ik_request.pose_stamped = target
        req.ik_request.robot_state.is_diff = True  # 以当前规划场景状态为种子
        req.ik_request.timeout.sec = int(self._ik_request_timeout)
        req.ik_request.avoid_collisions = True
        self._ik_pending[side] = True

        future = self._ik_client.call_async(req)
        future.add_done_callback(
            lambda f, s=side, ps=target, r=retried:
                self._on_ik_result(f, s, ps, r))

    def _on_ik_result(self, future, side: str, p: PoseStamped,
                      retried: bool) -> None:
        """IK 响应处理：解出 7 关节解后先 FK 校验，再经插值发布。"""
        self._ik_pending[side] = False
        if not future.done() or future.result() is None:
            self.get_logger().warn(f"[{side}] IK 无响应，跳过")
            return
        resp = future.result()
        if resp.error_code.val != 1:
            self.get_logger().warn(
                f"[{side}] IK 求解失败 (error_code.val={resp.error_code.val})，"
                f"保持当前目标，下帧重试")
            return

        solution = resp.solution.joint_state
        sol_positions = {n: v for n, v in zip(solution.name, solution.position)}
        targets = [sol_positions.get(n, 0.0) for n in MOVEIT_ARM_JOINTS[side]]

        # FK 校验 IK 解的实际末端位置（KDL 求解可能牺牲位置精度）
        self._verify_fk(side, p, targets, retried)

    def _verify_fk(self, side: str, p: PoseStamped, targets: list[float],
                   retried: bool) -> None:
        """异步调 /compute_fk 验证解的实际末端位置，结果进 _on_fk_result。"""
        if not self._fk_client.wait_for_service(timeout_sec=0.5):
            # FK 服务不可用 → 跳过校验直接发布
            self._publish_interpolated(side, p, targets)
            return
        link = "left_tcp_link" if side == "l" else "right_tcp_link"
        req = GetPositionFK.Request()
        req.header.stamp = self.get_clock().now().to_msg()
        req.header.frame_id = "base"
        req.fk_link_names = [link]
        req.robot_state.joint_state.name = MOVEIT_ARM_JOINTS[side]
        req.robot_state.joint_state.position = targets
        fk_future = self._fk_client.call_async(req)
        fk_future.add_done_callback(
            lambda f, s=side, ps=p, t=targets, r=retried:
                self._on_fk_result(f, s, ps, t, r))

    def _on_fk_result(self, future, side: str, p: PoseStamped,
                      targets: list[float], retried: bool) -> None:
        """FK 校验结果：位置偏差超容差且未重试过 → 补偿目标位姿重试 IK 一次。"""
        if not future.done() or future.result() is None:
            self._publish_interpolated(side, p, targets)
            return
        resp = future.result()
        if resp.error_code.val != 1 or not resp.pose_stamped:
            self._publish_interpolated(side, p, targets)
            return

        fk_pose = resp.pose_stamped[0].pose
        dp = p.pose.position
        err = math.sqrt(
            (fk_pose.position.x - dp.x) ** 2
            + (fk_pose.position.y - dp.y) ** 2
            + (fk_pose.position.z - dp.z) ** 2)

        if err > self._pose_tolerance:
            if not retried:
                # 位置补偿重试：目标位置 += (目标 - 解实际位置)，朝向不变，
                # 重新求解一次，从机制上阻断漂移累积
                retry_target = PoseStamped()
                retry_target.header.stamp = self.get_clock().now().to_msg()
                retry_target.header.frame_id = p.header.frame_id
                retry_target.pose.position = Point(
                    x=dp.x + (dp.x - fk_pose.position.x),
                    y=dp.y + (dp.y - fk_pose.position.y),
                    z=dp.z + (dp.z - fk_pose.position.z),
                )
                retry_target.pose.orientation = p.pose.orientation
                self.get_logger().warn(
                    f"[{side}] IK 末端位置误差 {err:.4f} m > "
                    f"{self._pose_tolerance} m，补偿重试")
                self._request_ik(side, retry_target, retried=True)
                return
            self.get_logger().warn(
                f"[{side}] IK 末端位置误差 {err:.4f} m > "
                f"{self._pose_tolerance} m（重试后仍超差）")

        # 跟随判定基准推进（成功解的位置，供下一帧节流比较）
        self._last_sol_pos[side] = (dp.x, dp.y, dp.z)
        self._publish_interpolated(side, p, targets)

    # ── 插值发布（同 ik_node 机制）──

    def _cancel_interp(self, side: str) -> None:
        """取消该臂进行中的插值序列（新序列/直接发布前调用）。"""
        timer = self._interp_timer.get(side)
        if timer is not None:
            timer.destroy()
            self._interp_timer[side] = None

    def _publish_interpolated(self, side: str, p: PoseStamped,
                              targets: list[float]) -> None:
        """按最大角度差决定插值步数并逐拍发布（基准：反馈当前值）。"""
        # 基准：反馈当前值（/joint_states 缓存），缺失关节直接以目标起步
        current = [
            self._joint_positions.get(n, t)
            for n, t in zip(MOVEIT_ARM_JOINTS[side], targets)
        ]

        # 按最大角度差决定插值次数
        max_delta = max(abs(t - c) for c, t in zip(current, targets))
        n = max(1, math.ceil(max_delta / self._interp_step_rad))

        if n == 1:
            # 直接发布也必须取消进行中的旧插值，否则精确目标会被
            # 旧序列的中间点覆盖（命令回跳）
            self._cancel_interp(side)
            self._publish_arm_values(side, targets)
            return

        # 新序列：取消未发完的旧插值，从最新反馈值重新插值
        self._cancel_interp(side)
        self._interp_base[side] = current
        self._interp_target[side] = targets
        self._interp_step[side] = 0
        self._interp_total[side] = n
        self._interp_timer[side] = self.create_timer(
            self._interp_interval, lambda: self._on_interp_tick(side))

        self.get_logger().info(
            f"[{side}] IK 解 最大角度差 {max_delta:.3f} rad → {n} 步插值 "
            f"目标位姿 ({p.pose.position.x:.3f}, {p.pose.position.y:.3f}, "
            f"{p.pose.position.z:.3f})"
        )

    def _on_interp_tick(self, side: str) -> None:
        """插值定时器：发布第 k/n 步关节指令（基准 + (目标-基准)*k/n），发完销毁。"""
        base = self._interp_base.get(side)
        target = self._interp_target.get(side)
        if base is None or target is None:
            return
        k = self._interp_step[side] + 1
        n = self._interp_total[side]
        self._interp_step[side] = k
        values = [b + (t - b) * k / n for b, t in zip(base, target)]
        self._publish_arm_values(side, values)
        if k >= n:
            self._interp_timer[side].destroy()
            self._interp_timer[side] = None

    def _publish_arm_values(self, side: str, values: list[float]) -> None:
        """发布单臂 7 关节指令（values 顺序与 ARM_FIELDS 一致）。"""
        msg = ArmJoints()
        for field, v in zip(ARM_FIELDS, values):
            setattr(msg, field, float(v))
        (self._pub_left_arm if side == "l" else self._pub_right_arm).publish(msg)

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


def main(args=None):
    rclpy.init(args=args)
    node = TeleopRetargetNode()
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
