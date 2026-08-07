#!/usr/bin/env python3
"""ik_node — 遥操作组合增量（位姿+关节）专用求解节点（模式 5）。

订阅左右臂 ``delta_pose_joint`` 话题（``DeltaPoseJoint``），统一流程：

    位姿增量（可含关节增量）叠加到当前末端位姿
    → 调 ``/compute_ik`` 求解 7 关节解（无关节增量时 IK 请求的
      关节约束为空，退化为纯位姿求解）
    → 关节解经插值后发布到 ``/joint_command/<left_arm|right_arm>``

（右臂话题将 ``left_arm`` 换为 ``right_arm``，下同。）

统一经 IK 转为关节指令的原因：实测 MoveIt 对"位置球 + 关节约束"混合
goal 的目标区域采样无法命中（Invalid goal state → 超时），而纯位姿/纯关节
目标均可正常规划，故所有指令先经 IK 求解。求解结果不再走 MoveIt 规划/
轨迹执行（trac_node 插值），直接发关节指令，由仿真 PD 伺服跟到目标
（与遥操 DIRECT 直控机制一致）。

关节指令插值：计算目标值与反馈当前值（/joint_states 缓存）各关节的
角度差，取最大角度差 max_delta，插值步数 n = max(1, ceil(max_delta /
interp_step_rad))；n>1 时按 interp_interval 间隔逐拍发布第 k 步
（当前 + (目标-当前)*k/n）。基准取反馈当前值（非上次命令值）：增量目标
的语义本就是"当前位置 + 增量"，从反馈值起步保证命令单调无回退无漂移。
新 IK 解到达时未发完的插值序列被取消，重新以最新反馈值插值。

参数（默认值从 config/ik_node.yaml 读取，launch 可覆盖）:
    delta_joint_tolerance  (double, 默认 0.02) — IK 关节约束容差 (rad)
    interp_step_rad        (double, 默认 0.05) — 插值每步最大角度增量 (rad)，决定插值步数
    interp_interval        (double, 默认 0.02) — 插值两步之间的发布间隔 (s)
    pose_tolerance         (double, 默认 0.005) — IK 解末端位置校验容差 (m)
    anchor_resync_dist     (double, 默认 0.03) — 实际位置与命令锚点偏离超过此值 (m) 时重新锚定

IK 解末端位置校验：KDL 在带关节约束求解时约束优先，末端位置精度可能被
牺牲（实测 wrist_roll 微操时 TCP 位置系统性漂移）。每解出 7 关节后调
``/compute_fk`` 验证实际末端位置，与目标位姿偏差超 pose_tolerance 时
以"目标位置 += 偏差"补偿后重试一次 IK（同一约束），再超差仅告警，
从机制上阻断漂移累积。

位姿叠加锚点（命令基准）：增量叠加在"上次命令目标位姿"而非 TF 实际
位姿上——关节空间插值的中间点/PD 滞后会使实际位置偏离命令，若以实际
位置为基准，偏离被锁定进新目标并累积漂移（速度式增量无绝对锚点）。
锚点仅在首次进入增量模式、或与实际位置偏离超过 anchor_resync_dist
（期间被其他控制移动过）时用 TF 重新初始化。
"""

import math
import os

import rclpy
import yaml
from rclpy.node import Node
from rclpy.time import Time
from rclpy.duration import Duration

from geometry_msgs.msg import PoseStamped, Pose, Quaternion, Point, TransformStamped
from sensor_msgs.msg import JointState
from msgs.msg import ArmJoints, DeltaPoseJoint
from moveit_msgs.msg import Constraints, JointConstraint
from moveit_msgs.srv import GetPositionFK, GetPositionIK

import tf2_ros


# ═══════════════════════════════════════════════════════════════
# 臂关节名（与 moveit_bridge_node 中 ARM_MSG_FIELDS 保持一致）
# ═══════════════════════════════════════════════════════════════

_ARM_JOINT_FIELDS = [
    "shoulder_pitch",
    "shoulder_roll",
    "shoulder_yaw",
    "elbow_pitch",
    "elbow_yaw",
    "wrist_pitch",
    "wrist_roll",
]

LEFT_ARM_JOINTS = [f"{name}_l_joint" for name in _ARM_JOINT_FIELDS]
RIGHT_ARM_JOINTS = [f"{name}_r_joint" for name in _ARM_JOINT_FIELDS]


# ═══════════════════════════════════════════════════════════════
# 臂配置：话题 → 规划组 / 末端 link / 关节指令话题
# ═══════════════════════════════════════════════════════════════

ARM_CONFIG = {
    "left_arm": {
        "topic":     "left_arm/delta_pose_joint",
        "group":     "left_arm",
        "link":      "left_tcp_link",
        "cmd_topic": "/joint_command/left_arm",
    },
    "right_arm": {
        "topic":     "right_arm/delta_pose_joint",
        "group":     "right_arm",
        "link":      "right_tcp_link",
        "cmd_topic": "/joint_command/right_arm",
    },
}


def _load_config() -> dict:
    """从 moveit share 目录加载 ik_node.yaml（节点自行读取，不由 launch 传入）。"""
    from ament_index_python.packages import get_package_share_directory
    path = os.path.join(
        get_package_share_directory("moveit"), "config", "ik_node.yaml")
    with open(path, "r") as f:
        config = yaml.safe_load(f)
    return config.get("ik_node", {})


# ═══════════════════════════════════════════════════════════════
# 辅助函数
# ═══════════════════════════════════════════════════════════════

def _quat_multiply(q1: Quaternion, q2: Quaternion) -> Quaternion:
    """四元数乘法 q1 * q2（先应用 q2 再应用 q1）。"""
    return Quaternion(
        x=q1.w * q2.x + q1.x * q2.w + q1.y * q2.z - q1.z * q2.y,
        y=q1.w * q2.y - q1.x * q2.z + q1.y * q2.w + q1.z * q2.x,
        z=q1.w * q2.z + q1.x * q2.y - q1.y * q2.x + q1.z * q2.w,
        w=q1.w * q2.w - q1.x * q2.x - q1.y * q2.y - q1.z * q2.z,
    )


def _transform_to_pose(t: TransformStamped) -> Pose:
    """TransformStamped → Pose。"""
    return Pose(
        position=Point(
            x=t.transform.translation.x,
            y=t.transform.translation.y,
            z=t.transform.translation.z,
        ),
        orientation=t.transform.rotation,
    )


def _apply_delta_pose(current: Pose, delta: Pose) -> Pose:
    """在 current 位姿上叠加 world 坐标系增量 delta，返回新位姿。

    位置: new = current + delta
    朝向: new = delta.orientation * current.orientation（delta 旋转作用于 world 系）
    """
    return Pose(
        position=Point(
            x=current.position.x + delta.position.x,
            y=current.position.y + delta.position.y,
            z=current.position.z + delta.position.z,
        ),
        orientation=_quat_multiply(delta.orientation, current.orientation),
    )


def _pose_distance(a: Pose, b: Pose) -> float:
    """两 Pose 位置的三维距离。"""
    return math.sqrt(
        (a.position.x - b.position.x) ** 2
        + (a.position.y - b.position.y) ** 2
        + (a.position.z - b.position.z) ** 2
    )


# ═══════════════════════════════════════════════════════════════
# IKNode
# ═══════════════════════════════════════════════════════════════

class IKNode(Node):
    """订阅 delta_pose_joint 组合增量指令，经 IK 求解后直接发布关节指令。"""

    def __init__(self):
        super().__init__("ik_node")

        # ── 参数（默认值来自 ik_node.yaml，launch 可覆盖）──
        cfg = _load_config()
        self.declare_parameter(
            "delta_joint_tolerance", cfg.get("delta_joint_tolerance", 0.02))
        self.declare_parameter(
            "interp_step_rad", cfg.get("interp_step_rad", 0.05))
        self.declare_parameter(
            "interp_interval", cfg.get("interp_interval", 0.02))
        self.declare_parameter(
            "pose_tolerance", cfg.get("pose_tolerance", 0.005))
        self.declare_parameter(
            "anchor_resync_dist", cfg.get("anchor_resync_dist", 0.03))

        # ── TF 缓存与监听（查询当前末端位姿）──
        self._tf_buffer = tf2_ros.Buffer()
        self._tf_listener = tf2_ros.TransformListener(self._tf_buffer, self)

        # ── IK 服务客户端（目标位姿+关节约束 → 关节解）──
        self._ik_client = self.create_client(GetPositionIK, "/compute_ik")

        # ── FK 服务客户端（IK 解 → 实际末端位置，校验求解精度）──
        self._fk_client = self.create_client(GetPositionFK, "/compute_fk")

        # ── 当前关节状态缓存（关节增量叠加）──
        self._joint_positions: dict[str, float] = {}
        self.create_subscription(
            JointState, "/joint_states", self._on_joint_state, 10,
        )

        # ── 发布器（IK 解 → 关节指令）与订阅（delta_pose_joint）──
        self._pubs: dict[str, rclpy.publisher.Publisher] = {}
        for arm, cfg in ARM_CONFIG.items():
            self._pubs[arm] = self.create_publisher(
                ArmJoints, cfg["cmd_topic"], 10)
            self.create_subscription(
                DeltaPoseJoint, cfg["topic"],
                lambda msg, a=arm, c=cfg: self._on_delta_pose_joint(msg, a, c), 10,
            )

        # ── 插值状态（每臂独立；基准 B：反馈当前值）──
        self._last_target_pose: dict[str, Pose | None] = {}
        self._interp_timer: dict[str, rclpy.timer.Timer] = {}
        self._interp_base: dict[str, list[float]] = {}
        self._interp_target: dict[str, list[float]] = {}
        self._interp_step: dict[str, int] = {}
        self._interp_total: dict[str, int] = {}

        self.get_logger().info(
            "ik_node 已就绪 | 订阅 2 路 delta_pose_joint → IK → 插值 → 关节指令")

    # ── 关节状态缓存 ──────────────────────────────────────────

    def _on_joint_state(self, msg: JointState):
        """缓存 /joint_states 当前值，供关节增量叠加使用。"""
        for name, pos in zip(msg.name, msg.position):
            self._joint_positions[name] = pos

    # ── 模式 5：位姿+关节组合增量（遥操作按钮模式）──────────────

    def _lookup_arm_pose(self, arm: str, cfg: dict) -> Pose | None:
        """TF 查询当前末端位姿；查询失败返回 None。"""
        try:
            transform = self._tf_buffer.lookup_transform(
                "base", cfg["link"], Time(), timeout=Duration(seconds=0.5),
            )
        except tf2_ros.LookupException as e:
            self.get_logger().warn(f"[{arm}] TF 查询失败 ({e})")
            return None
        return _transform_to_pose(transform)

    def _on_delta_pose_joint(self, msg: DeltaPoseJoint, arm: str, cfg: dict):
        """收到位姿增量（可含关节增量），叠加后统一经 IK 求解关节目标。

        位姿叠加基准 = 命令锚点（上次成功 IK 的目标位姿）：关节空间插值
        的中间点/PD 滞后会使实际位置偏离命令，若以 TF 实际位置为叠加
        基准，偏离被锁定进新目标并累积漂移（速度式增量无绝对锚点）。
        锚点仅在首次进入增量模式、或与实际位置偏离超过 anchor_resync_dist
        （期间被其他控制移动过）时用 TF 重新初始化。注意不能在回调内
        阻塞等待服务响应（SingleThreadedExecutor 嵌套 spin 死锁），故
        call_async + done_callback 非阻塞处理。
        """
        anchor = self._last_target_pose.get(arm)
        if anchor is not None:
            actual = self._lookup_arm_pose(arm, cfg)
            if actual is None:
                return
            if _pose_distance(anchor, actual) > self._get_anchor_resync_dist():
                self.get_logger().info(
                    f"[{arm}] 实际位置与命令锚点偏离 > "
                    f"{self._get_anchor_resync_dist():.3f} m，重新锚定")
                anchor = actual
        else:
            anchor = self._lookup_arm_pose(arm, cfg)
            if anchor is None:
                return

        new_pose = _apply_delta_pose(anchor, msg.pose.pose)

        # 构造 PoseStamped 复用 IK 逻辑
        target = PoseStamped()
        target.header.stamp = self.get_clock().now().to_msg()
        target.header.frame_id = "base"
        target.pose = new_pose

        # 关节增量叠加（可空：无关节约束时 IK 退化为纯位姿求解）
        joint_targets: list[tuple[str, float]] = []
        for name, delta in zip(msg.joints.name, msg.joints.position):
            joint_targets.append(
                (name, self._joint_positions.get(name, 0.0) + delta))

        self._request_ik(arm, cfg, joint_targets, target)

    def _request_ik(self, arm: str, cfg: dict,
                    joint_targets: list[tuple[str, float]],
                    target: PoseStamped, retried: bool = False) -> None:
        """异步调用 /compute_ik（目标位姿 + 关节约束 → 关节解）。"""
        if not self._ik_client.wait_for_service(timeout_sec=0.5):
            self.get_logger().warn(f"[{arm}] /compute_ik 服务不可用，跳过")
            return

        req = GetPositionIK.Request()
        req.ik_request.group_name = cfg["group"]
        req.ik_request.pose_stamped = target
        req.ik_request.robot_state.is_diff = True  # 以当前规划场景状态为种子
        req.ik_request.timeout.sec = 2
        req.ik_request.avoid_collisions = True
        req.ik_request.constraints = Constraints(
            joint_constraints=[
                JointConstraint(
                    joint_name=name,
                    position=pos,
                    tolerance_above=self._get_delta_joint_tolerance(),
                    tolerance_below=self._get_delta_joint_tolerance(),
                    weight=1.0,
                )
                for name, pos in joint_targets
            ],
        )

        future = self._ik_client.call_async(req)
        future.add_done_callback(
            lambda f, a=arm, c=cfg, t=joint_targets, ps=target, r=retried:
                self._on_ik_result(f, a, c, t, ps, r))

    def _on_ik_result(self, future, arm: str, cfg: dict,
                      joint_targets: list[tuple[str, float]],
                      p: PoseStamped, retried: bool = False) -> None:
        """IK 响应处理：解出 7 关节解后先 FK 校验，再经插值发布。"""
        if not future.done() or future.result() is None:
            self.get_logger().warn(f"[{arm}] IK 无响应，跳过")
            return
        resp = future.result()
        if resp.error_code.val != 1:
            self.get_logger().warn(
                f"[{arm}] IK 求解失败 (error_code.val={resp.error_code.val})，跳过")
            return

        # 锚点推进：仅成功求解后（失败的增量不推进命令轨迹）
        self._last_target_pose[arm] = p.pose

        solution = resp.solution.joint_state
        group_names = (LEFT_ARM_JOINTS if arm == "left_arm" else RIGHT_ARM_JOINTS)
        sol_positions = {n: v for n, v in zip(solution.name, solution.position)}

        # 校验受限关节是否落在目标内（KDL 可能忽略关节约束，给出告警）
        for name, pos in joint_targets:
            got = sol_positions.get(name)
            if got is not None and abs(got - pos) > self._get_delta_joint_tolerance():
                self.get_logger().warn(
                    f"[{arm}] IK 未满足关节约束 {name}={pos:.3f}，"
                    f"实际 {got:.3f}（z 控制不受影响）")

        targets = [sol_positions.get(n, 0.0) for n in group_names]

        # FK 校验 IK 解的实际末端位置（KDL 带约束求解可能牺牲位置精度）
        self._verify_fk(arm, cfg, joint_targets, p, targets, retried)

    def _verify_fk(self, arm: str, cfg: dict,
                   joint_targets: list[tuple[str, float]],
                   p: PoseStamped, targets: list[float],
                   retried: bool) -> None:
        """异步调 /compute_fk 验证解的实际末端位置，结果进 _on_fk_result。"""
        if not self._fk_client.wait_for_service(timeout_sec=0.5):
            # FK 服务不可用 → 跳过校验直接发布
            self._publish_interpolated(arm, cfg, p, targets)
            return
        group_names = (LEFT_ARM_JOINTS if arm == "left_arm" else RIGHT_ARM_JOINTS)
        req = GetPositionFK.Request()
        req.header.stamp = self.get_clock().now().to_msg()
        req.header.frame_id = "base"
        req.fk_link_names = [cfg["link"]]
        req.robot_state.joint_state.name = group_names
        req.robot_state.joint_state.position = targets
        fk_future = self._fk_client.call_async(req)
        fk_future.add_done_callback(
            lambda f, a=arm, c=cfg, jt=joint_targets, ps=p, t=targets, r=retried:
                self._on_fk_result(f, a, c, jt, ps, t, r))

    def _on_fk_result(self, future, arm: str, cfg: dict,
                      joint_targets: list[tuple[str, float]],
                      p: PoseStamped, targets: list[float],
                      retried: bool) -> None:
        """FK 校验结果：位置偏差超容差且未重试过 → 补偿目标位姿重试 IK 一次。"""
        if not future.done() or future.result() is None:
            self._publish_interpolated(arm, cfg, p, targets)
            return
        resp = future.result()
        if resp.error_code.val != 1 or not resp.pose_stamped:
            self._publish_interpolated(arm, cfg, p, targets)
            return

        fk_pose = resp.pose_stamped[0].pose
        dp = p.pose.position
        err = math.sqrt(
            (fk_pose.position.x - dp.x) ** 2
            + (fk_pose.position.y - dp.y) ** 2
            + (fk_pose.position.z - dp.z) ** 2)
        tol = self._get_pose_tolerance()

        if err > tol:
            if not retried:
                # 位置补偿重试：目标位置 += (目标 - 解实际位置)，朝向不变，
                # 同一关节约束重新求解一次，从机制上阻断漂移累积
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
                    f"[{arm}] IK 末端位置误差 {err:.4f} m > {tol} m，"
                    f"补偿重试 (dx={retry_target.pose.position.x - dp.x:.4f}, "
                    f"dy={retry_target.pose.position.y - dp.y:.4f}, "
                    f"dz={retry_target.pose.position.z - dp.z:.4f})")
                self._request_ik(arm, cfg, joint_targets, retry_target,
                                 retried=True)
                return
            self.get_logger().warn(
                f"[{arm}] IK 末端位置误差 {err:.4f} m > {tol} m（重试后仍超差）")

        self._publish_interpolated(arm, cfg, p, targets)

    def _cancel_interp(self, arm: str) -> None:
        """取消该臂进行中的插值序列（新序列/直接发布前调用）。"""
        timer = self._interp_timer.get(arm)
        if timer is not None:
            timer.destroy()
            self._interp_timer[arm] = None

    def _publish_interpolated(self, arm: str, cfg: dict,
                              p: PoseStamped, targets: list[float]) -> None:
        """按最大角度差决定插值步数并逐拍发布（基准 B：反馈当前值）。"""
        group_names = (LEFT_ARM_JOINTS if arm == "left_arm" else RIGHT_ARM_JOINTS)
        # 基准 B：反馈当前值（/joint_states 缓存），缺失关节直接以目标起步
        current = [
            self._joint_positions.get(n, t)
            for n, t in zip(group_names, targets)
        ]

        # 按最大角度差决定插值次数
        max_delta = max(abs(t - c) for c, t in zip(current, targets))
        n = max(1, math.ceil(max_delta / self._get_interp_step_rad()))

        if n == 1:
            # 直接发布也必须取消进行中的旧插值，否则精确目标会被
            # 旧序列的中间点覆盖（命令回跳）
            self._cancel_interp(arm)
            self._publish_arm_values(arm, targets, p)
            return

        # 新序列：取消未发完的旧插值，从最新反馈值重新插值
        self._cancel_interp(arm)
        self._interp_base[arm] = current
        self._interp_target[arm] = targets
        self._interp_step[arm] = 0
        self._interp_total[arm] = n
        self._interp_timer[arm] = self.create_timer(
            self._get_interp_interval(),
            lambda: self._on_interp_tick(arm, cfg, p))

        self.get_logger().info(
            f"[{arm}] IK 解 最大角度差 {max_delta:.3f} rad → "
            f"{n} 步插值 (wrist_roll={targets[-1]:.3f}) "
            f"目标位姿 ({p.pose.position.x:.3f}, {p.pose.position.y:.3f}, "
            f"{p.pose.position.z:.3f})"
        )

    def _on_interp_tick(self, arm: str, cfg: dict, p: PoseStamped) -> None:
        """插值定时器：发布第 k/n 步关节指令（基准 + (目标-基准)*k/n），发完销毁。"""
        base = self._interp_base.get(arm)
        target = self._interp_target.get(arm)
        if base is None or target is None:
            return
        k = self._interp_step[arm] + 1
        n = self._interp_total[arm]
        self._interp_step[arm] = k
        values = [b + (t - b) * k / n for b, t in zip(base, target)]
        self._publish_arm_values(arm, values, p, interp=(k, n))
        if k >= n:
            self._interp_timer[arm].destroy()
            self._interp_timer[arm] = None

    def _publish_arm_values(self, arm: str, values: list[float], p,
                            interp: tuple[int, int] | None = None) -> None:
        """发布单臂 7 关节指令（values 顺序与 _ARM_JOINT_FIELDS 一致）。"""
        msg = ArmJoints()
        for field, v in zip(_ARM_JOINT_FIELDS, values):
            setattr(msg, field, float(v))
        self._pubs[arm].publish(msg)

        step_txt = f" (插值 {interp[0]}/{interp[1]})" if interp else ""
        self.get_logger().info(
            f"[{arm}] 组合增量 → IK 解 (wrist_roll={msg.wrist_roll:.3f}) "
            f"目标位姿 ({p.pose.position.x:.3f}, {p.pose.position.y:.3f}, "
            f"{p.pose.position.z:.3f}) → 关节指令{step_txt}"
        )

    # ── 参数读取快捷方法 ──────────────────────────────────────

    def _get_delta_joint_tolerance(self) -> float:
        return self.get_parameter(
            "delta_joint_tolerance").get_parameter_value().double_value

    def _get_interp_step_rad(self) -> float:
        return self.get_parameter(
            "interp_step_rad").get_parameter_value().double_value

    def _get_interp_interval(self) -> float:
        return self.get_parameter(
            "interp_interval").get_parameter_value().double_value

    def _get_pose_tolerance(self) -> float:
        return self.get_parameter(
            "pose_tolerance").get_parameter_value().double_value

    def _get_anchor_resync_dist(self) -> float:
        return self.get_parameter(
            "anchor_resync_dist").get_parameter_value().double_value


def main(args=None):
    rclpy.init(args=args)
    node = IKNode()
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
