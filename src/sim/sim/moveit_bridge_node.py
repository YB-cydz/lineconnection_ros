#!/usr/bin/env python3
"""moveit_bridge_node.py — MuJoCo 仿真 ↔ MoveIt2/RViz 桥接节点。

两大功能：
  1. 状态同步（sim → /joint_states）
     订阅 5 路 ``/sim/joint_states/*``，聚合成标准 ``sensor_msgs/JointState``，
     发布到 ``/joint_states``，供 robot_state_publisher 更新 TF，使 RViz 中
     机器人模型实时跟随仿真状态。

  2. 轨迹执行（MoveIt → sim）
     提供 ``<arm>_controller/follow_joint_trajectory`` action server，
     接收 MoveIt 规划结果，插值后发布到 ``/joint_command/<left_arm|right_arm>``
     驱动仿真手臂运动。

话题:
    /sim/joint_states/body        (BodyJoints)   → 订阅
    /sim/joint_states/left_arm    (ArmJoints)    → 订阅
    /sim/joint_states/right_arm   (ArmJoints)    → 订阅
    /sim/joint_states/left_hand   (HandJoints)   → 订阅
    /sim/joint_states/right_hand  (HandJoints)   → 订阅
    /joint_states                 (JointState)   → 发布
    /joint_command/left_arm       (ArmJoints)    → 发布（轨迹执行）
    /joint_command/right_arm      (ArmJoints)    → 发布（轨迹执行）

Action:
    left_arm_controller/follow_joint_trajectory   (FollowJointTrajectory)
    right_arm_controller/follow_joint_trajectory  (FollowJointTrajectory)

参数:
    state_publish_rate  (double, 默认 50.0)  — /joint_states 发布频率 Hz
    exec_rate           (double, 默认 100.0) — 轨迹插值执行频率 Hz
"""

import rclpy
from rclpy.node import Node
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup

from sensor_msgs.msg import JointState
from control_msgs.action import FollowJointTrajectory
from builtin_interfaces.msg import Duration

from msgs.msg import BodyJoints, ArmJoints, HandJoints


# ============================================================
# 关节名映射表（与 sim/sim/joint.py 保持同步）
# ============================================================

# 消息字段名 → MuJoCo 关节名
BODY_MSG_FIELDS: list[tuple[str, str]] = [
    ("first_leg_pitch",   "first_leg_pitch_joint"),
    ("second_leg_pitch",  "second_leg_pitch_joint"),
    ("waist_pitch",       "waist_pitch_joint"),
    ("waist_yaw",         "waist_yaw_joint"),
    ("head_yaw",          "head_yaw_joint"),
    ("head_pitch",        "head_pitch_joint"),
    ("head_roll",         "head_roll_joint"),
]

ARM_MSG_FIELDS: list[tuple[str, str]] = [
    ("shoulder_pitch", "shoulder_pitch_{side}_joint"),
    ("shoulder_roll",  "shoulder_roll_{side}_joint"),
    ("shoulder_yaw",   "shoulder_yaw_{side}_joint"),
    ("elbow_pitch",    "elbow_pitch_{side}_joint"),
    ("elbow_yaw",      "elbow_yaw_{side}_joint"),
    ("wrist_pitch",    "wrist_pitch_{side}_joint"),
    ("wrist_roll",     "wrist_roll_{side}_joint"),
]

HAND_MSG_FIELDS: list[tuple[str, str]] = [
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


def _build_joint_name_list() -> list[str]:
    """构建完整的 40 关节名称列表，顺序与 /joint_states 发布一致。"""
    names: list[str] = []
    for _, jname in BODY_MSG_FIELDS:
        names.append(jname)
    for _, jname_tpl in ARM_MSG_FIELDS:
        names.append(jname_tpl.format(side="l"))
    for _, jname_tpl in ARM_MSG_FIELDS:
        names.append(jname_tpl.format(side="r"))
    for _, jname_tpl in HAND_MSG_FIELDS:
        names.append(jname_tpl.format(side="left"))
    for _, jname_tpl in HAND_MSG_FIELDS:
        names.append(jname_tpl.format(side="right"))
    return names


# 轨迹关节名 → ArmJoints 消息字段名的反向映射
def _build_traj_joint_to_field(side: str) -> dict[str, str]:
    """构建 {joint_name: msg_field} 映射，用于轨迹执行时写入 ArmJoints。"""
    mapping: dict[str, str] = {}
    side_code = "l" if side == "left" else "r"
    for field, jname_tpl in ARM_MSG_FIELDS:
        mapping[jname_tpl.format(side=side_code)] = field
    return mapping


# ============================================================
# 臂控制器配置
# ============================================================

ARM_CONTROLLER_CONFIG: dict[str, dict] = {
    "left_arm_controller": {
        "action": "left_arm_controller/follow_joint_trajectory",
        "command_topic": "/joint_command/left_arm",
        "side": "left",
    },
    "right_arm_controller": {
        "action": "right_arm_controller/follow_joint_trajectory",
        "command_topic": "/joint_command/right_arm",
        "side": "right",
    },
}


# ============================================================
# BridgeNode
# ============================================================

class MoveItBridgeNode(Node):
    """仿真↔MoveIt 桥接节点：状态同步 + 轨迹执行。"""

    def __init__(self):
        super().__init__("moveit_bridge_node")

        # Reentrant 回调组：action server 和 timer 可在不同线程并发
        self._cb_group = ReentrantCallbackGroup()

        # ── 参数 ──
        self.declare_parameter("state_publish_rate", 50.0)
        self.declare_parameter("exec_rate", 100.0)

        state_rate = self.get_parameter("state_publish_rate").value
        exec_rate = self.get_parameter("exec_rate").value

        # ── 状态缓存 ──
        self._body_joints: list[float] = [0.0] * len(BODY_MSG_FIELDS)
        self._left_arm_joints: list[float] = [0.0] * len(ARM_MSG_FIELDS)
        self._right_arm_joints: list[float] = [0.0] * len(ARM_MSG_FIELDS)
        self._left_hand_joints: list[float] = [0.0] * len(HAND_MSG_FIELDS)
        self._right_hand_joints: list[float] = [0.0] * len(HAND_MSG_FIELDS)

        self._joint_names = _build_joint_name_list()

        # ===== 状态同步 =====

        self._sub_body = self.create_subscription(
            BodyJoints, "/sim/joint_states/body",
            self._on_body_state, 10)
        self._sub_left_arm = self.create_subscription(
            ArmJoints, "/sim/joint_states/left_arm",
            self._on_left_arm_state, 10)
        self._sub_right_arm = self.create_subscription(
            ArmJoints, "/sim/joint_states/right_arm",
            self._on_right_arm_state, 10)
        self._sub_left_hand = self.create_subscription(
            HandJoints, "/sim/joint_states/left_hand",
            self._on_left_hand_state, 10)
        self._sub_right_hand = self.create_subscription(
            HandJoints, "/sim/joint_states/right_hand",
            self._on_right_hand_state, 10)

        self._pub_joint_states = self.create_publisher(
            JointState, "/joint_states", 10)

        period = 1.0 / state_rate
        self._state_timer = self.create_timer(
            period, self._publish_joint_states,
            callback_group=self._cb_group)

        # ===== 轨迹执行 =====

        self._exec_rate = exec_rate
        self._exec_timers: dict[str, rclpy.timer.Timer | None] = {}
        self._active_goals: dict[str, object] = {}  # goal_handle per arm key
        self._traj_data: dict[str, dict] = {}  # trajectory data per arm key
        self._exec_generation: dict[str, int] = {}  # generation counter per arm key

        for ctrl_name, cfg in ARM_CONTROLLER_CONFIG.items():
            self._exec_timers[ctrl_name] = None
            self._active_goals[ctrl_name] = None
            self._traj_data[ctrl_name] = None

            # 反向映射：轨迹关节名 → ArmJoints msg 字段
            traj_to_field = _build_traj_joint_to_field(cfg["side"])
            cfg["traj_to_field"] = traj_to_field

            # 命令发布器
            cfg["pub"] = self.create_publisher(
                ArmJoints, cfg["command_topic"], 10)

            # Action server
            cfg["action_server"] = ActionServer(
                self,
                FollowJointTrajectory,
                cfg["action"],
                execute_callback=lambda _: FollowJointTrajectory.Result(),
                goal_callback=lambda req, c=ctrl_name: self._on_goal(req, c),
                handle_accepted_callback=lambda gh, c=ctrl_name: self._handle_accepted(gh, c),
                cancel_callback=lambda req, c=ctrl_name: self._on_cancel(req, c),
                callback_group=self._cb_group,
            )

        self.get_logger().info(
            f"moveit_bridge_node 已就绪 | "
            f"状态同步 5→1 路 @ {state_rate}Hz | "
            f"轨迹执行 @ {exec_rate}Hz | "
            f"{len(self._joint_names)} 个关节"
        )

    # ============================================================
    # 状态同步回调
    # ============================================================

    def _on_body_state(self, msg: BodyJoints):
        self._read_msg_fields(msg, BODY_MSG_FIELDS, self._body_joints)

    def _on_left_arm_state(self, msg: ArmJoints):
        self._read_msg_fields(msg, ARM_MSG_FIELDS, self._left_arm_joints)

    def _on_right_arm_state(self, msg: ArmJoints):
        self._read_msg_fields(msg, ARM_MSG_FIELDS, self._right_arm_joints)

    def _on_left_hand_state(self, msg: HandJoints):
        self._read_msg_fields(msg, HAND_MSG_FIELDS, self._left_hand_joints)

    def _on_right_hand_state(self, msg: HandJoints):
        self._read_msg_fields(msg, HAND_MSG_FIELDS, self._right_hand_joints)

    @staticmethod
    def _read_msg_fields(msg, fields: list[tuple[str, str]], arr: list[float]):
        for i, (attr, _) in enumerate(fields):
            arr[i] = getattr(msg, attr, 0.0)

    def _publish_joint_states(self):
        """定时器回调：聚合 5 路缓存 → /joint_states。"""
        js = JointState()
        js.header.stamp = self.get_clock().now().to_msg()
        js.header.frame_id = ""
        js.name = self._joint_names
        js.position = (
            self._body_joints +
            self._left_arm_joints +
            self._right_arm_joints +
            self._left_hand_joints +
            self._right_hand_joints
        )
        # 速度/力未测量，留空
        self._pub_joint_states.publish(js)

    # ============================================================
    # 轨迹执行 — Action Server 回调
    # ============================================================

    def _on_goal(self, goal_request: FollowJointTrajectory.Goal, ctrl_name: str):
        """goal 到达时：抢占（先接受，执行时取消旧轨迹）。"""
        self.get_logger().info(
            f"[{ctrl_name}] 收到轨迹 goal "
            f"({len(goal_request.trajectory.points)} 点)"
        )
        return GoalResponse.ACCEPT

    def _on_cancel(self, _cancel_request, ctrl_name: str):
        """取消请求。"""
        self.get_logger().info(f"[{ctrl_name}] 收到取消请求")
        return CancelResponse.ACCEPT

    def _handle_accepted(self, goal_handle, ctrl_name: str):
        """goal 被接受后的处理：抢占旧轨迹，启动新执行。"""
        cfg = ARM_CONTROLLER_CONFIG[ctrl_name]

        # 抢占：中止旧 goal 再清理资源
        old_goal = self._active_goals.get(ctrl_name)
        self._cancel_execution(ctrl_name)
        if old_goal is not None:
            try:
                old_goal.abort()
            except Exception:
                pass

        # 递增代数，使旧 _exec_step 回调能检测到被抢占
        gen = self._exec_generation.get(ctrl_name, 0) + 1
        self._exec_generation[ctrl_name] = gen

        # 注册新 goal，状态: ACCEPTED → EXECUTING
        self._active_goals[ctrl_name] = goal_handle
        goal_handle.execute()
        traj = goal_handle.request.trajectory

        if not traj.points:
            self.get_logger().warn(f"[{ctrl_name}] 空轨迹，直接成功")
            goal_handle.succeed()
            self._active_goals[ctrl_name] = None
            return

        # 构建轨迹数据
        traj_to_field = cfg["traj_to_field"]
        joint_indices: list[int] = []
        msg_field_names: list[str] = []

        for j_name in traj.joint_names:
            field = traj_to_field.get(j_name)
            if field is None:
                self.get_logger().warn(
                    f"[{ctrl_name}] 未知关节 '{j_name}'，跳过")
                joint_indices.append(-1)
                msg_field_names.append("")
            else:
                # 找到 field 在 ARM_MSG_FIELDS 中的索引
                idx = next(
                    (i for i, (f, _) in enumerate(ARM_MSG_FIELDS) if f == field),
                    -1,
                )
                joint_indices.append(idx)
                msg_field_names.append(field)

        times: list[float] = []
        positions: list[list[float]] = []
        velocities: list[list[float]] = []

        for pt in traj.points:
            dur = pt.time_from_start
            secs = float(dur.sec) + float(dur.nanosec) * 1e-9
            times.append(secs)
            positions.append(list(pt.positions))
            velocities.append(
                list(pt.velocities) if pt.velocities
                else [0.0] * len(pt.positions),
            )

        n_joints = len(traj.joint_names)

        self._traj_data[ctrl_name] = {
            "times": times,
            "positions": positions,
            "velocities": velocities,
            "joint_indices": joint_indices,
            "msg_field_names": msg_field_names,
            "n_joints": n_joints,
            "start_wall": self.get_clock().now(),
            "generation": gen,
        }

        # 启动执行定时器
        period = 1.0 / self._exec_rate
        self._exec_timers[ctrl_name] = self.create_timer(
            period,
            lambda c=ctrl_name: self._exec_step(c),
            callback_group=self._cb_group,
        )

        self.get_logger().info(
            f"[{ctrl_name}] 开始执行 "
            f"({len(traj.points)} 点, {times[-1]:.2f}s)"
        )

    # ============================================================
    # 轨迹执行 — 插值 & 发布
    # ============================================================

    def _cancel_execution(self, ctrl_name: str):
        """清理执行资源：销毁定时器、清空轨迹数据和 active goal 引用。

        不改变 goal 状态，状态由调用方自行处理（succeed/abort/canceled）。
        """
        timer = self._exec_timers.get(ctrl_name)
        if timer is not None:
            timer.cancel()
            self._exec_timers[ctrl_name] = None

        self._traj_data[ctrl_name] = None
        self._active_goals[ctrl_name] = None

    def _exec_step(self, ctrl_name: str):
        """定时器回调：插值 → 发布 ArmJoints → 反馈/结束。"""
        goal_handle = self._active_goals.get(ctrl_name)
        traj_data = self._traj_data.get(ctrl_name)
        cfg = ARM_CONTROLLER_CONFIG[ctrl_name]

        if goal_handle is None or traj_data is None:
            self._cancel_execution(ctrl_name)
            if goal_handle is not None:
                try:
                    goal_handle.abort()
                except Exception:
                    pass
            return

        # 检测被新 goal 抢占：代数不匹配则静默退出
        current_gen = self._exec_generation.get(ctrl_name, 0)
        if traj_data.get("generation", 0) != current_gen:
            return

        # 检查取消
        if goal_handle.is_cancel_requested:
            self.get_logger().info(f"[{ctrl_name}] goal 已取消")
            self._cancel_execution(ctrl_name)
            try:
                goal_handle.canceled()
            except Exception:
                pass
            return

        # 计算已用时间
        elapsed = (self.get_clock().now() - traj_data["start_wall"])
        t = elapsed.nanoseconds * 1e-9

        times = traj_data["times"]
        total_dur = times[-1]

        # 轨迹执行完毕
        if t >= total_dur:
            self._publish_arm_cmd(
                cfg,
                traj_data["joint_indices"],
                traj_data["positions"][-1],
            )
            self.get_logger().info(
                f"[{ctrl_name}] 轨迹执行完成 ({total_dur:.2f}s)")
            self._cancel_execution(ctrl_name)
            try:
                goal_handle.succeed()
            except Exception:
                pass
            return

        # 线性插值
        interp_pos = self._interpolate(t, times, traj_data["positions"])
        self._publish_arm_cmd(cfg, traj_data["joint_indices"], interp_pos)

        # 发布反馈
        feedback = FollowJointTrajectory.Feedback()
        feedback.header.stamp = self.get_clock().now().to_msg()
        # 填充实际/期望/误差（简化为期望=实际，误差=0）
        feedback.actual.positions = interp_pos
        feedback.actual.time_from_start = Duration(
            sec=int(t), nanosec=int((t - int(t)) * 1e9))
        feedback.desired.positions = interp_pos
        feedback.desired.time_from_start = feedback.actual.time_from_start
        goal_handle.publish_feedback(feedback)

    @staticmethod
    def _interpolate(
        t: float,
        times: list[float],
        positions: list[list[float]],
    ) -> list[float]:
        """线性插值：在 times 和 positions 之间，求 t 时刻的位置。"""
        if t <= times[0]:
            return list(positions[0])
        for i in range(len(times) - 1):
            t0, t1 = times[i], times[i + 1]
            if t0 <= t < t1:
                alpha = (t - t0) / (t1 - t0)
                n = len(positions[i])
                return [
                    positions[i][j] + alpha * (positions[i + 1][j] - positions[i][j])
                    for j in range(n)
                ]
        return list(positions[-1])

    def _publish_arm_cmd(
        self,
        cfg: dict,
        indices: list[int],
        traj_positions: list[float],
    ):
        """将轨迹位置写入 ArmJoints 消息并发布。"""
        msg = ArmJoints()
        # 先清零所有字段
        for field, _ in ARM_MSG_FIELDS:
            setattr(msg, field, 0.0)
        # 填入轨迹中有的关节
        for traj_idx, arm_field_idx in enumerate(indices):
            if arm_field_idx < 0:
                continue
            field_name, _ = ARM_MSG_FIELDS[arm_field_idx]
            setattr(msg, field_name, traj_positions[traj_idx])
        cfg["pub"].publish(msg)


# ============================================================
# main
# ============================================================

def main(args=None):
    rclpy.init(args=args)
    node = MoveItBridgeNode()
    executor = rclpy.executors.MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
