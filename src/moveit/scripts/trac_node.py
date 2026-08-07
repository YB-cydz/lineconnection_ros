#!/usr/bin/env python3
"""trac_node.py — MoveIt 轨迹执行节点。

提供 ``<arm>_controller/follow_joint_trajectory`` action server，
接收 MoveIt 规划结果，线性插值后发布到 ``/joint_command/<left_arm|right_arm>``
驱动仿真手臂运动。

目标终态（succeed/canceled）由 execute 协程统一转换：插值定时器只置位
_GoalState 标志，协程等待标志后做唯一一次状态转换，避免与 rclpy 的
自动 abort（execute 回调返回后若目标仍 active 则 abort）并发导致
SUCCEEDED→ABORT 非法转换崩溃。

话题:
    /joint_command/left_arm       (ArmJoints)    → 发布
    /joint_command/right_arm      (ArmJoints)    → 发布

Action:
    left_arm_controller/follow_joint_trajectory   (FollowJointTrajectory)
    right_arm_controller/follow_joint_trajectory  (FollowJointTrajectory)

参数:
    exec_rate  (double, 默认 100.0) — 轨迹插值执行频率 Hz
"""

from functools import partial

import rclpy
from rclpy.node import Node
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.task import Future

from control_msgs.action import FollowJointTrajectory
from builtin_interfaces.msg import Duration

from msgs.msg import ArmJoints


# ============================================================
# 关节名映射表（与 sim/sim/joint.py 保持同步）
# ============================================================

ARM_MSG_FIELDS: list[tuple[str, str]] = [
    ("shoulder_pitch", "shoulder_pitch_{side}_joint"),
    ("shoulder_roll",  "shoulder_roll_{side}_joint"),
    ("shoulder_yaw",   "shoulder_yaw_{side}_joint"),
    ("elbow_pitch",    "elbow_pitch_{side}_joint"),
    ("elbow_yaw",      "elbow_yaw_{side}_joint"),
    ("wrist_pitch",    "wrist_pitch_{side}_joint"),
    ("wrist_roll",     "wrist_roll_{side}_joint"),
]


def _build_traj_joint_to_field(side: str) -> dict[str, str]:
    """构建 {joint_name: msg_field} 映射，用于轨迹执行时写入 ArmJoints。"""
    side_code = "l" if side == "left" else "r"
    mapping: dict[str, str] = {}
    for field, jname_tpl in ARM_MSG_FIELDS:
        mapping[jname_tpl.format(side=side_code)] = field
    return mapping


class _GoalState:
    """单个轨迹目标的执行状态（execute 协程与插值定时器共享）。

    done_future 由插值定时器在完成/取消时 resolve，用于唤醒
    execute 协程做终态转换。不能用 asyncio.sleep —— rclpy 的
    Task 机制没有运行中的 asyncio 事件循环，只能用 rclpy Future。
    """

    def __init__(self):
        self.finished = False      # 轨迹插值完成（由 _exec_step 置位）
        self.cancelled = False     # 收到取消请求（由 _exec_step 置位）
        self.done_future = Future()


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


class TracNode(Node):
    """MoveIt 轨迹执行节点。"""

    def __init__(self):
        super().__init__("trac_node")

        self._cb_group = ReentrantCallbackGroup()

        self.declare_parameter("exec_rate", 100.0)
        exec_rate = self.get_parameter("exec_rate").value

        self._exec_rate = exec_rate
        self._exec_timers: dict[str, rclpy.timer.Timer | None] = {}
        self._active_goals: dict[str, object] = {}
        self._goal_states: dict[str, _GoalState | None] = {}
        self._traj_data: dict[str, dict] = {}
        self._exec_generation: dict[str, int] = {}

        for ctrl_name, cfg in ARM_CONTROLLER_CONFIG.items():
            self._exec_timers[ctrl_name] = None
            self._active_goals[ctrl_name] = None
            self._goal_states[ctrl_name] = None
            self._traj_data[ctrl_name] = None

            cfg["traj_to_field"] = _build_traj_joint_to_field(cfg["side"])

            cfg["pub"] = self.create_publisher(
                ArmJoints, cfg["command_topic"], 10)

            cfg["action_server"] = ActionServer(
                self,
                FollowJointTrajectory,
                cfg["action"],
                # 注意：execute 回调必须是真正的协程函数（或用 partial 包装），
                # 不能用 lambda —— rclpy 的 await_or_execute 用
                # inspect.iscoroutinefunction 判断，lambda 返回协程对象但不被 await，
                # 会把未执行的协程当结果返回导致断言崩溃
                execute_callback=partial(self._on_execute, ctrl_name=ctrl_name),
                goal_callback=lambda req, c=ctrl_name: self._on_goal(req, c),
                handle_accepted_callback=lambda gh, c=ctrl_name: self._handle_accepted(gh, c),
                cancel_callback=lambda req, c=ctrl_name: self._on_cancel(req, c),
                callback_group=self._cb_group,
            )

        self.get_logger().info(
            f"trac_node 已就绪 | 轨迹执行 @ {exec_rate}Hz"
        )

    # ================================================================
    # Action Server 回调
    # ================================================================

    def _on_goal(self, goal_request: FollowJointTrajectory.Goal, ctrl_name: str):
        self.get_logger().info(
            f"[{ctrl_name}] 收到轨迹 goal "
            f"({len(goal_request.trajectory.points)} 点)"
        )
        return GoalResponse.ACCEPT

    def _on_cancel(self, _cancel_request, ctrl_name: str):
        self.get_logger().info(f"[{ctrl_name}] 收到取消请求")
        return CancelResponse.ACCEPT

    def _handle_accepted(self, goal_handle, ctrl_name: str):
        cfg = ARM_CONTROLLER_CONFIG[ctrl_name]

        old_state = self._goal_states.get(ctrl_name)
        old_goal = self._active_goals.get(ctrl_name)
        if old_state is not None:
            old_state.finished = True
            self._resolve_goal_wait(old_state)
        self._cancel_execution(ctrl_name)
        if old_goal is not None:
            try:
                old_goal.abort()
            except Exception:
                pass

        gen = self._exec_generation.get(ctrl_name, 0) + 1
        self._exec_generation[ctrl_name] = gen

        self._active_goals[ctrl_name] = goal_handle
        self._goal_states[ctrl_name] = _GoalState()
        goal_handle.execute()
        traj = goal_handle.request.trajectory

        if not traj.points:
            self.get_logger().warn(f"[{ctrl_name}] 空轨迹，直接成功")
            goal_handle.succeed()
            self._active_goals[ctrl_name] = None
            return

        traj_to_field = cfg["traj_to_field"]
        joint_indices: list[int] = []
        msg_field_names: list[str] = []

        for j_name in traj.joint_names:
            field = traj_to_field.get(j_name)
            if field is None:
                self.get_logger().warn(f"[{ctrl_name}] 未知关节 '{j_name}'，跳过")
                joint_indices.append(-1)
                msg_field_names.append("")
            else:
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

        self._traj_data[ctrl_name] = {
            "times": times,
            "positions": positions,
            "velocities": velocities,
            "joint_indices": joint_indices,
            "msg_field_names": msg_field_names,
            "start_wall": self.get_clock().now(),
            "generation": gen,
        }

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
        # 调试：打印轨迹关节名与首末点（排查关节错位）
        self.get_logger().info(
            f"[{ctrl_name}] traj joint_names = {list(traj.joint_names)}"
        )
        self.get_logger().info(
            f"[{ctrl_name}] 首点 pos = {[round(v, 3) for v in positions[0]]}"
        )
        self.get_logger().info(
            f"[{ctrl_name}] 末点 pos = {[round(v, 3) for v in positions[-1]]}"
        )

    # ================================================================
    # 轨迹执行
    # ================================================================

    def _cancel_execution(self, ctrl_name: str):
        timer = self._exec_timers.get(ctrl_name)
        if timer is not None:
            timer.cancel()
            self._exec_timers[ctrl_name] = None
        self._traj_data[ctrl_name] = None
        self._active_goals[ctrl_name] = None
        self._goal_states[ctrl_name] = None

    @staticmethod
    def _resolve_goal_wait(state: _GoalState) -> None:
        """resolve 目标的 done_future，唤醒等待中的 execute 协程。"""
        try:
            state.done_future.set_result(None)
        except Exception:
            pass  # 已被 resolve（如取消与完成竞态）

    async def _on_execute(self, goal_handle, ctrl_name: str):
        """execute 协程：目标终态（succeed/canceled）的唯一转换者。

        插值定时器 _exec_step 只置位 _GoalState 标志并 resolve
        done_future，本协程被唤醒后做唯一一次状态转换。协程返回时
        目标已处于终态，rclpy 的自动 abort（execute 回调返回后若
        is_active 仍为真则 abort）不会触发，消除与定时器并发转换
        导致的 SUCCEEDED→ABORT 非法状态崩溃。

        注意：不能用 asyncio.sleep 轮询 —— rclpy 的 Task 机制没有
        运行中的 asyncio 事件循环，只能 await rclpy Future。
        """
        state = self._goal_states.get(ctrl_name)
        if state is None:
            return FollowJointTrajectory.Result()

        await state.done_future

        # 已被新目标取代（is_active=False）：不做转换，终态由接管方处理
        if not goal_handle.is_active:
            return FollowJointTrajectory.Result()

        if state.cancelled:
            self.get_logger().info(f"[{ctrl_name}] 轨迹取消，上报取消")
            goal_handle.canceled()
        else:
            self.get_logger().debug(f"[{ctrl_name}] 轨迹完成，上报成功")
            goal_handle.succeed()
        return FollowJointTrajectory.Result()

    def _exec_step(self, ctrl_name: str):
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

        current_gen = self._exec_generation.get(ctrl_name, 0)
        if traj_data.get("generation", 0) != current_gen:
            return

        if goal_handle.is_cancel_requested:
            self.get_logger().info(f"[{ctrl_name}] goal 已取消")
            state = self._goal_states.get(ctrl_name)
            if state is not None:
                state.cancelled = True
                self._resolve_goal_wait(state)
            self._cancel_execution(ctrl_name)
            return

        elapsed = (self.get_clock().now() - traj_data["start_wall"])
        t = elapsed.nanoseconds * 1e-9

        times = traj_data["times"]
        total_dur = times[-1]

        if t >= total_dur:
            self._publish_arm_cmd(cfg, traj_data["joint_indices"], traj_data["positions"][-1])
            self.get_logger().info(f"[{ctrl_name}] 轨迹执行完成 ({total_dur:.2f}s)")
            state = self._goal_states.get(ctrl_name)
            if state is not None:
                state.finished = True
                self._resolve_goal_wait(state)
            self._cancel_execution(ctrl_name)
            return

        interp_pos = self._interpolate(t, times, traj_data["positions"])
        self._publish_arm_cmd(cfg, traj_data["joint_indices"], interp_pos)

        feedback = FollowJointTrajectory.Feedback()
        feedback.header.stamp = self.get_clock().now().to_msg()
        feedback.actual.positions = interp_pos
        feedback.actual.time_from_start = Duration(
            sec=int(t), nanosec=int((t - int(t)) * 1e9))
        feedback.desired.positions = interp_pos
        feedback.desired.time_from_start = feedback.actual.time_from_start
        goal_handle.publish_feedback(feedback)

    @staticmethod
    def _interpolate(t: float, times: list[float], positions: list[list[float]]) -> list[float]:
        if t <= times[0]:
            return list(positions[0])
        for i in range(len(times) - 1):
            t0, t1 = times[i], times[i + 1]
            if t0 <= t < t1:
                alpha = (t - t0) / (t1 - t0)
                return [
                    positions[i][j] + alpha * (positions[i + 1][j] - positions[i][j])
                    for j in range(len(positions[i]))
                ]
        return list(positions[-1])

    def _publish_arm_cmd(self, cfg: dict, indices: list[int], traj_positions: list[float]):
        msg = ArmJoints()
        for field, _ in ARM_MSG_FIELDS:
            setattr(msg, field, 0.0)
        for traj_idx, arm_field_idx in enumerate(indices):
            if arm_field_idx < 0:
                continue
            field_name, _ = ARM_MSG_FIELDS[arm_field_idx]
            setattr(msg, field_name, traj_positions[traj_idx])
        cfg["pub"].publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = TracNode()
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
