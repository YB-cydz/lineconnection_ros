#!/usr/bin/env python3
"""规划起始状态源——为未来仿真/真实机器人集成提供的扩展接口。

规划节点从 ``RobotState`` 开始规划。默认的 :class:`CurrentStateSource`
返回一个空的 ``RobotState`` 且 ``is_diff=True``，即"使用 move_group 的
PlanningSceneMonitor 已经知道的当前状态"（从模拟硬件发布的 ``/joint_states`` 读取）。

后续若要集成仿真或真实机器人，可实现一个 :class:`StateSource`，
读取机器人当前关节角度并返回填充好的 ``RobotState``——例如，
一个 ``SimStateSource`` 订阅 ``msgs/JointState`` 并映射到
``sensor_msgs/JointState``。该桥接模块此处**有意**未实现；
本模块仅提供接口。
"""

from __future__ import annotations

from moveit_msgs.msg import RobotState


class StateSource:
    """为运动规划提供起始状态。

    子类重写 :meth:`get_start_state`。返回的 ``RobotState``
    将原样用作 ``MotionPlanRequest.start_state``。
    """

    def get_start_state(self) -> RobotState:  # pragma: no cover - 接口
        raise NotImplementedError


class CurrentStateSource(StateSource):
    """使用 ``move_group`` 监控的当前状态。

    ``RobotState(is_diff=True)`` 告诉 MoveIt "无变化——从当前状态开始规划"。
    使用模拟 ros2_control 硬件时，该当前状态来自 ``/joint_states``
    （初始值为 ``initial_positions.yaml`` 中的名义位姿）。
    """

    def get_start_state(self) -> RobotState:
        state = RobotState()
        state.is_diff = True
        return state


# ── 扩展接口 ──────────────────────────────────────────────────────────────
# class SimStateSource(StateSource):
#     """未来：从 MuJoCo 仿真读取当前关节角度（msgs/JointState），
#     并将其转换为 sensor_msgs/JointState 的 RobotState。尚未实现。"""
#
# class RealRobotStateSource(StateSource):
#     """未来：从真实天一二号机器人读取当前关节角度。尚未实现。"""
