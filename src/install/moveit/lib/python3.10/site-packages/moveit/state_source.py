#!/usr/bin/env python3
"""Start-state source for planning — the extension point for future sim/real integration.

The planning node plans from a ``RobotState``. The default :class:`CurrentStateSource`
returns an empty ``RobotState`` with ``is_diff=True``, i.e. "use the current state that
``move_group``'s PlanningSceneMonitor already knows" (read from ``/joint_states`` published
by the mock hardware).

To integrate the simulation or the real robot later, implement a :class:`StateSource` that
reads the robot's current joint angles and returns a filled ``RobotState`` — for example a
``SimStateSource`` that subscribes to ``msgs/JointState`` and maps it onto
``sensor_msgs/JointState``. That bridge is intentionally **not** implemented here; this
module is only the seam.
"""

from __future__ import annotations

from moveit_msgs.msg import RobotState


class StateSource:
    """Provides the start state for a motion plan.

    Subclasses override :meth:`get_start_state`. The returned ``RobotState`` is used
    verbatim as ``MotionPlanRequest.start_state``.
    """

    def get_start_state(self) -> RobotState:  # pragma: no cover - interface
        raise NotImplementedError


class CurrentStateSource(StateSource):
    """Use ``move_group``'s monitored current state.

    ``RobotState(is_diff=True)`` tells MoveIt "no change — plan from the current
    state". With the mock ros2_control hardware, that current state comes from
    ``/joint_states`` (initially the nominal pose in ``initial_positions.yaml``).
    """

    def get_start_state(self) -> RobotState:
        state = RobotState()
        state.is_diff = True
        return state


# ── Extension point ──────────────────────────────────────────────────────────
# class SimStateSource(StateSource):
#     """Future: read current joints from the MuJoCo sim (msgs/JointState) and
#     convert to a sensor_msgs/JointState RobotState. Not implemented yet."""
#
# class RealRobotStateSource(StateSource):
#     """Future: read current joints from the real tianyi2 robot. Not implemented yet."""
