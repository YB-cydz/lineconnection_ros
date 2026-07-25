#!/usr/bin/env python3
"""Helpers to build a MoveGroup action goal for an end-effector pose target.

These construct the ``Constraints`` (position + orientation) that tell MoveIt
"move this link's origin to this pose". Field names verified against the
installed ``moveit_msgs``/``shape_msgs`` definitions (Humble).
"""

from __future__ import annotations

from geometry_msgs.msg import Pose, PoseStamped, Vector3
from moveit_msgs.msg import (
    BoundingVolume,
    Constraints,
    MotionPlanRequest,
    OrientationConstraint,
    PositionConstraint,
    RobotState,
    WorkspaceParameters,
)
from shape_msgs.msg import SolidPrimitive


def build_pose_constraints(
    tip_link: str,
    target: PoseStamped,
    position_tolerance: float,
    orientation_tolerance: float,
) -> Constraints:
    """Build a Constraints message requiring ``tip_link`` to reach ``target``.

    Position is constrained to a small sphere (radius ``position_tolerance``) at
    the target point; orientation is constrained within ``orientation_tolerance``
    on each axis. ``target.header.frame_id`` may be any TF frame known to MoveIt;
    it is transformed to the group's planning frame internally.
    """
    constraints = Constraints()

    # ── Position constraint: tiny sphere at the target point ──
    pos = PositionConstraint()
    pos.header = target.header
    pos.link_name = tip_link
    pos.target_point_offset = Vector3(x=0.0, y=0.0, z=0.0)  # constrain the link origin

    sphere = SolidPrimitive()
    sphere.type = SolidPrimitive.SPHERE
    sphere.dimensions = [position_tolerance]  # SPHERE_RADIUS = dimensions[0]

    region_pose = Pose()
    region_pose.position = target.pose.position
    region_pose.orientation.w = 1.0

    pos.constraint_region = BoundingVolume(
        primitives=[sphere],
        primitive_poses=[region_pose],
    )
    pos.weight = 1.0
    constraints.position_constraints = [pos]

    # ── Orientation constraint ──
    ori = OrientationConstraint()
    ori.header = target.header
    ori.link_name = tip_link
    ori.orientation = target.pose.orientation
    ori.absolute_x_axis_tolerance = orientation_tolerance
    ori.absolute_y_axis_tolerance = orientation_tolerance
    ori.absolute_z_axis_tolerance = orientation_tolerance
    ori.parameterization = OrientationConstraint.XYZ_EULER_ANGLES
    ori.weight = 1.0
    constraints.orientation_constraints = [ori]

    return constraints


def build_motion_plan_request(
    group_name: str,
    tip_link: str,
    target: PoseStamped,
    start_state: RobotState,
    planning_frame: str,
    *,
    planner_id: str = "",
    num_planning_attempts: int = 5,
    allowed_planning_time: float = 5.0,
    position_tolerance: float = 1e-3,
    orientation_tolerance: float = 1e-2,
    max_velocity_scaling: float = 0.5,
    max_acceleration_scaling: float = 0.5,
) -> MotionPlanRequest:
    """Assemble a MotionPlanRequest for a single pose goal."""
    request = MotionPlanRequest()
    request.group_name = group_name
    request.planner_id = planner_id
    request.num_planning_attempts = num_planning_attempts
    request.allowed_planning_time = allowed_planning_time
    request.max_velocity_scaling_factor = max_velocity_scaling
    request.max_acceleration_scaling_factor = max_acceleration_scaling
    request.start_state = start_state
    request.goal_constraints = [
        build_pose_constraints(tip_link, target, position_tolerance, orientation_tolerance)
    ]

    # OMPL wants non-zero workspace bounds; give it a generous box.
    workspace = WorkspaceParameters()
    workspace.header.frame_id = planning_frame
    workspace.min_corner = Vector3(x=-2.0, y=-2.0, z=-2.0)
    workspace.max_corner = Vector3(x=2.0, y=2.0, z=2.0)
    request.workspace_parameters = workspace

    return request
