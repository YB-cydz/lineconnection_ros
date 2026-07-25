#!/usr/bin/env python3
"""构建末端执行器位姿目标的 MoveGroup action goal 辅助函数。

这些函数构建 ``Constraints``（位置 + 方向），告诉 MoveIt
"将此连杆的原点移动到此位姿"。字段名称已对照 Humble 版本
已安装的 ``moveit_msgs``/``shape_msgs`` 消息定义进行验证。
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
    """构建要求 ``tip_link`` 到达 ``target`` 的 Constraints 消息。

    位置约束为以目标点为中心、``position_tolerance`` 为半径的小球体；
    方向约束在每个轴上允许 ``orientation_tolerance`` 的容差。
    ``target.header.frame_id`` 可以是 MoveIt 已知的任何 TF 坐标系，
    内部会自动转换到规划组的规划坐标系。
    """
    constraints = Constraints()

    # ── 位置约束：目标点处的小球体 ──
    pos = PositionConstraint()
    pos.header = target.header
    pos.link_name = tip_link
    pos.target_point_offset = Vector3(x=0.0, y=0.0, z=0.0)  # 约束连杆原点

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

    # ── 方向约束 ──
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
    """为单个位姿目标组装 MotionPlanRequest。"""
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

    # OMPL 需要非零的工作空间边界；提供一个宽松的包围盒。
    workspace = WorkspaceParameters()
    workspace.header.frame_id = planning_frame
    workspace.min_corner = Vector3(x=-2.0, y=-2.0, z=-2.0)
    workspace.max_corner = Vector3(x=2.0, y=2.0, z=2.0)
    request.workspace_parameters = workspace

    return request
