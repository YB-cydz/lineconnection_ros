# moveit — MoveIt2 dual-arm planner for tianyi2

A self-contained MoveIt2 package that opens the `tianyi2.0_urdf_with_hands.urdf` model in
RViz and plans to left/right end-effector target poses read from topics. It is decoupled
from the rest of the workspace: it uses **only standard ROS messages** (no `msgs`/`sim`
dependency) and keeps every topic under `/moveit/` so it never clashes with the sim
pipeline's `/joint_command`, `/joint_states`, `/hand_state`, or `/camera/*`.

## Architecture

```
/moveit/{left,right}_arm/target_pose (PoseStamped)
        │  planning_node
        ▼
   /move_group action  ──►  plan (+ execute on mock hardware)
        │
        ├── /move_group/display_planned_path  → RViz (Trajectory display)
        └── /moveit/<arm>/planned_trajectory  (JointTrajectory)  → future bridge
            /moveit/<arm>/plan_status         (String)

move_group ◄── tianyi2.urdf.xacro (plain URDF + mock ros2_control)
                tianyi2.srdf (left_arm / right_arm groups)
                kinematics / OMPL / controllers
```

Execution uses `mock_components/GenericSystem` — purely simulated animation inside
MoveIt, **not** a sim/real bridge. The start state defaults to move_group's current
state.

## Prerequisites

1. Build the model package (ships the URDF + meshes the URDF references via
   `package://tianyi2_urdf/...`):

   ```bash
   cd ~/ros2ws
   conda activate sim            # ROS-compatible python 3.10 (see repo readme)
   source /opt/ros/humble/setup.bash
   colcon build --packages-select tianyi2_urdf --cmake-args -DBUILD_TESTING=OFF
   ```

2. Build this package:

   ```bash
   colcon build --packages-select moveit
   source install/setup.bash
   ```

## Run

```bash
ros2 launch moveit moveit_demo.launch.py
```

RViz opens showing the robot; the MotionPlanning panel and Trajectory display are
preconfigured. Then send a target pose (terminal 2). The target must be in the
right arm's reachable workspace and not near a singularity — a small move from
the nominal pose is a safe first test:

```bash
ros2 topic pub --once /moveit/right_arm/target_pose geometry_msgs/PoseStamped \
  "{header: {frame_id: 'base'},
    pose: {position: {x: 0.049, y: -0.399, z: 0.492},
           orientation: {x: -0.143, y: 0.0, z: 0.0, w: 0.990}}}"
```

`planning_node` plans and (by default) executes on the mock, so the robot model
animates to the goal. The planned trajectory is also published on
`/moveit/right_arm/planned_trajectory`, and `SUCCESS` (or `FAILED:<code>`) on
`/moveit/right_arm/plan_status`.

### Launch arguments

| arg         | default | meaning                                              |
|-------------|---------|------------------------------------------------------|
| `rviz`      | true    | launch RViz                                          |
| `plan_only` | false   | `planning_node`: plan-only vs plan+execute on mock   |

### planning_node parameters (via `ros2 run moveit planning_node --ros-args -p ...`)

| param                       | default                       |
|-----------------------------|-------------------------------|
| `planning_frame`            | `base`                        |
| `plan_only`                 | `false`                       |
| `planner_id`                | `""` (OMPL default)           |
| `num_planning_attempts`     | `5`                           |
| `allowed_planning_time`     | `5.0`                         |
| `position_tolerance`        | `1e-3` (m, sphere radius)     |
| `orientation_tolerance`     | `1e-2` (rad, per axis)        |
| `left_group`/`right_group`  | `left_arm` / `right_arm`      |
| `left_tip`/`right_tip`      | `left_tcp_link` / `right_tcp_link` |
| `left_target_topic`/`right_target_topic` | `/moveit/left_arm/target_pose` / `/moveit/right_arm/target_pose` |

## Topics (all `/moveit/` — no clash with sim)

- Subscribed: `/moveit/left_arm/target_pose`, `/moveit/right_arm/target_pose` (`PoseStamped`)
- Published: `/moveit/<arm>/planned_trajectory` (`JointTrajectory`),
  `/moveit/<arm>/plan_status` (`String`)

## Extensibility — future sim/real integration (NOT implemented here)

The package is built so the simulation and real robot can be plugged in later without
restructuring:

1. **Current joint angles (start state)** — implement a `StateSource` in
   `moveit/state_source.py` that returns a `RobotState` filled from the robot's joints,
   then set it on the node. The default `CurrentStateSource` uses move_group's monitored
   state.
2. **Execution** — replace the `mock_components/GenericSystem` plugin in
   `config/tianyi2.ros2_control.xacro` with a real hardware interface (standard
   ros2_control), or subscribe a bridge to `/moveit/<arm>/planned_trajectory` and forward
   to the robot.
3. **Planning groups** — add a `dual_arm` group or hand groups by editing
   `scripts/generate_config.py` (`ARM_GROUPS`) and re-running it.

## Regenerating derived config

`config/tianyi2.srdf`, `joint_limits.yaml`, `initial_positions.yaml`, and
`tianyi2.ros2_control.xacro` are generated from the URDF. Re-run after URDF changes:

```bash
python3 src/moveit/scripts/generate_config.py
```

## Known limitations

- **Self-collision matrix (ACM) is heuristic.** The SRDF disables collisions for link
  pairs within graph distance ≤ 2 (joint-region mesh overlaps) and within each hand
  (held fixed during arm planning). Inter-arm, arm-body, and arm-folding collisions are
  still checked. For production, regenerate a sampled ACM with `moveit_setup_assistant`.
- **KDL IK, no TRAC-IK.** Only `kdl_kinematics_plugin` is available (TRAC-IK is not
  installed in this environment). KDL is a local solver: targets near a kinematic
  singularity or workspace boundary return `FAILED:-31` (`NO_IK_SOLUTION`) even when
  reachable. A slightly different target usually succeeds. Installing
  `ros-humble-trac-ik-*` and switching `kinematics.yaml` to `trac_ik_kinematics_plugin/TRAC_IKKinematicsPlugin`
  makes IK far more robust.
- **Standalone `/joint_states`.** The demo publishes `sensor_msgs/JointState` on
  `/joint_states` from the mock hardware. The `sim` package publishes a *custom*
  `msgs/JointState` on the same topic — so **do not run this demo alongside `sim`**
  until the bridge exists. The application topics (`/moveit/...`) never clash.
- **Action name.** `move_group` serves `moveit_msgs/action/MoveGroup` at action name
  `move_action` (verify with `ros2 node info /move_group`). The node reads this from the
  `move_group_action` param (default `move_action`) if your MoveIt build differs.

