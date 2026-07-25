# moveit — 天一二号双臂机器人 MoveIt2 规划器

独立完整的 MoveIt2 软件包，加载 `tianyi2.0_urdf_with_hands.urdf` 模型到
RViz 中，并规划左右末端执行器的目标位姿（从话题读取）。与工作区其余部分解耦：
**仅使用标准 ROS 消息**（不依赖 `msgs`/`sim`），所有话题位于 `/moveit/` 下，
不会与仿真管线的 `/joint_command`、`/joint_states`、`/hand_state`、`/camera/*` 冲突。

## 架构

```
/moveit/{left,right}_arm/target_pose (PoseStamped)
        │  planning_node
        ▼
   /move_group action  ──►  规划（+ 模拟硬件执行）
        │
        ├── /move_group/display_planned_path  → RViz（轨迹显示）
        └── /moveit/<arm>/planned_trajectory  (JointTrajectory)  → 未来桥接模块
            /moveit/<arm>/plan_status         (String)

move_group ◄── tianyi2.urdf.xacro（纯 URDF + 模拟 ros2_control）
                tianyi2.srdf（left_arm / right_arm 规划组）
                运动学 / OMPL / 控制器配置
```

执行使用 `mock_components/GenericSystem`——纯粹在 MoveIt 内部模拟动画，
**不是**仿真/真实机器人桥接。起始状态默认为 move_group 的当前状态。

## 前提条件

1. 构建模型包（提供 URDF + 网格文件，通过 `package://tianyi2_urdf/...` 引用）：

   ```bash
   cd ~/ros2ws
   conda activate sim            # ROS 兼容的 Python 3.10（见仓库 README）
   source /opt/ros/humble/setup.bash
   colcon build --packages-select tianyi2_urdf --cmake-args -DBUILD_TESTING=OFF
   ```

2. 构建本包：

   ```bash
   colcon build --packages-select moveit
   source install/setup.bash
   ```

## 运行

```bash
ros2 launch moveit moveit_demo.launch.py
```

RViz 启动后显示机器人；MotionPlanning 面板和 Trajectory 显示已预配置。
然后在另一个终端发送目标位姿。目标必须位于对应臂的可达工作空间内，
且不能靠近奇异点——建议首次测试时从名义位姿出发做小幅移动：

```bash
ros2 topic pub --once /moveit/right_arm/target_pose geometry_msgs/PoseStamped \
  "{header: {frame_id: 'base'},
    pose: {position: {x: 0.049, y: -0.399, z: 0.492},
           orientation: {x: -0.143, y: 0.0, z: 0.0, w: 0.990}}}"
```

`planning_node` 规划后（默认）在模拟硬件上执行，机器人模型会动画移动到目标。
规划出的轨迹同时发布到 `/moveit/right_arm/planned_trajectory`，
状态（`SUCCESS` 或 `FAILED:<code>`）发布到 `/moveit/right_arm/plan_status`。

### 启动参数

| 参数         | 默认值  | 含义                                              |
|-------------|---------|------------------------------------------------------|
| `rviz`      | true    | 是否启动 RViz                                        |
| `plan_only` | false   | `planning_node`：true=仅规划, false=规划+模拟执行  |

### planning_node 参数（通过 `ros2 run moveit planning_node --ros-args -p ...`）

| 参数                          | 默认值                         |
|-------------------------------|-------------------------------|
| `planning_frame`              | `base`                        |
| `plan_only`                   | `false`                       |
| `planner_id`                  | `""`（使用 OMPL 默认规划器）    |
| `num_planning_attempts`       | `5`                           |
| `allowed_planning_time`       | `5.0`                         |
| `position_tolerance`          | `1e-3`（米，球体半径）          |
| `orientation_tolerance`       | `1e-2`（弧度，每轴容差）        |
| `left_group`/`right_group`    | `left_arm` / `right_arm`      |
| `left_tip`/`right_tip`        | `left_tcp_link` / `right_tcp_link` |
| `left_target_topic`/`right_target_topic` | `/moveit/left_arm/target_pose` / `/moveit/right_arm/target_pose` |

## 话题（全部位于 `/moveit/` 下——与 sim 无冲突）

- 订阅：`/moveit/left_arm/target_pose`、`/moveit/right_arm/target_pose`（`PoseStamped`）
- 发布：`/moveit/<arm>/planned_trajectory`（`JointTrajectory`）、
  `/moveit/<arm>/plan_status`（`String`）

## 可扩展性——未来仿真/真实机器人集成（此处尚未实现）

本包的设计允许后续无需重构即可接入仿真和真实机器人：

1. **当前关节角度（起始状态）**——在 `moveit/state_source.py` 中实现一个
   `StateSource`，从机器人关节读取并返回填充好的 `RobotState`，
   然后设置到节点上。默认的 `CurrentStateSource` 使用 move_group 监控的状态。
2. **执行**——将 `config/tianyi2.ros2_control.xacro` 中的 `mock_components/GenericSystem`
   插件替换为真实硬件接口（标准 ros2_control），或订阅
   `/moveit/<arm>/planned_trajectory` 后转发到机器人。
3. **规划组**——编辑 `scripts/generate_config.py`（`ARM_GROUPS`）添加
   `dual_arm` 组或手部组，然后重新运行生成。

## 重新生成派生配置

`config/tianyi2.srdf`、`joint_limits.yaml`、`initial_positions.yaml` 和
`tianyi2.ros2_control.xacro` 均由 URDF 自动生成。URDF 变更后请重新运行：

```bash
python3 src/moveit/scripts/generate_config.py
```

## 已知限制

- **自碰撞矩阵 (ACM) 为启发式方法。** SRDF 禁用了图距离 ≤ 2 的连杆对
  （关节区域网格重叠）以及手部内部连杆对的碰撞检测。双臂间、臂-体间
  和手臂折叠碰撞仍然会被检测。生产环境建议使用 `moveit_setup_assistant`
  重新生成采样 ACM。
- **仅 KDL IK，无 TRAC-IK。** 当前环境仅安装了 `kdl_kinematics_plugin`
  （未安装 TRAC-IK）。KDL 是局部求解器：靠近运动学奇异点或工作空间边界的
  目标会返回 `FAILED:-31`（`NO_IK_SOLUTION`），即使实际可达。
  换一个稍有不同的目标通常能成功。安装 `ros-humble-trac-ik-*` 并将
  `kinematics.yaml` 切换为 `trac_ik_kinematics_plugin/TRAC_IKKinematicsPlugin`
  可大幅提升 IK 鲁棒性。
- **独立的 `/joint_states`。** 演示程序从模拟硬件在 `/joint_states` 上发布
  `sensor_msgs/JointState`。`sim` 包在同一话题上发布*自定义*的
  `msgs/JointState`——因此**在桥接模块存在之前，请勿与 `sim` 同时运行**。
  应用层话题（`/moveit/...`）永远不会冲突。
- **Action 名称。** `move_group` 在 action 名称 `move_action` 下提供
  `moveit_msgs/action/MoveGroup`（可使用 `ros2 node info /move_group` 验证）。
  节点从参数 `move_group_action`（默认 `move_action`）读取此值，
  若你的 MoveIt 构建不同可自行调整。

