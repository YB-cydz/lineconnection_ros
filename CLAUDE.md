# CLAUDE.md

## 工作方式

- **始终使用中文回复。**
- **修改代码前，先简要说明修改思路和方案，不要直接给出代码。** 待用户确认后再编写代码。
- **每次完成一个功能模块后，在 [readme.md](readme.md) 中添加一段说明**（不超过 200 字，包含功能用途和核心实现思路，附带启动指令，参照现有 readme 的章节结构和代码块格式）。
- **严禁使用绝对路径。** 所有路径通过 `get_package_share_directory()`、`os.path.dirname(__file__)` 或基于工作空间根目录的相对路径获取。
- **代码保持解耦。** 新功能优先作为独立节点/独立包实现，通过 ROS 2 话题与其他模块通信。每个包应能独立运行和测试，不直接 import 其他包的内部模块（`msgs` 消息定义除外）。桥接逻辑放入独立的桥接包，不混入源包。
- **非必要不加锁。** rclpy 默认 SingleThreadedExecutor 串行执行所有回调，无并发竞争。
- **colcon build 不使用 `--symlink-install`**，避免入口脚本 shebang 指向系统 Python 导致找不到 conda 包元数据。
- **launch 文件中使用 `_find_python` 作为 Node 的 `prefix`**，确保子进程使用 conda 环境的 Python（而非 entry_point 脚本 shebang 指定的系统 Python）。该函数通过 `CONDA_PREFIX` 环境变量定位 conda python3，回退到 `sys.executable`。参照 `src/sim/launch/sim.launch.py` 的实现。
- **YAML 配置由节点自行读取**（通过 `ament_index` 定位 share 目录），不由 launch 传入。
- **忽略 `src/tele/` 目录**，不要读取、修改或引用其中的任何文件。

## 项目

天一二号双臂人形机器人强化学习控制，完成线缆连接（USB-A 插入充电头）任务。目标是通用 RL 控制参考框架，可迁移至其他操作任务。作者 林宇恒，北京邮电大学具身智能机器人操作实验室。

运行环境：ROS 2 Humble + conda 环境 `sim`（Python 3.10）。所有命令需先 `conda activate sim` 和 `source install/setup.bash`。

## 包结构

| 包 | 类型 | 职责 |
|----|------|------|
| `msgs` | CMake | 自定义 ROS 消息（`BodyJoints`/`ArmJoints`/`HandJoints`/`JointState`/`SceneObjects`/`ContactForces`）和服务（`srv/Replay.srv`，int8 index → bool success + string message） |
| `bodyctrl_msgs` | CMake | 真实机器人底层消息定义（`CmdMotorCtrl`/`CmdSetMotorPosition`/`MotorStatusMsg`/`MotorCtrl`/`SetMotorPosition` 等），与机器人端一致 |
| `sim` | Python | MuJoCo 仿真引擎：加载 MJCF、物理循环、关节控制（5 路指令/状态）、RGB-D 相机；`moveit_bridge_node`（5路仿真状态→`/joint_states`） |
| `moveit` | CMake | MoveIt2 规划器：话题驱动规划（`plan_node` → MoveGroup action）、场景障碍物（`scene_objects_node`）、轨迹执行（`trac_node`，FollowJointTrajectory→`/joint_command`）、手臂位姿初始化（`arm_init_node`）、RViz 可视化 |
| `hand` | Python | 双手手势控制：`f2_gesture_node`（/gesture_cmd→`/joint_command/{left,right}_hand`）、`g2_gesture_node`（/gesture_cmd→`/left|right_hand/angle_set`） |
| `tianyi` | Python | 真实机器人集成：`robot_relay_node`（状态→`/joint_states`→RViz）、`motion_record_node`（指令录制为 CSV）、`motion_replay_node`（CSV 多文件回放，服务触发）、`virtual_bridge`（回放指令→仿真控制） |
| `convert` | Python | 离线工具：URDF↔MJCF 转换、场景+机器人合并 |
| `testall` | Python | 测试脚本：`joint_control_test`（关节控制）、`moveit_test`（末端位姿→MoveIt）、`gesture_test`（手部状态） |

包间依赖：`msgs` ← `sim`；`msgs` + `rh5dg2_interfaces` ← `hand`；`bodyctrl_msgs` + `msgs` ← `tianyi`；`tiansuo` 依赖 `hand`（teleop_node / teleop_simple_node 读取 f2_gestures.yaml 手势数）；`moveit` 独立（依赖外部 moveit_msgs/tianyi2_urdf）。

## 核心话题

### 指令话题（5 路独立 → MuJoCo）

| 话题 | 类型 | 发布者 |
|------|------|--------|
| `/joint_command/body` | `BodyJoints` | `trajectory_executor` / `virtual_bridge` |
| `/joint_command/left_arm` | `ArmJoints` | `trajectory_executor` / `virtual_bridge` |
| `/joint_command/right_arm` | `ArmJoints` | `trajectory_executor` / `virtual_bridge` |
| `/joint_command/left_hand` | `HandJoints` | `f2_gesture_node` / `virtual_bridge` |
| `/joint_command/right_hand` | `HandJoints` | `f2_gesture_node` / `virtual_bridge` |

### 状态话题（5 路独立 ← MuJoCo）

| 话题 | 类型 | 说明 |
|------|------|------|
| `/sim/joint_states/body` | `BodyJoints` | 头腰部 7 关节 |
| `/sim/joint_states/left_arm` | `ArmJoints` | 左臂 7 关节 |
| `/sim/joint_states/right_arm` | `ArmJoints` | 右臂 7 关节 |
| `/sim/joint_states/left_hand` | `HandJoints` | 左手 12 关节 |
| `/sim/joint_states/right_hand` | `HandJoints` | 右手 12 关节 |

→ `joint_state_relay` 聚合 5 路为 `/joint_states`（`sensor_msgs/JointState`）

### 真实机器人控制指令话题（6 路）

| 话题 | 类型 | 说明 |
|------|------|------|
| `/head/cmd_ctrl` | `CmdMotorCtrl` | 头部 3 电机（ID 1-3） |
| `/arm/cmd_ctrl` | `CmdMotorCtrl` | 左右臂 14 电机（ID 11-17, 21-27） |
| `/waist/cmd_pos` | `CmdSetMotorPosition` | 腰部 3 电机（ID 31-32） |
| `/leg/cmd_pos` | `CmdSetMotorPosition` | 腿部电机（ID 51-52, 默认禁用） |
| `/inspire_hand/ctrl/left_hand` | `JointState` | 左手 6 手指（motor ID 1-6 字符串） |
| `/inspire_hand/ctrl/right_hand` | `JointState` | 右手 6 手指（motor ID 1-6 字符串） |

### 真实机器人状态话题

| 话题 | 类型 | 说明 |
|------|------|------|
| `/head/status` | `MotorStatusMsg` | 头部电机状态 |
| `/arm/status` | `MotorStatusMsg` | 手臂电机状态 |
| `/waist/status` | `MotorStatusMsg` | 腰部电机状态 |
| `/leg/status` | `MotorStatusMsg` | 腿部电机状态 |
| `/inspire_hand/state/left_hand` | `JointState` | 左手手指状态 |
| `/inspire_hand/state/right_hand` | `JointState` | 右手手指状态 |

### 回放相关话题与服务

| 名称 | 类型 | 方向 | 说明 |
|------|------|------|------|
| `/motion_record/start` | `Trigger` 服务 | → record | 开始录制 |
| `/motion_record/stop` | `Trigger` 服务 | → record | 停止录制并保存 CSV |
| `/motion_replay/play` | `Replay` 服务 | → replay | 传入 index，开始回放；回放中调用返回 success=false |
| `/motion_replay/stop` | `Trigger` 服务 | → replay | 停止回放 |
| `/motion_replay/done` | `Int8` 话题 | replay → | 回放完成时发布，值为完成索引 |

### MoveIt 规划话题

- `left_arm/target_pose`, `right_arm/target_pose` (`PoseStamped`) — 双臂末端目标位姿，由 `arm_init_node` 发布，`plan_node` 订阅后转为 MoveGroup action
- `/collision_object` (`CollisionObject`) — 场景障碍物，由 `scene_objects_node` 发布
- `<arm>_controller/follow_joint_trajectory` — MoveIt 调用轨迹执行的 action，由 ros2_control `joint_trajectory_controller` 提供

### 其他

- `/camera/rgb`, `/camera/depth`, `/camera/camera_info` — 头部 RGB-D 相机输出
- `/gesture_cmd` (`GesturesMsg`) — 手势指令（left/right_gesture + left/right_range），由 `f2_gesture_node` / `g2_gesture_node` 订阅

## 关键文件

- 完整仿真场景：`robot_model/scene_with_robot.xml`（由 `merge_scene.py` 生成）
- 机器人 MJCF：`robot_model/tianyi2_with_camera.xml`
- 机器人 URDF（含双手）：`robot_model/tianyi2.0_urdf_with_hands.urdf`
- 自定义消息定义：`src/msgs/msg/`、`src/msgs/srv/`
- 真实机器人消息定义：`src/bodyctrl_msgs/msg/`
- 关节名映射表：`src/sim/sim/joint.py` 中的 `BODY_MSG_FIELDS`/`ARM_MSG_FIELDS`/`HAND_MSG_FIELDS`
- 电机分组配置（record/replay/relay/virtual_bridge 共用）：`src/tianyi/config/motor_groups.yaml`
- 回放配置（CSV 列表、loop、speed_scale）：`src/tianyi/config/motion_replay.yaml`
- YAML 配置：`src/moveit/config/arm_init_poses.yaml`（双臂初始化位姿）、`src/hand/config/f2_gestures.yaml`（F2 手势）、`src/hand/config/g2_gestures.yaml`（G2 手势）、`src/moveit/config/scene_objects.yaml`（场景障碍物）
- MoveIt 脚本：`src/moveit/scripts/plan_node.py`（话题→MoveGroup action）、`src/moveit/scripts/scene_objects_node.py`（障碍物发布）
- MoveIt 独立启动：`src/moveit/launch/plan.launch.py`（move_group + ros2_control + RViz + plan_node + scene_objects）
- 联合启动：`src/sim/launch/moveit_sim.launch.py`（仿真 + MoveIt + 桥接 + 手臂初始化 + 手势控制）
- 仿真↔MoveIt 桥接：`src/sim/sim/moveit_bridge_node.py`
- 天轶真实机器人节点：`src/tianyi/tianyi/robot_relay_node.py`（状态→RViz）、`motion_record_node.py`（录制）、`motion_replay_node.py`（回放）、`virtual_bridge.py`（回放→仿真桥接）
- 天轶启动：`src/tianyi/launch/real_robot_rviz.launch.py`（真实机器人 RViz）、`src/tianyi/launch/sim_replay.launch.py`（仿真+桥接+回放一键启动）

## 构建与启动

详见 [readme.md](readme.md) 各章节的启动指令。常用命令：

```bash
conda activate sim
colcon build --packages-select <pkg>
source install/setup.bash
```

- 场景准备：`python3 src/convert/merge_scene.py`
- 独立仿真：`ros2 launch sim sim.launch.py`
- 独立 MoveIt：`ros2 launch moveit plan.launch.py`
- 联合运行：`ros2 launch sim moveit_sim.launch.py`
- 仿真回放：`ros2 launch tianyi sim_replay.launch.py`
- 真实机器人 RViz：`ros2 launch tianyi real_robot_rviz.launch.py`

### 测试节点

```bash
ros2 run testall joint_control_test    # 交互式关节控制
ros2 run testall moveit_test          # 交互式 MoveIt 目标位姿发布
ros2 run testall gesture_test         # 交互式手部状态控制
ros2 run moveit arm_init_node.py       # 双臂初始化（自动发布预设位姿）
```

### 天轶节点

```bash
ros2 run tianyi robot_relay_node       # 真实机器人状态 → /joint_states
ros2 run tianyi motion_record_node     # 指令录制为 CSV
ros2 run tianyi motion_replay_node     # CSV 多文件回放（服务触发）
ros2 run tianyi virtual_bridge         # 回放指令 → 仿真控制话题
```

## 兼容性注意

- `cv_bridge` 在 NumPy 2.x 下可能崩溃，`sim/camera.py` 已有回退处理
- MuJoCo depth 渲染结果可能是 (H,W) 或 (H,W,1)，需 `squeeze(-1)` 统一
- `MoveItConfigsBuilder` API 在 Humble 不同版本间有差异
- ROS 2 Humble 的 `ActionServer.__init__` 需要 `execute_callback` 必选参数；使用 `handle_accepted_callback` 时仍需传占位 lambda
- `create_timer` 不支持 `oneshot` 参数（Humble），用 `destroy_timer` 手动停止
- `declare_parameter` 不支持嵌套 dict 类型，需拆分为平铺参数或从 YAML 文件直接读取
- `ros2 run` 的入口脚本 shebang 由 colcon 根据当前 `python3` 路径生成，conda 环境下正常
- 因时灵巧手话题 `msg.name` 为 motor ID 字符串（`"1"`~`"6"`），不是手指名
