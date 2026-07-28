# CLAUDE.md

## 工作方式

- **始终使用中文回复。**
- **修改代码前，先简要说明修改思路和方案，不要直接给出代码。** 待用户确认后再编写代码。
- **每次完成一个功能模块后，在 [readme.md](readme.md) 中添加一段说明**（不超过 200 字，包含功能用途和核心实现思路，附带启动指令，参照现有 readme 的章节结构和代码块格式）。
- **严禁使用绝对路径。** 所有路径通过 `get_package_share_directory()`、`os.path.dirname(__file__)` 或基于工作空间根目录的相对路径获取。
- **代码保持解耦。** 新功能优先作为独立节点/独立包实现，通过 ROS 2 话题与其他模块通信。每个包应能独立运行和测试，不直接 import 其他包的内部模块（`msgs` 消息定义除外）。桥接逻辑放入独立的桥接包，不混入源包。
- **非必要不加锁。** rclpy 默认 SingleThreadedExecutor 串行执行所有回调，无并发竞争。
- **launch 中所有 Python 节点需加 `prefix=_find_python()`** 指向 conda Python，否则 `--symlink-install` 下系统 Python 找不到包元数据。
- **YAML 配置由节点自行读取**（通过 `ament_index` 定位 share 目录），不由 launch 传入。

## 项目

天一二号双臂人形机器人强化学习控制，完成线缆连接（USB-A 插入充电头）任务。目标是通用 RL 控制参考框架，可迁移至其他操作任务。作者 林宇恒，北京邮电大学具身智能机器人操作实验室。

运行环境：ROS 2 Humble + conda 环境 `sim`（Python 3.10）。所有命令需先 `conda activate sim` 和 `source install/setup.bash`。

## 包结构

| 包 | 类型 | 职责 |
|----|------|------|
| `msgs` | CMake | 自定义 ROS 消息：`JointState`（含 BodyJoints/ArmJoints/HandJoints 子消息） |
| `sim` | Python | MuJoCo 仿真引擎：加载 MJCF、物理循环、关节控制、RGB-D 相机 |
| `moveit` | CMake | MoveIt2 规划器：话题驱动规划（`plan_node` → MoveGroup action）、场景障碍物（`scene_objects_node`）、RViz 可视化 |
| `planner` | Python | 桥接层：`joint_state_relay`（5路状态→`/joint_states`）、`trajectory_executor`（JointTrajectory→臂部指令，含 FollowJointTrajectory action server）、`grab_node`（手部控制）、`arm_init_node`（双臂初始化位姿）、`bridge_node`（MuJoCo↔MoveIt 双向桥接） |
| `convert` | Python | 离线工具：URDF↔MJCF 转换、场景+机器人合并 |
| `testall` | Python | 测试脚本：`joint_control_test`（关节控制）、`moveit_test`（末端位姿→MoveIt）、`gesture_test`（手部状态） |
| `rl` | — | 强化学习（待实现） |

包间依赖：`msgs` ← `sim` ← `planner`，`moveit` 独立（依赖外部 moveit_msgs/tianyi2_urdf）。`planner` 桥接 `sim` ↔ `moveit`，不修改两边的内部逻辑。

## 核心话题

### 指令话题（5 路独立 → MuJoCo）

| 话题 | 类型 | 发布者 |
|------|------|--------|
| `/joint_command/body` | `BodyJoints` | —（预留） |
| `/joint_command/left_arm` | `ArmJoints` | `trajectory_executor` |
| `/joint_command/right_arm` | `ArmJoints` | `trajectory_executor` |
| `/joint_command/left_hand` | `HandJoints` | —（预留） |
| `/joint_command/right_hand` | `HandJoints` | `grab_node` |

### 状态话题（5 路独立 ← MuJoCo）

| 话题 | 类型 | 说明 |
|------|------|------|
| `/sim/joint_states/body` | `BodyJoints` | 头腰部 7 关节 |
| `/sim/joint_states/left_arm` | `ArmJoints` | 左臂 7 关节 |
| `/sim/joint_states/right_arm` | `ArmJoints` | 右臂 7 关节 |
| `/sim/joint_states/left_hand` | `HandJoints` | 左手 12 关节 |
| `/sim/joint_states/right_hand` | `HandJoints` | 右手 12 关节 |

→ `joint_state_relay` 聚合 5 路为 `/joint_states`（`sensor_msgs/JointState`）

### MoveIt 规划话题

- `left_arm/target_pose`, `right_arm/target_pose` (`PoseStamped`) — 双臂末端目标位姿，由 `arm_init_node` 发布，`plan_node` 订阅后转为 MoveGroup action
- `/collision_object` (`CollisionObject`) — 场景障碍物，由 `scene_objects_node` 发布
- `<arm>_controller/follow_joint_trajectory` — MoveIt 调用轨迹执行的 action，由 ros2_control `joint_trajectory_controller` 提供

### 其他

- `/camera/rgb`, `/camera/depth`, `/camera/camera_info` — 头部 RGB-D 相机输出
- `/gesture_state` (`Int8`) — 手部开合控制（0=开，1=闭），由 `gesture_node` 订阅

## 关键文件

- 完整仿真场景：`robot_model/scene_with_robot.xml`（由 `merge_scene.py` 生成）
- 机器人 MJCF：`robot_model/tianyi2_with_camera.xml`
- 自定义消息定义：`src/msgs/msg/` 目录
- 关节名映射表：`src/sim/sim/joint.py` 中的 `BODY_MSG_FIELDS`/`ARM_MSG_FIELDS`/`HAND_MSG_FIELDS`，`src/planner/planner/joint_state_relay.py` 中有同步副本
- YAML 配置：`src/planner/config/arm_init_poses.yaml`（双臂初始化位姿）、`src/planner/config/grab_hand_poses.yaml`（手部关节角度）、`src/moveit/config/scene_objects.yaml`（场景障碍物）
- MoveIt 脚本：`src/moveit/scripts/plan_node.py`（话题→MoveGroup action）、`src/moveit/scripts/scene_objects_node.py`（障碍物发布）
- MoveIt 启动：`src/moveit/launch/plan.launch.py`（move_group + ros2_control + RViz + plan_node + scene_objects）

## 构建与启动

详见 [readme.md](readme.md) 各章节的启动指令。常用命令：

```bash
conda activate sim
colcon build --symlink-install --packages-select <pkg>
source install/setup.bash
```

- 场景准备：`python3 src/convert/merge_scene.py`
- 独立仿真：`ros2 launch sim sim.launch.py`
- 独立 MoveIt：`ros2 launch moveit plan.launch.py`
- 联合运行：`ros2 launch planner moveit_sim.launch.py`

### 测试节点

```bash
ros2 run testall joint_control_test    # 交互式关节控制
ros2 run testall moveit_test          # 交互式 MoveIt 目标位姿发布
ros2 run testall gesture_test         # 交互式手部状态控制
ros2 run planner arm_init_node         # 双臂初始化（自动发布预设位姿）
```

## 兼容性注意

- `cv_bridge` 在 NumPy 2.x 下可能崩溃，`sim/camera.py` 已有回退处理
- MuJoCo depth 渲染结果可能是 (H,W) 或 (H,W,1)，需 `squeeze(-1)` 统一
- `MoveItConfigsBuilder` API 在 Humble 不同版本间有差异
- ROS 2 Humble 的 `ActionServer.__init__` 需要 `execute_callback` 必选参数；使用 `handle_accepted_callback` 时仍需传占位 lambda
- `create_timer` 不支持 `oneshot` 参数（Humble），用 `destroy_timer` 手动停止
- `declare_parameter` 不支持嵌套 dict 类型，需拆分为平铺参数或从 YAML 文件直接读取
