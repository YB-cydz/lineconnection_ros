# CLAUDE.md

## 工作方式

- **始终使用中文回复。**
- **修改代码前，先简要说明修改思路和方案，不要直接给出代码。** 待用户确认后再编写代码。
- **每次完成一个功能模块后，在 [readme.md](readme.md) 中添加一段说明**（不超过 200 字，包含功能用途和核心实现思路，附带启动指令，参照现有 readme 的章节结构和代码块格式）。
- **严禁使用绝对路径。** 所有路径通过 `get_package_share_directory()`、`os.path.dirname(__file__)` 或基于工作空间根目录的相对路径获取。
- **代码保持解耦。** 新功能优先作为独立节点/独立包实现，通过 ROS 2 话题与其他模块通信。每个包应能独立运行和测试，不直接 import 其他包的内部模块（`msgs` 消息定义除外）。桥接逻辑放入独立的桥接包，不混入源包。

## 项目

天一二号双臂人形机器人强化学习控制，完成线缆连接（USB-A 插入充电头）任务。目标是通用 RL 控制参考框架，可迁移至其他操作任务。作者 林宇恒，北京邮电大学具身智能机器人操作实验室。

运行环境：ROS 2 Humble + conda 环境 `sim`（Python 3.10）。所有命令需先 `conda activate sim` 和 `source install/setup.bash`。

## 包结构

| 包 | 类型 | 职责 |
|----|------|------|
| `msgs` | CMake | 自定义 ROS 消息：`JointState`（含 BodyJoints/ArmJoints/HandJoints 子消息） |
| `sim` | Python | MuJoCo 仿真引擎：加载 MJCF、物理循环、关节控制、RGB-D 相机 |
| `moveit` | Python | MoveIt2 规划器：RViz 独立演示、话题驱动规划（MoveGroup action）、场景障碍物 |
| `planner` | Python | 桥接层：`joint_state_relay`（msgs→sensor_msgs）、`trajectory_executor`（JointTrajectory→/joint_command）、`grab_node`（手部控制） |
| `convert` | Python | 离线工具：URDF↔MJCF 转换、场景+机器人合并 |
| `testall` | Python | 测试脚本：交互式关节控制测试 |
| `rl` | — | 强化学习（待实现） |

包间依赖：`msgs` ← `sim` ← `planner`，`moveit` 独立（依赖外部 moveit_msgs/tianyi2_urdf）。`planner` 桥接 `sim` ↔ `moveit`，不修改两边的内部逻辑。

## 核心话题

- `/joint_command` (`msgs/JointState`) — 控制 MuJoCo 所有 41 个关节
- `/sim/joint_states` (`msgs/JointState`) — MuJoCo 当前关节角度
- `/joint_states` (`sensor_msgs/JointState`) — `joint_state_relay` 转换后给 MoveIt/robot_state_publisher
- `/moveit/<left_arm|right_arm>/target_pose` (`PoseStamped`) → `planned_trajectory` (`JointTrajectory`)
- `/camera/rgb`, `/camera/depth`, `/camera/camera_info` — 头部 RGB-D 相机输出
- `/hand_state` (`Int8`) — 手部开合控制（0=开，1=闭）

`joint_state_relay` 桥接：`/sim/joint_states` → `/joint_states`。`trajectory_executor` 桥接：`/moveit/<arm>/planned_trajectory` → `/joint_command`。

## 关键文件

- 完整仿真场景：`robot_model/scene_with_robot.xml`（由 `merge_scene.py` 生成）
- 机器人 MJCF：`robot_model/tianyi2_with_camera.xml`
- 自定义消息定义：`src/msgs/msg/` 目录
- 关节名映射表：`src/sim/sim/joint.py` 中的 `BODY_MSG_FIELDS`/`ARM_MSG_FIELDS`/`HAND_MSG_FIELDS`，`src/planner/planner/joint_state_relay.py` 中有同步副本

## 构建与启动

详见 [readme.md](readme.md) 各章节的启动指令。常用命令：

```bash
conda activate sim
colcon build --symlink-install --packages-select <pkg>
source install/setup.bash
```

- 场景准备：`python3 src/convert/merge_scene.py`
- 独立仿真：`ros2 launch sim sim.launch.py`
- 独立 MoveIt：`ros2 launch moveit moveit_demo.launch.py`
- 联合运行：`ros2 launch planner moveit_sim.launch.py`

## 兼容性注意

- `cv_bridge` 在 NumPy 2.x 下可能崩溃，`sim/camera.py` 已有回退处理
- MuJoCo depth 渲染结果可能是 (H,W) 或 (H,W,1)，需 `squeeze(-1)` 统一
- `MoveItConfigsBuilder` API 在 Humble 不同版本间有差异
