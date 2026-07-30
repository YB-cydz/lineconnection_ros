# 人型机器人强化学习控制完成指定任务（线缆连接）
作者：林宇恒 单位：北京邮电大学具身智能机器人操作实验室 更新日期：2026年7月23日  

## 环境

| 组件 | 版本 |
|------|------|
| Ubuntu | 22.04.5 LTS (Jammy) |
| Kernel | 6.8.0-124-generic |
| ROS | ROS 2 Humble (Desktop) |
| Python | 3.10 |
| Conda | 25.11.1 |
| PyTorch | 2.13.0 |
| MuJoCo | 3.10.0 |
| stable-baselines3 | 2.9.0 |
| Gymnasium | 1.3.0 |
| NumPy | 2.2.6 |
| OpenCV-Python | 5.0.0.93 |
| Matplotlib | 3.10.9 |

## 文件结构
├── config                      // 配置  
├── imgs                        // 演示图片  
├── robot_model                 // 机器人模型文件  
├── src                         // 源码  
│   ├── sim/                    // 仿真环境，包括仿真环境打开、相机读取、关节控制   
│   ├── convert/                // 模型转换工具  
│   ├── rl/                     // 强化学习  
│   └── testall/                // 测试脚本  
├── worklog                     // 工作日志  
├── .gitignore  
└── readme.md      

### 场景搭建
将urdf模型转换为mujoco所需的mjcf模型(已经转换好了，要转换自己的模型需修改文件路径)
```
python3 src/convert/urdf_to_mjcf.py
```
  
添加仿真摄像头
直接ai改吧[doge]。提示词示例：
```
为tianyi2.xml的机器人头部添加深度摄像头，生成新的xml文件，不要覆盖原文件，摄像头可以输出RGB图像与深度图像。摄像头具体参数如下：奥比中光 Gemini 335 是一款双目结构光 RGB‑D 相机。彩色传感器分辨率 1920×1080 @30fps，视场角水平 69°、垂直 42°、对角线 77°；深度传感器分辨率 1280×800 @30fps，视场角水平 79°、垂直 63°、对角线 93°，工作距离 0.2 m–2.5 m，深度精度优于 2%（2 m 内），彩色与深度已对齐，基线约 40 mm，整机尺寸约 95×35×25 mm，重量约 100 g，USB 3.0 接口。在 MuJoCo 仿真中将其建模为头部固定相机：采用彩色传感器的垂直 FOV 42°（fovy="42"），分辨率设为 1920×1080（可降低至 640×480 用于训练），深度裁剪近平面 near="0.2"、远平面 far="2.5"，内参由视场角和分辨率自动计算。位置安放在机器人头部连杆前上方（示例局部坐标 pos="0.12 0 0.08"），光轴指向前方，四元数默认为 1 0 0 0（需根据头部坐标系调整为看向场景方向）。渲染时通过同一相机同时获取 RGB 图像（renderer.render()）和深度图像（renderer.render(renderer.DEPTH)），真实深度由 depth * (far - near) + near 换算。
```
  
创建场景
比较复杂的场景可以自行寻找模型，对于简单的场景可以直接AI生成XML文件(一次不能生成完美的模型，多次调整)。提示词示例：
```
创建场景xml文件scene_connectline.xml， 包含一个桌子（1.2m*0.8m，高0.75m，视为刚体）、有USB-A接口的充电头（0.03m*0.055m*0.055m，视为刚体，在其中一个0.03m*0.055m的面上有一个标准USB-A接口12mm*4.5mm，深度为14mm，内部舌片厚2.2mm，距离四周均有一定距离保证线头可以插入），要跟长为1m的USB-A转TYPEC线材，USB-A端线头尺寸与上面接口对应，线头经过个15mm*5mm*19mm的刚体与线体连接，线头视为刚体，线体可视为多段链条，桌子是固定的物体，充电头和线都是可以自由物体
```
  
合并场景与机器人  
```
python3 src/convert/merge_scene.py
```
  
场景测试
```
source install/setup.bash
ros2 launch sim sim.launch.py
```
![imgs/scene.png](imgs/scene.png)

### 关节控制
关节控制和关节数据读取都是JointState.msg，topic分别是"/joint_command"和"/joint_states"  
关节控制测试
```
source install/setup.bash
ros2 launch sim sim.launch.py
```
再开一个终端
```
source install/setup.bash
ros2 run testall joint_control_test
```

### 规划器
从一个简单的逆解改为使用moveit2,moveit效果可以在rviz中独立演示，也可以桥接入mujoco，桥接节点将/sim/joint_states转化为moveit需要的/joint_states，/moveit/arm/planned_trajectory转化为/joint_command控制仿真

moveit独立测试（仅 RViz，不连仿真）
```
source install/setup.bash
ros2 launch moveit demo.launch.py
```
  
手臂位姿初始化
```
source install/setup.bash
ros2 run planner arm_init_node
```

### 桥接节点

`bridge_node` 负责打通 MuJoCo 仿真与 MoveIt/RViz 之间的数据链路，替代 `ros2_control` mock 硬件。

### IK 快速求解节点

`ik_node` 是一个轻量级逆运动学求解器，专为强化学习训练设计。与 MoveIt 规划链路不同，它通过加载 MuJoCo 模型直接在本地进行运动学计算（不跑物理仿真），省去 MoveGroup action 的 IPC 开销。
```
source install/setup.bash
ros2 launch planner ik_sim.launch.py
```

moveit+mujoco联合启动（一键启动仿真 + MoveIt + 桥接 + 手臂初始化 + 手势控制）
```
source install/setup.bash
ros2 launch planner moveit_sim.launch.py           # 完整启动（含 RViz）
ros2 launch planner moveit_sim.launch.py rviz:=false  # 无 RViz（训练用）
```
  
```
也可以在 RViz 里直接点击 Plan & Execute 规划运动到目标位姿。
![imgs/planner.png](imgs/planner.png)

手部抓取动作（同上，由 moveit_sim 联合启动自动运行）
```
source install/setup.bash
ros2 run planner gesture_node
```
```
source install/setup.bash
ros2 run testall hand_state_test
```
![imgs/motion.png](imgs/motion.png)

### 遥操作

`tele_node` 集成相机采集 / YOLO 人体关键点检测 / 坐标变换，将操作者手臂动作映射为机器人末端目标位姿，发布到 `left_arm/target_pose` 和 `right_arm/target_pose`。支持实时相机和录制视频回放两种模式，可保存遥操作数据为 CSV。

- **相机实时模式（ik_node 求解）：** 用 MuJoCo DLS 逆运动学直接求解关节角，低延迟
- **视频回放 + MoveIt 规划模式：** 用 MoveIt2 规划链路（plan_node → MoveGroup → bridge_node）替代 ik_node，利用 OMPL 运动规划避免关节限位和碰撞

```bash
source install/setup.bash
# 相机实时 + ik_node
ros2 launch tele teleop.launch.py
# 视频回放 + ik_node
ros2 launch tele teleop_video.launch.py video_prefix:=/path/to/tele_rec_xxx
# 视频回放 + MoveIt 规划（推荐用于数据收集回放）
ros2 launch tele teleop_moveit_video.launch.py video_prefix:=/path/to/tele_rec_xxx
```

### 真实机器人状态中继

`bodyctrl_msgs` 包定义真实机器人电机状态消息（`MotorStatus`/`MotorStatusMsg`），不含 IDL，仅依赖 `std_msgs`。`tianyi` 包中的 `real_robot_relay` 节点订阅 6 路真实机器人话题（头部/腰部/手臂/腿部/左右手），将电机 ID 按 `MotorName` 枚举映射为 URDF 关节名，聚合成标准 `sensor_msgs/JointState` 发布到 `/joint_states`，驱动 RViz 中机器人模型跟随真实机器人运动。

```bash
# 构建
colcon build --symlink-install --packages-select bodyctrl_msgs tianyi
source install/setup.bash

# 启动 RViz 可视化（需真实机器人数据源）
ros2 launch tianyi real_robot_rviz.launch.py
ros2 launch tianyi real_robot_rviz.launch.py rviz:=false  # 仅 relay
```
