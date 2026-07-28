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

moveit+mujoco联合启动（一键启动仿真 + MoveIt + 桥接 + 手臂初始化 + 手势控制）
```
source install/setup.bash
ros2 launch planner moveit_sim.launch.py           # 完整启动（含 RViz）
ros2 launch planner moveit_sim.launch.py rviz:=false  # 无 RViz（训练用）
```
  
```
也可以在 RViz 里直接点击 Plan & Execute 规划运动到目标位姿。
![imgs/planner.png](imgs/planner.png)

MoveIt2 直接规划测试（不通过话题，直接调用 `pymoveit2.MoveIt2` 规划并执行），支持关节空间和笛卡尔空间两种模式：
```
source install/setup.bash
ros2 run testall moveit_test
```
  
手臂位姿初始化（由 moveit_sim 联合启动自动运行，也可单独启动）
```
source install/setup.bash
ros2 run planner arm_init_node
```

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

### 桥接节点

`bridge_node` 负责打通 MuJoCo 仿真与 MoveIt/RViz 之间的数据链路，替代 `ros2_control` mock 硬件。功能分为两部分：

1. **状态同步**：订阅 5 路 `/sim/joint_states/*` 自定义话题，聚合为 40 关节的标准 `/joint_states`（`sensor_msgs/JointState`），供 `robot_state_publisher` 更新 TF，使 RViz 中机器人跟随仿真姿态。
2. **轨迹执行**：提供 `left_arm_controller/follow_joint_trajectory` 和 `right_arm_controller/follow_joint_trajectory` 两个 action server，接收 MoveIt 规划结果后线性插值，逐点发布到 `/joint_command/<arm>` 驱动仿真手臂。

```bash
ros2 run planner bridge_node
```

### 强化学习 (SAC)

使用 SAC (Soft Actor-Critic) 训练双臂机器人完成 USB-A 线缆插入充电头任务。RL 输出末端位姿增量，经 MoveIt IK 求解（带碰撞检测）后由底层执行。奖励函数包含接近、抓取、对齐、插入、平滑、掉落、碰撞 7 个分量，参数可在 `config/reward_params.yaml` 中调整。

**Reward 测试工具**（手动操作验证奖励函数）：
```bash
ros2 launch rl rl_test.launch.py
```

**训练**（无 GUI，快速）：
```bash
ros2 launch rl rl_train.launch.py gui:=false rviz:=false
```

**可视化训练**（MuJoCo GUI + 实时 reward 曲线）：
```bash
ros2 launch rl rl_vis.launch.py
```

奖励参数调优：编辑 `src/rl/config/reward_params.yaml` 后运行测试工具并按 `Ctrl+R` 热加载。