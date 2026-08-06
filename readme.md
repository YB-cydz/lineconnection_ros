# 天轶2机器人自制功能包
作者：林宇恒 单位：北京邮电大学具身智能机器人操作实验室 更新日期：2026年8月4日  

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
│   ├── bodyctrl_msgs/          // 机器控制相关话题  
│   ├── rh5dg2_interfaces/      // G2相关话题   
│   ├── msgs/                   // 该功能包需要的话题  
│   ├── hand/                   // F2/G2 灵巧手手势控制  
│   ├── moveit/                 // moveit规划、手臂位姿初始化
│   ├── sim/                    // 仿真环境，包括仿真环境打开、相机读取、关节控制   
│   ├── convert/                // 模型转换工具  
│   ├── tiansuo/                // 遥操臂  
│   ├── tianyi/                 // 机器人控制       
│   ├── camera/                 // 传统视觉测试  
│   └── testall/                // 测试脚本    
├── .gitignore  
├── CLAUDE.md 
└── readme.md      

### 场景搭建
将urdf模型转换为mujoco所需的mjcf模型(已经转换好了，要转换自己的模型需修改文件路径)
```bash
python3 src/convert/urdf_to_mjcf.py
```
  
添加仿真摄像头
直接ai改吧[doge]。提示词示例：
```bash
为tianyi2.xml的机器人头部添加深度摄像头，生成新的xml文件，不要覆盖原文件，摄像头可以输出RGB图像与深度图像。摄像头具体参数如下：奥比中光 Gemini 335 是一款双目结构光 RGB‑D 相机。彩色传感器分辨率 1920×1080 @30fps，视场角水平 69°、垂直 42°、对角线 77°；深度传感器分辨率 1280×800 @30fps，视场角水平 79°、垂直 63°、对角线 93°，工作距离 0.2 m–2.5 m，深度精度优于 2%（2 m 内），彩色与深度已对齐，基线约 40 mm，整机尺寸约 95×35×25 mm，重量约 100 g，USB 3.0 接口。在 MuJoCo 仿真中将其建模为头部固定相机：采用彩色传感器的垂直 FOV 42°（fovy="42"），分辨率设为 1920×1080（可降低至 640×480 用于训练），深度裁剪近平面 near="0.2"、远平面 far="2.5"，内参由视场角和分辨率自动计算。位置安放在机器人头部连杆前上方（示例局部坐标 pos="0.12 0 0.08"），光轴指向前方，四元数默认为 1 0 0 0（需根据头部坐标系调整为看向场景方向）。渲染时通过同一相机同时获取 RGB 图像（renderer.render()）和深度图像（renderer.render(renderer.DEPTH)），真实深度由 depth * (far - near) + near 换算。
```
  
创建场景
比较复杂的场景可以自行寻找模型，对于简单的场景可以直接AI生成XML文件(一次不能生成完美的模型，多次调整)。提示词示例：
```bash
创建场景xml文件scene_connectline.xml， 包含一个桌子（1.2m*0.8m，高0.75m，视为刚体）、有USB-A接口的充电头（0.03m*0.055m*0.055m，视为刚体，在其中一个0.03m*0.055m的面上有一个标准USB-A接口12mm*4.5mm，深度为14mm，内部舌片厚2.2mm，距离四周均有一定距离保证线头可以插入），要跟长为1m的USB-A转TYPEC线材，USB-A端线头尺寸与上面接口对应，线头经过个15mm*5mm*19mm的刚体与线体连接，线头视为刚体，线体可视为多段链条，桌子是固定的物体，充电头和线都是可以自由物体
```
  
合并场景与机器人  
```bash
python3 src/convert/merge_scene.py
```
  
场景测试
```bash
source install/setup.bash
ros2 launch sim sim.launch.py
```
![imgs/scene.png](imgs/scene.png)

### 关节控制
关节控制和关节数据读取都是JointState.msg，topic分别是"/joint_command"和"/joint_states"  
关节控制测试
```bash
source install/setup.bash
ros2 launch sim sim.launch.py
```
再开一个终端
```bash
source install/setup.bash
ros2 run testall joint_control_test
```

### 规划器
从一个简单的逆解改为使用moveit2,moveit效果可以在rviz中独立演示，也可以桥接入mujoco，桥接节点将/sim/joint_states转化为moveit需要的/joint_states，/moveit/arm/planned_trajectory转化为/joint_command控制仿真

moveit独立测试（仅 RViz，不连仿真）
```bash
source install/setup.bash
ros2 launch moveit demo.launch.py
```
  
手臂位姿初始化
```bash
source install/setup.bash
ros2 run moveit arm_init_node.py
```

### 桥接节点

`moveit_bridge_node` 将仿真状态同步至 `/joint_states`；`trac_node` 接收 MoveIt 规划结果执行轨迹，两节点共同替代 `ros2_control` mock 硬件。

moveit+mujoco联合启动（一键启动仿真 + MoveIt + 桥接 + 手臂初始化 + 手势控制）
```bash
source install/setup.bash
ros2 launch sim moveit_sim.launch.py           # 完整启动（含 RViz）
ros2 launch sim moveit_sim.launch.py rviz:=false  # 无 RViz
```
  
也可以在 RViz 里直接点击 Plan & Execute 规划运动到目标位姿。
![imgs/planner.png](imgs/planner.png)

### 场景障碍物与允许碰撞矩阵

`scene_objects_node` 启动时向 MoveIt 发布静态障碍物（任务桌子），并发布允许碰撞矩阵（PlanningScene diff）：插线任务要求指尖在桌面表面操作（压线、贴桌面插线），若桌面为完全禁碰障碍物，起点/目标指尖贴桌会被判碰撞导致规划失败（RRTConnect 目标树采样失败）。故在 `moveit/config/scene_objects.yaml` 的 `allowed_contacts` 中允许 8 个指尖 link 与 table 接触，前臂/手腕等其余部位仍与桌面避碰。

```bash
ros2 run moveit scene_objects_node.py
```

### 天轶机器人连接

`bodyctrl_msgs` 包与机器人上话题相同。连接机器后，`robot_relay_node` 将真实机器人运动映射到rviz上，演示用。

```bash
source install/setup.bash
ros2 launch tianyi real_robot_rviz.launch.py
```

### 动作录制与回放

`motion_record_node` 订阅真实机器人的控制指令话题，保存为 CSV 文件。`motion_replay_node` 读取多个 CSV 路径，通过 `/motion_replay/play`（Int8）接收回放索引，按原始时间间隔将关节指令重建并发布回真实机器人话题。

```bash
ros2 run tianyi motion_record_node
ros2 service call /motion_record/start std_srvs/srv/Trigger  # 开始录制
ros2 service call /motion_record/stop std_srvs/srv/Trigger   # 停止并保存

ros2 run tianyi motion_replay_node
ros2 service call /motion_replay/play msgs/srv/Replay "{index: 0}"   # 回放第 0 个文件
```

`sim_bridge_node` 将机器人控制话题转换成仿真控制，用于在仿真中查看录制动作

```bash
ros2 launch tianyi sim_replay.launch.py
ros2 service call /motion_replay/play msgs/srv/Replay "{index: 0}" # 回放第 0 个 CSV
```

### 灵巧手控制

F2手先需要启动bodyctrl，G2手先需要额外启动脚本（双手start_rh5g2_both.sh 右手start_rh5g2_right.sh 如果启动报错则重启机器）  
F2手势在hand的f2_gestures.yaml里，G2手势在hand的g2_gestures.yaml；手势数自动从f2_gestures.yaml读取  
F2发布 `/joint_command/{left,right}_hand`（用于接入仿真），需要再启动ctrl_node连接仿真控制话题与真实控制话题才能控制手，G2可以直接控制手。  
```bash
ros2 run hand f2_gesture_node
ros2 run hand g2_gesture_node
```

### 遥操作

每次遥操数据流开始（含中断后重新开始），双臂先由 MoveIt 规划一条缓慢轨迹接近当前遥操值，到达后切换为直接遥操直控，避免瞬移。接近期间操作者移动主端，目标会跟随重规划；超时则强制切换直控兜底。可通过按钮切换为微操模式，由遥操改为通过摇杆控制末端位姿进行微调。  
  
仿真测试
```bash
ros2 launch tiansuo teleop_sim.launch.py               # 默认无 RViz，仿真摄像头关闭（enable_camera=false）
ros2 launch tiansuo teleop_sim.launch.py rviz:=true    # 开启 RViz 查看规划
```
  
真实机器控制，可通过修改tianyi下的motor_groups.yaml来修改要把哪些控制映射到真实控制话题。  
```bash
source install/setup.bash
ros2 launch tiansuo teleop_gesture.launch.py # F2
ros2 launch tiansuo teleop_g2.launch.py # G2
ros2 launch tiansuo teleop_all.launch.py # 如果两边手不一样启动这个
```
