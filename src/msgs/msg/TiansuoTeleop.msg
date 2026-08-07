# 天索主端遥操作设备完整状态
#
# ZMQ 接收节点 (zmq_node) 解析后发布此消息，
# teleop_node / teleop_simple_node 订阅后映射到 5 路仿真控制话题。

# 臂部关节位置 (7 DOF, rad)
float32[7] left_arm
float32[7] right_arm

# 手部开合度 (0~1)
float32 left_hand
float32 right_hand

# 腰部位置 (rad)
float32 waist

# 按钮 (5 个)
bool[5] left_button
bool[5] right_button

# 滚轮（有符号）
int32 left_scroll
int32 right_scroll

# 摇杆 (-1~1, 2 轴)
float32[2] left_joystick
float32[2] right_joystick

# 扳机 (0~1)
float32 left_trigger
float32 right_trigger
