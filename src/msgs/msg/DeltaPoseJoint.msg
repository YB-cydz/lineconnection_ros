# 遥操作增量模式（按钮 mode1/mode2）组合目标
#
# 在单个 MoveGroup goal 中同时包含末端位姿增量 + 关节增量，
# 避免 pose/joint 两个话题各自触发 goal 互相抢占取消。
#
# mode1（x/y 平移）: pose.position.x/y = 摇杆增量(m)，z=0，
#   orientation = 单位四元数（无旋转增量），joints 留空
# mode2（z + wrist_roll）: pose.position.z = 摇杆增量(m)，
#   joints.name = ["wrist_roll_{l|r}_joint"], joints.position = [增量(rad)]
#
# 所有增量均为 base/world 系，plan_node 叠加到当前 TF/关节值
geometry_msgs/PoseStamped pose
sensor_msgs/JointState joints
