#!/usr/bin/env bash
# ============================================================
# kill_all.sh — 清空所有未正常退出的 ROS 2 / 仿真相关进程
#
# 用途：遥操/仿真环境通过 Ctrl+C 或异常退出后，ros2 launch
# 的子树可能残留（move_group、sim_node、ik_node 等仍在运行），
# 多套环境并存会在同一 ROS 域争抢话题/服务。本脚本一键清空，
# 清理前后各打印一次进程清单供核对。
#
# 用法：
#     bash kill_all.sh          # 或 chmod +x kill_all.sh 后 ./kill_all.sh
# ============================================================

# 需清理的关键进程名（pkill -f 精确匹配，避免误杀无关程序）
PATTERNS=(
    "ros2 launch"
    "move_group"
    "sim_node"
    "teleop_node"
    "zmq_node"
    "ik_node"
    "plan_node"
    "trac_node"
    "moveit_bridge_node"
    "robot_state_publisher"
    "arm_init_node"
    "scene_objects_node"
    "f2_gesture_node"
    "g2_gesture_node"
    "rviz2"
)

GREP_RE="ros2 launch|move_group|sim_node|teleop_node|zmq_node|ik_node|plan_node|trac_node|moveit_bridge|robot_state_publisher|arm_init|scene_objects|gesture_node|rviz2"

echo "=== 清理前残留进程 ==="
ps -eo pid,args | grep -E "$GREP_RE" | grep -v grep || echo "（无残留进程）"
echo ""

echo "=== 开始清理 ==="
# 1. 先杀 launch 进程树（连带其子进程）
pkill -f "ros2 launch" 2>/dev/null
sleep 1
# 2. 逐个精确匹配杀剩余节点（覆盖 launch 已死但子树残留的情况）
for pat in "${PATTERNS[@]}"; do
    pkill -f "$pat" 2>/dev/null
done
sleep 1

echo ""
echo "=== 清理后剩余 ==="
ps -eo pid,args | grep -E "$GREP_RE" | grep -v grep || echo "（无残留，全部清理干净）"
