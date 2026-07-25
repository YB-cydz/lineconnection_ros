#!/usr/bin/env python3
"""从 tianyi2 URDF 生成 MoveIt 配置文件。

读取 ``tianyi2.0_urdf_with_hands.urdf`` 并生成以下文件（输出至 ``../config``）：
  * ``tianyi2.srdf``              — 规划组（left_arm/right_arm）、"ready" 组状态、
                                   被动（mimic）关节，以及基于相邻连杆的碰撞矩阵
                                   （每对父子连杆的 disable_collisions）。
  * ``joint_limits.yaml``         — 各旋转关节的速度/加速度限制。
  * ``initial_positions.yaml``    — 模拟硬件的名义（零位）关节位置。
  * ``tianyi2.ros2_control.xacro``— 模拟硬件接口，为每个旋转关节暴露位置指令
                                   和位置/速度状态接口（mock_components/GenericSystem）。

URDF 变更后请重新运行::

    python3 src/moveit/scripts/generate_config.py

以下手写文件不会被重新生成：kinematics.yaml、*_controllers.yaml、ompl_planning.yaml、
pilz_cartesian_limits.yaml、tianyi2.urdf.xacro。
"""

from __future__ import annotations

import os
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

# ── 机器人运动学定义（独立于 URDF 本体） ─────────────────────────────────
ROBOT_NAME = "tianyi2.0_complete"
URDF_RELPATH = "urdf/tianyi2.0_urdf_with_hands.urdf"  # 位于 tianyi2_urdf 包内

# 左右臂：7-DOF 运动链。base_link = waist_yaw_link，使运动链包含
# shoulder_pitch_{l,r}_joint（MoveIt 排除 base_link 自身的父关节，
# 因此 waist_yaw_joint 不会被拉入——刚好 7 个关节）。
# 这与旧规划器的 IK 根（waist_yaw_link）保持一致。
ARM_GROUPS = {
    "left_arm": {
        "base_link": "waist_yaw_link",
        "tip_link": "left_tcp_link",
        "joints": [
            "shoulder_pitch_l_joint",
            "shoulder_roll_l_joint",
            "shoulder_yaw_l_joint",
            "elbow_pitch_l_joint",
            "elbow_yaw_l_joint",
            "wrist_pitch_l_joint",
            "wrist_roll_l_joint",
        ],
    },
    "right_arm": {
        "base_link": "waist_yaw_link",
        "tip_link": "right_tcp_link",
        "joints": [
            "shoulder_pitch_r_joint",
            "shoulder_roll_r_joint",
            "shoulder_yaw_r_joint",
            "elbow_pitch_r_joint",
            "elbow_yaw_r_joint",
            "wrist_pitch_r_joint",
            "wrist_roll_r_joint",
        ],
    },
}

# 名义"ready"位姿——小幅肩部外展使 7-DOF 臂避开奇异点，
# 同时避免手腕折叠到肘部（后者会导致自碰撞）。
# 生成时各值会被夹紧到关节的 URDF 限制范围内。
READY_POSE = {
    "shoulder_pitch_l_joint": 0.0, "shoulder_roll_l_joint": 0.2,
    "shoulder_yaw_l_joint": 0.0, "elbow_pitch_l_joint": 0.0,
    "elbow_yaw_l_joint": 0.0, "wrist_pitch_l_joint": 0.0, "wrist_roll_l_joint": 0.0,
    "shoulder_pitch_r_joint": 0.0, "shoulder_roll_r_joint": -0.2,
    "shoulder_yaw_r_joint": 0.0, "elbow_pitch_r_joint": 0.0,
    "elbow_yaw_r_joint": 0.0, "wrist_pitch_r_joint": 0.0, "wrist_roll_r_joint": 0.0,
}


def find_urdf() -> Path:
    """查找 URDF 路径：优先从 tianyi2_urdf 包的 share 目录查找，
    其次在工作空间的 robot_model/ 目录查找。"""
    try:
        from ament_index_python.packages import get_package_share_directory
        p = Path(get_package_share_directory("tianyi2_urdf")) / URDF_RELPATH
        if p.exists():
            return p
    except ImportError:
        pass
    # 回退：工作空间源码树（开发工作流，与 sim/launch 一致）
    ws = Path(__file__).resolve().parents[3]  # src/moveit/scripts → 工作空间根目录
    for cand in (ws / "robot_model" / "tianyi2_urdf" / URDF_RELPATH,
                 ws / "robot_model" / "tianyi2.0_urdf_with_hands.urdf"):
        if cand.exists():
            return cand
    raise FileNotFoundError("找不到 tianyi2.0_urdf_with_hands.urdf "
                            "（请先构建 tianyi2_urdf 或传入路径参数）")


def parse_urdf(urdf_path: Path):
    """解析 URDF，返回 (robot_name, joints)，joints 为字典列表。"""
    tree = ET.parse(urdf_path)
    root = tree.getroot()
    robot_name = root.get("name", ROBOT_NAME)
    joints = []
    for j in root.findall("joint"):
        name = j.get("name")
        jtype = j.get("type")
        parent = j.find("parent")
        child = j.find("child")
        lim = j.find("limit")
        mimic = j.find("mimic")
        joint = {
            "name": name,
            "type": jtype,
            "parent": parent.get("link") if parent is not None else None,
            "child": child.get("link") if child is not None else None,
            "lower": float(lim.get("lower", 0.0)) if lim is not None else 0.0,
            "upper": float(lim.get("upper", 0.0)) if lim is not None else 0.0,
            "velocity": float(lim.get("velocity", 0.0)) if lim is not None else 0.0,
            "effort": float(lim.get("effort", 0.0)) if lim is not None else 0.0,
            "mimic_of": mimic.get("joint") if mimic is not None else None,
        }
        joints.append(joint)
    return robot_name, joints


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


def subtree_links(joints, root: str) -> list[str]:
    """获取 `root`（含）下游的所有连杆，通过关节树 BFS 遍历。"""
    children: dict[str, list[str]] = {}
    for j in joints:
        if j["parent"] and j["child"]:
            children.setdefault(j["parent"], []).append(j["child"])
    out, stack = [], [root]
    while stack:
        link = stack.pop()
        if link in out:
            continue
        out.append(link)
        stack.extend(children.get(link, []))
    return out


# 手部根连杆：每只手是一个固定的子运动链，
# 在名义（张手）位姿下手指网格体之间存在重叠。
# 手臂规划时手部保持固定，因此禁用手部内部的
# 自碰撞以避免误检。
HAND_ROOTS = ["L_base_link", "R_base_link"]


# ── 文件生成器 ─────────────────────────────────────────────────────────────

def emit_srdf(robot_name, joints, out: Path):
    """生成 tianyi2.srdf：规划组、组状态、被动关节和碰撞矩阵。"""
    revolute = [j for j in joints if j["type"] in ("revolute", "continuous")]
    mimic_joints = [j for j in joints if j["mimic_of"]]

    lines = [
        '<?xml version="1.0" encoding="utf-8"?>',
        f'<!-- 由 {Path(__file__).name} 从 tianyi2 URDF 自动生成。'
        '可在此处或生成器中编辑规划组后重新运行。 -->',
        '<robot name="' + robot_name + '">',
    ]

    # 规划组（运动链）
    for gname, g in ARM_GROUPS.items():
        lines.append(f'  <group name="{gname}">')
        lines.append(f'    <chain base_link="{g["base_link"]}" tip_link="{g["tip_link"]}"/>')
        lines.append('  </group>')

    # 组状态（"ready"）——夹紧在关节限制范围内
    for gname, g in ARM_GROUPS.items():
        lines.append(f'  <group_state name="ready" group="{gname}">')
        for jn in g["joints"]:
            j = next(x for x in joints if x["name"] == jn)
            val = clamp(READY_POSE.get(jn, 0.0), j["lower"], j["upper"])
            lines.append(f'    <joint name="{jn}" value="{val:.6f}"/>')
        lines.append('  </group_state>')

    # 被动（mimic）关节——MoveIt 不应独立规划它们
    for j in mimic_joints:
        lines.append(f'  <passive_joint name="{j["name"]}"/>')

    # 碰撞矩阵（ACM）：
    #  1) 图距离 ≤ 2 的所有连杆对——相邻连杆及共享中间连杆的连杆对。
    #     它们的网格体在关节周围重叠（CAD 伪影），不可能发生有意义的碰撞，故禁检。
    #  2) 每只手子树内的所有连杆对——在张手位姿下手指网格体重叠；
    #     手臂规划时手部保持固定。
    # 距离更远的连杆对（手臂折叠、臂-体碰撞、双臂碰撞）仍然会被检测。
    # 生产环境建议使用 moveit_setup_assistant 重新生成采样 ACM。
    all_links = sorted({j["parent"] for j in joints if j["parent"]} |
                       {j["child"] for j in joints if j["child"]})
    children: dict[str, list[str]] = {}
    for j in joints:
        if j["parent"] and j["child"]:
            children.setdefault(j["parent"], []).append(j["child"])

    def dist(a: str, b: str) -> int:
        """无向连杆图中的 BFS 最短距离。"""
        if a == b:
            return 0
        frontier, seen_b = [a], {a}
        d = 0
        while frontier and d < 3:
            d += 1
            nxt = []
            for link in frontier:
                for nb in children.get(link, []):
                    if nb not in seen_b:
                        if nb == b:
                            return d
                        seen_b.add(nb)
                        nxt.append(nb)
                for parent, kids in children.items():
                    if link in kids and parent not in seen_b:
                        if parent == b:
                            return d
                        seen_b.add(parent)
                        nxt.append(parent)
            frontier = nxt
        return 99

    seen: set[tuple[str, str]] = set()

    def _disable(a: str, b: str, reason: str):
        key = tuple(sorted((a, b)))
        if key in seen:
            return
        seen.add(key)
        lines.append(f'  <disable_collisions link1="{a}" link2="{b}" '
                     f'reason="{reason}"/>')

    lines.append('  <!-- 图距离 ≤ 2 的连杆对（关节区域网格重叠）。 -->')
    for i in range(len(all_links)):
        for k in range(i + 1, len(all_links)):
            if dist(all_links[i], all_links[k]) <= 2:
                _disable(all_links[i], all_links[k], "Close")

    lines.append('  <!-- 每只手内部的连杆对（手臂规划时手部保持固定）。 -->')
    for root in HAND_ROOTS:
        hand = subtree_links(joints, root)
        for i in range(len(hand)):
            for k in range(i + 1, len(hand)):
                _disable(hand[i], hand[k], "Hand")

    lines.append('</robot>')
    out.write_text("\n".join(lines) + "\n")


def emit_joint_limits(joints, out: Path):
    """生成 joint_limits.yaml：从 URDF 限制中提取。max_acceleration 因
    URDF 中不存在，保守设为与 max_velocity 相同。"""
    lines = [
        '# 从 tianyi2 URDF 自动生成。覆盖/补充 URDF 中的规划用限制。',
        '# max_acceleration 在 URDF 中未定义，保守设为与 max_velocity 相同。',
        'joint_limits:',
    ]
    for j in joints:
        if j["type"] not in ("revolute", "continuous"):
            continue
        v = j["velocity"] if j["velocity"] > 0 else 1.0
        lines.append(f'  {j["name"]}:')
        lines.append(f'    has_velocity_limits: true')
        lines.append(f'    max_velocity: {v:.6f}')
        lines.append(f'    has_acceleration_limits: true')
        lines.append(f'    max_acceleration: {v:.6f}')
    out.write_text("\n".join(lines) + "\n")


def emit_initial_positions(joints, out: Path):
    """生成 initial_positions.yaml：模拟硬件关节名义位置。
    手臂关节保持"ready"位姿，其他关节置零。"""
    lines = [
        '# 自动生成的模拟 ros2_control 硬件名义关节位置。',
        'initial_positions:']
    for j in joints:
        if j["type"] not in ("revolute", "continuous"):
            continue
        val = clamp(READY_POSE.get(j["name"], 0.0), j["lower"], j["upper"])
        lines.append(f'  {j["name"]}: {val:.6f}')
    out.write_text("\n".join(lines) + "\n")


def emit_ros2_control_xacro(joints, out: Path):
    """生成 tianyi2.ros2_control.xacro：mock_components/GenericSystem
    暴露每个旋转关节。"""
    revolute = [j for j in joints if j["type"] in ("revolute", "continuous")]
    lines = [
        '<?xml version="1.0"?>',
        '<robot xmlns:xacro="http://www.ros.org/wiki/xacro">',
        '',
        '  <xacro:macro name="tianyi2_ros2_control" '
        'params="name initial_positions_file">',
        '    <xacro:property name="initial_positions" '
        'value="${xacro.load_yaml(initial_positions_file)[\'initial_positions\']}"/>',
        '',
        '    <ros2_control name="${name}" type="system">',
        '      <hardware>',
        '        <plugin>mock_components/GenericSystem</plugin>',
        '      </hardware>',
    ]
    for j in revolute:
        n = j["name"]
        lines.append(f'      <joint name="{n}">')
        lines.append('        <command_interface name="position"/>')
        lines.append('        <state_interface name="position">')
        lines.append(f"          <param name=\"initial_value\">${{initial_positions['{n}']}}</param>")
        lines.append('        </state_interface>')
        lines.append('        <state_interface name="velocity">')
        lines.append('          <param name="initial_value">0.0</param>')
        lines.append('        </state_interface>')
        lines.append('      </joint>')
    lines.append('    </ros2_control>')
    lines.append('  </xacro:macro>')
    lines.append('</robot>')
    out.write_text("\n".join(lines) + "\n")


def main():
    urdf_path = Path(sys.argv[1]) if len(sys.argv) > 1 else find_urdf()
    config_dir = Path(__file__).resolve().parent.parent / "config"
    config_dir.mkdir(parents=True, exist_ok=True)

    robot_name, joints = parse_urdf(urdf_path)
    print(f"URDF: {urdf_path}")
    print(f"机器人名称: {robot_name}, 关节总数: {len(joints)} "
          f"（旋转关节: {sum(1 for j in joints if j['type'] in ('revolute','continuous'))}, "
          f"mimic 关节: {sum(1 for j in joints if j['mimic_of'])}）")

    emit_srdf(robot_name, joints, config_dir / "tianyi2.srdf")
    emit_joint_limits(joints, config_dir / "joint_limits.yaml")
    emit_initial_positions(joints, config_dir / "initial_positions.yaml")
    emit_ros2_control_xacro(joints, config_dir / "tianyi2.ros2_control.xacro")

    for f in ("tianyi2.srdf", "joint_limits.yaml",
              "initial_positions.yaml", "tianyi2.ros2_control.xacro"):
        print(f"  已写入 config/{f}")


if __name__ == "__main__":
    main()
