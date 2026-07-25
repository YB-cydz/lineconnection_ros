#!/usr/bin/env python3
"""Generate MoveIt config files derived from the tianyi2 URDF.

Reads ``tianyi2.0_urdf_with_hands.urdf`` and emits (into ``../config``):
  * ``tianyi2.srdf``              — planning groups (left_arm/right_arm), ``ready`` group
                                   state, passive (mimic) joints, and an adjacent-link
                                   collision matrix (disable_collisions for every joint's
                                   parent/child pair).
  * ``joint_limits.yaml``         — velocity/acceleration limits per revolute joint.
  * ``initial_positions.yaml``    — nominal (zero) joint positions for the mock hardware.
  * ``tianyi2.ros2_control.xacro``— ``mock_components/GenericSystem`` hardware exposing every
                                   revolute joint with position command + position/velocity state.

Re-run whenever the URDF changes::

    python3 src/moveit/scripts/generate_config.py

The hand-authored files (kinematics.yaml, *_controllers.yaml, ompl_planning.yaml,
pilz_cartesian_limits.yaml, tianyi2.urdf.xacro) are NOT regenerated.
"""

from __future__ import annotations

import os
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

# ── Robot kinematics definition (independent of the URDF body) ───────────────
ROBOT_NAME = "tianyi2.0_complete"
URDF_RELPATH = "urdf/tianyi2.0_urdf_with_hands.urdf"  # inside the tianyi2_urdf package

# Left/right arm: 7-DOF chain. base_link = waist_yaw_link so the chain includes
# shoulder_pitch_{l,r}_joint (MoveIt excludes the base link's *own* parent joint,
# so waist_yaw_joint is NOT pulled in — exactly the 7 arm joints). This matches the
# old planner's IK root (waist_yaw_link).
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

# Nominal "ready" pose — a small shoulder splay keeps the 7-DOF arm off
# singularity without folding the wrist into the elbow (which self-collides).
# Values are clamped to each joint's URDF limits at generation time.
READY_POSE = {
    "shoulder_pitch_l_joint": 0.0, "shoulder_roll_l_joint": 0.2,
    "shoulder_yaw_l_joint": 0.0, "elbow_pitch_l_joint": 0.0,
    "elbow_yaw_l_joint": 0.0, "wrist_pitch_l_joint": 0.0, "wrist_roll_l_joint": 0.0,
    "shoulder_pitch_r_joint": 0.0, "shoulder_roll_r_joint": -0.2,
    "shoulder_yaw_r_joint": 0.0, "elbow_pitch_r_joint": 0.0,
    "elbow_yaw_r_joint": 0.0, "wrist_pitch_r_joint": 0.0, "wrist_roll_r_joint": 0.0,
}


def find_urdf() -> Path:
    """Resolve the URDF path: tianyi2_urdf package share → workspace robot_model/."""
    try:
        from ament_index_python.packages import get_package_share_directory
        p = Path(get_package_share_directory("tianyi2_urdf")) / URDF_RELPATH
        if p.exists():
            return p
    except Exception:
        pass
    # Fallback: workspace source tree (dev workflow, mirrors sim/launch).
    ws = Path(__file__).resolve().parents[3]  # src/moveit/scripts → workspace root
    for cand in (ws / "robot_model" / "tianyi2_urdf" / URDF_RELPATH,
                 ws / "robot_model" / "tianyi2.0_urdf_with_hands.urdf"):
        if cand.exists():
            return cand
    raise FileNotFoundError("Could not find tianyi2.0_urdf_with_hands.urdf "
                            "(build tianyi2_urdf or pass a path)")


def parse_urdf(urdf_path: Path):
    """Return (robot_name, joints) where joints is a list of dicts."""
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
    """All links downstream of `root` (inclusive) via the joint tree."""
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


# Hand roots: each hand is a fixed sub-tree whose finger meshes overlap at the
# nominal (open-hand) pose. The hands are held fixed during arm planning, so
# disable self-collisions within each hand to avoid false positives.
HAND_ROOTS = ["L_base_link", "R_base_link"]


# ── Emitters ─────────────────────────────────────────────────────────────────

def emit_srdf(robot_name, joints, out: Path):
    revolute = [j for j in joints if j["type"] in ("revolute", "continuous")]
    mimic_joints = [j for j in joints if j["mimic_of"]]

    lines = [
        '<?xml version="1.0" encoding="utf-8"?>',
        f'<!-- Autogenerated by {Path(__file__).name} from the tianyi2 URDF. '
        'Edit groups here or in the generator and re-run. -->',
        '<robot name="' + robot_name + '">',
    ]

    # Groups (chains)
    for gname, g in ARM_GROUPS.items():
        lines.append(f'  <group name="{gname}">')
        lines.append(f'    <chain base_link="{g["base_link"]}" tip_link="{g["tip_link"]}"/>')
        lines.append('  </group>')

    # Group states ("ready") — clamped within limits
    for gname, g in ARM_GROUPS.items():
        lines.append(f'  <group_state name="ready" group="{gname}">')
        for jn in g["joints"]:
            j = next(x for x in joints if x["name"] == jn)
            val = clamp(READY_POSE.get(jn, 0.0), j["lower"], j["upper"])
            lines.append(f'    <joint name="{jn}" value="{val:.6f}"/>')
        lines.append('  </group_state>')

    # Passive (mimic) joints — MoveIt should not plan them independently
    for j in mimic_joints:
        lines.append(f'  <passive_joint name="{j["name"]}"/>')

    # Collision matrix (ACM):
    #  1) All link pairs within graph distance ≤ 2 — adjacent links and links
    #     sharing an intermediate link. Their meshes overlap around joints
    #     (CAD artifacts) and they cannot meaningfully collide, so disable them.
    #  2) All pairs within each hand sub-tree — finger meshes overlap at the
    #     open-hand pose; hands are held fixed during arm planning.
    # Pairs farther apart (arm-folding, arm-body, inter-arm) are still checked.
    # For production use, regenerate a sampled ACM via moveit_setup_assistant.
    all_links = sorted({j["parent"] for j in joints if j["parent"]} |
                       {j["child"] for j in joints if j["child"]})
    children: dict[str, list[str]] = {}
    for j in joints:
        if j["parent"] and j["child"]:
            children.setdefault(j["parent"], []).append(j["child"])

    def dist(a: str, b: str) -> int:
        if a == b:
            return 0
        # BFS over the undirected link graph.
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

    lines.append('  <!-- Links within graph distance 2 (joint-region mesh overlaps). -->')
    for i in range(len(all_links)):
        for k in range(i + 1, len(all_links)):
            if dist(all_links[i], all_links[k]) <= 2:
                _disable(all_links[i], all_links[k], "Close")

    lines.append('  <!-- Within each hand (held fixed during arm planning). -->')
    for root in HAND_ROOTS:
        hand = subtree_links(joints, root)
        for i in range(len(hand)):
            for k in range(i + 1, len(hand)):
                _disable(hand[i], hand[k], "Hand")

    lines.append('</robot>')
    out.write_text("\n".join(lines) + "\n")


def emit_joint_limits(joints, out: Path):
    lines = [
        '# Autogenerated from the tianyi2 URDF. Overrides/augments URDF limits for planning.',
        '# max_acceleration is not in the URDF; set to max_velocity as a conservative default.',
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
    lines = [
        '# Autogenerated nominal joint positions for the mock ros2_control hardware.',
        'initial_positions:']
    for j in joints:
        if j["type"] not in ("revolute", "continuous"):
            continue
        # Keep "ready" pose for arm joints, zero otherwise.
        val = clamp(READY_POSE.get(j["name"], 0.0), j["lower"], j["upper"])
        lines.append(f'  {j["name"]}: {val:.6f}')
    out.write_text("\n".join(lines) + "\n")


def emit_ros2_control_xacro(joints, out: Path):
    """mock_components/GenericSystem exposing every revolute joint."""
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
    print(f"robot name: {robot_name}, joints: {len(joints)} "
          f"({sum(1 for j in joints if j['type'] in ('revolute','continuous'))} revolute, "
          f"{sum(1 for j in joints if j['mimic_of'])} mimic)")

    emit_srdf(robot_name, joints, config_dir / "tianyi2.srdf")
    emit_joint_limits(joints, config_dir / "joint_limits.yaml")
    emit_initial_positions(joints, config_dir / "initial_positions.yaml")
    emit_ros2_control_xacro(joints, config_dir / "tianyi2.ros2_control.xacro")

    for f in ("tianyi2.srdf", "joint_limits.yaml",
              "initial_positions.yaml", "tianyi2.ros2_control.xacro"):
        print(f"  wrote config/{f}")


if __name__ == "__main__":
    main()
