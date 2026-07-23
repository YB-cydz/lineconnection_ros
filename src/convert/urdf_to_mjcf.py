#!/usr/bin/env python3
"""
将URDF文件转换为MJCF文件 (使用相对路径，自动添加位置执行器)。

生成:
  - robot_model/tianyi2.xml              (基础机器人 + position actuators)
  - robot_model/tianyi2_with_camera.xml  (机器人 + 摄像头 + actuators)

用法:
    python3 src/convert/urdf_to_mjcf.py
"""

import mujoco
import os
import re
import sys

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
WS = os.path.join(SCRIPT_DIR, "../..")

INPUT_PATH = os.path.join(WS, "robot_model/tianyi2.0_urdf_with_hands.urdf")
OUTPUT_PATH = os.path.join(WS, "robot_model/tianyi2.xml")
OUTPUT_CAMERA_PATH = os.path.join(WS, "robot_model/tianyi2_with_camera.xml")

# 相对路径前缀 (从 robot_model/ 到 robot_model/tianyi2_urdf/)
MESH_RELATIVE_PREFIX = "tianyi2_urdf/"

# 位置执行器增益 (按关节组分档，腿部需大力矩对抗重力)
# kp 值: 腿部=500, 手臂=200, 手腕=80, 手指=50
ACT_KP_BODY = 500
ACT_KP_ARM = 200
ACT_KP_WRIST = 80
ACT_KP_FINGER = 50
ACT_KV = 20   # 速度阻尼 (防止振荡)

# 根据关节名前缀判断所属分组
def get_kp_for_joint(name):
    if name.startswith(("first_leg", "second_leg", "waist_")):
        return ACT_KP_BODY
    if name.startswith("head_"):
        return ACT_KP_WRIST
    if name.startswith("shoulder_") or name.startswith("elbow_"):
        return ACT_KP_ARM
    if name.startswith("wrist_"):
        return ACT_KP_WRIST
    if any(name.startswith(p) for p in ("left_", "right_")):
        return ACT_KP_FINGER
    return ACT_KP_ARM  # default


def convert_urdf_to_mjcf(input_urdf, output_xml):
    """将 URDF 转换为 MJCF，mesh 路径使用相对路径

    注意: 临时 URDF 文件必须放在 robot_model/ 目录下，
    因为 MuJoCo 从 XML 文件所在目录解析相对 mesh 路径。
    """
    with open(input_urdf, 'r') as f:
        urdf_content = f.read()

    # 将 ROS package:// 路径替换为相对路径 (从 robot_model/ 出发)
    urdf_content = urdf_content.replace(
        "package://tianyi2_urdf/", MESH_RELATIVE_PREFIX
    )

    # 临时文件必须放在 robot_model/ 下, 相对路径才能正确解析
    robot_model_dir = os.path.join(WS, "robot_model")
    tmp_path = os.path.join(robot_model_dir, "_tmp_converted.urdf")
    with open(tmp_path, 'w') as f:
        f.write(urdf_content)

    try:
        model = mujoco.MjModel.from_xml_path(tmp_path)
        mujoco.mj_saveLastXML(output_xml, model)
        print(f"  ✓ {os.path.basename(output_xml)}")
    finally:
        os.unlink(tmp_path)


def add_actuators(xml_path):
    """为所有铰链关节添加 position 执行器，实现平滑力矩控制

    解析 XML 中的 joint 元素，提取 actuatorfrcrange，
    生成 <position> 执行器。
    """
    with open(xml_path, 'r') as f:
        content = f.read()

    # 匹配所有带 actuatorfrcrange 的 hinge joint
    joint_pattern = re.compile(
        r'<joint\s+name="(\w+)"\s+[^>]*?actuatorfrcrange="([^"]*)"[^>]*?/>'
    )

    actuator_lines = []
    for match in joint_pattern.finditer(content):
        name = match.group(1)
        frcrange = match.group(2)  # e.g. "-332 332"
        kp = get_kp_for_joint(name)
        actuator_lines.append(
            f'    <position name="{name}" joint="{name}" '
            f'kp="{kp}" kv="{ACT_KV}" forcerange="{frcrange}"/>'
        )

    if not actuator_lines:
        print("  ⚠ 未找到带 actuatorfrcrange 的关节，跳过执行器生成")
        return

    actuator_xml = "  <actuator>\n" + "\n".join(actuator_lines) + "\n  </actuator>"

    # 插入到 </compiler> 或 <option> 之后、<asset> 之前
    if '<asset>' in content:
        content = content.replace('<asset>', actuator_xml + '\n\n<asset>')
    else:
        # fallback: 插入到 <worldbody> 之前
        content = content.replace('<worldbody>', actuator_xml + '\n\n<worldbody>')

    with open(xml_path, 'w') as f:
        f.write(content)

    print(f"     + {len(actuator_lines)} position actuators → {os.path.basename(xml_path)}")


def add_camera_and_env(input_xml, output_xml):
    """在基础机器人 XML 上添加地板、光照和头部摄像头"""
    with open(input_xml, 'r') as f:
        content = f.read()

    # 1. 在 <worldbody> 开头添加地板和光照
    floor_and_light = """
    <!-- 地面 -->
    <geom name="floor" type="plane" pos="0 0 0" size="10 10 0.1" rgba="0.8 0.8 0.8 1"/>
    <!-- 光照 -->
    <light directional="true" pos="5 0 5" dir="-1 0 -1" diffuse="0.8 0.8 0.8"/>
"""
    content = content.replace("<worldbody>", "<worldbody>" + floor_and_light)

    # 2. 在 camera_head_link geom 之后插入摄像头
    camera_xml = """                  <!-- ===== Orbbec Gemini 335 RGB-D Camera =====
                       Color sensor: 1920x1080 @30fps, FOV H:69° V:42° D:77°
                       Depth sensor: 1280x800 @30fps, FOV H:79° V:63° D:93°
                       Working range: 0.2m - 2.5m, accuracy <2% within 2m
                       Baseline: 40mm, RGB-depth aligned
                       Resolution: 640x480 (change to "1920 1080" for full res)
                       xyaxes: right=-Y, up=+Z -> 视线=+X(前方) -->
                  <camera name="head_rgbd" pos="0.12 0 0.08" xyaxes="0 -1 0 0 0 1" fovy="42" resolution="640 480"/>"""

    marker = '<geom pos="0.075288 0.010935 0.07441" quat="0.430457 -0.560985 0.560987 -0.430459" type="mesh" rgba="0.752941 0.752941 0.752941 1" mesh="camera_head_link"/>'
    if marker in content:
        content = content.replace(marker, marker + "\n" + camera_xml)
    else:
        print("  ⚠ 未找到 camera_head_link geom，摄像头未添加")

    with open(output_xml, 'w') as f:
        f.write(content)
    print(f"  ✓ {os.path.basename(output_xml)}")


def main():
    print("=" * 55)
    print("  URDF → MJCF 转换 (相对路径 + 执行器)")
    print("=" * 55)
    print(f"  输入:        {os.path.basename(INPUT_PATH)}")
    print(f"  Mesh 前缀:   {MESH_RELATIVE_PREFIX}")
    print(f"  执行器 kv:   {ACT_KV}")
    print(f"  执行器 kp:   Body={ACT_KP_BODY} Arm={ACT_KP_ARM} Wrist={ACT_KP_WRIST} Finger={ACT_KP_FINGER}")

    if not os.path.exists(INPUT_PATH):
        print(f"\n错误: 找不到 {INPUT_PATH}")
        sys.exit(1)

    # 第一步: URDF → MJCF (基础机器人, 相对路径)
    print("\n[1/3] 转换 URDF → MJCF ...")
    convert_urdf_to_mjcf(INPUT_PATH, OUTPUT_PATH)

    # 第二步: 添加 position actuators
    print("\n[2/3] 添加 position 执行器 ...")
    add_actuators(OUTPUT_PATH)

    # 第三步: 复制 → 添加摄像头 + 地板 + 光照
    print("\n[3/3] 生成带摄像头的版本 ...")
    add_camera_and_env(OUTPUT_PATH, OUTPUT_CAMERA_PATH)
    # tianyi2_with_camera.xml 也需要执行器 (从 tianyi2.xml 复制时已包含)

    print(f"\n{'=' * 55}")
    print("  完成! 生成的文件 (均含 position actuators):")
    print(f"    {os.path.basename(OUTPUT_PATH)}")
    print(f"    {os.path.basename(OUTPUT_CAMERA_PATH)}")
    print(f"{'=' * 55}")


if __name__ == "__main__":
    main()
