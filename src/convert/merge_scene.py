#!/usr/bin/env python3
"""
合并 scene_connectline.xml 和 tianyi2_with_camera.xml 为一个完整场景。

生成:
  - 无限大地板
  - 全局光照 (方向光 + 环境光)
  - 桌子 + USB 充电头 + 线材 (来自 scene_connectline.xml)
  - 天yi2.0 机器人 + 头部深度摄像头 (来自 tianyi2_with_camera.xml)
  - 位置执行器 (继承自机器人 XML)
  - 机器人放置在场景前方，摄像头朝向桌子

用法:
    python3 src/convert/merge_scene.py
输出:
    robot_model/scene_with_robot.xml
"""

import os
import sys
import re
import xml.etree.ElementTree as ET

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
WS = os.path.join(SCRIPT_DIR, "../..")
SCENE_FILE = os.path.join(WS, "robot_model/scene_connectline.xml")
ROBOT_FILE = os.path.join(WS, "robot_model/tianyi2_with_camera.xml")
OUTPUT_FILE = os.path.join(WS, "robot_model/scene_with_robot.xml")

# 机器人在世界中的放置位置 (站在地面上, 面向桌子)
ROBOT_POS = "0 -0.8 0"
ROBOT_QUAT = "0.7071 0 0 0.7071"  # 保持原有朝向 (朝 +X = 面向桌子)


def extract_inner_xml(element):
    """提取元素内部 XML (排除外层标签)"""
    text = ET.tostring(element, encoding="unicode")
    text = re.sub(r'^<[^>]+>', '', text)
    text = re.sub(r'<[^>]+>$', '', text)
    return text.strip()


def extract_worldbody(xml_content):
    """从 MJCF 内容中提取 <worldbody> 内部元素"""
    match = re.search(r'<worldbody>(.*?)</worldbody>', xml_content, re.DOTALL)
    if match:
        return match.group(1).strip()
    return ""


def extract_assets(xml_content):
    """从 MJCF 内容中提取 <asset> 内部元素"""
    match = re.search(r'<asset>(.*?)</asset>', xml_content, re.DOTALL)
    if match:
        return match.group(1).strip()
    return ""


def extract_actuators(xml_content):
    """从 MJCF 内容中提取 <actuator> 内部元素"""
    match = re.search(r'<actuator>(.*?)</actuator>', xml_content, re.DOTALL)
    if match:
        return match.group(1).strip()
    return ""


def extract_defaults(xml_content):
    """从 MJCF 内容中提取外层 <default> 内部元素 (正确处理嵌套的 default class)"""
    # 找到外层 <default> (无属性)
    start_match = re.search(r'<default>\s*\n', xml_content)
    if not start_match:
        return ""
    start = start_match.end()

    # 计数嵌套深度, 找到匹配的 </default>
    depth = 1
    i = start
    while i < len(xml_content) and depth > 0:
        next_tag = re.search(r'<(/?)\s*default', xml_content[i:])
        if not next_tag:
            break
        tag = next_tag.group(1)
        if tag == '/':
            depth -= 1
        else:
            depth += 1
        if depth == 0:
            inner = xml_content[start:i + next_tag.start()]
            # 统一缩进为 4 空格
            lines = inner.split('\n')
            out = []
            for line in lines:
                stripped = line.strip()
                if stripped:
                    out.append('    ' + stripped)
            return '\n'.join(out)
        i += next_tag.end()

    return ""


def extract_robot_assets(xml_content):
    """从机器人 MJCF 中提取 <asset> 内部的 mesh 定义"""
    match = re.search(r'<asset>(.*?)</asset>', xml_content, re.DOTALL)
    if not match:
        return ""
    assets = match.group(1).strip()
    # 只保留 <mesh> 元素 (排除贴图等, 场景文件已有)
    meshes = re.findall(r'<mesh\s[^>]*/>', assets)
    return '\n'.join(meshes)


def main():
    print("合并场景...")
    print(f"  场景:  {SCENE_FILE}")
    print(f"  机器人: {ROBOT_FILE}")

    # 读取源文件
    with open(SCENE_FILE, 'r') as f:
        scene_xml = f.read()
    with open(ROBOT_FILE, 'r') as f:
        robot_xml = f.read()

    # 提取 worldbody 内容
    scene_wb = extract_worldbody(scene_xml)
    robot_wb = extract_worldbody(robot_xml)

    # 提取 asset 内容
    scene_assets = extract_assets(scene_xml)
    robot_assets = extract_robot_assets(robot_xml)

    # 提取 default 内容 (从场景文件, 动态同步)
    scene_defaults = extract_defaults(scene_xml)

    # 提取 actuator 内容 (机器人的位置执行器)
    robot_actuators = extract_actuators(robot_xml)

    if not scene_wb:
        print("错误: 无法提取场景 worldbody")
        sys.exit(1)
    if not robot_wb:
        print("错误: 无法提取机器人 worldbody")
        sys.exit(1)

    # 移除机器人中的地板 (由组合文件统一管理)
    robot_wb = re.sub(
        r'\s*<geom name="floor"[^>]*/>\s*',
        '\n',
        robot_wb
    )
    # 移除机器人中的光照 (由组合文件统一管理)
    robot_wb = re.sub(
        r'\s*<light[^>]*/>\s*',
        '\n',
        robot_wb
    )

    # 移除场景中的地板 (组合文件提供更大的 ground)
    scene_wb = re.sub(
        r'\s*<geom name="floor"[^>]*/>\s*',
        '\n',
        scene_wb
    )
    # 移除场景中的光照 (组合文件已有全局光照)
    scene_wb = re.sub(
        r'\s*<light[^>]*/>\s*',
        '\n',
        scene_wb
    )

    # 构建 actuator 段
    actuator_section = ""
    if robot_actuators:
        actuator_section = f"""  <!-- ============ 执行器 ============ -->
  <actuator>
{robot_actuators}
  </actuator>
"""

    # 生成组合 XML
    combined = f"""<mujoco model="scene_with_robot">
  <!-- ================================================================
       组合场景: 天逸2.0 机器人 + 桌子/USB场景 + 深度摄像头
       坐标: Z-up, +X 前方

       机器人位于 ({ROBOT_POS}), 面向桌子方向 (+X)
       桌子位于原点, 桌面高度 0.75m
       摄像头: Orbbec Gemini 335 RGB-D, 安装在机器人头部
       ================================================================ -->

  <compiler angle="radian" autolimits="true"/>

  <option timestep="0.002" gravity="0 0 -9.81" integrator="implicitfast"
          cone="elliptic" impratio="5" tolerance="1e-6"
          noslip_iterations="5">
    <flag contact="enable" gravity="enable" energy="enable"/>
  </option>

  <statistic extent="2.0" center="0 0 0.5"/>

  <visual><map znear="0.005"/></visual>

  <!-- ============ 碰撞参数 ============ -->
  <contact>
    <!-- 全局: 硬接触 + 足够 margin 防止 mesh 穿透 -->
    <pair solref="0.01 1" solimp="0.95 0.98 0.0001"
          margin="0.005" gap="0.0" friction="1 1 1"/>
  </contact>

  <!-- ============ 材质 ============ -->
  <asset>
    <texture name="tex_wood" type="2d" builtin="checker" width="64" height="64"
             rgb1="0.55 0.35 0.15" rgb2="0.5 0.3 0.1"/>
    <material name="mat_wood" texture="tex_wood" reflectance="0.05"/>

    <!-- 从机器人文件继承的 mesh assets -->
{robot_assets}
  </asset>

{actuator_section}
  <!-- ============ 默认 (从场景文件动态提取) ============ -->
  <default>
    <!-- 全局 geom 碰撞默认 (机器人 mesh geom 继承此设定) -->
    <geom contype="1" conaffinity="1"/>
{scene_defaults}
  </default>

  <!-- ============ 世界体 ============ -->
  <worldbody>

    <!-- ===== 无限大地板 ===== -->
    <geom name="ground" type="plane" size="20 20 0.1" pos="0 0 0"
          rgba="0.45 0.45 0.5 1"/>

    <!-- ===== 全局光照 ===== -->
    <light name="sun" directional="true" pos="10 5 10" dir="-1 -0.5 -1"
           diffuse="0.8 0.8 0.8" specular="0.15 0.15 0.15" castshadow="true"/>
    <light name="fill" directional="true" pos="-5 0 3" dir="1 0 -0.6"
           diffuse="0.3 0.3 0.35"/>
    <light name="ambient" pos="0 0 5" directional="false"
           diffuse="0.35 0.35 0.4"/>

    <!-- ============================================================
         场景物体: 桌子 + 充电头 + USB线材
         原点位于地面、桌面中心
         ============================================================ -->
{scene_wb}

    <!-- ============================================================
         天逸2.0 机器人 + 头部 Gemini 335 RGB-D 摄像头
         站在 (0 -0.8 0), 面朝 +X (面向桌子)
         摄像头高度约 1.3m, 水平 FOV 69°, 垂直 FOV 42°
         ============================================================ -->
    <body pos="{ROBOT_POS}" quat="{ROBOT_QUAT}">
{robot_wb}
    </body>

  </worldbody>

</mujoco>
"""

    # 写入文件
    os.makedirs(os.path.dirname(OUTPUT_FILE), exist_ok=True)
    with open(OUTPUT_FILE, 'w') as f:
        f.write(combined)

    print(f"\n 已生成: {OUTPUT_FILE}")
    print(f"  文件大小: {os.path.getsize(OUTPUT_FILE):,} bytes")
    if robot_actuators:
        act_count = robot_actuators.count('position name=')
        print(f"  执行器:   {act_count} 个 position actuators")


if __name__ == "__main__":
    main()
