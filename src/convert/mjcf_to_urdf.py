#!/usr/bin/env python3
"""
MJCF → URDF 转换工具
=====================
将 MuJoCo MJCF 格式的机器人模型转换为 URDF 格式。

支持:
  - hinge/slide joint → URDF revolute/prismatic
  - freejoint → URDF floating joint
  - 无 joint 的 body → URDF fixed joint
  - mesh 几何体 (STL/OBJ), 自动转换路径
  - collision 几何体 (contype/conaffinity ≠ 0 的 geom)
  - inertial 参数
  - actuator forcerange → joint effort limit
  - 多 geom 的 body (多个 visual/collision)
  - euler / quat 姿态表示

不支持:
  - MJCF tendon, equality, site, sensor, camera (URDF 无对应)
  - MJCF composite, flexcomp (URDF 无对应)

用法:
    python3 src/convert/mjcf_to_urdf.py
    python3 src/convert/mjcf_to_urdf.py -i robot_model/tianyi2.xml
    python3 src/convert/mjcf_to_urdf.py -i robot_model/tianyi2.xml -o output.urdf
    python3 src/convert/mjcf_to_urdf.py -i robot_model/scene_with_robot.xml -o output.urdf
"""

import os
import sys
import math
import argparse
import xml.etree.ElementTree as ET
from xml.dom import minidom
from typing import Optional


# ============================================================
# 数学工具
# ============================================================

def quat_to_rpy(qw: float, qx: float, qy: float, qz: float) -> tuple[float, float, float]:
    """四元数 (w,x,y,z) → RPY (roll, pitch, yaw), xyz 固定轴"""
    # roll (x-axis)
    sinr_cosp = 2.0 * (qw * qx + qy * qz)
    cosr_cosp = 1.0 - 2.0 * (qx * qx + qy * qy)
    roll = math.atan2(sinr_cosp, cosr_cosp)

    # pitch (y-axis)
    sinp = 2.0 * (qw * qy - qz * qx)
    pitch = math.asin(max(-1.0, min(1.0, sinp)))

    # yaw (z-axis)
    siny_cosp = 2.0 * (qw * qz + qx * qy)
    cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz)
    yaw = math.atan2(siny_cosp, cosy_cosp)

    return roll, pitch, yaw


def parse_vec3(s: str, default=(0.0, 0.0, 0.0)) -> list[float]:
    """解析 "x y z" 字符串"""
    parts = s.strip().split()
    if len(parts) >= 3:
        return [float(parts[0]), float(parts[1]), float(parts[2])]
    return list(default)


def parse_quat(s: str) -> tuple[float, float, float, float, float, float]:
    """解析四元数字符串 "w x y z" → rpy (roll, pitch, yaw)"""
    parts = s.strip().split()
    if len(parts) >= 4:
        return quat_to_rpy(float(parts[0]), float(parts[1]),
                           float(parts[2]), float(parts[3]))
    return (0.0, 0.0, 0.0)


def parse_euler(s: str) -> tuple[float, float, float]:
    """解析 euler 字符串 "rx ry rz" → RPY (MJCF euler 就是 X-Y-Z 序列, 等同 RPY)"""
    parts = s.strip().split()
    if len(parts) >= 3:
        return (float(parts[0]), float(parts[1]), float(parts[2]))
    return (0.0, 0.0, 0.0)


# ============================================================
# XML 辅助
# ============================================================

def indent_xml(elem: ET.Element, level: int = 0) -> None:
    """格式化 XML 缩进"""
    indent = "\n" + "  " * level
    if len(elem):
        if not elem.text or not elem.text.strip():
            elem.text = indent + "  "
        if not elem.tail or not elem.tail.strip():
            elem.tail = indent
        for child in elem:
            indent_xml(child, level + 1)
        if not child.tail or not child.tail.strip():
            child.tail = indent
    else:
        if level and (not elem.tail or not elem.tail.strip()):
            elem.tail = indent


def elem_to_str(elem: ET.Element) -> str:
    """将 Element 转为格式化的 XML 字符串"""
    rough = ET.tostring(elem, encoding='unicode')
    reparsed = minidom.parseString(rough)
    return reparsed.toprettyxml(indent="  ")


# ============================================================
# MJCF → URDF 转换器
# ============================================================

class MJCF2URDF:
    """MJCF → URDF 转换器

    解析 MJCF XML, 提取运动学树, 生成 URDF XML。
    """

    def __init__(self, input_path: str, output_path: str,
                 mesh_dir: Optional[str] = None,
                 package_name: Optional[str] = None):
        """
        Args:
            input_path:   MJCF 输入文件路径
            output_path:  URDF 输出文件路径
            mesh_dir:     mesh 文件目录 (相对于 URDF 输出目录)
            package_name: ROS package 名, 用于生成 package:// 路径
        """
        self.input_path = os.path.abspath(input_path)
        self.output_path = os.path.abspath(output_path)
        self.mjcf_dir = os.path.dirname(self.input_path)
        self.urdf_dir = os.path.dirname(self.output_path)

        # Mesh 路径: 默认相对于 URDF 输出目录的 meshes/ 子目录
        if mesh_dir:
            self.mesh_dir = mesh_dir
        else:
            self.mesh_dir = os.path.relpath(
                os.path.join(self.mjcf_dir, "tianyi2_urdf", "meshes_convex"),
                self.urdf_dir
            )

        self.package_name = package_name  # 可选: ROS package 名

        # 内部状态
        self.mesh_files: dict[str, str] = {}       # mesh name → file path
        self.actuator_force: dict[str, float] = {}  # joint name → max effort
        self.geom_defaults: dict[str, dict] = {}     # class name → default geom attrs
        self.global_geom_defaults: dict[str, str] = {}  # global geom defaults (no class)
        self.link_names: set[str] = set()
        self.link_counter: int = 0

        # 解析
        self.tree = ET.parse(self.input_path)
        self.root = self.tree.getroot()

    # ---- 主入口 ----

    def convert(self) -> None:
        """执行转换并写入输出文件"""
        print(f"输入: {self.input_path}")
        print(f"输出: {self.output_path}")
        print(f"Mesh 目录: {self.mesh_dir}")

        # 解析 asset, actuator, defaults
        self._parse_assets()
        self._parse_actuators()
        self._parse_defaults()

        # 构建 URDF
        urdf = ET.Element("robot", {"name": self.root.get("model", "robot")})

        # 收集所有 link
        links: dict[str, ET.Element] = {}  # body name → link element

        # 处理 worldbody
        worldbody = self.root.find("worldbody")
        if worldbody is None:
            print("错误: 未找到 <worldbody>")
            sys.exit(1)

        root_body_name = self._process_worldbody(worldbody, urdf, links)

        # 写入文件
        indent_xml(urdf)
        xml_str = elem_to_str(urdf)

        # minidom 产生 <?xml version="1.0" ?> 声明，去掉 encoding 声明
        # (urdf_parser_py 的 lxml 不接受 unicode+encoding 的组合)
        xml_str = xml_str.replace(
            '<?xml version="1.0" ?>',
            '<?xml version="1.0"?>'
        )

        # 清理多余空行
        lines = []
        prev_empty = False
        for line in xml_str.split('\n'):
            stripped = line.strip()
            if not stripped:
                if not prev_empty:
                    lines.append('')
                    prev_empty = True
            else:
                lines.append(line)
                prev_empty = False
        xml_str = '\n'.join(lines)

        os.makedirs(os.path.dirname(self.output_path) or ".", exist_ok=True)
        with open(self.output_path, 'w', encoding='utf-8') as f:
            f.write(xml_str)

        print(f"\n完成! 共 {len(links)} 个 link, "
              f"{sum(1 for e in urdf if e.tag == 'joint')} 个 joint")
        print(f"输出: {self.output_path}")

    # ---- 解析 MJCF ----

    def _parse_assets(self) -> None:
        """解析 <asset> 中的 mesh 定义"""
        asset = self.root.find("asset")
        if asset is None:
            return
        for mesh in asset.findall("mesh"):
            name = mesh.get("name", "")
            file_path = mesh.get("file", "")
            if name and file_path:
                self.mesh_files[name] = file_path
        print(f"  解析到 {len(self.mesh_files)} 个 mesh 资源")

    def _parse_actuators(self) -> None:
        """解析 <actuator> 中的 forcerange"""
        actuator = self.root.find("actuator")
        if actuator is None:
            return
        for act in actuator:
            joint_name = act.get("joint", "")
            frcrange = act.get("forcerange", "")
            if joint_name and frcrange:
                parts = frcrange.strip().split()
                if len(parts) >= 2:
                    # 取绝对值的最大值作为 effort limit
                    max_effort = max(abs(float(parts[0])), abs(float(parts[1])))
                    self.actuator_force[joint_name] = max_effort
        print(f"  解析到 {len(self.actuator_force)} 个 actuator")

    def _parse_defaults(self) -> None:
        """解析 <default> 中的 geom class 定义"""
        default_root = self.root.find("default")
        if default_root is None:
            return

        # 先解析全局 geom 默认 (直接子元素 <geom>, 无 class)
        global_geom = default_root.find("geom")
        if global_geom is not None:
            self.global_geom_defaults = dict(global_geom.attrib)

        # 解析 class 默认
        for default_elem in default_root.findall("default"):
            class_name = default_elem.get("class", "")
            if not class_name:
                continue
            geom = default_elem.find("geom")
            if geom is not None:
                self.geom_defaults[class_name] = dict(geom.attrib)

        print(f"  解析到 {len(self.geom_defaults)} 个 geom class 默认"
              f" (+ {'有' if self.global_geom_defaults else '无'} 全局默认)")

    def _apply_geom_defaults(self, geom: ET.Element) -> None:
        """将 <default class> 中的属性继承到 geom 元素上"""
        # 先应用全局默认
        for key, val in self.global_geom_defaults.items():
            if key not in geom.attrib:
                geom.attrib[key] = val

        # 再应用 class 默认 (覆盖全局)
        class_name = geom.get("class", "")
        if class_name and class_name in self.geom_defaults:
            for key, val in self.geom_defaults[class_name].items():
                if key not in geom.attrib or key == "class":
                    geom.attrib[key] = val

    def _resolve_mesh_path(self, mesh_name: str) -> str:
        """将 MJCF mesh 名转换为 package:// 相对路径

        使用 package://tianyi2_urdf/ 协议，RViz 可通过 ament_index 自动解析，
        不依赖绝对路径或工作目录。
        """
        if mesh_name in self.mesh_files:
            file_path = self.mesh_files[mesh_name]
            basename = os.path.basename(file_path)
            return f"package://tianyi2_urdf/meshes_convex/{basename}"
        # fallback
        return f"package://tianyi2_urdf/meshes_convex/{mesh_name}.STL"

    # ---- 处理 worldbody ----

    def _process_worldbody(self, worldbody: ET.Element,
                           urdf: ET.Element,
                           links: dict[str, ET.Element]) -> str:
        """处理 worldbody, 返回根 link 名

        遍历 worldbody 的直接子元素:
        - <body>: 有 joint → 创建 link + joint
        - <body>: 无 joint → 创建 link + fixed joint
        - <geom>: 直接 geom → 加入根 link
        - <light>, <camera>, <site>: 跳过
        """
        root_link_name = "base"
        root_geoms: list[ET.Element] = []
        child_bodies: list[ET.Element] = []

        for elem in worldbody:
            tag = elem.tag.lower() if callable(elem.tag) else elem.tag
            # ElementTree 中 tag 是字符串，不需要 lower
            if elem.tag == "body":
                child_bodies.append(elem)
            elif elem.tag == "geom":
                root_geoms.append(elem)
            # light, camera, site 等跳过

        # 创建根 link
        root_link = ET.SubElement(urdf, "link", {"name": root_link_name})
        links[root_link_name] = root_link
        self.link_names.add(root_link_name)

        # 添加根 link 的 visual / collision / inertial
        for geom in root_geoms:
            self._apply_geom_defaults(geom)
            self._add_geom_to_link(root_link, geom)

        # 处理子 body
        for body in child_bodies:
            parent_link = root_link_name
            self._process_body(body, parent_link, urdf, links)

        return root_link_name

    # ---- 处理 body ----

    def _process_body(self, body: ET.Element, parent_link: str,
                      urdf: ET.Element,
                      links: dict[str, ET.Element]) -> str:
        """递归处理 <body> 元素

        Args:
            body:        MJCF body 元素
            parent_link: 父 link 名
            urdf:        URDF robot 根元素
            links:       已创建的 link 字典

        Returns:
            当前 body 对应的 link 名
        """
        body_name = body.get("name", f"link_{self.link_counter}")
        self.link_counter += 1

        # 获取 body 的位姿 (相对于父 link)
        body_pos = body.get("pos", "0 0 0")
        xyz = parse_vec3(body_pos)

        if "quat" in body.attrib:
            rpy = parse_quat(body.get("quat", "1 0 0 0"))
        elif "euler" in body.attrib:
            rpy = parse_euler(body.get("euler", "0 0 0"))
        elif "axisangle" in body.attrib:
            # axisangle: "ax ay az angle" — 不常见, 跳过姿态
            print(f"    警告: {body_name} 使用 axisangle, 暂不处理姿态")
            rpy = (0.0, 0.0, 0.0)
        else:
            rpy = (0.0, 0.0, 0.0)

        # 提取子元素
        joints: list[ET.Element] = []
        geoms: list[ET.Element] = []
        inertials: list[ET.Element] = []
        child_bodies: list[ET.Element] = []

        for elem in body:
            if elem.tag == "joint":
                joints.append(elem)
            elif elem.tag == "geom":
                geoms.append(elem)
            elif elem.tag == "inertial":
                inertials.append(elem)
            elif elem.tag == "body":
                child_bodies.append(elem)

        # 生成唯一的 link 名 (处理重复)
        link_name = self._unique_link_name(body_name)

        # 创建 URDF link
        link_elem = ET.SubElement(urdf, "link", {"name": link_name})
        links[link_name] = link_elem

        # 添加 inertial
        if inertials:
            for inertial in inertials:
                self._add_inertial_to_link(link_elem, inertial)
        # 如果 body 有多个 geom 但没 inertial, 尝试用 geom 估算
        # (复杂且不准确, 跳过)

        # 添加 visual / collision
        for geom in geoms:
            self._apply_geom_defaults(geom)
            self._add_geom_to_link(link_elem, geom)

        # 创建 URDF joint (从 parent 到当前 body)
        if joints:
            # 有显式 joint
            for joint in joints:
                jtype = joint.get("type", "hinge")
                self._add_joint(urdf, joint, parent_link, link_name, xyz, rpy)
        elif body_name == "base":
            # root body without joint → skip joint creation
            pass
        else:
            # 无 joint → fixed joint
            self._add_fixed_joint(urdf, body_name, parent_link, link_name, xyz, rpy)

        # 递归处理子 body
        for child in child_bodies:
            self._process_body(child, link_name, urdf, links)

        return link_name

    def _unique_link_name(self, name: str) -> str:
        """生成唯一的 link 名"""
        if name not in self.link_names:
            self.link_names.add(name)
            return name
        # 加后缀
        idx = 1
        while f"{name}_{idx}" in self.link_names:
            idx += 1
        unique = f"{name}_{idx}"
        self.link_names.add(unique)
        print(f"    注意: link 名重复, {name} → {unique}")
        return unique

    # ---- 添加几何体 ----

    def _add_geom_to_link(self, link_elem: ET.Element, geom: ET.Element) -> None:
        """将 MJCF geom 转换为 URDF visual + collision"""
        geom_type = geom.get("type", "mesh")
        mesh_name = geom.get("mesh", "")
        rgba = geom.get("rgba", "")
        geom_size = geom.get("size", "")
        geom_pos = geom.get("pos", "0 0 0")
        geom_quat = geom.get("quat", "")

        # 判断是否为碰撞体 (contype/conaffinity 非零)
        contype = int(geom.get("contype", "1"))
        conaffinity = int(geom.get("conaffinity", "1"))
        is_collision = contype != 0 and conaffinity != 0
        is_visual = True  # MJCF 没有单独的 visual/collision 区分

        # 解析颜色
        color_rgba = None
        if rgba:
            parts = rgba.strip().split()
            if len(parts) >= 4:
                color_rgba = [float(p) for p in parts[:4]]

        # geom 自身的位姿
        g_xyz = parse_vec3(geom_pos)
        g_rpy = (0.0, 0.0, 0.0)
        if geom_quat:
            g_rpy = parse_quat(geom_quat)

        # 构建 origin 子元素
        def make_origin(xyz, rpy):
            origin = ET.Element("origin", {
                "xyz": f"{xyz[0]:.6g} {xyz[1]:.6g} {xyz[2]:.6g}",
                "rpy": f"{rpy[0]:.6g} {rpy[1]:.6g} {rpy[2]:.6g}",
            })
            return origin

        if geom_type == "mesh" and mesh_name:
            mesh_path = self._resolve_mesh_path(mesh_name)
            geometry = ET.Element("geometry")
            ET.SubElement(geometry, "mesh", {
                "filename": mesh_path,
            })

            # visual
            visual = ET.SubElement(link_elem, "visual")
            if g_xyz != [0, 0, 0] or g_rpy != (0, 0, 0):
                visual.append(make_origin(g_xyz, g_rpy))
            visual.append(geometry)
            if color_rgba:
                material = ET.Element("material", {"name": ""})
                ET.SubElement(material, "color", {
                    "rgba": f"{color_rgba[0]:.4f} {color_rgba[1]:.4f} "
                            f"{color_rgba[2]:.4f} {color_rgba[3]:.4f}"
                })
                visual.append(material)

            # collision
            if is_collision:
                collision = ET.SubElement(link_elem, "collision")
                if g_xyz != [0, 0, 0] or g_rpy != (0, 0, 0):
                    collision.append(make_origin(g_xyz, g_rpy))
                # 深拷贝 geometry (避免同一 Element 挂两个父节点)
                geom_copy = ET.Element("geometry")
                ET.SubElement(geom_copy, "mesh", {
                    "filename": mesh_path,
                })
                collision.append(geom_copy)

        elif geom_type == "box" and geom_size:
            size = parse_vec3(geom_size)
            # URDF box size 是半长 (half-extents)
            # MJCF 也是从中心到表面的距离
            geometry = ET.Element("geometry")
            ET.SubElement(geometry, "box", {
                "size": f"{size[0]:.6g} {size[1]:.6g} {size[2]:.6g}"
            })

            visual = ET.SubElement(link_elem, "visual")
            if g_xyz != [0, 0, 0] or g_rpy != (0, 0, 0):
                visual.append(make_origin(g_xyz, g_rpy))
            visual.append(geometry)
            if color_rgba:
                material = ET.Element("material", {"name": ""})
                ET.SubElement(material, "color", {
                    "rgba": f"{color_rgba[0]:.4f} {color_rgba[1]:.4f} "
                            f"{color_rgba[2]:.4f} {color_rgba[3]:.4f}"
                })
                visual.append(material)

            if is_collision:
                collision = ET.SubElement(link_elem, "collision")
                if g_xyz != [0, 0, 0] or g_rpy != (0, 0, 0):
                    collision.append(make_origin(g_xyz, g_rpy))
                geom_copy = ET.Element("geometry")
                ET.SubElement(geom_copy, "box", {
                    "size": f"{size[0]:.6g} {size[1]:.6g} {size[2]:.6g}"
                })
                collision.append(geom_copy)

        elif geom_type == "capsule" and geom_size:
            # MJCF capsule: size="radius length" (从一端球心到另一端球心)
            # URDF cylinder: radius + length, 近似表示
            parts = geom_size.strip().split()
            if len(parts) >= 2:
                radius = float(parts[0])
                full_length = float(parts[1])  # MJCF 中不含半球的总长
            elif len(parts) >= 1:
                radius = float(parts[0])
                full_length = 0.05
            else:
                radius, full_length = 0.002, 0.05
            # URDF cylinder length 含两端半球 (近似)
            cyl_length = full_length + 2 * radius

            geometry = ET.Element("geometry")
            ET.SubElement(geometry, "cylinder", {
                "radius": f"{radius:.6g}",
                "length": f"{cyl_length:.6g}",
            })

            visual = ET.SubElement(link_elem, "visual")
            if g_xyz != [0, 0, 0] or g_rpy != (0, 0, 0):
                visual.append(make_origin(g_xyz, g_rpy))
            visual.append(geometry)
            if color_rgba:
                material = ET.Element("material", {"name": ""})
                ET.SubElement(material, "color", {
                    "rgba": f"{color_rgba[0]:.4f} {color_rgba[1]:.4f} "
                            f"{color_rgba[2]:.4f} {color_rgba[3]:.4f}"
                })
                visual.append(material)

            if is_collision:
                collision = ET.SubElement(link_elem, "collision")
                if g_xyz != [0, 0, 0] or g_rpy != (0, 0, 0):
                    collision.append(make_origin(g_xyz, g_rpy))
                geom_copy = ET.Element("geometry")
                ET.SubElement(geom_copy, "cylinder", {
                    "radius": f"{radius:.6g}",
                    "length": f"{cyl_length:.6g}",
                })
                collision.append(geom_copy)

        elif geom_type == "cylinder" and geom_size:
            parts = geom_size.strip().split()
            if len(parts) >= 2:
                radius = float(parts[0])
                half_length = float(parts[1])
            else:
                radius, half_length = 0.02, 0.05
            geometry = ET.Element("geometry")
            ET.SubElement(geometry, "cylinder", {
                "radius": f"{radius:.6g}",
                "length": f"{half_length * 2:.6g}",
            })

            visual = ET.SubElement(link_elem, "visual")
            if g_xyz != [0, 0, 0] or g_rpy != (0, 0, 0):
                visual.append(make_origin(g_xyz, g_rpy))
            visual.append(geometry)
            if color_rgba:
                material = ET.Element("material", {"name": ""})
                ET.SubElement(material, "color", {
                    "rgba": f"{color_rgba[0]:.4f} {color_rgba[1]:.4f} "
                            f"{color_rgba[2]:.4f} {color_rgba[3]:.4f}"
                })
                visual.append(material)

            if is_collision:
                collision = ET.SubElement(link_elem, "collision")
                if g_xyz != [0, 0, 0] or g_rpy != (0, 0, 0):
                    collision.append(make_origin(g_xyz, g_rpy))
                geom_copy = ET.Element("geometry")
                ET.SubElement(geom_copy, "cylinder", {
                    "radius": f"{radius:.6g}",
                    "length": f"{half_length * 2:.6g}",
                })
                collision.append(geom_copy)

        elif geom_type == "sphere" and geom_size:
            parts = geom_size.strip().split()
            radius = float(parts[0]) if parts else 0.02
            geometry = ET.Element("geometry")
            ET.SubElement(geometry, "sphere", {
                "radius": f"{radius:.6g}",
            })

            visual = ET.SubElement(link_elem, "visual")
            if g_xyz != [0, 0, 0] or g_rpy != (0, 0, 0):
                visual.append(make_origin(g_xyz, g_rpy))
            visual.append(geometry)
            if color_rgba:
                material = ET.Element("material", {"name": ""})
                ET.SubElement(material, "color", {
                    "rgba": f"{color_rgba[0]:.4f} {color_rgba[1]:.4f} "
                            f"{color_rgba[2]:.4f} {color_rgba[3]:.4f}"
                })
                visual.append(material)

            if is_collision:
                collision = ET.SubElement(link_elem, "collision")
                if g_xyz != [0, 0, 0] or g_rpy != (0, 0, 0):
                    collision.append(make_origin(g_xyz, g_rpy))
                geom_copy = ET.Element("geometry")
                ET.SubElement(geom_copy, "sphere", {
                    "radius": f"{radius:.6g}",
                })
                collision.append(geom_copy)

    # ---- 添加 inertial ----

    def _add_inertial_to_link(self, link_elem: ET.Element,
                              inertial: ET.Element) -> None:
        """将 MJCF inertial 转换为 URDF inertial"""
        mass = float(inertial.get("mass", "0"))
        diaginertia = inertial.get("diaginertia", "1 1 1")
        ipos = inertial.get("pos", "0 0 0")
        iquat = inertial.get("quat", "")

        i_xyz = parse_vec3(ipos)
        i_rpy = (0.0, 0.0, 0.0)
        if iquat:
            i_rpy = parse_quat(iquat)

        # diaginertia → 6 分量惯量 (MJCF 只有对角, 忽略非对角)
        parts = diaginertia.strip().split()
        ixx = float(parts[0]) if len(parts) >= 1 else 1.0
        iyy = float(parts[1]) if len(parts) >= 2 else 1.0
        izz = float(parts[2]) if len(parts) >= 3 else 1.0

        urdf_inertial = ET.SubElement(link_elem, "inertial")

        if i_xyz != [0, 0, 0] or i_rpy != (0, 0, 0):
            ET.SubElement(urdf_inertial, "origin", {
                "xyz": f"{i_xyz[0]:.6g} {i_xyz[1]:.6g} {i_xyz[2]:.6g}",
                "rpy": f"{i_rpy[0]:.6g} {i_rpy[1]:.6g} {i_rpy[2]:.6g}",
            })

        ET.SubElement(urdf_inertial, "mass", {"value": f"{mass:.6g}"})
        ET.SubElement(urdf_inertial, "inertia", {
            "ixx": f"{ixx:.6g}", "ixy": "0", "ixz": "0",
            "iyy": f"{iyy:.6g}", "iyz": "0",
            "izz": f"{izz:.6g}",
        })

    # ---- 添加 joint ----

    def _add_joint(self, urdf: ET.Element, mjcf_joint: ET.Element,
                   parent_link: str, child_link: str,
                   body_xyz: list[float], body_rpy: tuple[float, float, float]) -> None:
        """将 MJCF joint 转换为 URDF joint

        Args:
            urdf:        URDF robot 根元素
            mjcf_joint:  MJCF joint 元素
            parent_link: 父 link 名
            child_link:  子 link 名
            body_xyz:    body 相对于 parent 的位置
            body_rpy:    body 相对于 parent 的姿态 (RPY)
        """
        joint_name = mjcf_joint.get("name", f"{child_link}_joint")
        joint_type = mjcf_joint.get("type", "hinge")

        # 映射 MJCF joint type → URDF joint type
        type_map = {
            "hinge": "revolute",
            "slide": "prismatic",
            "ball": "floating",
            "free": "floating",
        }
        urdf_type = type_map.get(joint_type, "revolute")

        # joint 的本地位置 (通常是 0 0 0)
        joint_pos = mjcf_joint.get("pos", "0 0 0")
        j_xyz = parse_vec3(joint_pos)

        # 最终的 joint origin = body 的 world 位姿 (因为 body pos 是相对于 parent 的)
        origin_xyz = [body_xyz[0] + j_xyz[0],
                       body_xyz[1] + j_xyz[1],
                       body_xyz[2] + j_xyz[2]]

        joint_elem = ET.SubElement(urdf, "joint", {
            "name": joint_name,
            "type": urdf_type,
        })

        ET.SubElement(joint_elem, "parent", {"link": parent_link})
        ET.SubElement(joint_elem, "child", {"link": child_link})

        ET.SubElement(joint_elem, "origin", {
            "xyz": f"{origin_xyz[0]:.6g} {origin_xyz[1]:.6g} {origin_xyz[2]:.6g}",
            "rpy": f"{body_rpy[0]:.6g} {body_rpy[1]:.6g} {body_rpy[2]:.6g}",
        })

        # axis
        if urdf_type in ("revolute", "prismatic"):
            axis_str = mjcf_joint.get("axis", "0 0 1")
            axis = parse_vec3(axis_str)
            ET.SubElement(joint_elem, "axis", {
                "xyz": f"{axis[0]:.6g} {axis[1]:.6g} {axis[2]:.6g}"
            })

        # limits
        range_str = mjcf_joint.get("range", "")
        if range_str and urdf_type in ("revolute", "prismatic"):
            parts = range_str.strip().split()
            if len(parts) >= 2:
                lo = float(parts[0])
                hi = float(parts[1])
                limit_kwargs = {
                    "lower": f"{lo:.6g}",
                    "upper": f"{hi:.6g}",
                    "effort": "0",
                    "velocity": "0",
                }
                # 从 actuator 获取 effort
                if joint_name in self.actuator_force:
                    limit_kwargs["effort"] = f"{self.actuator_force[joint_name]:.6g}"
                elif "actuatorfrcrange" in mjcf_joint.attrib:
                    frc = mjcf_joint.get("actuatorfrcrange", "")
                    parts_frc = frc.strip().split()
                    if len(parts_frc) >= 2:
                        max_effort = max(abs(float(parts_frc[0])),
                                         abs(float(parts_frc[1])))
                        limit_kwargs["effort"] = f"{max_effort:.6g}"
                ET.SubElement(joint_elem, "limit", limit_kwargs)
        elif urdf_type in ("revolute", "prismatic"):
            # continuous joint (无 range)
            limit_kwargs = {
                "lower": "0",
                "upper": "0",
                "effort": "0",
                "velocity": "0",
            }
            if joint_name in self.actuator_force:
                limit_kwargs["effort"] = f"{self.actuator_force[joint_name]:.6g}"
            ET.SubElement(joint_elem, "limit", limit_kwargs)

    def _add_fixed_joint(self, urdf: ET.Element, body_name: str,
                         parent_link: str, child_link: str,
                         body_xyz: list[float],
                         body_rpy: tuple[float, float, float]) -> None:
        """为无 joint 的 body 创建 fixed joint"""
        joint_name = f"{body_name}_fixed_joint"
        joint_elem = ET.SubElement(urdf, "joint", {
            "name": joint_name,
            "type": "fixed",
        })
        ET.SubElement(joint_elem, "parent", {"link": parent_link})
        ET.SubElement(joint_elem, "child", {"link": child_link})
        ET.SubElement(joint_elem, "origin", {
            "xyz": f"{body_xyz[0]:.6g} {body_xyz[1]:.6g} {body_xyz[2]:.6g}",
            "rpy": f"{body_rpy[0]:.6g} {body_rpy[1]:.6g} {body_rpy[2]:.6g}",
        })


# ============================================================
# 入口
# ============================================================

def main():
    parser = argparse.ArgumentParser(
        description="MJCF → URDF 转换工具",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog="""
示例:
  python3 src/convert/mjcf_to_urdf.py
  python3 src/convert/mjcf_to_urdf.py -i robot_model/tianyi2.xml
  python3 src/convert/mjcf_to_urdf.py -i robot_model/tianyi2.xml -o output.urdf
  python3 src/convert/mjcf_to_urdf.py -i robot_model/scene_with_robot.xml -o robot.urdf --mesh-dir meshes/
        """,
    )
    parser.add_argument(
        "-i", "--input",
        help="MJCF 输入文件路径 (默认: robot_model/tianyi2.xml)",
    )
    parser.add_argument(
        "-o", "--output",
        help="URDF 输出文件路径 (默认: robot_model/<model_name>.urdf)",
    )
    parser.add_argument(
        "--mesh-dir",
        help="mesh 文件目录 (相对于 URDF 输出目录, 默认自动检测)",
    )
    parser.add_argument(
        "--package",
        help="ROS package 名, 用于生成 package:// 路径引用 mesh",
    )

    args = parser.parse_args()

    # 默认路径
    script_dir = os.path.dirname(os.path.abspath(__file__))
    ws = os.path.join(script_dir, "../..")

    if args.input:
        input_path = os.path.abspath(args.input)
    else:
        input_path = os.path.join(ws, "robot_model", "tianyi2.xml")

    if not os.path.exists(input_path):
        print(f"错误: 输入文件不存在: {input_path}")
        sys.exit(1)

    if args.output:
        output_path = os.path.abspath(args.output)
    else:
        base = os.path.splitext(os.path.basename(input_path))[0]
        output_path = os.path.join(os.path.dirname(input_path), base + ".urdf")

    converter = MJCF2URDF(
        input_path=input_path,
        output_path=output_path,
        mesh_dir=args.mesh_dir,
        package_name=args.package,
    )
    converter.convert()


if __name__ == "__main__":
    main()
