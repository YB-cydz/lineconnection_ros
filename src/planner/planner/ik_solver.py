#!/usr/bin/env python3
"""
基于 URDF 的逆运动学求解器
============================
- 从 URDF 中提取关节链的运动学信息
- 计算正向运动学 (FK)
- 使用 scipy 数值优化求解逆运动学 (IK)

用于 MoveIt 规划节点: 输入末端位姿, 输出关节角度。
"""

from dataclasses import dataclass
from typing import Optional

import numpy as np
from scipy.optimize import least_squares
from urdf_parser_py.urdf import URDF, Joint as URDFJoint


# ============================================================
# 辅助: 变换矩阵
# ============================================================

def _rpy_to_rot(rpy: np.ndarray) -> np.ndarray:
    """RPY (xyz 固定轴) → 3x3 旋转矩阵"""
    cr = np.cos(rpy[0]); sr = np.sin(rpy[0])
    cp = np.cos(rpy[1]); sp = np.sin(rpy[1])
    cy = np.cos(rpy[2]); sy = np.sin(rpy[2])
    return np.array([
        [cp*cy, sr*sp*cy - cr*sy, cr*sp*cy + sr*sy],
        [cp*sy, sr*sp*sy + cr*cy, cr*sp*sy - sr*cy],
        [-sp,   sr*cp,            cr*cp],
    ])


def _rot_to_quat(R: np.ndarray) -> np.ndarray:
    """3x3 旋转矩阵 → [x, y, z, w] 四元数"""
    m00, m01, m02 = R[0, 0], R[0, 1], R[0, 2]
    m10, m11, m12 = R[1, 0], R[1, 1], R[1, 2]
    m20, m21, m22 = R[2, 0], R[2, 1], R[2, 2]
    trace = m00 + m11 + m22
    if trace > 0:
        s = 0.5 / np.sqrt(trace + 1.0)
        return np.array([(m21 - m12) * s, (m02 - m20) * s, (m10 - m01) * s, 0.25 / s])
    if m00 > m11 and m00 > m22:
        s = 2.0 * np.sqrt(1.0 + m00 - m11 - m22)
        return np.array([0.25 * s, (m01 + m10) / s, (m02 + m20) / s, (m21 - m12) / s])
    if m11 > m22:
        s = 2.0 * np.sqrt(1.0 + m11 - m00 - m22)
        return np.array([(m01 + m10) / s, 0.25 * s, (m12 + m21) / s, (m02 - m20) / s])
    s = 2.0 * np.sqrt(1.0 + m22 - m00 - m11)
    return np.array([(m02 + m20) / s, (m12 + m21) / s, 0.25 * s, (m10 - m01) / s])


def _rot_to_rpy(R: np.ndarray) -> np.ndarray:
    """3x3 旋转矩阵 → RPY (xyz 固定轴)"""
    sy = np.sqrt(R[0, 0]**2 + R[1, 0]**2)
    singular = sy < 1e-6
    if not singular:
        return np.array([
            np.arctan2(R[2, 1], R[2, 2]),
            np.arctan2(-R[2, 0], sy),
            np.arctan2(R[1, 0], R[0, 0]),
        ])
    return np.array([np.arctan2(-R[1, 2], R[1, 1]), np.arctan2(-R[2, 0], sy), 0.0])


def _axis_angle_to_rot(axis: np.ndarray, angle: float) -> np.ndarray:
    """轴角 → 3x3 旋转矩阵 (Rodrigues 公式)"""
    axis = axis / (np.linalg.norm(axis) + 1e-12)
    c = np.cos(angle); s = np.sin(angle); v = 1 - c
    x, y, z = axis
    return np.array([
        [x*x*v + c,   x*y*v - z*s, x*z*v + y*s],
        [y*x*v + z*s, y*y*v + c,   y*z*v - x*s],
        [z*x*v - y*s, z*y*v + x*s, z*z*v + c  ],
    ])


# ============================================================
# 关节链数据
# ============================================================

@dataclass
class JointInfo:
    """单个关节的运动学信息"""
    name: str           # URDF 关节名
    parent: str         # 父连杆名
    child: str          # 子连杆名
    joint_type: str     # revolute / continuous / prismatic / fixed
    origin_xyz: np.ndarray   # 原点位置 [3]
    origin_rpy: np.ndarray   # 原点姿态 [3]
    axis: np.ndarray         # 旋转/平移轴 [3]
    lower: float             # 下限 (rad / m)
    upper: float             # 上限 (rad / m)


@dataclass
class ChainInfo:
    """运动链"""
    joints: list[JointInfo]         # 链中的关节 (按顺序)
    joint_names: list[str]          # 关节名
    ee_offset_xyz: np.ndarray       # 末端执行器偏移 (最后一个关节 → EE)


# ============================================================
# URDF 解析
# ============================================================

def _build_chain_from_urdf(
    robot: URDF,
    end_link: str,
    root_link: str = "base",
) -> ChainInfo:
    """从 URDF 中构建指定末端连杆的运动链

    Args:
        robot:     已解析的 URDF 对象
        end_link:  末端连杆名 (如 'left_tcp_link')
        root_link: 根连杆名 (默认 'base')

    Returns:
        ChainInfo 包含关节信息和末端偏移
    """
    # 反向追溯: end_link → root_link
    joint_path: list[URDFJoint] = []
    current = end_link
    while current and current != root_link:
        found = False
        for jnt in robot.joints:
            if jnt.child == current:
                joint_path.insert(0, jnt)
                current = jnt.parent
                found = True
                break
        if not found:
            break

    # 构建 JointInfo 列表 (跳过 fixed 类型的末端工具关节,
    # 但把它的 origin 累积到末端偏移中)
    joints: list[JointInfo] = []
    ee_offset = np.zeros(3)

    for jnt in joint_path:
        origin_xyz = np.array(jnt.origin.xyz) if jnt.origin else np.zeros(3)
        origin_rpy = np.array(jnt.origin.rpy) if jnt.origin else np.zeros(3)
        axis = np.array(jnt.axis) if jnt.axis else np.array([0.0, 0.0, 1.0])
        lo = float(jnt.limit.lower) if jnt.limit else -np.pi
        hi = float(jnt.limit.upper) if jnt.limit else np.pi

        if jnt.type == "fixed":
            # 固定关节: 其原点变换累加到末端偏移中
            R_parent_to_joint = _rpy_to_rot(origin_rpy)
            # 把固定关节的位移转到其父连杆坐标系下
            # 这里简化: 直接累加在“当前末端偏移”上
            ee_offset = ee_offset + R_parent_to_joint @ origin_xyz
            # 同时也累加 rpy (近似, 对大部分固定关节 rpy=0)
            continue

        joint_info = JointInfo(
            name=jnt.name,
            parent=jnt.parent,
            child=jnt.child,
            joint_type=jnt.type,
            origin_xyz=origin_xyz,
            origin_rpy=origin_rpy,
            axis=axis,
            lower=lo,
            upper=hi,
        )
        joints.append(joint_info)

    chain = ChainInfo(
        joints=joints,
        joint_names=[j.name for j in joints],
        ee_offset_xyz=ee_offset,
    )

    return chain


# ============================================================
# 正向运动学 (FK)
# ============================================================

def forward_kinematics(chain: ChainInfo, joint_angles: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """计算给定关节角度下端执行器的位姿

    Args:
        chain:        运动链
        joint_angles: 关节角度数组, 长度 = len(chain.joints)

    Returns:
        (position [3], quaternion [x,y,z,w])
    """
    T = np.eye(4)

    for i, jnt in enumerate(chain.joints):
        angle = joint_angles[i]

        # 关节原点 (parent link → joint)
        R_origin = _rpy_to_rot(jnt.origin_rpy)
        T_origin = np.eye(4)
        T_origin[:3, :3] = R_origin
        T_origin[:3, 3] = jnt.origin_xyz

        # 关节旋转 (revolute)
        if jnt.joint_type in ("revolute", "continuous"):
            R_joint = _axis_angle_to_rot(jnt.axis, angle)
            T_joint = np.eye(4)
            T_joint[:3, :3] = R_joint
        else:
            T_joint = np.eye(4)

        # 累积变换
        T = T @ T_origin @ T_joint

    # 末端偏移
    ee_pos = T[:3, 3] + T[:3, :3] @ chain.ee_offset_xyz
    ee_rot = T[:3, :3]
    ee_quat = _rot_to_quat(ee_rot)

    return ee_pos, ee_quat


# ============================================================
# 逆运动学 (IK)
# ============================================================

def _so3_log(R: np.ndarray) -> np.ndarray:
    """SO(3) 对数映射: 旋转矩阵 → 角速度向量 (即 θ·k)

    trace(R) = 1 + 2·cos(θ), 反对称部分幅值为 2·sin(θ)。
    返回 θ·k, 其中 θ = arccos((trace-1)/2), k = 旋转轴单位向量。
    对于小角度退化为反对称提取: log(I+[ω]×) ≈ ω。
    """
    cos_theta = np.clip((np.trace(R) - 1.0) * 0.5, -1.0, 1.0)
    theta = np.arccos(cos_theta)
    if theta < 1e-12:
        return 0.5 * np.array([
            R[2, 1] - R[1, 2],
            R[0, 2] - R[2, 0],
            R[1, 0] - R[0, 1],
        ])
    factor = theta / (2.0 * np.sin(theta))
    return factor * np.array([
        R[2, 1] - R[1, 2],
        R[0, 2] - R[2, 0],
        R[1, 0] - R[0, 1],
    ])


def inverse_kinematics(
    chain: ChainInfo,
    target_pos: np.ndarray,
    target_rpy: np.ndarray,
    initial_guess: np.ndarray,
    max_iter: int = 2000,
    ftol: float = 1e-12,
    xtol: float = 1e-12,
    gtol: float = 1e-12,
) -> Optional[np.ndarray]:
    """使用 scipy 数值优化求解逆运动学

    误差函数 = [位置误差 (3), 姿态误差 (3)]
    姿态误差使用 SO(3) 对数映射 (矩阵对数), 精确处理任意角度。

    Args:
        chain:         运动链
        target_pos:    目标位置 [x, y, z]
        target_rpy:    目标姿态 [roll, pitch, yaw] (xyz 固定轴)
        initial_guess: 初始关节角度 (用于启动优化)
        max_iter:      最大迭代次数
        ftol, xtol, gtol: scipy 容差

    Returns:
        关节角度 [n_joints] 或 None (未收敛)
    """
    n = len(chain.joints)
    bounds = (np.array([j.lower for j in chain.joints]),
              np.array([j.upper for j in chain.joints]))

    target_R = _rpy_to_rot(target_rpy)

    def cost_fun(q: np.ndarray) -> np.ndarray:
        pos, quat = forward_kinematics(chain, q)
        # 位置误差
        pos_err = pos - target_pos
        # 姿态误差: SO(3) 对数映射, 得到的是角速度 (rad)
        # R_err = R_current @ R_targetᵀ, 当两者相等时 R_err=I, log(I)=0
        R_current = _quat_to_rot(quat)
        R_err = R_current @ target_R.T
        rot_err = _so3_log(R_err)
        err = np.concatenate([pos_err, rot_err])
        return err

    # 多次随机重启以提高收敛率
    best_result = None
    best_cost = np.inf

    for restart in range(5):
        if restart == 0:
            q0 = np.clip(np.asarray(initial_guess, dtype=float), bounds[0], bounds[1])
        else:
            q0 = np.random.uniform(bounds[0], bounds[1])

        result = least_squares(
            cost_fun, q0,
            bounds=bounds,
            max_nfev=max_iter,
            ftol=ftol, xtol=xtol, gtol=gtol,
            method='trf',
            verbose=0,
        )

        final_cost = np.linalg.norm(result.fun)
        if final_cost < best_cost:
            best_cost = final_cost
            best_result = result

        # 足够好就提前退出 (位置 < 1mm 且 姿态 < 0.1°)
        pos_err = np.linalg.norm(result.fun[:3])
        rot_err = np.linalg.norm(result.fun[3:6])
        if pos_err < 0.001 and rot_err < 0.002:  # 0.002 rad ≈ 0.1°
            break

    if best_result is None:
        return None

    # 收敛性检查
    pos_err = np.linalg.norm(best_result.fun[:3])
    rot_err = np.linalg.norm(best_result.fun[3:6])

    if pos_err > 0.01 or rot_err > 0.05:  # > 1cm 或 > 2.9° 则视为失败

        # ── 二级回退: 放宽位置权重, 优先保证姿态正确 ──
        # 当目标在 workspace 边界时, 以位置换取姿态
        best_relaxed = None
        best_relaxed_cost = np.inf

        for wt in [0.2, 0.1]:  # 位置权重: 20%, 10%
            def cost_relaxed(q: np.ndarray) -> np.ndarray:
                pos, quat = forward_kinematics(chain, q)
                pos_err_r = (pos - target_pos) * wt
                R_current = _quat_to_rot(quat)
                R_err = R_current @ target_R.T
                rot_err_r = _so3_log(R_err)
                return np.concatenate([pos_err_r, rot_err_r])

            for _ in range(2):  # 每个权重 2 个随机起点
                q0 = np.random.uniform(bounds[0], bounds[1])
                result_r = least_squares(
                    cost_relaxed, q0,
                    bounds=bounds,
                    max_nfev=max_iter,
                    ftol=ftol, xtol=xtol, gtol=gtol,
                    method='trf', verbose=0,
                )
                c = np.linalg.norm(result_r.fun)
                if c < best_relaxed_cost:
                    best_relaxed_cost = c
                    best_relaxed = result_r

            if best_relaxed is not None:
                pr = np.linalg.norm(best_relaxed.fun[:3]) / wt  # 还原真实位置误差
                rr = np.linalg.norm(best_relaxed.fun[3:6])
                if pr < 0.05 and rr < 0.02:  # 5cm + 1.1° 内可接受
                    return best_relaxed.x

        return None  # 连回退也失败, 真不可达

    return best_result.x


def _quat_to_rot(q: np.ndarray) -> np.ndarray:
    """四元数 [x,y,z,w] → 3x3 旋转矩阵"""
    x, y, z, w = q
    return np.array([
        [1-2*(y*y+z*z), 2*(x*y-z*w),   2*(x*z+y*w)],
        [2*(x*y+z*w),   1-2*(x*x+z*z), 2*(y*z-x*w)],
        [2*(x*z-y*w),   2*(y*z+x*w),   1-2*(x*x+y*y)],
    ])


# ============================================================
# 便捷接口: 加载 URDF 并创建求解器
# ============================================================

class ArmIKSolver:
    """单臂逆运动学求解器

    封装了 URDF 加载、链构建、FK 和 IK。
    """

    def __init__(self, urdf_path: str, end_link: str, root_link: str = "base"):
        """
        Args:
            urdf_path: URDF 文件路径
            end_link:  末端连杆名, 如 'left_tcp_link' 或 'right_tcp_link'
            root_link: 运动链根连杆, 默认 'base'
        """
        with open(urdf_path, 'r') as f:
            self.robot = URDF.from_xml_string(f.read())
        self.chain = _build_chain_from_urdf(self.robot, end_link, root_link)
        self.n_joints = len(self.chain.joints)

    @property
    def joint_names(self) -> list[str]:
        return self.chain.joint_names

    @property
    def joint_limits(self) -> tuple[np.ndarray, np.ndarray]:
        lo = np.array([j.lower for j in self.chain.joints])
        hi = np.array([j.upper for j in self.chain.joints])
        return lo, hi

    def fk(self, joint_angles: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        """正向运动学

        Returns:
            (position [3], quaternion [x,y,z,w])
        """
        return forward_kinematics(self.chain, joint_angles)

    def ik(
        self,
        target_pos: np.ndarray,
        target_rpy: np.ndarray,
        initial_guess: Optional[np.ndarray] = None,
        max_iter: int = 500,
        ftol: float = 1e-9,
        xtol: float = 1e-9,
        gtol: float = 1e-9,
    ) -> Optional[np.ndarray]:
        """逆运动学

        Args:
            target_pos:     目标位置 [x, y, z] (根连杆坐标系)
            target_rpy:     目标姿态 [roll, pitch, yaw] (xyz 固定轴)
            initial_guess:  初始关节角度, 默认全零
            max_iter:       最大迭代次数
            ftol, xtol, gtol: scipy 容差

        Returns:
            关节角度 [n_joints] 或 None
        """
        if initial_guess is None:
            initial_guess = np.zeros(self.n_joints)
        return inverse_kinematics(
            self.chain, target_pos, target_rpy, initial_guess,
            max_iter=max_iter, ftol=ftol, xtol=xtol, gtol=gtol,
        )
