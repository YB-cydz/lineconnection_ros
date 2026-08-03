#!/usr/bin/env python3
"""
block_detector_node.py
从 /camera/pointcloud 中检测积木立方体并发布 RViz Marker。

流程: RANSAC 去桌面 → DBSCAN 聚类 → OBB 拟合 → MarkerArray 发布

参数:
  block_size      积木尺寸 (mm)，默认 [25, 15, 75]
  plane_dist      平面距离阈值 (m)，默认 0.005
  cluster_eps     聚类邻域半径 (m)，默认 0.003
  cluster_min     最小聚类点数，默认 200
  process_hz      处理频率，默认 5 Hz
"""

import struct
import numpy as np

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2, PointField
from visualization_msgs.msg import Marker, MarkerArray
from geometry_msgs.msg import Point, Quaternion, Vector3
from std_msgs.msg import ColorRGBA

import open3d as o3d


def ros2_to_o3d(msg):
    """PointCloud2 → Open3D PointCloud (只取 xyz)。"""
    data = np.frombuffer(msg.data, dtype=np.uint8)
    n = msg.width
    step = msg.point_step
    pts = np.zeros((n, 3), dtype=np.float32)
    for i in range(n):
        off = i * step
        pts[i, 0] = struct.unpack_from("<f", data, off)[0]
        pts[i, 1] = struct.unpack_from("<f", data, off + 4)[0]
        pts[i, 2] = struct.unpack_from("<f", data, off + 8)[0]
    pcd = o3d.geometry.PointCloud()
    pcd.points = o3d.utility.Vector3dVector(pts)
    return pcd


def quantize_yaw_to_90(R):
    """将旋转矩阵绕 Z 轴的偏航角量化到最接近的 90°。"""
    # 从旋转矩阵提取三个主轴方向
    axes = R.T  # 每行是一个主轴
    # 找最接近世界 Z 的轴
    dots = np.abs(axes[:, 2])  # 与 (0,0,1) 的点积绝对值
    z_idx = np.argmax(dots)
    vz = axes[z_idx]
    if vz[2] < 0:
        vz = -vz

    # 从剩余两轴中，找与世界 Y 最接近的作为第二轴
    remaining = [i for i in range(3) if i != z_idx]
    a0, a1 = axes[remaining[0]], axes[remaining[1]]
    vy = a0 if np.abs(a0[1]) >= np.abs(a1[1]) else a1
    vx = np.cross(vy, vz)
    vy = np.cross(vz, vx)

    # 量化 vx 到最接近 90°
    angle = np.arctan2(vx[1], vx[0])
    angle = np.round(angle / (np.pi / 2)) * (np.pi / 2)
    c, s = np.cos(angle), np.sin(angle)
    vx_q = np.array([c, s, 0.0])
    vy_q = np.array([-s, c, 0.0])
    vz_q = np.array([0.0, 0.0, 1.0])

    return np.column_stack([vx_q, vy_q, vz_q])


def rotation_to_quaternion(R):
    """3×3 旋转矩阵 → Quaternion (x,y,z,w)。"""
    trace = np.trace(R)
    if trace > 0:
        s = np.sqrt(trace + 1.0) * 2
        w = 0.25 * s
        x = (R[2, 1] - R[1, 2]) / s
        y = (R[0, 2] - R[2, 0]) / s
        z = (R[1, 0] - R[0, 1]) / s
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = np.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2
        w = (R[2, 1] - R[1, 2]) / s
        x = 0.25 * s
        y = (R[0, 1] + R[1, 0]) / s
        z = (R[0, 2] + R[2, 0]) / s
    elif R[1, 1] > R[2, 2]:
        s = np.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2
        w = (R[0, 2] - R[2, 0]) / s
        x = (R[0, 1] + R[1, 0]) / s
        y = 0.25 * s
        z = (R[1, 2] + R[2, 1]) / s
    else:
        s = np.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2
        w = (R[1, 0] - R[0, 1]) / s
        x = (R[0, 2] + R[2, 0]) / s
        y = (R[1, 2] + R[2, 1]) / s
        z = 0.25 * s
    return Quaternion(x=float(x), y=float(y), z=float(z), w=float(w))


class BlockDetectorNode(Node):
    """积木立方体检测节点。"""

    def __init__(self):
        super().__init__("block_detector")

        self.declare_parameter("block_size", [25.0, 15.0, 75.0])
        self.declare_parameter("plane_dist", 0.008)
        self.declare_parameter("cluster_eps", 0.008)
        self.declare_parameter("cluster_min", 80)
        self.declare_parameter("process_hz", 5.0)
        self.declare_parameter("max_range", 2.0)   # 超过此距离的点丢弃 (m)
        self.declare_parameter("above_max", 0.3)   # 桌面以上裁剪高度 (m)

        bs = self.get_parameter("block_size").value  # mm
        self._block_w = bs[0] * 0.001  # m
        self._block_d = bs[1] * 0.001
        self._block_h = bs[2] * 0.001
        self._plane_dist = self.get_parameter("plane_dist").value
        self._cluster_eps = self.get_parameter("cluster_eps").value
        self._cluster_min = self.get_parameter("cluster_min").value
        self._max_range = self.get_parameter("max_range").value
        self._above_max = self.get_parameter("above_max").value
        process_hz = self.get_parameter("process_hz").value

        self._latest = None  # 缓存最新点云
        self._sub = self.create_subscription(
            PointCloud2, "/camera/pointcloud", self._on_cloud, 10)
        self._pub = self.create_publisher(
            MarkerArray, "/blocks/markers", 10)

        period = 1.0 / process_hz
        self._timer = self.create_timer(period, self._process)
        self.get_logger().info(
            f"积木尺寸 {bs}mm  plane_dist={self._plane_dist}m"
            f" eps={self._cluster_eps}m  min={self._cluster_min}pts"
            f" max_range={self._max_range}m  above_max={self._above_max}m"
        )

    def _on_cloud(self, msg):
        self._latest = msg

    def _process(self):
        msg = self._latest
        if msg is None:
            self.get_logger().debug("无点云数据", throttle_duration_sec=5.0)
            return

        t0 = self.get_clock().now()

        try:
            pcd = ros2_to_o3d(msg)
        except Exception as e:
            self.get_logger().error(f"点云转换失败: {e}")
            return

        n_raw = len(pcd.points)
        if n_raw < 100:
            self.get_logger().debug(f"点云点数过少: {n_raw}", throttle_duration_sec=5.0)
            return

        # 距离过滤（去掉远处背景）
        pts = np.asarray(pcd.points)
        dists = np.linalg.norm(pts, axis=1)
        near_mask = dists <= self._max_range
        pts_near = pts[near_mask]
        if len(pts_near) < 100:
            return
        pcd = o3d.geometry.PointCloud()
        pcd.points = o3d.utility.Vector3dVector(pts_near)
        n_filtered = len(pts_near)

        # 降采样加速
        pcd = pcd.voxel_down_sample(voxel_size=0.002)
        n_ds = len(pcd.points)
        self.get_logger().debug(
            f"点云: 原始{n_raw} → 距离过滤{n_filtered} → 降采样{n_ds}",
            throttle_duration_sec=2.0)

        # ── 1. RANSAC 找桌面平面并剔除 ──────────────
        try:
            plane_model, inliers = pcd.segment_plane(
                distance_threshold=self._plane_dist,
                ransac_n=3, num_iterations=200)
        except Exception as e:
            self.get_logger().error(f"RANSAC 失败: {e}")
            return

        a, b, c, d = plane_model
        n_inliers = len(inliers)
        self.get_logger().debug(
            f"RANSAC 平面: {a:.3f}x + {b:.3f}y + {c:.3f}z + {d:.3f} = 0  "
            f"内点={n_inliers}/{n_ds}",
            throttle_duration_sec=2.0)

        # 裁剪：只保留桌面以上 above_max 范围内的点
        pts_all = np.asarray(pcd.points)
        dist_to_plane = np.abs(pts_all[:, 0] * a + pts_all[:, 1] * b +
                               pts_all[:, 2] * c + d) / np.sqrt(a*a + b*b + c*c)
        keep = (dist_to_plane > self._plane_dist) & (dist_to_plane < self._above_max)
        above_pts = pts_all[keep]
        if len(above_pts) < self._cluster_min:
            self.get_logger().debug(
                f"裁剪后点数不足: {len(above_pts)} < {self._cluster_min}",
                throttle_duration_sec=2.0)
            return
        above = o3d.geometry.PointCloud()
        above.points = o3d.utility.Vector3dVector(above_pts)
        n_above = len(above.points)
        self.get_logger().debug(
            f"桌面以上裁剪后: {n_above} 点", throttle_duration_sec=2.0)

        if n_above < self._cluster_min:
            self.get_logger().debug(
                f"剔除桌面后点数不足: {n_above} < {self._cluster_min}",
                throttle_duration_sec=2.0)
            return

        # ── 2. DBSCAN 欧式聚类 ──────────────────────
        labels = np.array(
            above.cluster_dbscan(eps=self._cluster_eps,
                                 min_points=self._cluster_min,
                                 print_progress=False))
        unique = np.unique(labels)
        unique = unique[unique >= 0]  # 排除噪声 (-1)
        n_noise = int(np.sum(labels < 0))
        self.get_logger().debug(
            f"DBSCAN: {len(unique)} 簇  noise={n_noise}  total={len(labels)}",
            throttle_duration_sec=2.0)

        if len(unique) == 0:
            self.get_logger().debug("未找到有效聚类", throttle_duration_sec=2.0)
            return

        markers = MarkerArray()
        cube_id = 0

        for lbl in unique:
            indices = np.where(labels == lbl)[0]
            cluster = above.select_by_index(indices)
            n_cluster = len(cluster.points)
            if n_cluster < self._cluster_min:
                continue

            # ── 3. OBB 拟合 ─────────────────────────
            obb = cluster.get_oriented_bounding_box()
            center = obb.center
            extent = obb.extent  # 包围盒三条边长度
            R = obb.R  # 3×3 列为主轴

            # 量化旋转到 90°
            R_q = quantize_yaw_to_90(R)

            self.get_logger().info(
                f"积木[{cube_id}]: 中心=({center[0]:.3f},{center[1]:.3f},{center[2]:.3f})  "
                f"范围=({extent[0]:.3f},{extent[1]:.3f},{extent[2]:.3f})  "
                f"点数={n_cluster}")

            # ── 构建 Marker ─────────────────────────
            marker = Marker()
            marker.header.frame_id = "camera_depth_frame"
            marker.header.stamp = msg.header.stamp
            marker.ns = "blocks"
            marker.id = cube_id
            marker.type = Marker.CUBE
            marker.action = Marker.ADD

            marker.pose.position = Point(
                x=float(center[0]), y=float(center[1]), z=float(center[2]))
            marker.pose.orientation = rotation_to_quaternion(R_q)

            marker.scale = Vector3(
                x=self._block_w, y=self._block_d, z=self._block_h)

            marker.color = ColorRGBA(
                r=0.2, g=0.6, b=1.0, a=0.7)

            marker.lifetime.sec = 1  # 1 秒后消失（新帧会刷新）

            markers.markers.append(marker)
            cube_id += 1

        self._pub.publish(markers)
        dt = (self.get_clock().now() - t0).nanoseconds * 1e-9
        if cube_id > 0:
            self.get_logger().info(
                f"检测到 {cube_id} 个积木  (耗时 {dt:.3f}s)",
                throttle_duration_sec=2.0)
        else:
            self.get_logger().debug(
                f"未检测到积木，{len(unique)} 簇均被过滤  (耗时 {dt:.3f}s)",
                throttle_duration_sec=2.0)


def main():
    rclpy.init()
    node = BlockDetectorNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, SystemExit):
        pass
    finally:
        node.destroy_node()
        try:
            rclpy.shutdown()
        except Exception:
            pass


if __name__ == "__main__":
    main()
