#!/usr/bin/env python3
"""
table_detector_node.py
RANSAC 检测桌面 + DBSCAN 聚类桌面上的物体，不同簇用不同颜色 OBB 显示。

参数:
  plane_dist     平面内点距离阈值 (m)，默认 0.008
  cluster_eps    聚类邻域半径 (m)，默认 0.01
  cluster_min    最小聚类点数，默认 50
  above_max      桌面以上裁剪高度 (m)，默认 0.3
  max_range      点云最大距离 (m)，默认 2.0
  process_hz     处理频率，默认 5 Hz
"""

import os
import struct
import yaml
import numpy as np

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2
from visualization_msgs.msg import Marker, MarkerArray
from geometry_msgs.msg import Point, Quaternion, Vector3
from std_msgs.msg import ColorRGBA
from ament_index_python.packages import get_package_share_directory

import open3d as o3d

# 20 种区分度高的颜色
PALETTE = [
    (1.0, 0.0, 0.0), (0.0, 0.0, 1.0), (1.0, 1.0, 0.0),
    (1.0, 0.0, 1.0), (0.0, 1.0, 1.0), (1.0, 0.5, 0.0),
    (0.5, 0.0, 1.0), (0.0, 0.5, 0.0), (1.0, 0.0, 0.5),
    (0.0, 1.0, 0.5), (0.5, 0.5, 0.0), (0.5, 0.0, 0.5),
    (0.0, 0.5, 0.5), (0.8, 0.3, 0.0), (0.0, 0.3, 0.8),
    (0.8, 0.0, 0.3), (0.3, 0.8, 0.0), (0.0, 0.8, 0.3),
    (0.3, 0.0, 0.8), (0.8, 0.8, 0.3),
]


def ros2_to_o3d(msg):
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


def plane_normal_to_quaternion(a, b, c):
    normal = np.array([a, b, c], dtype=np.float64)
    normal /= np.linalg.norm(normal)
    z_axis = np.array([0.0, 0.0, 1.0])
    v = np.cross(z_axis, normal)
    s = np.linalg.norm(v)
    c_dot = np.dot(z_axis, normal)
    if s < 1e-6:
        return Quaternion(x=0.0, y=0.0, z=0.0, w=1.0 if c_dot > 0 else 0.0)
    v /= s
    angle = np.arctan2(s, c_dot)
    half = angle * 0.5
    sin_half = np.sin(half)
    return Quaternion(x=float(v[0] * sin_half), y=float(v[1] * sin_half),
                      z=float(v[2] * sin_half), w=float(np.cos(half)))


def rotation_to_quaternion(R):
    """3×3 旋转矩阵 (列为主轴) → Quaternion。"""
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


class TableDetectorNode(Node):
    """桌面检测 + 桌面物体聚类。"""

    def __init__(self):
        super().__init__("table_detector")

        # 从 YAML 读取参数（节点自行定位 share 目录）
        pkg_share = get_package_share_directory("camera")
        yaml_path = os.path.join(pkg_share, "config", "table_detector.yaml")
        with open(yaml_path, "r") as f:
            cfg = yaml.safe_load(f)
        params = cfg["/**"]["ros__parameters"]

        self._plane_dist = params["plane_dist"]
        self._cluster_eps = params["cluster_eps"]
        self._cluster_min = params["cluster_min"]
        self._above_max = params["above_max"]
        self._max_range = params["max_range"]
        self._voxel_size = params["voxel_size"]
        process_hz = params["process_hz"]

        self._latest = None
        self._sub = self.create_subscription(
            PointCloud2, "/camera/pointcloud", self._on_cloud, 10)
        self._table_pub = self.create_publisher(Marker, "/table/marker", 10)
        self._cluster_pub = self.create_publisher(
            MarkerArray, "/clusters/markers", 10)

        period = 1.0 / process_hz
        self._timer = self.create_timer(period, self._process)

        self.get_logger().info(
            f"plane_dist={self._plane_dist}m  eps={self._cluster_eps}m  "
            f"min={self._cluster_min}pts  above_max={self._above_max}m  "
            f"max_range={self._max_range}m"
        )

    def _on_cloud(self, msg):
        self._latest = msg

    def _process(self):
        msg = self._latest
        if msg is None:
            return

        try:
            pcd = ros2_to_o3d(msg)
        except Exception:
            return

        if len(pcd.points) < 100:
            return

        # ── 距离过滤 ────────────────────────────────
        pts = np.asarray(pcd.points)
        dists = np.linalg.norm(pts, axis=1)
        near = pts[dists <= self._max_range]
        if len(near) < 100:
            return
        pcd = o3d.geometry.PointCloud()
        pcd.points = o3d.utility.Vector3dVector(near)

        # 降采样
        pcd = pcd.voxel_down_sample(voxel_size=self._voxel_size)

        # ── RANSAC 找桌面 ──────────────────────────
        try:
            plane_model, inliers = pcd.segment_plane(
                distance_threshold=self._plane_dist,
                ransac_n=3, num_iterations=300)
        except Exception:
            return

        a, b, c, d = plane_model
        n_inliers = len(inliers)

        # 桌面内点质心
        inlier_pts = np.asarray(pcd.points)[inliers]
        cx, cy, cz = inlier_pts.mean(axis=0)

        # ── 发布桌面 Marker ────────────────────────
        table_marker = Marker()
        table_marker.header.frame_id = "camera_depth_frame"
        table_marker.header.stamp = msg.header.stamp
        table_marker.ns = "table"
        table_marker.id = 0
        table_marker.type = Marker.CUBE
        table_marker.action = Marker.ADD
        table_marker.pose.position = Point(x=float(cx), y=float(cy), z=float(cz))
        table_marker.pose.orientation = plane_normal_to_quaternion(a, b, c)
        table_marker.scale = Vector3(x=1.5, y=1.0, z=0.005)
        table_marker.color = ColorRGBA(r=0.0, g=0.8, b=0.2, a=0.4)
        table_marker.lifetime.sec = 2
        self._table_pub.publish(table_marker)

        # ── 裁剪桌面以上区域 ───────────────────────
        pts_all = np.asarray(pcd.points)
        dist_to_plane = np.abs(
            pts_all[:, 0] * a + pts_all[:, 1] * b +
            pts_all[:, 2] * c + d) / np.sqrt(a*a + b*b + c*c)
        keep = (dist_to_plane > self._plane_dist) & (dist_to_plane < self._above_max)
        above_pts = pts_all[keep]

        # 把平面以上的点云沿平面法向量投影到平面，再做 2D 网格聚类
        # 这样贴在一起的物体也能被分开 (高度差)
        # 先用 3D DBSCAN 聚类
        clust_in = o3d.geometry.PointCloud()
        clust_in.points = o3d.utility.Vector3dVector(above_pts)

        # ── DBSCAN 聚类 ────────────────────────────
        labels = np.array(
            clust_in.cluster_dbscan(eps=self._cluster_eps,
                                    min_points=self._cluster_min,
                                    print_progress=False))
        unique = np.unique(labels)
        unique = unique[unique >= 0]
        n_noise = int(np.sum(labels < 0))

        self.get_logger().info(
            f"桌面内点={n_inliers}  桌上点数={len(above_pts)}  "
            f"聚类={len(unique)}  噪声={n_noise}",
            throttle_duration_sec=2.0)

        # ── 发布聚类 Marker ────────────────────────
        cluster_arr = MarkerArray()
        for idx, lbl in enumerate(unique):
            indices = np.where(labels == lbl)[0]
            cluster = clust_in.select_by_index(indices)
            if len(cluster.points) < self._cluster_min:
                continue

            obb = cluster.get_oriented_bounding_box()
            center = obb.center
            extent = obb.extent
            R = obb.R

            color = PALETTE[idx % len(PALETTE)]

            marker = Marker()
            marker.header.frame_id = "camera_depth_frame"
            marker.header.stamp = msg.header.stamp
            marker.ns = "cluster"
            marker.id = idx
            marker.type = Marker.CUBE
            marker.action = Marker.ADD

            marker.pose.position = Point(
                x=float(center[0]), y=float(center[1]), z=float(center[2]))
            marker.pose.orientation = rotation_to_quaternion(R)
            marker.scale = Vector3(
                x=float(extent[0]), y=float(extent[1]), z=float(extent[2]))
            marker.color = ColorRGBA(
                r=color[0], g=color[1], b=color[2], a=0.6)
            marker.lifetime.sec = 2
            cluster_arr.markers.append(marker)

        self._cluster_pub.publish(cluster_arr)


def main():
    rclpy.init()
    node = TableDetectorNode()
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
