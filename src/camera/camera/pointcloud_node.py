#!/usr/bin/env python3
"""
pointcloud_node.py
直接打开 Orbbec Gemini 335 相机，发布 PointCloud2 和 Image。

发布话题:
  /camera/pointcloud       sensor_msgs/PointCloud2
  /camera/color/image_raw  sensor_msgs/Image (bgr8)
  /camera/depth/image_raw  sensor_msgs/Image (16UC1, mm)

参数:
  resize  分辨率，默认 640x480
"""

import struct

import cv2
import numpy as np

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, PointCloud2, PointField
from cv_bridge import CvBridge

from pyorbbecsdk import (
    Config, Context, OBAlignMode, OBError, OBFormat,
    OBSensorType, Pipeline,
)


def _build_cloud_buf(depth_mm, bgr, fx, fy, cx, cy, min_z=10.0):
    """深度+彩色 → PointCloud2 data buffer + 点数。
    depth_mm 是毫米值，内部转为米制坐标。"""
    h, w = depth_mm.shape
    u = np.arange(w, dtype=np.float32)
    v = np.arange(h, dtype=np.float32)
    uu, vv = np.meshgrid(u, v)

    valid = depth_mm > min_z
    z = depth_mm[valid].astype(np.float32) * 0.001  # mm → m
    x = (uu[valid] - cx) * z / fx
    y = (vv[valid] - cy) * z / fy
    r = bgr[valid, 2]
    g = bgr[valid, 1]
    b = bgr[valid, 0]
    n = len(z)

    buf = bytearray(n * 16)
    for i in range(n):
        off = i * 16
        struct.pack_into("<fff", buf, off, x[i], y[i], z[i])
        struct.pack_into("<BBBB", buf, off + 12, int(b[i]), int(g[i]), int(r[i]), 0)
    return buf, n


def _frame_to_bgr(frame):
    """VideoFrame → BGR uint8。"""
    w, h = frame.get_width(), frame.get_height()
    fmt = frame.get_format()
    data = np.asanyarray(frame.get_data())
    if fmt == OBFormat.BGR:
        return data.reshape((h, w, 3))
    elif fmt == OBFormat.RGB:
        return cv2.cvtColor(data.reshape((h, w, 3)), cv2.COLOR_RGB2BGR)
    elif fmt == OBFormat.MJPG:
        return cv2.imdecode(data, cv2.IMREAD_COLOR)
    elif fmt == OBFormat.YUYV:
        return cv2.cvtColor(data.reshape((h, w, 2)), cv2.COLOR_YUV2BGR_YUYV)
    else:
        try:
            return data.reshape((h, w, 3))
        except ValueError:
            return None


# ═══════════════════════════════════════════════════════
# ROS 2 节点（主线程同步取帧，无后台线程避免 C++ 崩溃）
# ═══════════════════════════════════════════════════════

class PCPublisherNode(Node):
    """Orbbec → PointCloud2 + Image 发布节点。"""

    def __init__(self):
        super().__init__("pointcloud_node")

        self.declare_parameter("resize", "640x480")
        resize = self.get_parameter("resize").value
        try:
            width, height = map(int, resize.split("x"))
        except ValueError:
            width, height = 640, 480

        # ── 打开相机（参照 tele/camera.py） ──────────
        ctx = Context()
        devices = ctx.query_devices()
        if devices.get_count() == 0:
            self.get_logger().error("未检测到 Orbbec 相机")
            raise RuntimeError("未检测到 Orbbec 相机")

        self._pipeline = Pipeline()
        profiles_c = self._pipeline.get_stream_profile_list(OBSensorType.COLOR_SENSOR)
        profiles_d = self._pipeline.get_stream_profile_list(OBSensorType.DEPTH_SENSOR)

        color_p = self._get_profile(profiles_c, width, height,
                                    [OBFormat.BGR, OBFormat.MJPG])
        depth_p = self._get_profile(profiles_d, width, height,
                                    [OBFormat.Y16])
        self.get_logger().info(
            f"Color: {color_p.get_width()}x{color_p.get_height()}"
            f" @{color_p.get_fps()}fps {color_p.get_format()}")
        self.get_logger().info(
            f"Depth: {depth_p.get_width()}x{depth_p.get_height()}"
            f" @{depth_p.get_fps()}fps {depth_p.get_format()}")

        config = Config()
        config.enable_stream(color_p)
        config.enable_stream(depth_p)
        try:
            config.set_align_mode(OBAlignMode.HW_MODE)
            self.get_logger().info("D2C 对齐：硬件")
        except OBError:
            try:
                config.set_align_mode(OBAlignMode.SW_MODE)
                self.get_logger().info("D2C 对齐：软件")
            except OBError:
                self.get_logger().warn("D2C 对齐不可用")

        try:
            self._pipeline.enable_frame_sync()
        except OBError:
            pass

        self._pipeline.start(config)
        self.get_logger().info("Pipeline 已启动")

        # 内参
        try:
            cam_param = self._pipeline.get_camera_param()
            intr = cam_param.depth_intrinsic
            self._fx, self._fy = intr.fx, intr.fy
            self._cx, self._cy = intr.cx, intr.cy
        except OBError:
            self._fx = self._fy = self._cx = self._cy = 0.0
        self.get_logger().info(
            f"内参 fx={self._fx:.2f} fy={self._fy:.2f}"
            f" cx={self._cx:.2f} cy={self._cy:.2f}")

        # 深度缩放因子（首帧获取）
        self._depth_scale = 1.0
        self._depth_scale_ready = False

        # ── 发布者 ──────────────────────────────────
        self._bridge = CvBridge()
        self._pc_pub = self.create_publisher(
            PointCloud2, "/camera/pointcloud", 10)
        self._color_pub = self.create_publisher(
            Image, "/camera/color/image_raw", 10)
        self._depth_pub = self.create_publisher(
            Image, "/camera/depth/image_raw", 10)

        # ── 定时器：30Hz 取帧+发布 ──────────────────
        self._timer = self.create_timer(1.0 / 30.0, self._tick)
        self.get_logger().info("就绪，发布中...")

    def _tick(self):
        try:
            frames = self._pipeline.wait_for_frames(100)
        except OBError:
            return
        if frames is None:
            return

        self.get_logger().info("收到帧", throttle_duration_sec=5.0)

        # 深度
        depth_frame = frames.get_depth_frame()
        if depth_frame is None:
            return
        if not self._depth_scale_ready:
            try:
                self._depth_scale = depth_frame.get_depth_scale()
            except AttributeError:
                self._depth_scale = 1.0
            self._depth_scale_ready = True

        depth_raw = np.frombuffer(depth_frame.get_data(), dtype=np.uint16)
        try:
            depth_raw = depth_raw.reshape(
                (depth_frame.get_height(), depth_frame.get_width()))
        except ValueError:
            return
        depth_mm = depth_raw.astype(np.float32) * self._depth_scale

        # 彩色
        color_frame = frames.get_color_frame()
        if color_frame is None:
            return
        color = _frame_to_bgr(color_frame)
        if color is None:
            return

        stamp = self.get_clock().now().to_msg()

        # 发布 RGB
        cmsg = self._bridge.cv2_to_imgmsg(color, encoding="bgr8")
        cmsg.header.stamp = stamp
        cmsg.header.frame_id = "camera_color_frame"
        self._color_pub.publish(cmsg)

        # 发布深度
        depth_u16 = depth_mm.clip(0, 65535).astype(np.uint16)
        dmsg = self._bridge.cv2_to_imgmsg(depth_u16, encoding="16UC1")
        dmsg.header.stamp = stamp
        dmsg.header.frame_id = "camera_depth_frame"
        self._depth_pub.publish(dmsg)

        # 发布点云
        buf, n = _build_cloud_buf(depth_mm, color,
                                  self._fx, self._fy, self._cx, self._cy)
        msg = PointCloud2()
        msg.header.stamp = stamp
        msg.header.frame_id = "camera_depth_frame"
        msg.height = 1
        msg.width = n
        msg.fields = [
            PointField(name="x",   offset=0,  datatype=PointField.FLOAT32, count=1),
            PointField(name="y",   offset=4,  datatype=PointField.FLOAT32, count=1),
            PointField(name="z",   offset=8,  datatype=PointField.FLOAT32, count=1),
            PointField(name="rgb", offset=12, datatype=PointField.UINT32, count=1),
        ]
        msg.is_bigendian = False
        msg.point_step = 16
        msg.row_step = 16 * n
        msg.data = bytes(buf)
        msg.is_dense = True
        self._pc_pub.publish(msg)

    def destroy_node(self):
        if self._pipeline:
            try:
                self._pipeline.stop()
            except OBError:
                pass
        super().destroy_node()

    @staticmethod
    def _get_profile(profiles, width, height, preferred_fmts):
        for fmt in preferred_fmts:
            try:
                return profiles.get_video_stream_profile(width, height, fmt, 30)
            except OBError:
                continue
        return profiles.get_default_video_stream_profile()


def main():
    rclpy.init()
    node = PCPublisherNode()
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
