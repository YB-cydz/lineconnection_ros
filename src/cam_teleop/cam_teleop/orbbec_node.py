#!/usr/bin/env python3
"""orbbec_node — Orbbec Gemini335 深度相机采集节点。

用 pyorbbecsdk2 打开彩色 + 深度双流（软件 D2C 对齐，深度图与 RGB
同分辨率），发布：

    /camera/color/image_raw   sensor_msgs/Image (bgr8)
    /camera/depth/image_raw   sensor_msgs/Image (16UC1, 单位 mm)
    /camera/camera_info       sensor_msgs/CameraInfo (彩色内参)

采集运行在独立线程（wait_for_frames 阻塞），ROS 定时器只从队列取
最新帧发布，避免阻塞其他回调。`display` 参数开启 OpenCV 窗口
（RGB 与深度伪彩并排，参照 sim/camera.py 的显示模式）。

未检测到 Orbbec 设备时打印错误日志并退出（仅设备模式，不支持文件源）。

配置从 ``config/cam_teleop.yaml`` 读取（camera 段），节点自行读取。

用法:
    ros2 run cam_teleop orbbec_node
"""

import os
import queue
import threading

import cv2
import numpy as np
import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image
from cv_bridge import CvBridge

from pyorbbecsdk import (
    Config,
    OBAlignMode,
    OBFormat,
    OBSensorType,
    Pipeline,
)


def _load_config() -> dict:
    """从 cam_teleop share 目录加载 cam_teleop.yaml。"""
    path = os.path.join(
        get_package_share_directory("cam_teleop"), "config", "cam_teleop.yaml")
    with open(path, "r") as f:
        return yaml.safe_load(f)


def _depth_colormap(depth_mm: np.ndarray, max_mm: float = 2500.0) -> np.ndarray:
    """16 位深度 → 伪彩图（0~max_mm 线性映射，0 为无效显示为黑）。"""
    img = np.clip(depth_mm.astype(np.float32) / max_mm, 0.0, 1.0)
    img8 = (img * 255.0).astype(np.uint8)
    return cv2.applyColorMap(img8, cv2.COLORMAP_JET)


class OrbbecNode(Node):
    """Orbbec 深度相机采集节点（采集线程 + ROS 定时器发布）。"""

    def __init__(self):
        super().__init__("orbbec_node")

        # ── 配置（camera 段）──
        config = _load_config().get("camera", {})
        self._width = int(config.get("width", 640))
        self._height = int(config.get("height", 480))
        self._fps = int(config.get("fps", 30))
        self._fallback_fx = float(config.get("fx", 0.0))
        self._fallback_fy = float(config.get("fy", 0.0))
        self._fallback_cx = float(config.get("cx", 0.0))
        self._fallback_cy = float(config.get("cy", 0.0))

        self.declare_parameter("display", True)
        self._display = bool(self.get_parameter("display").value)

        # ── 发布器 ──
        self._pub_rgb = self.create_publisher(Image, "/camera/color/image_raw", 10)
        self._pub_depth = self.create_publisher(Image, "/camera/depth/image_raw", 10)
        self._pub_info = self.create_publisher(CameraInfo, "/camera/camera_info", 10)
        self._bridge = CvBridge()

        # ── 打开相机（失败即退出，仅设备模式）──
        # 注意 Pipeline() 构造即枚举设备，无设备时同样抛异常，一并捕获
        try:
            self._pipe = Pipeline()
            config_cfg = Config()
            config_cfg.enable_video_stream(
                OBSensorType.COLOR_SENSOR, self._width, self._height, self._fps,
                OBFormat.RGB)
            config_cfg.enable_video_stream(
                OBSensorType.DEPTH_SENSOR, self._width, self._height, self._fps,
                OBFormat.Y16)
            # 软件 D2C 对齐：深度图与 RGB 同分辨率逐像素对齐
            config_cfg.set_align_mode(OBAlignMode.SW_MODE)
            self._pipe.start(config_cfg)
        except Exception as e:
            self.get_logger().error(
                f"未找到 Orbbec 设备或启动失败: {e}\n"
                f"请检查相机连接（USB 3.0）与 SDK 环境，无相机时无法运行")
            raise SystemExit(1)

        self.get_logger().info(
            f"Orbbec 相机已启动: {self._width}x{self._height}@{self._fps}Hz, "
            f"软件 D2C 对齐")

        # ── 相机内参（优先 SDK，回退 YAML）──
        self._fx = self._fallback_fx
        self._fy = self._fallback_fy
        self._cx = self._fallback_cx
        self._cy = self._fallback_cy
        try:
            cam_param = self._pipe.get_camera_param()
            intr = cam_param.rgb_intrinsic
            if intr is not None and intr.fx > 0:
                self._fx, self._fy = float(intr.fx), float(intr.fy)
                self._cx, self._cy = float(intr.cx), float(intr.cy)
                self._width, self._height = int(intr.width), int(intr.height)
        except Exception as e:
            self.get_logger().warn(f"读取相机内参失败，使用 YAML 回退值: {e}")

        self.get_logger().info(
            f"彩色内参 fx={self._fx:.2f} fy={self._fy:.2f} "
            f"cx={self._cx:.2f} cy={self._cy:.2f}")
        self._publish_camera_info()

        # ── 采集线程 → 帧队列（最新帧覆盖）──
        self._frame_queue: queue.Queue = queue.Queue(maxsize=2)
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._capture_loop, daemon=True)
        self._thread.start()

        # ── ROS 定时器发布（仅取最新帧，不阻塞）──
        self._timer = self.create_timer(0.01, self._publish_frames)
        self._fps_win: tuple[float, int] = (0.0, 0)  # 调试用

    # ── 采集线程 ──────────────────────────────────────────

    def _capture_loop(self):
        """SDK 帧循环：wait_for_frames → 拷贝数据入队（帧对象在线程内释放）。"""
        while not self._stop.is_set():
            try:
                frames = self._pipe.wait_for_frames(100)
            except Exception:
                continue
            if frames is None:
                continue

            color = frames.get_color_frame()
            depth = frames.get_depth_frame()
            if color is None or depth is None:
                continue

            # SDK RGB888 → 转 BGR 后发布（bgr8 编码），显示/下游颜色才正确
            rgb = np.frombuffer(color.get_data(), dtype=np.uint8)
            h, w = color.get_height(), color.get_width()
            rgb = rgb.reshape(h, w, 3)[:, :, ::-1]
            depth_data = np.frombuffer(depth.get_data(), dtype=np.uint16)
            depth_mm = depth_data.reshape(
                depth.get_height(), depth.get_width()).astype(np.float32)
            scale = depth.get_depth_scale()
            if scale > 0:
                depth_mm *= scale

            try:
                self._frame_queue.put_nowait((rgb.copy(), depth_mm.copy()))
            except queue.Full:
                try:
                    self._frame_queue.get_nowait()
                except queue.Empty:
                    pass
                try:
                    self._frame_queue.put_nowait((rgb.copy(), depth_mm.copy()))
                except queue.Full:
                    pass

    # ── 发布 ─────────────────────────────────────────────

    def _publish_camera_info(self):
        msg = CameraInfo()
        msg.header.frame_id = "camera_color_optical_frame"
        msg.width, msg.height = self._width, self._height
        msg.distortion_model = "plumb_bob"
        msg.k = [self._fx, 0.0, self._cx,
                 0.0, self._fy, self._cy,
                 0.0, 0.0, 1.0]
        msg.p = [self._fx, 0.0, self._cx, 0.0,
                 0.0, self._fy, self._cy, 0.0,
                 0.0, 0.0, 1.0, 0.0]
        self._pub_info.publish(msg)

    def _publish_frames(self):
        try:
            rgb, depth_mm = self._frame_queue.get_nowait()
        except queue.Empty:
            return

        stamp = self.get_clock().now().to_msg()

        rgb_msg = self._bridge.cv2_to_imgmsg(rgb, encoding="bgr8")
        rgb_msg.header.stamp = stamp
        rgb_msg.header.frame_id = "camera_color_optical_frame"
        self._pub_rgb.publish(rgb_msg)

        depth_msg = self._bridge.cv2_to_imgmsg(
            depth_mm.astype(np.uint16), encoding="16UC1")
        depth_msg.header.stamp = stamp
        depth_msg.header.frame_id = "camera_color_optical_frame"
        self._pub_depth.publish(depth_msg)

        # 可视化窗口（RGB + 深度伪彩并排），无 GUI 环境时降级不退出
        if self._display:
            try:
                view = np.hstack([rgb, _depth_colormap(depth_mm)])
                cv2.imshow("Orbbec RGB | Depth", view)
                cv2.waitKey(1)
            except cv2.error as e:
                self._display = False
                self.get_logger().warn(f"可视化窗口不可用，已关闭: {e}")

    # ── 退出 ─────────────────────────────────────────────

    def destroy_node(self):
        self._stop.set()
        self._thread.join(timeout=1.0)
        try:
            self._pipe.stop()
        except Exception:
            pass
        if self._display:
            try:
                cv2.destroyAllWindows()
            except cv2.error:
                pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = OrbbecNode()
    try:
        rclpy.spin(node)
    except SystemExit:
        pass
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
