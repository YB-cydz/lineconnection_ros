#!/usr/bin/env python3
"""
虚拟摄像头模块（由 SimNode 持有的普通类，不再是独立 ROS 2 节点）
===============================================================
封装 DepthRenderer 和 ROS 2 话题发布。

发布的话题:
    /camera/rgb          (sensor_msgs/Image)  — RGB 彩色图像
    /camera/depth        (sensor_msgs/Image)  — 32FC1 深度图 (米)
    /camera/camera_info  (sensor_msgs/CameraInfo) — 内参 (latched)

参数 (通过 SimNode 声明):
    publish_rate  - 发布频率 Hz (默认: 30)
    frame_id      - 图像 frame_id (默认: "head_rgbd")
    display       - 是否弹出 OpenCV 窗口显示画面 (默认: true)
"""

import mujoco
import numpy as np
from sensor_msgs.msg import Image, CameraInfo
from std_msgs.msg import Header


# ============================================================
# 深度渲染器
# ============================================================
class DepthRenderer:
    """MuJoCo 离屏 RGB-D 渲染器

    封装 mujoco.Renderer，提供单帧 RGB + 深度捕获。
    """

    def __init__(self, model, camera_name="head_rgbd",
                 width=640, height=480,
                 depth_near=0.2, depth_far=3.0):
        self.camera_name = camera_name
        self.width = width
        self.height = height
        self.depth_near = depth_near
        self.depth_far = depth_far
        self.renderer = mujoco.Renderer(model, height, width)

    def capture(self, data):
        """渲染一帧 RGB + 深度图

        Returns:
            (rgb, depth): rgb (H,W,3) uint8, depth (H,W) float32
        """
        self.renderer.update_scene(data, camera=self.camera_name)
        rgb = self.renderer.render().copy()

        # Depth
        self.renderer.enable_depth_rendering()
        self.renderer.update_scene(data, camera=self.camera_name)
        d = self.renderer.render().copy()
        self.renderer.disable_depth_rendering()

        if d.ndim == 3:
            d = d.squeeze(-1)
        depth = np.clip(d, self.depth_near, self.depth_far)
        return rgb, depth


def depth_to_colormap(depth, near=0.2, far=3.0, colormap=None):
    """将深度图映射为伪彩色 BGR 图像"""
    import cv2
    if colormap is None:
        colormap = cv2.COLORMAP_JET
    d_norm = np.clip((depth - near) / (far - near), 0, 1)
    d_uint8 = (d_norm * 255).astype(np.uint8)
    return cv2.applyColorMap(d_uint8, colormap)


# ============================================================
# cv_bridge 兼容层 (NumPy 2.x 回退)
# ============================================================
_CvBridge = None
try:
    from cv_bridge import CvBridge as _CvBridge
    # 烟雾测试: NumPy 2.x 下 cv_bridge import 可能成功但运行时 crash
    import cv2
    bridge = _CvBridge()
    img = np.zeros((4, 4, 3), dtype=np.uint8)
    bridge.cv2_to_imgmsg(img, encoding="rgb8")
except Exception:
    _CvBridge = None


def _numpy_to_image(array: np.ndarray, encoding: str,
                    frame_id: str = "", stamp=None) -> Image:
    """纯 NumPy → sensor_msgs/Image 转换 (不依赖 cv_bridge)"""
    msg = Image()
    msg.header = Header(frame_id=frame_id, stamp=stamp)
    if array.ndim == 2:
        msg.height, msg.width = array.shape
    elif array.ndim == 3:
        msg.height, msg.width, _ = array.shape
    else:
        raise ValueError(f"不支持的数组维度: {array.ndim}")
    msg.encoding = encoding
    msg.step = (array.dtype.itemsize * array.shape[-1]
                if array.ndim == 3 else array.dtype.itemsize * array.shape[1])
    msg.data = array.tobytes()
    msg.is_bigendian = (array.dtype.byteorder == '>')
    return msg


# ============================================================
# CameraPublisher
# ============================================================
class CameraPublisher:
    """RGB-D 摄像头发布器（普通类，由 SimNode 持有）

    定时从共享 MuJoCo data 渲染 RGB + 深度图像并发布。
    """

    def __init__(self, model, data, renderer: DepthRenderer, node):
        """
        Args:
            model:    MuJoCo MjModel
            data:     MuJoCo MjData
            renderer: DepthRenderer 实例
            node:     rclpy.node.Node — 用于创建 publisher / timer / 参数
        """
        self._model    = model
        self._data     = data
        self._renderer = renderer
        self._node     = node

        # 参数
        node.declare_parameter("publish_rate", 30)
        node.declare_parameter("frame_id", "head_rgbd")
        node.declare_parameter("display", True)

        publish_rate   = node.get_parameter("publish_rate").value
        self._frame_id = node.get_parameter("frame_id").value
        self._display  = node.get_parameter("display").value

        # 转换器
        self._bridge = _CvBridge() if _CvBridge is not None else None
        bridge_mode  = "cv_bridge" if self._bridge else "numpy (fallback)"

        # 发布者
        self._pub_rgb   = node.create_publisher(Image, "/camera/rgb", 10)
        self._pub_depth = node.create_publisher(Image, "/camera/depth", 10)
        self._pub_info  = node.create_publisher(CameraInfo, "/camera/camera_info", 10)

        # 定时器
        period = 1.0 / publish_rate
        self._timer = node.create_timer(period, self._publish_frame)
        self._frame_seq = 0

        node.get_logger().info(
            f"摄像头发布器已就绪 | {publish_rate} Hz | "
            f"RGB: /camera/rgb | Depth: /camera/depth | "
            f"转换: {bridge_mode}"
        )

    def _build_camera_info(self) -> CameraInfo:
        """从 MuJoCo 模型构建 CameraInfo"""
        cam_id = mujoco.mj_name2id(
            self._model, mujoco.mjtObj.mjOBJ_CAMERA, self._renderer.camera_name,
        )
        if cam_id < 0:
            self._node.get_logger().warn(f"找不到相机 '{self._renderer.camera_name}'")
            return CameraInfo()

        w, h = self._renderer.width, self._renderer.height
        fovy = self._model.cam_fovy[cam_id]
        fy = (h / 2.0) / np.tan(np.deg2rad(fovy / 2.0))
        fx = fy

        msg = CameraInfo()
        msg.header.frame_id = self._frame_id
        msg.height = h
        msg.width  = w
        msg.k[0] = fx
        msg.k[2] = w / 2.0
        msg.k[4] = fy
        msg.k[5] = h / 2.0
        msg.k[8] = 1.0
        msg.p[0] = fx
        msg.p[2] = w / 2.0
        msg.p[5] = fy
        msg.p[6] = h / 2.0
        msg.p[10] = 1.0
        msg.distortion_model = "plumb_bob"
        return msg

    def _publish_frame(self):
        """定时回调: 渲染并发布"""
        rgb, depth = self._renderer.capture(self._data)

        if rgb is None or depth is None:
            return

        now = self._node.get_clock().now().to_msg()

        # RGB → Image
        if self._bridge:
            rgb_msg = self._bridge.cv2_to_imgmsg(rgb, encoding="rgb8")
            rgb_msg.header.stamp    = now
            rgb_msg.header.frame_id = self._frame_id
        else:
            rgb_msg = _numpy_to_image(rgb, "rgb8", frame_id=self._frame_id, stamp=now)

        # Depth → Image (32FC1, 单位: 米)
        if self._bridge:
            depth_msg = self._bridge.cv2_to_imgmsg(depth, encoding="32FC1")
            depth_msg.header.stamp    = now
            depth_msg.header.frame_id = self._frame_id
        else:
            depth_msg = _numpy_to_image(depth, "32FC1", frame_id=self._frame_id, stamp=now)

        # CameraInfo (首帧发布)
        if self._frame_seq == 0:
            info_msg = self._build_camera_info()
            info_msg.header.stamp = now
            self._pub_info.publish(info_msg)

        self._pub_rgb.publish(rgb_msg)
        self._pub_depth.publish(depth_msg)
        self._frame_seq += 1

        # OpenCV 显示
        if self._display:
            import cv2
            depth_color = depth_to_colormap(depth, self._renderer.depth_near,
                                            self._renderer.depth_far)
            cv2.imshow("Camera RGB", cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR))
            cv2.imshow("Camera Depth", depth_color)
            cv2.waitKey(1)
