#!/usr/bin/env python3
"""
capture_node.py
实时显示 RGB 话题图像，按空格键截图保存到 datasets/ 目录。

参数:
  --topic      订阅的 RGB 话题名 (默认 /camera/color/image_raw)
  --save-dir   保存目录 (默认 datasets)
  --prefix     文件名前缀 (默认 capture)
"""

import os
import sys
import time

import cv2
import numpy as np

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge


SPACE_KEY = 32
ESC_KEY   = 27
WINDOW_NAME = "RGB Capture [空格=截图  Esc=退出]"


class CaptureNode(Node):
    """订阅 RGB Image 话题，实时显示并按空格截图。"""

    def __init__(self):
        super().__init__("capture_node")

        self.declare_parameter("topic", "/camera/color/image_raw")
        self.declare_parameter("save_dir", "datasets")
        self.declare_parameter("prefix", "capture")

        topic    = self.get_parameter("topic").value
        save_dir = self.get_parameter("save_dir").value
        prefix   = self.get_parameter("prefix").value

        # 创建保存目录
        os.makedirs(save_dir, exist_ok=True)
        self._save_dir = save_dir
        self._prefix   = prefix
        self._count    = 0
        self._latest   = None  # 最新一帧 BGR
        self._bridge   = CvBridge()

        self._sub = self.create_subscription(Image, topic, self._on_frame, 10)
        self.get_logger().info(f"订阅 {topic}  → 保存到 {save_dir}/")
        self.get_logger().info("空格=截图  Esc=退出")

        # 显示定时器（30Hz，保证 UI 响应）
        self._timer = self.create_timer(1.0 / 30.0, self._show_loop)

    def _on_frame(self, msg: Image):
        try:
            self._latest = self._bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        except Exception as e:
            self.get_logger().warn(f"转换失败: {e}")

    def _show_loop(self):
        if self._latest is None:
            return

        cv2.imshow(WINDOW_NAME, self._latest)
        key = cv2.waitKey(1) & 0xFF

        if key == SPACE_KEY:
            self._save()
        elif key == ESC_KEY:
            self.get_logger().info("Esc 按下，退出")
            raise SystemExit

    def _save(self):
        if self._latest is None:
            self.get_logger().warn("尚无图像帧可保存")
            return

        ts = time.strftime("%Y%m%d_%H%M%S")
        fname = f"{self._prefix}_{self._count:04d}_{ts}.jpg"
        path = os.path.join(self._save_dir, fname)
        cv2.imwrite(path, self._latest)
        self._count += 1
        self.get_logger().info(f"已保存: {path}")

    def destroy_node(self):
        cv2.destroyWindow(WINDOW_NAME)
        super().destroy_node()


def main():
    rclpy.init()
    node = CaptureNode()
    try:
        rclpy.spin(node)
    except SystemExit:
        pass
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        cv2.destroyAllWindows()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
