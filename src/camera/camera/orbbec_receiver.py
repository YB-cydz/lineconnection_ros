#!/usr/bin/env python3
"""
orbbec_receiver.py
Orbbec RGB-D UDP 接收端 → ROS 2 Image 话题

协议: [8B double timestamp][4B data_len][compressed_data]  (大端)

发布话题:
  /camera/color/image_raw   sensor_msgs/Image (bgr8)
  /camera/depth/image_raw   sensor_msgs/Image (mono8)

参数:
  --rgb-port      RGB UDP 监听端口 (默认 9998)
  --depth-port    Depth UDP 监听端口 (默认 9999)
  --bind-ip       绑定 IP (默认 0.0.0.0)
"""

import cv2
import numpy as np
import socket
import struct
import time
import threading
import queue

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge

# ── 默认参数 ────────────────────────────────────────────
DEFAULT_BIND_IP   = "0.0.0.0"
DEFAULT_RGB_PORT   = 9998
DEFAULT_DEPTH_PORT = 9999
MAX_PACKET_SIZE    = 65536
SOCK_TIMEOUT       = 1.0


# ═══════════════════════════════════════════════════════
# UDP 接收线程
# ═══════════════════════════════════════════════════════

class UDPReceiver:
    """单端口 UDP 接收线程，将解码后的帧放入队列。"""

    def __init__(self, name, bind_ip, port):
        self.name = name
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.sock.settimeout(SOCK_TIMEOUT)
        # 增大接收缓冲区
        try:
            self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 4 * 1024 * 1024)
        except Exception:
            pass
        self.sock.bind((bind_ip, port))
        self.queue = queue.Queue(maxsize=2)
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._lost = 0
        self._recv_cnt = 0

    def start(self):
        self._thread.start()

    def _run(self):
        buf = bytearray()
        t0 = time.time()
        while not self._stop.is_set():
            try:
                data, addr = self.sock.recvfrom(MAX_PACKET_SIZE)
            except socket.timeout:
                continue
            except Exception as e:
                print(f"[{self.name}] recv 异常: {e}")
                continue

            if not data:
                continue

            buf.extend(data)
            # 解析协议: [8B timestamp][4B len][data]
            while len(buf) >= 12:
                ts = struct.unpack(">d", buf[:8])[0]
                payload_len = struct.unpack(">I", buf[8:12])[0]
                total = 12 + payload_len
                if len(buf) < total:
                    break
                payload = bytes(buf[12:total])
                del buf[:total]

                try:
                    self.queue.put_nowait((ts, payload))
                except queue.Full:
                    try:
                        self.queue.get_nowait()
                    except queue.Empty:
                        pass
                    try:
                        self.queue.put_nowait((ts, payload))
                    except queue.Full:
                        pass

                self._recv_cnt += 1
                if time.time() - t0 >= 2.0:
                    fps = self._recv_cnt / (time.time() - t0)
                    print(f"[{self.name}] recv_fps={fps:.1f}  "
                          f"size={payload_len/1024:.1f}KB  lost={self._lost}")
                    t0, self._recv_cnt = time.time(), 0

    def get(self, timeout=0.1):
        """获取一帧 (timestamp, payload)，无数据返回 None。"""
        try:
            return self.queue.get(timeout=timeout)
        except queue.Empty:
            return None

    def stop(self):
        self._stop.set()
        self._thread.join(timeout=1.0)
        self.sock.close()


# ═══════════════════════════════════════════════════════
# ROS 2 节点
# ═══════════════════════════════════════════════════════

class OrbbecReceiverNode(Node):
    """Orbbec RGB-D UDP 接收节点。"""

    def __init__(self):
        super().__init__("orbbec_receiver")

        self.declare_parameter("bind_ip", DEFAULT_BIND_IP)
        self.declare_parameter("rgb_port", DEFAULT_RGB_PORT)
        self.declare_parameter("depth_port", DEFAULT_DEPTH_PORT)

        bind_ip    = self.get_parameter("bind_ip").value
        rgb_port   = self.get_parameter("rgb_port").value
        depth_port = self.get_parameter("depth_port").value

        # ── 发布者 ──────────────────────────────────
        self._rgb_pub   = self.create_publisher(Image, "/camera/color/image_raw", 10)
        self._depth_pub = self.create_publisher(Image, "/camera/depth/image_raw", 10)
        self._bridge = CvBridge()

        # ── UDP 接收 ────────────────────────────────
        self._rgb_recv   = UDPReceiver("RGB",   bind_ip, rgb_port)
        self._depth_recv = UDPReceiver("Depth", bind_ip, depth_port)
        self._rgb_recv.start()
        self._depth_recv.start()

        self.get_logger().info(
            f"监听 RGB:{bind_ip}:{rgb_port}  Depth:{bind_ip}:{depth_port}"
        )
        self.get_logger().info(
            "发布 /camera/color/image_raw (bgr8)  /camera/depth/image_raw (mono8)"
        )

        # ── 定时处理 ─────────────────────────────────
        self._timer = self.create_timer(0.01, self._process)  # 100 Hz
        self._seq = 0

    def _process(self):
        # RGB
        rgb_frame = self._rgb_recv.get(timeout=0.0)
        if rgb_frame is not None:
            ts, payload = rgb_frame
            img = cv2.imdecode(np.frombuffer(payload, dtype=np.uint8),
                               cv2.IMREAD_COLOR)
            if img is not None:
                msg = self._bridge.cv2_to_imgmsg(img, encoding="bgr8")
                msg.header.stamp = self.get_clock().now().to_msg()
                msg.header.frame_id = "camera_color_frame"
                self._rgb_pub.publish(msg)
                self._seq += 1

        # Depth (uint8 scaled JPEG)
        depth_frame = self._depth_recv.get(timeout=0.0)
        if depth_frame is not None:
            ts, payload = depth_frame
            depth = cv2.imdecode(np.frombuffer(payload, dtype=np.uint8),
                                 cv2.IMREAD_GRAYSCALE)
            if depth is not None:
                msg = self._bridge.cv2_to_imgmsg(depth, encoding="mono8")
                msg.header.stamp = self.get_clock().now().to_msg()
                msg.header.frame_id = "camera_depth_frame"
                self._depth_pub.publish(msg)
                self._seq += 1

    def destroy_node(self):
        self._rgb_recv.stop()
        self._depth_recv.stop()
        super().destroy_node()


def main():
    rclpy.init()
    node = OrbbecReceiverNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
