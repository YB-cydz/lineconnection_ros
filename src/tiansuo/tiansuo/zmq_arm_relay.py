#!/usr/bin/env python3
"""
同构臂 ZMQ 数据中继节点
======================
通过 ZMQ SUB socket 接收主端同构臂发送的多帧数据包，
解析关节角度后发布到仿真控制话题。

ZMQ 协议（JSON/msgpack，multipart → 取第一个 dict）:
    arm.position.left   → [7 floats]  → /joint_command/left_arm
    arm.position.right  → [7 floats]  → /joint_command/right_arm

线程模型：
    ZMQ 接收线程 (daemon) — 只负责 recv + 解析，写入 self._latest
    ROS 定时器回调          — 读取 self._latest 并发布
"""

import json
import math
import threading
from typing import Any

import rclpy
from rclpy.node import Node

from msgs.msg import ArmJoints


# ── 臂关节字段顺序（与 ArmJoints.msg 定义一一对应）──────────────
ARM_FIELDS = [
    "shoulder_pitch",
    "shoulder_roll",
    "shoulder_yaw",
    "elbow_pitch",
    "elbow_yaw",
    "wrist_pitch",
    "wrist_roll",
]


def _finite_float_list(value: Any, expected_length: int) -> list[float] | None:
    """校验长度为 expected_length 且全为有限浮点数的列表。"""
    if not isinstance(value, list) or len(value) != expected_length:
        return None
    try:
        converted = [float(item) for item in value]
    except (TypeError, ValueError):
        return None
    return converted if all(math.isfinite(item) for item in converted) else None


class ZmqArmRelay(Node):
    """ZMQ → ROS 2 同构臂数据中继节点

    参数:
        zmq_endpoint  (str)  — ZMQ SUB 连接地址，默认 192.168.41.100:7015
        publish_rate  (float) — 发布频率 (Hz)，默认 50.0
    """

    def __init__(self):
        super().__init__("zmq_arm_relay")

        # 参数
        self.declare_parameter("zmq_endpoint", "tcp://192.168.41.100:5001")
        self.declare_parameter("publish_rate", 50.0)

        endpoint = self.get_parameter("zmq_endpoint").value
        self._endpoint = endpoint
        self._publish_rate = self.get_parameter("publish_rate").value

        # 最新数据缓存（ZMQ 线程写入，ROS 回调读取）
        # 单线程执行器下无并发竞争，CPython dict 赋值原子，无需加锁
        self._latest: dict[str, Any] | None = None

        # ── 发布器 ──
        self._pub_left_arm = self.create_publisher(
            ArmJoints, "/joint_command/left_arm", 10)
        self._pub_right_arm = self.create_publisher(
            ArmJoints, "/joint_command/right_arm", 10)

        # ── ZMQ 接收线程 ──
        self._stop_event = threading.Event()
        self._zmq_thread = threading.Thread(
            target=self._zmq_loop,
            name="zmq-receiver",
            daemon=True,
        )
        self._zmq_thread.start()

        # ── 定时发布 ──
        period = 1.0 / self._publish_rate
        self._timer = self.create_timer(period, self._publish)

        self.get_logger().info(
            f"同构臂 ZMQ 中继已就绪 | endpoint={self._endpoint} "
            f"rate={self._publish_rate} Hz"
        )

    # ── ZMQ 接收循环（后台线程）───────────────────────────────

    def _zmq_loop(self) -> None:
        try:
            import zmq

            context = zmq.Context()
            socket = context.socket(zmq.SUB)
            socket.setsockopt(zmq.SUBSCRIBE, b"")
            socket.setsockopt(zmq.RCVHWM, 100_000)
            socket.setsockopt(zmq.RCVTIMEO, 100)
            socket.setsockopt(zmq.LINGER, 0)
            socket.connect(self._endpoint)

            try:
                while not self._stop_event.is_set():
                    try:
                        frames = socket.recv_multipart()
                    except zmq.Again:
                        continue
                    self._process_frames(frames)
            finally:
                socket.close()
                context.term()
        except Exception as exc:
            self.get_logger().error(f"ZMQ 线程异常: {exc}")

    def _process_frames(self, frames: list[bytes]) -> None:
        """解码多帧数据并提取同构臂关节信息。"""
        # 解码：优先 JSON → msgpack
        payload = None
        for frame in frames:
            try:
                decoded = json.loads(frame.decode("utf-8"))
            except (UnicodeDecodeError, json.JSONDecodeError):
                try:
                    import msgpack
                    decoded = msgpack.unpackb(frame, raw=False, strict_map_key=False)
                except Exception:
                    continue
            if isinstance(decoded, dict):
                payload = decoded
                break

        if payload is None:
            return

        # 提取并校验
        left_arm = _finite_float_list(
            _nested_get(payload, "arm", "position", "left"), 7)
        right_arm = _finite_float_list(
            _nested_get(payload, "arm", "position", "right"), 7)

        if left_arm is None or right_arm is None:
            self.get_logger().warn(
                "ZMQ 数据校验失败: 左右臂关节必须为 7 个有限浮点数",
                throttle_duration_sec=5.0,
            )
            return

        # 写入共享缓存
        self._latest = {
            "left_arm": left_arm,
            "right_arm": right_arm,
        }

    # ── 定时发布（ROS 回调线程）───────────────────────────────

    def _publish(self) -> None:
        latest = self._latest
        if latest is None:
            return

        # 发布左臂
        if latest["left_arm"] is not None:
            msg = ArmJoints()
            for i, field in enumerate(ARM_FIELDS):
                setattr(msg, field, latest["left_arm"][i])
            self._pub_left_arm.publish(msg)

        # 发布右臂
        if latest["right_arm"] is not None:
            msg = ArmJoints()
            for i, field in enumerate(ARM_FIELDS):
                setattr(msg, field, latest["right_arm"][i])
            self._pub_right_arm.publish(msg)

    # ── 清理 ──

    def destroy_node(self) -> None:
        self._stop_event.set()
        super().destroy_node()


def _nested_get(value: Any, *path: str) -> Any:
    """按路径访问嵌套 dict，任意一层不存在返回 None。"""
    for key in path:
        if not isinstance(value, dict) or key not in value:
            return None
        value = value[key]
    return value


def main(args=None):
    rclpy.init(args=args)
    node = ZmqArmRelay()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
