#!/usr/bin/env python3
"""
ZMQ 遥操作数据接收节点
=======================
通过 ZMQ SUB socket 接收主端设备发送的多帧数据包，
解析全部字段后发布为 ``TiansuoTeleop`` 消息。

ZMQ 协议（JSON/msgpack，multipart → 取第一个 dict）::

    arm.position.left    → list[float64, 7]  (rad)
    arm.position.right   → list[float64, 7]  (rad)
    hand.position.left   → float64           (0~1)
    hand.position.right  → float64           (0~1)
    waist.position       → float64           (rad)
    button.left          → list[bool, 5]
    button.right         → list[bool, 5]
    scroll.left          → uint32
    scroll.right         → uint32
    joystick.left        → list[float64, 2]  (-1~1)
    joystick.right       → list[float64, 2]  (-1~1)
    trigger.left         → float64           (0~1)
    trigger.right        → float64           (0~1)

线程模型：
    ZMQ 接收线程 (daemon) — 只负责 recv + 解析，写入 self._latest
    ROS 定时器回调          — 读取 self._latest 并发布 TiansuoTeleop

话题:
    发布:
        /master_device/state  (TiansuoTeleop) — 主端设备完整状态

参数:
    zmq_endpoint  (str)   — ZMQ SUB 连接地址，默认 tcp://192.168.41.100:5001
    publish_rate  (float) — 发布频率 (Hz)，默认 50.0
"""

import json
import math
import threading
from typing import Any

import rclpy
from rclpy.node import Node

from msgs.msg import TiansuoTeleop


# ── 校验工具函数 ──────────────────────────────────────────────


def _finite_float_list(value: Any, expected_length: int) -> list[float] | None:
    """校验长度为 expected_length 且全为有限浮点数的列表。"""
    if not isinstance(value, list) or len(value) != expected_length:
        return None
    try:
        converted = [float(item) for item in value]
    except (TypeError, ValueError):
        return None
    return converted if all(math.isfinite(item) for item in converted) else None


def _finite_float(value: Any) -> float | None:
    """校验一个有限浮点数。"""
    try:
        v = float(value)
    except (TypeError, ValueError):
        return None
    return v if math.isfinite(v) else None


def _finite_bool_list(value: Any, expected_length: int) -> list[bool] | None:
    """校验长度为 expected_length 的布尔列表。"""
    if not isinstance(value, list) or len(value) != expected_length:
        return None
    try:
        return [bool(item) for item in value]
    except (TypeError, ValueError):
        return None


def _finite_uint(value: Any) -> int | None:
    """校验非负整数。"""
    try:
        v = int(value)
    except (TypeError, ValueError):
        return None
    return v if v >= 0 else None


def _nested_get(value: Any, *path: str) -> Any:
    """按路径访问嵌套 dict，任意一层不存在返回 None。"""
    for key in path:
        if not isinstance(value, dict) or key not in value:
            return None
        value = value[key]
    return value


# ── 默认值（字段缺失时使用）─────────────────────────────────────

_DEFAULT_ARMS: list[float] = [0.0] * 7
_DEFAULT_HANDS: float = 0.0
_DEFAULT_WAIST: float = 0.0
_DEFAULT_BUTTONS: list[bool] = [False] * 5
_DEFAULT_SCROLL: int = 0
_DEFAULT_JOYSTICKS: list[float] = [0.0] * 2
_DEFAULT_TRIGGER: float = 0.0


# ═══════════════════════════════════════════════════════════════
# ZMQReceiver 节点
# ═══════════════════════════════════════════════════════════════


class ZMQReceiver(Node):
    """ZMQ → ROS 2 遥操作数据接收节点。

    只负责接收和发布 TiansuoTeleop，不感知仿真控制话题。
    """

    def __init__(self):
        super().__init__("zmq_receiver")

        # 参数
        self.declare_parameter("zmq_endpoint", "tcp://192.168.41.100:5001")
        self.declare_parameter("publish_rate", 50.0)

        endpoint = self.get_parameter("zmq_endpoint").value
        self._endpoint = endpoint
        self._publish_rate = self.get_parameter("publish_rate").value

        # 最新数据缓存（ZMQ 线程写入，ROS 回调读取）
        # 单线程执行器下无并发竞争，无需加锁
        self._latest: dict[str, Any] | None = None

        # ── 发布器 ──
        self._pub = self.create_publisher(TiansuoTeleop, "/master_device/state", 10)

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
            f"ZMQ 遥操作接收已就绪 | endpoint={self._endpoint} "
            f"rate={self._publish_rate} Hz → /master_device/state"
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
        """解码多帧数据并提取全部遥操作字段。"""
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

        # ── 提取各字段，缺失使用默认值 ──
        left_arm = (_finite_float_list(
            _nested_get(payload, "arm", "position", "left"), 7)
            or _DEFAULT_ARMS)
        right_arm = (_finite_float_list(
            _nested_get(payload, "arm", "position", "right"), 7)
            or _DEFAULT_ARMS)

        left_hand = _finite_float(
            _nested_get(payload, "hand", "position", "left"))
        if left_hand is None:
            left_hand = _DEFAULT_HANDS
        right_hand = _finite_float(
            _nested_get(payload, "hand", "position", "right"))
        if right_hand is None:
            right_hand = _DEFAULT_HANDS

        waist = _finite_float(_nested_get(payload, "waist", "position"))
        if waist is None:
            waist = _DEFAULT_WAIST

        left_button = (_finite_bool_list(
            _nested_get(payload, "button", "left"), 5)
            or _DEFAULT_BUTTONS)
        right_button = (_finite_bool_list(
            _nested_get(payload, "button", "right"), 5)
            or _DEFAULT_BUTTONS)

        left_scroll = _finite_uint(_nested_get(payload, "scroll", "left"))
        if left_scroll is None:
            left_scroll = _DEFAULT_SCROLL
        right_scroll = _finite_uint(_nested_get(payload, "scroll", "right"))
        if right_scroll is None:
            right_scroll = _DEFAULT_SCROLL

        left_joystick = (_finite_float_list(
            _nested_get(payload, "joystick", "left"), 2)
            or _DEFAULT_JOYSTICKS)
        right_joystick = (_finite_float_list(
            _nested_get(payload, "joystick", "right"), 2)
            or _DEFAULT_JOYSTICKS)

        left_trigger = _finite_float(
            _nested_get(payload, "trigger", "left"))
        if left_trigger is None:
            left_trigger = _DEFAULT_TRIGGER
        right_trigger = _finite_float(
            _nested_get(payload, "trigger", "right"))
        if right_trigger is None:
            right_trigger = _DEFAULT_TRIGGER

        # 写入共享缓存
        self._latest = {
            "left_arm": left_arm,
            "right_arm": right_arm,
            "left_hand": left_hand,
            "right_hand": right_hand,
            "waist": waist,
            "left_button": left_button,
            "right_button": right_button,
            "left_scroll": left_scroll,
            "right_scroll": right_scroll,
            "left_joystick": left_joystick,
            "right_joystick": right_joystick,
            "left_trigger": left_trigger,
            "right_trigger": right_trigger,
        }

    # ── 定时发布（ROS 回调线程）───────────────────────────────

    def _publish(self) -> None:
        latest = self._latest
        if latest is None:
            return

        msg = TiansuoTeleop()
        msg.left_arm = latest["left_arm"]
        msg.right_arm = latest["right_arm"]
        msg.left_hand = latest["left_hand"]
        msg.right_hand = latest["right_hand"]
        msg.waist = latest["waist"]
        msg.left_button = latest["left_button"]
        msg.right_button = latest["right_button"]
        msg.left_scroll = latest["left_scroll"]
        msg.right_scroll = latest["right_scroll"]
        msg.left_joystick = latest["left_joystick"]
        msg.right_joystick = latest["right_joystick"]
        msg.left_trigger = latest["left_trigger"]
        msg.right_trigger = latest["right_trigger"]
        self._pub.publish(msg)

    # ── 清理 ──

    def destroy_node(self) -> None:
        self._stop_event.set()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = ZMQReceiver()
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
