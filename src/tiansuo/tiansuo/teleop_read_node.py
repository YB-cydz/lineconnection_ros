#!/usr/bin/env python3
"""
天梭2Pro 同构臂 Dynamixel 舵机直读/控制节点
==========================================
绕过 xtele 包，直接通过串口 (Dynamixel Protocol 2.0) 读写舵机:

* 读侧: 后台读线程持续轮询所有关节 (逐 ID Read 0x02)，原始 LSB → 角度
        (弧度)，减去 yaml 零位偏移 (joint_offsets) 并应用方向 (joint_signs)，
        记录每个关节最近两次采样 (时刻, 角度)；发布定时器按 publish_rate
        从最新采样向未来线性平滑 (把已确认的单周期位移在一个采样周期内
        播完)，输出连续轨迹无采样台阶，采样中断时饱和在最后一周期位移
        不超前发散 (interpolate: false 则直通最新采样)。以 TiansuoTeleop
        发布到 /master_device/state——与 zmq_node 输出格式一致，下游
        teleop_node / teleop_simple_node 等可直接复用；手/按钮/滚轮/摇杆/
        扳机等主端设备值置 0 (该直读路径没有这些输入)。
* 控侧: 订阅 /teleop/ctrl，每个 id 对应目标角度与使能标志:
        enable=true  → 目标角度加零位偏移、应用方向、限幅 (joint_limits)
                       后写 goal_position 并使能扭矩;
        enable=false → 失能扭矩 (可外力自由转动)。
        指令仅缓存，由控制定时器按最新值周期重发 (幂等, 抗丢包)。

配置从 ``tiansuo/config/xlinker_bimanual.yaml`` 读取 (字段名与 xlinker 一致):
    左臂 joint_ids=[0..6], 右臂 [10..16], 腰部 [25];
    角度限制 joint_limits 单位为度, 零位偏移 joint_offsets 为弧度。

话题:
    发布: /master_device/state (TiansuoTeleop) — 臂/腰角度 (rad) + 零值设备输入
    订阅: /teleop/ctrl   (TeleopCtrl)   — 目标角度 (rad) + 使能标志

用法:
    ros2 run tiansuo teleop_read_node
"""

import math
import os
import threading
import time

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from rclpy.node import Node

from msgs.msg import TeleopCtrl, TiansuoTeleop

from tiansuo.dynamixel_bus import DxlBus, POS_RES_DEG

# 每 LSB 对应弧度 = 360/4096 * π/180 = π/2048
POS_RES_RAD = POS_RES_DEG * math.pi / 180.0
RAD2DEG = 180.0 / math.pi
DEG2RAD = math.pi / 180.0


def _load_config() -> dict:
    """从 tiansuo share 目录加载 xlinker_bimanual.yaml。"""
    share = get_package_share_directory("tiansuo")
    path = os.path.join(share, "config", "xlinker_bimanual.yaml")
    with open(path, "r") as f:
        return yaml.safe_load(f)


def raw_to_angle(raw: int, offset_rad: float, sign: float) -> float:
    """舵机原始 LSB → 关节角度 (rad, 零位坐标系)。

    (raw 度 - 零位偏移度) * 方向 → 弧度
    """
    return (raw * POS_RES_DEG - offset_rad * RAD2DEG) * sign * DEG2RAD


def angle_to_raw(angle: float, offset_rad: float, sign: float) -> int:
    """关节角度 (rad, 零位坐标系) → 舵机目标 LSB (round)。"""
    return round((angle / sign * RAD2DEG + offset_rad * RAD2DEG)
                 / POS_RES_DEG)


def parse_groups(config: dict) -> tuple[dict, list, dict]:
    """解析 xlinker.bimanual 分组为统一关节表。

    返回 (joints, 各 id 列表, 分组 id 表):
        joints:  {id: {"offset_rad": float, "sign": 1|-1, "limit": (lo, hi) 弧度}}
        group_ids: {分组名: [id...]} (left / right / waist, 按配置顺序)
    所有分组的 port 必须一致 (同一根总线)。
    """
    groups = config["xlinker"]["bimanual"]
    joints: dict[int, dict] = {}
    group_ids: dict[str, list] = {}
    ports = set()
    for name, g in groups.items():
        ids = [int(i) for i in g.get("joint_ids", [])]
        n = len(ids)
        offsets = [float(v) for v in g.get("joint_offsets", [0.0] * n)]
        signs = [float(v) for v in g.get("joint_signs", [1.0] * n)]
        # joint_limits: 多关节为二维 [[min,max],...], 单关节组可写一维 [min,max]
        limits_raw = g.get("joint_limits")
        if limits_raw and not isinstance(limits_raw[0], (list, tuple)):
            limits_raw = [limits_raw]
        limits = [(float(lo) * DEG2RAD, float(hi) * DEG2RAD)
                  for lo, hi in (limits_raw or [])]
        for field, values in (("joint_offsets", offsets),
                              ("joint_signs", signs),
                              ("joint_limits", limits)):
            if len(values) != n:
                raise ValueError(
                    f"分组 [{name}] 的 {field} 数量 {len(values)} 与 joint_ids 数量 {n} 不一致")
        ports.add(g.get("port"))
        for i, off, sign, lim in zip(ids, offsets, signs, limits):
            if sign not in (1.0, -1.0):
                raise ValueError(f"分组 [{name}] joint_signs 只支持 1/-1, 得到 {sign}")
            joints[i] = {"offset_rad": off, "sign": sign, "limit": lim}
        group_ids[name] = ids
    if len(ports) > 1:
        raise ValueError(f"所有分组的 port 必须一致 (同一总线), 得到 {sorted(ports)}")
    return joints, sorted(joints.keys()), group_ids


class TeleopReadNode(Node):
    """Dynamixel 舵机轮询直读 / 限幅控制节点。"""

    def __init__(self):
        super().__init__("teleop_read_node")

        # ── 配置 ──
        config = _load_config()
        self._joints, self._all_ids, self._group_ids = parse_groups(config)
        node_cfg = config.get("teleop_read_node", {})
        baudrate = int(node_cfg.get("baudrate", 2_000_000))
        pub_rate = float(node_cfg.get("publish_rate", 100.0))
        ctrl_rate = float(node_cfg.get("ctrl_rate", 50.0))
        self._interpolate = bool(node_cfg.get("interpolate", True))
        port = next(g["port"] for g in
                    config["xlinker"]["bimanual"].values())

        # ── 串口总线 (逐 ID Read/Write, 该固件不支持组操作) ──
        try:
            self._bus = DxlBus(port, baudrate, ids=self._all_ids,
                               timeout=0.02, verbose=False)
        except Exception as e:
            raise RuntimeError(
                f"打开串口失败: {port} ({e})\n"
                f"检查舵机串口是否连接 (ls /dev/serial/by-id/) 且权限正确") from e
        self.get_logger().info(
            f"DxlBus 已打开: {port} @ {baudrate} baud, "
            f"{len(self._all_ids)} 个舵机 (IDs={self._all_ids})")
        if self._bus.latency_timer:
            old, new = self._bus.latency_timer
            self.get_logger().info(
                f"FTDI latency_timer {old}ms → {new}ms "
                f"(采样轮耗时减 ~{15 * (old - new)}ms)")

        # ── 最新控制指令缓存 ──
        self._latest_ctrl: TeleopCtrl | None = None

        # ── 控制去重: torque_enable 只在状态变化时写; 目标变化 <1 LSB 不重发 ──
        self._torque_state: dict[int, bool] = {}
        self._last_lsb: dict[int, int] = {}

        # ── 读侧采样缓冲: id → [(t0, v0), (t1, v1)] (最近两次真实采样) ──
        #    后台读线程写, 发布定时器读, 用锁保护
        self._lock = threading.Lock()
        self._samples: dict[int, list[tuple[float, float]]] = {
            i: [] for i in self._all_ids}
        self._last: dict[int, float] = {i: 0.0 for i in self._all_ids}
        self._stop_read = threading.Event()

        # ── 发布 / 订阅 ──
        self._pub_state = self.create_publisher(
            TiansuoTeleop, "/master_device/state", 10)
        self._sub_ctrl = self.create_subscription(
            TeleopCtrl, "/teleop/ctrl", self._on_ctrl, 10)

        # ── 定时器: 发布定时器只插值发布, 不阻塞串口 ──
        self._pub_timer = self.create_timer(
            1.0 / pub_rate, self._publish_state)
        self._ctrl_timer = self.create_timer(
            1.0 / ctrl_rate, self._apply_ctrl)

        # ── 后台读线程 (持续轮询舵机, 物理上限) ──
        self._read_thread = threading.Thread(
            target=self._read_loop, name="teleop_read", daemon=True)
        self._read_thread.start()

        # ── 错误节流 ──
        self._last_warn_ts = 0.0
        self._warn_interval = 5.0

        self.get_logger().info(
            f"teleop_read_node 已就绪 | /master_device/state @ {pub_rate} Hz"
            f"{' (插值)' if self._interpolate else ''} | "
            f"/teleop/ctrl @ {ctrl_rate} Hz")

    # ── 订阅回调 ──

    def _on_ctrl(self, msg: TeleopCtrl) -> None:
        """缓存最新控制指令 (不阻塞, 由控制定时器下发)。"""
        self._latest_ctrl = msg

    # ── 读侧: 后台读线程 + 插值发布 ──

    def _read_loop(self) -> None:
        """后台逐 ID 轮询, 每个关节记录真实采样时刻 (时刻, 角度)。

        逐 ID 串行读一轮约 15-25ms (2Mbps), 单关节读失败该关节采样不更新,
        发布定时器从最新采样向未来平滑插值、采样中断时饱和不发散。
        """
        while not self._stop_read.is_set():
            for i in self._all_ids:
                ts = time.monotonic()
                try:
                    v = self._bus.read_register(i, "present_position")
                except Exception as e:  # 串口异常: 该关节跳过, 不崩溃
                    self._warn(f"读关节 {i} 失败: {e}")
                    continue
                if v is None:
                    continue  # 无响应: 保持上次采样
                info = self._joints[i]
                ang = raw_to_angle(v, info["offset_rad"], info["sign"])
                with self._lock:
                    buf = self._samples[i]
                    buf.append((ts, ang))
                    if len(buf) > 2:
                        buf.pop(0)

    @staticmethod
    def _interp(now: float, buf: list[tuple[float, float]]) -> float:
        """最新采样向未来线性平滑: 把已确认的单周期位移 dv 在 [t1, t1+周期]
        内线性播完, 到达下一采样时刻恰好等于新采样值, 无缝衔接无阶跃。

        实时系统中发布时刻恒晚于最新采样时刻, 只能从最新采样向未来平滑
        (过去的"区间内插值"永不触发, 输出会保持原始采样阶跃):
        - 主端静止 (dv≈0): 输出恒为最新值, 无抖动
        - 新采样到达: 输出连续 (v2 ≈ v1+dv), 速度突变时衔接误差
          约等于一个周期内的加速度×周期, 通常可忽略
        - 采样中断 (now 超出一个周期): 饱和在 v1+dv, 不超前发散
        """
        if not buf:
            return 0.0
        if len(buf) == 1:
            return buf[-1][1]
        (t0, v0), (t1, v1) = buf[0], buf[1]
        if t1 <= t0:
            return v1
        if now <= t1:
            return v1
        dv = v1 - v0
        period = t1 - t0
        r = (now - t1) / period
        if r >= 1.0:
            return v1 + dv  # 饱和一个周期位移, 不超前发散
        return v1 + dv * r

    def _publish_state(self) -> None:
        now = time.monotonic()
        with self._lock:
            for i in self._all_ids:
                buf = self._samples[i]
                if self._interpolate:
                    self._last[i] = self._interp(now, buf)
                else:
                    self._last[i] = buf[-1][1] if buf else 0.0
        self._pub_state.publish(self._build_state_msg())

    def _build_state_msg(self) -> TiansuoTeleop:
        """构建 TiansuoTeleop: 臂/腰为真实角度, 其余主端输入置 0。"""
        msg = TiansuoTeleop()
        msg.left_arm = [self._last[i] for i in self._group_ids.get("left", [])]
        msg.right_arm = [self._last[i] for i in self._group_ids.get("right", [])]
        waist_ids = self._group_ids.get("waist", [])
        msg.waist = self._last[waist_ids[0]] if waist_ids else 0.0
        # 直读路径没有手/按钮/滚轮/摇杆/扳机输入, 全部置 0
        msg.left_hand = 0.0
        msg.right_hand = 0.0
        msg.left_button = [False] * 5
        msg.right_button = [False] * 5
        msg.left_scroll = 0
        msg.right_scroll = 0
        msg.left_joystick = [0.0, 0.0]
        msg.right_joystick = [0.0, 0.0]
        msg.left_trigger = 0.0
        msg.right_trigger = 0.0
        return msg

    # ── 控侧: 周期下发 ──

    def _apply_ctrl(self) -> None:
        latest = self._latest_ctrl
        if latest is None:
            return
        wrote = False  # 本轮是否有写事务 (决定是否 drain)
        try:
            for dxl_id, angle, enable in zip(latest.ids, latest.angles,
                                             latest.enable):
                i = int(dxl_id)
                info = self._joints.get(i)
                if info is None:
                    continue  # 未知 id 忽略
                if enable:
                    # 限幅 → 加零位/方向 → LSB → 写目标位置 → 使能
                    lo, hi = info["limit"]
                    a = min(max(float(angle), lo), hi)
                    lsb = angle_to_raw(a, info["offset_rad"], info["sign"])
                    if self._torque_state.get(i) is not True:
                        self._bus.write_register(i, "torque_enable", 1,
                                                 signed=False)
                        self._torque_state[i] = True
                        wrote = True
                    last = self._last_lsb.get(i)
                    if last is None or abs(lsb - last) >= 1:
                        self._bus.write_register(i, "goal_position", lsb)
                        self._last_lsb[i] = lsb
                        wrote = True
                else:
                    if self._torque_state.get(i) is not False:
                        self._bus.write_register(i, "torque_enable", 0,
                                                 signed=False)
                        self._torque_state[i] = False
                        wrote = True
        except Exception as e:
            self._warn(f"控制下发失败: {e}")
        finally:
            if wrote:
                # 消费 Write 残留的状态响应, 防污染读线程的下一次 Read 事务
                self._bus.drain()

    # ── 工具 ──

    def _warn(self, message: str) -> None:
        """节流告警: 每 _warn_interval 秒最多打一条, 避免刷屏。"""
        now = time.monotonic()
        if now - self._last_warn_ts >= self._warn_interval:
            self._last_warn_ts = now
            self.get_logger().warn(message)

    def destroy_node(self) -> None:
        self._stop_read.set()
        if self._read_thread.is_alive():
            self._read_thread.join(timeout=0.5)
        self._bus.close()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = TeleopReadNode()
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
