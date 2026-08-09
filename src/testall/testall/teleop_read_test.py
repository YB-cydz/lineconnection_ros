#!/usr/bin/env python3
"""
teleop_read_node 测试工具
=========================
交互式测试天梭2Pro 舵机直读/控制节点:

* 订阅 /master_device/state (TiansuoTeleop) 显示当前关节角度
  (弧度, 零位坐标系; 手/按钮/滚轮等为 0)
* 发布 /teleop/ctrl 控制关节: 使能转动到目标角度 / 失能自由转动

关节分组从 ``tiansuo/config/xlinker_bimanual.yaml`` 读取
(与 teleop_read_node 同一份配置, 保证 id/限幅一致)。

用法:
    ros2 run testall teleop_read_test

命令:
    list                    列出关节 (id, 分组, 限幅)
    show [id]               显示当前角度 (弧度), 可指定单个 id
    set <id> <angle>        使能并转动到目标角度 (弧度)
    off <id>                失能该关节 (可外力自由转动)
    setall <a> <a> ...      一次设置全部关节角度 (按 list 顺序, 15 个)
    offall                  全部失能
    help                    显示帮助
    quit / Ctrl+D           退出
"""

import math
import os
import threading

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from rclpy.node import Node

from msgs.msg import TeleopCtrl, TiansuoTeleop


def _load_config() -> dict:
    """从 tiansuo share 目录加载 xlinker_bimanual.yaml。"""
    share = get_package_share_directory("tiansuo")
    path = os.path.join(share, "config", "xlinker_bimanual.yaml")
    with open(path, "r") as f:
        return yaml.safe_load(f)


def _parse_groups(config: dict):
    """解析分组 → (有序 id 列表, {id: (分组名, 限幅(弧度) | None)})。"""
    groups = config["xlinker"]["bimanual"]
    ids: list[int] = []
    info: dict[int, tuple[str, tuple | None]] = {}
    for name, g in groups.items():
        gids = [int(i) for i in g.get("joint_ids", [])]
        # joint_limits: 多关节为二维, 单关节组可写一维
        limits_raw = g.get("joint_limits")
        if limits_raw and not isinstance(limits_raw[0], (list, tuple)):
            limits_raw = [limits_raw]
        limits = [(float(lo), float(hi)) for lo, hi in (limits_raw or [])]
        for i, lim in zip(gids, limits):
            info[i] = (name, (lim[0] * math.pi / 180.0, lim[1] * math.pi / 180.0))
        ids.extend(gids)
    return ids, info


class TeleopReadTest(Node):
    """交互式 teleop_read_node 测试节点"""

    def __init__(self):
        super().__init__("teleop_read_test")

        config = _load_config()
        self._ids, self._info = _parse_groups(config)

        self._latest: TiansuoTeleop | None = None
        self._lock = threading.Lock()

        self._pub = self.create_publisher(TeleopCtrl, "/teleop/ctrl", 10)
        self.create_subscription(
            TiansuoTeleop, "/master_device/state", self._on_status, 10)

        self.get_logger().info(
            f"teleop_read_test 已就绪 | {len(self._ids)} 个关节 "
            f"(ids={self._ids})")

    def _on_status(self, msg: TiansuoTeleop) -> None:
        with self._lock:
            self._latest = msg

    # ── 控制命令 ──

    def set_joint(self, dxl_id: int, angle: float) -> None:
        """使能并转动单个关节到目标角度 (弧度)。"""
        if dxl_id not in self._info:
            print(f"  未知 id: {dxl_id}, 可选: {self._ids}")
            return
        if not math.isfinite(angle):
            print(f"  角度非法: {angle}")
            return
        self._send_ctrl([dxl_id], [angle], [True])
        print(f"  关节 {dxl_id} 使能 -> {angle:.4f} rad")

    def off_joint(self, dxl_id: int) -> None:
        """失能单个关节 (可外力自由转动)。"""
        if dxl_id not in self._info:
            print(f"  未知 id: {dxl_id}, 可选: {self._ids}")
            return
        self._send_ctrl([dxl_id], [0.0], [False])
        print(f"  关节 {dxl_id} 已失能")

    def set_all(self, angles: list[float]) -> None:
        """一次设置全部关节角度 (按 _ids 顺序)。"""
        if len(angles) != len(self._ids):
            print(f"  需要 {len(self._ids)} 个角度, 给了 {len(angles)} 个 "
                  f"(按 list 顺序: {self._ids})")
            return
        self._send_ctrl(self._ids, angles, [True] * len(self._ids))
        print(f"  已下发全部 {len(self._ids)} 个关节角度: "
              f"{[f'{a:.3f}' for a in angles]}")

    def off_all(self) -> None:
        self._send_ctrl(self._ids, [0.0] * len(self._ids),
                        [False] * len(self._ids))
        print("  全部关节已失能")

    def _send_ctrl(self, ids, angles, enables) -> None:
        msg = TeleopCtrl()
        msg.ids = ids
        msg.angles = angles
        msg.enable = enables
        self._pub.publish(msg)

    # ── 显示命令 ──

    def list_joints(self) -> None:
        for i in self._ids:
            name, lim = self._info[i]
            lim_str = (f"[{lim[0]:.2f}, {lim[1]:.2f}] rad"
                       if lim is not None else "无限制")
            print(f"  id {i:>3}: {name:6s} {lim_str}")

    def show(self, dxl_id: int | None = None) -> None:
        with self._lock:
            latest = self._latest
        if latest is None:
            print("  尚未收到 /master_device/state 数据 (teleop_read_node 未运行?)")
            return
        state = {i: self._angle_of(latest, i) for i in self._ids}
        targets = [dxl_id] if dxl_id is not None else self._ids
        for i in targets:
            if i not in self._info:
                print(f"  未知 id: {i}, 可选: {self._ids}")
                continue
            name, lim = self._info[i]
            if i not in state:
                print(f"  id {i:>3} ({name:6s}): 无数据 (读取失败?)")
                continue
            val = state[i]
            bar = _bar(val, lim) if lim else ""
            print(f"  id {i:>3} ({name:6s}): {val: 8.4f} rad {bar}")

    @staticmethod
    def _angle_of(msg: TiansuoTeleop, dxl_id: int) -> float | None:
        """从 TiansuoTeleop 取指定舵机 id 的角度 (左臂 0~6, 右臂 10~16, 腰 25)。"""
        if 0 <= dxl_id < 7:
            return msg.left_arm[dxl_id]
        if 10 <= dxl_id < 17:
            return msg.right_arm[dxl_id - 10]
        if dxl_id == 25:
            return msg.waist
        return None

    @staticmethod
    def help():
        print("""
  命令:
    list                    列出关节 (id, 分组, 限幅)
    show [id]               显示当前角度 (弧度)
    set <id> <angle>        使能并转动到目标角度 (弧度)
    off <id>                失能该关节 (可外力自由转动)
    setall <a> <a> ...      一次设置全部关节角度 (按 list 顺序, 15 个)
    offall                  全部失能
    help                    显示帮助
    quit / Ctrl+D           退出

  示例:
    set 0 1.57        # 左臂第 1 关节转 90 度
    off 25            # 失能腰部
    setall 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0
    show 3
""")

    @staticmethod
    def parse_input(line: str):
        """解析输入: 命令 [参数...]。返回 (命令, 参数列表)。"""
        parts = line.strip().split()
        if not parts:
            return None, None
        return parts[0], parts[1:]


def _bar(val: float, lim, width=24):
    """相对限幅的 ASCII 条形图。"""
    lo, hi = lim
    pct = (val - lo) / (hi - lo)
    pct = max(0.0, min(1.0, pct))
    fill = int(pct * width)
    return "[" + "█" * fill + "·" * (width - fill) + f"] {pct * 100:5.1f}%"


def spin_thread(node: TeleopReadTest, stop_event: threading.Event):
    executor = rclpy.executors.SingleThreadedExecutor()
    executor.add_node(node)
    while not stop_event.is_set():
        executor.spin_once(timeout_sec=0.1)
    executor.shutdown()


def main(args=None):
    rclpy.init(args=args)
    node = TeleopReadTest()
    stop = threading.Event()
    thread = threading.Thread(target=spin_thread, args=(node, stop), daemon=True)
    thread.start()

    print("=" * 55)
    print("  teleop_read_node 测试 — 输入 help 查看命令, quit 退出")
    print("=" * 55)

    try:
        while rclpy.ok():
            try:
                line = input("\n> ").strip()
            except (EOFError, KeyboardInterrupt):
                print("\n退出")
                break

            if not line:
                continue

            cmd, args_ = node.parse_input(line)

            if cmd is None:
                print("  格式错误, 输入 help 查看帮助")
            elif cmd == "list":
                node.list_joints()
            elif cmd == "show":
                id_ = int(args_[0]) if args_ else None
                node.show(id_)
            elif cmd == "set":
                if len(args_) != 2:
                    print("  用法: set <id> <angle>")
                else:
                    node.set_joint(int(args_[0]), float(args_[1]))
            elif cmd == "off":
                if not args_:
                    print("  用法: off <id>")
                else:
                    node.off_joint(int(args_[0]))
            elif cmd == "setall":
                node.set_all([float(a) for a in args_])
            elif cmd == "offall":
                node.off_all()
            elif cmd == "help":
                node.help()
            elif cmd in ("quit", "exit", "q"):
                break
            else:
                print(f"  未知命令: {cmd}, 输入 help 查看帮助")

    finally:
        stop.set()
        thread.join(timeout=1)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
