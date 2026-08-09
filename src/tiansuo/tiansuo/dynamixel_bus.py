#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
天梭2Pro 同构臂 Dynamixel 舵机协议层 (绕过 xtele 包)

从 USB 串口原始数据读取/控制 Dynamixel 舵机 (Dynamixel Protocol 2.0)。
从 tiansuo_dynamixel_direct.py 提取，供 teleop_read_node 及诊断脚本复用。

硬件实测 (官方 SDK 验证):
  * 串口:      /dev/ttyUSB0, 波特率 2,000,000 (2Mbps), FT232H 适配器
  * 舵机:      15 个: 5x XM430-W350 (0x04C4) + 10x XC330-T288 (0x03FC)
  * 舵机 ID:   0~6, 10~16, 25 (两组 7 关节 + 1 个)
  * 寄存器:    X 系列基础表 (两型号通用): 0x0B 模式/0x40 扭矩/0x74 目标位置/0x84 当前位置
  * CRC:       官方 CRC16 (poly 0x8005), 计算域含帧头 (已逐字节对比官方 SDK)

用法:
    from tiansuo.dynamixel_bus import DxlBus, POS_RES_DEG
    bus = DxlBus("/dev/ttyUSB0", ids=(0, 1, 2, 3))
    bus.ping(1)                      # 诊断: 单个舵机
    raw = bus.read_positions()       # 逐 ID 读当前位置 (LSB)
    bus.write_register(1, "goal_position", 2048)
    bus.enable_torque(ids=(1,))      # 使能扭矩
    bus.disable_torque(ids=(1,))     # 失能扭矩
"""

import os
import struct
import threading
import time

try:
    import serial
except ImportError:
    raise ImportError("需要 pyserial: pip install pyserial")

# ============================================================
# 1. Dynamixel Protocol 2.0 基础
# ============================================================

# 帧头: FF FF FD 00
HEADER = bytes([0xFF, 0xFF, 0xFD, 0x00])

# 指令 (协议 2.0)
INST_PING = 0x01
INST_READ = 0x02
INST_WRITE = 0x03

# 状态包中的错误位
ERR_RESULT_FAIL = 1 << 0
ERR_INSTRUCTION_ERROR = 1 << 1
ERR_CRC_ERROR = 1 << 2
ERR_DATA_RANGE = 1 << 3
ERR_DATA_LENGTH = 1 << 4
ERR_DATA_LIMIT = 1 << 5
ERR_ACCESS = 1 << 6


# Dynamixel 官方 CRC16 查找表 (官方 C 代码直译, 多项式 0x8005 左移生成)
_CRC_TABLE = []
for _i in range(256):
    _c = _i << 8
    for _ in range(8):
        if _c & 0x8000:
            _c = ((_c << 1) ^ 0x8005) & 0xFFFF
        else:
            _c = (_c << 1) & 0xFFFF
    _CRC_TABLE.append(_c)


def update_crc(data: bytes, crc: int = 0) -> int:
    """Dynamixel 官方 CRC16 (表驱动, poly 0x8005)。

    计算域 = 整个包 (含帧头 FF FF FD 00), 不含 CRC 自身 2 字节。
    已用官方 SDK 帧逐字节验证: ping ID 0 -> 1A DA。
    """
    for b in data:
        i = ((crc >> 8) ^ b) & 0xFF
        crc = ((crc << 8) ^ _CRC_TABLE[i]) & 0xFFFF
    return crc


def make_packet(dxl_id: int, instruction: int, params: bytes = b"") -> bytes:
    """构造指令包:
    FF FF FD 00 | ID | LEN(2B LE) | INSTR | PARAMS... | CRC(2B LE)
    LEN = 指令(1) + 参数(N) + CRC(2) = N + 3 (不含帧头与 ID)
    CRC 计算域 = 整包 (含帧头)。
    """
    length = len(params) + 3
    body = bytes([dxl_id, length & 0xFF, length >> 8, instruction]) + params
    full = HEADER + body
    crc = update_crc(full)
    return full + bytes([crc & 0xFF, crc >> 8])


def parse_status_packet(pkt: bytes):
    """解析状态包: FF FF FD 00 | ID | LEN | 0x55 | ERROR | PARAMS... | CRC
    返回 (dxl_id, error, params); CRC 错误/长度错误返回 None。
    """
    if len(pkt) < 10 or pkt[:4] != HEADER:
        return None
    length = pkt[5] | (pkt[6] << 8)
    if len(pkt) != 7 + length:
        return None
    if pkt[7] != 0x55:  # 状态包指令恒为 0x55
        return None
    if update_crc(pkt[:-2]) != (pkt[-2] | (pkt[-1] << 8)):
        return None
    return pkt[4], pkt[8], pkt[9:-2]


# ============================================================
# 2. 寄存器地址 (XC330-T288 / XM430-W350 实测)
#    经真机实测确认: Present Position=0x84, Goal Position=0x74,
#    Operating Mode=0x0B, Torque Enable=0x40。
#    注意: 0x68 不是目标位置! 它是 1 字节寄存器 (上限 200,
#    与 EEPROM 0x2C 同值); 写 ≥201 被固件拒绝 (error=0x04/0x06)。
#    XC330 控制表比 XM430 紧凑: Goal Position=0x74 两型号通用,
#    Status Return Level=0x44 (非 0x42), 0x84/0x8C/0x74 均≈位置。
# ============================================================

# 数据长度 (X 系列基础表)
SIZE = {
    "operating_mode": 1,      # 0x0B 操作模式
    "torque_enable": 1,       # 0x40 扭矩使能
    "led": 1,                 # 0x41 LED
    "goal_position": 4,       # 0x74 目标位置 (XC330/XM430 实测通用!)
    "present_position": 4,    # 0x84 当前位置
}

ADDR = {k: int(v, 16) for k, v in {
    "operating_mode": "0x0B",
    "torque_enable": "0x40",
    "led": "0x41",
    "goal_position": "0x74",
    "present_position": "0x84",
}.items()}

# 操作模式 (X 系列 Operating Mode 0x0B)
MODE_VELOCITY = 1      # 速度控制
MODE_POSITION = 3      # 位置控制
MODE_EXT_POSITION = 4  # 扩展位置控制 (多圈, 实测同构臂当前配置)
MODE_CURRENT_POS = 5   # 当前位置+电流 (力位混合, 遥操作常用)
MODE_PWM = 16          # PWM 控制
MODE_CURRENT = 32      # 电流控制

# 关节分辨率: 单位角度 = 360/4096 = 0.087890625 度 (12-bit 编码器)
POS_RES_DEG = 360.0 / 4096.0


class DxlBus:
    """Dynamixel 总线 (串口)"""

    def __init__(self, port="/dev/ttyUSB0", baudrate=2_000_000,
                 ids=(1, 2, 3, 4, 5, 6, 7), timeout=0.1, verbose=False):
        self.port = port
        self.baudrate = baudrate
        self.ids = list(ids)
        self.verbose = verbose
        # 串口事务锁: 读线程与控制线程并发访问同一总线, 全包收发必须原子
        self._lock = threading.Lock()
        self.ser = serial.Serial(port, baudrate, timeout=timeout)
        self.ser.reset_input_buffer()
        self.ser.reset_output_buffer()
        time.sleep(0.2)  # 等舵机就绪
        # FTDI latency timer (Linux): 默认 16ms 会让每个孤立响应包延迟 16ms,
        # 逐 ID 读 15 个舵机时每轮固定 240ms; 设 1ms 后恢复 2ms/关节真实延迟
        self.latency_timer = self._set_latency_timer(port, 1)

    @staticmethod
    def _set_latency_timer(port: str, target_ms: int = 1) -> tuple | None:
        """Linux ftdi_sio 驱动: 设置 FTDI 芯片 latency timer 为 target_ms。

        读取 /sys/bus/usb-serial/devices/<tty>/latency_timer, 若大于目标值则
        写入 (临时生效, 重启/拔插后恢复默认 16ms; 持久化需 udev 规则)。
        非 Linux/非 FTDI/无权限时静默返回 None, 不影响串口使用。
        """
        tty = os.path.basename(port)
        path = f"/sys/bus/usb-serial/devices/{tty}/latency_timer"
        try:
            with open(path, "r") as f:
                cur = int(f.read().strip())
            if cur <= target_ms:
                return None
            with open(path, "w") as f:
                f.write(str(target_ms))
            return (cur, target_ms)
        except Exception:
            return None

    # ---------- 底层收发 ----------

    def _tx(self, pkt: bytes, expect_response=True):
        """发送指令包, 返回状态包 (无响应返回 None)。

        锁内完成发送+接收整个事务, 保证半双工总线上任何时刻只有一个包流。
        """
        with self._lock:
            if self.verbose:
                print(f"  TX: {pkt.hex(' ')}")
            self.ser.write(pkt)
            self.ser.flush()
            if not expect_response:
                return None
            # 读状态包 (帧头 + 长度)
            hdr = self.ser.read(7)
            if len(hdr) < 7 or hdr[:4] != HEADER:
                if self.verbose:
                    print(f"  RX: 帧头无效/无响应: {hdr.hex(' ')}")
                return None
            length = hdr[5] | (hdr[6] << 8)
            rest = self.ser.read(length)  # 指令(0x55)+ERROR+参数+CRC
            pkt_full = hdr + rest
            if self.verbose:
                print(f"  RX: {pkt_full.hex(' ')}")
            parsed = parse_status_packet(pkt_full)
            if parsed is None:
                raise RuntimeError(f"状态包解析失败: {pkt_full.hex(' ')}")
            dxl_id, err, params = parsed
            if err & ERR_RESULT_FAIL:
                raise RuntimeError(f"舵机 {dxl_id} 返回失败, error=0x{err:02X}")
            return parsed

    def drain(self, quiet_timeout: float = 0.003) -> None:
        """消费串口残留的状态响应包, 恢复总线同步。

        Write 指令 (expect_response=False) 后舵机若 Status Return Level≥1
        仍会回状态包; 不消费会残留缓冲, 污染下一次 Read 事务导致解析错乱
        (读线程与控制线程并发时尤其严重)。读到无数据 (quiet_timeout) 为止,
        无残留时 ~3ms 快速返回。
        """
        with self._lock:
            old = self.ser.timeout
            self.ser.timeout = quiet_timeout
            try:
                while True:
                    hdr = self.ser.read(7)
                    if len(hdr) < 7 or hdr[:4] != HEADER:
                        return
                    length = hdr[5] | (hdr[6] << 8)
                    self.ser.read(length)
            finally:
                self.ser.timeout = old

    # ---------- 单舵机操作 ----------

    def ping(self, dxl_id):
        return self._tx(make_packet(dxl_id, INST_PING))

    def read_register(self, dxl_id, name):
        addr, n = ADDR[name], SIZE[name]
        # 协议 2.0 Read 参数 = ADDR(2B) + LEN(2B)
        params = struct.pack("<H", addr) + struct.pack("<H", n)
        parsed = self._tx(make_packet(dxl_id, INST_READ, params))
        if parsed is None:
            return None
        _, err, data = parsed
        if len(data) != n:
            raise RuntimeError(f"读 {name} 返回 {len(data)} 字节, 期望 {n}")
        return int.from_bytes(data, "little", signed=True)

    def write_register(self, dxl_id, name, value, signed=True):
        addr = ADDR[name]
        data = int(value).to_bytes(SIZE[name], "little", signed=signed)
        params = struct.pack("<H", addr) + data
        return self._tx(make_packet(dxl_id, INST_WRITE, params), expect_response=False)

    # ---------- 组操作 ----------

    def read_positions(self):
        """逐 ID Read (0x02): 该固件实测不支持组读, 只能逐 ID 读。
        单个关节失败跳过 (返回 None), 不中断整轮。
        """
        result = {}
        for i in self.ids:
            try:
                v = self.read_register(i, "present_position")
            except RuntimeError as e:
                if self.verbose:
                    print(f"  关节 {i} 读取失败: {e}")
                v = None
            if v is not None:
                result[i] = v
        return result

    def set_positions(self, positions):
        """逐 ID 写目标位置 (LSB)。该固件实测不响应 Sync Write (0x83),
        只支持单机 Write (0x03), 故逐 ID 写。
        """
        for dxl_id, lsb in zip(self.ids, positions):
            self.write_register(dxl_id, "goal_position", lsb)

    # ---------- 扭矩 ----------

    def enable_torque(self, ids=None):
        for i in (ids if ids is not None else self.ids):
            self.write_register(i, "torque_enable", 1, signed=False)
            time.sleep(0.005)

    def disable_torque(self, ids=None):
        for i in (ids if ids is not None else self.ids):
            self.write_register(i, "torque_enable", 0, signed=False)
            time.sleep(0.005)

    def close(self):
        if self.ser:
            self.ser.close()
            self.ser = None
