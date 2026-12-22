#!/usr/bin/env python3
"""CANopen (CiA 301) + CiA 402 伺服子协议台架工具。

有两种用途：

1. **帧级自测（不需要硬件）**：`selftest` 在 python-can 的 virtual 总线上放一台
   按本固件行为写的假从站，再用本工具自己的客户端代码走一遍 NMT / SDO / PDO /
   使能走位 / 五种模式 / 故障复位。`make hosttest-py` 跑的就是它。
   线上字节（COB-ID、SDO 命令符、状态字位型、TPDO1 布局）另有**写死的字面量**
   断言，避免"客户端和假从站一起错"还能自证通过。

2. **台架（需要硬件）**：`--interface slcan|pcan|socketcan|...` 驱动真机。
   slcan 就是本固件 SLCAN 模式的 CDC 口（`config.usb_proto = 1`，默认），
   pcan 走 PCAN-USB。固件侧要先把 `config.can_prot = 2`（CANopen）并重启。

用法示例：

    # 不需要硬件
    python tools/canopen_test.py selftest

    # 出货板（CANable 2.0 / 本固件 SLCAN 口）
    python tools/canopen_test.py --interface slcan --channel COM12 scan
    python tools/canopen_test.py --interface slcan --channel COM12 walk
    python tools/canopen_test.py --interface slcan --channel COM12 csp --pos-rev 2 --duration 2
    python tools/canopen_test.py --interface slcan --channel COM12 csv --vel-rpm 60

    # PCAN-USB
    python tools/canopen_test.py --interface pcan --channel PCAN_USBBUS1 --bitrate 1000000 scan

⚠ 本固件把"收到 SYNC 或 RPDO"当作命令租约（`config.can_timeout` 到期就停机），
所以即使只用 SDO 使能，也要周期性发 SYNC —— 工具会自动做（`keep-alive`）。
⚠ CANopen 只跑 Classic（≤1 Mbit/s）；CAN FD 是 CYBERBEAST 协议，两者互斥。
"""

import argparse
import json
import os
import re
import struct
import sys
import threading
import time

try:
    import can
except ImportError:  # selftest 也需要它
    can = None

# ---------------------------------------------------------------- 协议常量
NMT_ID = 0x000
SYNC_ID = 0x080
TX_PDO_BASE = (0x180, 0x280, 0x380, 0x480)
RX_PDO_BASE = (0x200, 0x300, 0x400, 0x500)
TX_SDO_BASE = 0x580
RX_SDO_BASE = 0x600
EMCY_BASE = 0x080
HB_BASE = 0x700

NMT_START, NMT_STOP, NMT_PREOP = 1, 2, 0x80
NMT_RESET_NODE, NMT_RESET_COMM = 0x81, 0x82
NMT_NAMES = {0: "boot-up", 4: "stopped", 5: "operational", 127: "pre-operational"}

# CiA 402 状态字：bits 0..3/5/6 是状态，bit4 电压使能、bit7 警告只是条件
SW_MASK = 0x006F
SW_STATES = {
    0x00: "not-ready",
    0x40: "switch-on-disabled",
    0x21: "ready-to-switch-on",
    0x23: "switched-on",
    0x27: "operation-enabled",
    0x07: "quick-stop-active",
    0x0F: "fault-reaction",
    0x08: "fault",
}

CW_DISABLE_VOLTAGE = 0x0000
CW_QUICK_STOP = 0x0002
CW_SHUTDOWN = 0x0006
CW_SWITCH_ON = 0x0007
CW_ENABLE_OP = 0x000F
CW_FAULT_RESET = 0x0080

MODE_PP, MODE_PV, MODE_CSP, MODE_CSV, MODE_CST = 1, 3, 8, 9, 10
MODE_NAMES = {MODE_PP: "pp", MODE_PV: "pv", MODE_CSP: "csp", MODE_CSV: "csv", MODE_CST: "cst"}

# 默认 PDO 映射（canopen/od.json）：模式 -> (RPDO 序号, 目标对象, 结构)
# RPDO1 = 控制字+模式+目标位置，RPDO2 = +目标速度，RPDO3 = +目标转矩。
RPDO_FOR_MODE = {
    MODE_CSP: (1, 0x607A, "<HBi"),
    MODE_PP: (1, 0x607A, "<HBi"),
    MODE_CSV: (2, 0x60FF, "<HBi"),
    MODE_PV: (2, 0x60FF, "<HBi"),
    MODE_CST: (3, 0x6071, "<HBh"),
}

SDO_ABORT = 0x80


class SdoAbort(Exception):
    def __init__(self, index, sub, code):
        self.index, self.sub, self.code = index, sub, code
        super().__init__("SDO abort 0x%04X:%02X -> 0x%08X" % (index, sub, code))


class Timeout(Exception):
    pass


# ---------------------------------------------------------------- 客户端
class Node:
    """一台 CANopen 主站/客户端，只针对一个节点号。"""

    def __init__(self, bus, node, timeout=0.5):
        self.bus = bus
        self.node = node
        self.timeout = timeout
        self.emcy = []          # [(code, register)]
        self.tpdo = {}          # pdo 序号(1..4) -> 最近一帧
        self.hb = []            # [(nmt_state, monotonic)]
        self.pos_trace = []     # csp/csv/... 期间采到的 (t, position)

    # -- 底层 ---------------------------------------------------------
    def send(self, cob, data=b""):
        self.bus.send(can.Message(arbitration_id=cob, is_extended_id=False,
                                  is_fd=False, data=bytes(data)))

    def sync(self):
        self.send(SYNC_ID)

    def nmt(self, cmd, target=None):
        self.send(NMT_ID, bytes([cmd, self.node if target is None else target]))

    def _classify(self, msg):
        """旁路帧（心跳/EMCY/TPDO）记账，返回是否已消费。"""
        cob = msg.arbitration_id
        data = bytes(msg.data)
        if cob == HB_BASE + self.node and len(data) == 1:
            self.hb.append((data[0], time.monotonic()))
            return True
        if cob == EMCY_BASE + self.node and len(data) >= 3:
            code = data[0] | (data[1] << 8)
            self.emcy.append((code, data[2]))
            return True
        for i, base in enumerate(TX_PDO_BASE):
            if cob == base + self.node:
                self.tpdo[i + 1] = data
                return True
        return False

    def _wait(self, pred, what):
        deadline = time.monotonic() + self.timeout
        while True:
            left = deadline - time.monotonic()
            if left <= 0:
                raise Timeout("等待%s超时" % what)
            msg = self.bus.recv(left)
            if msg is None:
                raise Timeout("等待%s超时" % what)
            if pred(msg):
                return bytes(msg.data)
            self._classify(msg)

    def drain(self):
        while True:
            msg = self.bus.recv(0.0)
            if msg is None:
                return
            self._classify(msg)

    def pump(self, seconds=0.02):
        """读总线若干毫秒，把心跳/EMCY/TPDO 记账（SDO 以外只观察时用）。"""
        deadline = time.monotonic() + seconds
        while True:
            left = deadline - time.monotonic()
            if left <= 0:
                return
            msg = self.bus.recv(left)
            if msg is None:
                return
            self._classify(msg)

    # -- SDO ----------------------------------------------------------
    def _wait_sdo(self, index, sub, what):
        """Wait for an SDO reply *for this index/sub*.

        Matching only the COB-ID is not enough: the SLCAN bridge echoes frames
        and a late reply to an earlier request arrives on the same COB-ID, so a
        naive match silently pairs the wrong value with the request (this bit us
        while diagnosing; 0x603F read back as the statusword).
        """
        deadline = time.monotonic() + self.timeout
        while True:
            left = deadline - time.monotonic()
            if left <= 0:
                raise Timeout("等待%s超时" % what)
            msg = self.bus.recv(left)
            if msg is None:
                raise Timeout("等待%s超时" % what)
            if msg.arbitration_id == TX_SDO_BASE + self.node:
                d = bytes(msg.data)
                if len(d) >= 4 and (d[1] | (d[2] << 8)) == index and d[3] == sub:
                    return d
                continue                    # stale reply for another object
            self._classify(msg)

    def sdo_upload(self, index, sub=0, timeout=None):
        old, self.timeout = self.timeout, timeout or self.timeout
        try:
            self.send(RX_SDO_BASE + self.node,
                      bytes([0x40, index & 0xFF, (index >> 8) & 0xFF, sub, 0, 0, 0, 0]))
            rsp = self._wait_sdo(index, sub, "SDO upload 0x%04X:%02X" % (index, sub))
        finally:
            self.timeout = old
        cs = rsp[0]
        if cs == SDO_ABORT:
            raise SdoAbort(index, sub, struct.unpack_from("<I", rsp, 4)[0])
        if (cs & 0xE0) == 0x40:                     # 上传应答
            if cs & 0x02:                           # e = 1 -> expedited
                n = 4 - ((cs >> 2) & 0x03)
                return rsp[4:4 + n]
            # e = 0 -> 分段上传。initiate 应答不带数据（bit1..3 只是可选的
            # 长度提示），数据从第一个 0x60 段请求开始。
            out = bytearray()
            toggle = 0
            for _ in range(256):
                self.send(RX_SDO_BASE + self.node,
                          bytes([0x60 | (toggle << 4), 0, 0, 0, 0, 0, 0, 0]))
                seg = self._wait(lambda m: m.arbitration_id == TX_SDO_BASE + self.node,
                                 "SDO 分段上传 0x%04X:%02X" % (index, sub))
                if seg[0] == SDO_ABORT:
                    raise SdoAbort(index, sub, struct.unpack_from("<I", seg, 4)[0])
                n = (seg[0] >> 1) & 0x07
                out += seg[1:8 - n]
                toggle ^= 1
                if n:
                    return bytes(out)
            raise Timeout("分段上传超过 256 段")
        raise Timeout("未知的 SDO 上传应答 0x%02X" % cs)

    def sdo_download(self, index, sub, raw):
        cs = {1: 0x2F, 2: 0x2B, 3: 0x27, 4: 0x23}[len(raw)]
        data = bytearray(8)
        data[0] = cs
        data[1] = index & 0xFF
        data[2] = (index >> 8) & 0xFF
        data[3] = sub
        data[4:4 + len(raw)] = raw
        self.send(RX_SDO_BASE + self.node, data)
        rsp = self._wait_sdo(index, sub, "SDO download 0x%04X:%02X" % (index, sub))
        if rsp[0] == SDO_ABORT:
            raise SdoAbort(index, sub, struct.unpack_from("<I", rsp, 4)[0])
        if rsp[0] != 0x60:
            raise Timeout("未知的 SDO 下载应答 0x%02X" % rsp[0])
        return True

    def read_u8(self, i, s=0):
        return self.sdo_upload(i, s)[0]

    def read_i8(self, i, s=0):
        return struct.unpack("<b", self.sdo_upload(i, s))[0]

    def read_u16(self, i, s=0):
        return struct.unpack("<H", self.sdo_upload(i, s))[0]

    def read_i16(self, i, s=0):
        return struct.unpack("<h", self.sdo_upload(i, s))[0]

    def read_u32(self, i, s=0):
        return struct.unpack("<I", self.sdo_upload(i, s))[0]

    def read_i32(self, i, s=0):
        return struct.unpack("<i", self.sdo_upload(i, s))[0]

    def read_f32(self, i, s=0):
        return struct.unpack("<f", self.sdo_upload(i, s))[0]

    def read_string(self, i, s=0):
        return self.sdo_upload(i, s).decode("ascii", "replace")

    def write_u8(self, i, v, s=0):
        return self.sdo_download(i, s, struct.pack("<B", int(v) & 0xFF))

    def write_i8(self, i, v, s=0):
        return self.sdo_download(i, s, struct.pack("<b", int(v)))

    def write_u16(self, i, v, s=0):
        return self.sdo_download(i, s, struct.pack("<H", int(v) & 0xFFFF))

    def write_i16(self, i, v, s=0):
        return self.sdo_download(i, s, struct.pack("<h", int(v)))

    def write_u32(self, i, v, s=0):
        return self.sdo_download(i, s, struct.pack("<I", int(v) & 0xFFFFFFFF))

    def write_i32(self, i, v, s=0):
        return self.sdo_download(i, s, struct.pack("<i", int(v)))

    # -- CiA 402 ------------------------------------------------------
    def statusword(self):
        return self.read_u16(0x6041)

    def state(self):
        sw = self.statusword()
        return SW_STATES.get(sw & SW_MASK, "unknown"), sw

    def wait_state(self, want, timeout=3.0, keepalive=True):
        """轮询 0x6041 直到 (0x6041 & 0x6F) 等于 want 的位型。

        keepalive 会顺手发 SYNC —— 本固件把 SYNC/RPDO 当作命令租约，
        使能之后不发 SYNC 会在 config.can_timeout 到期时自己停机。
        """
        target = {name: bits for bits, name in SW_STATES.items()}[want]
        deadline = time.monotonic() + timeout
        last = None
        while time.monotonic() < deadline:
            if keepalive:
                self.sync()
            sw = self.statusword()
            last = sw & SW_MASK
            if last == target:
                return sw
            time.sleep(0.005)
        raise Timeout("状态没到 %s（0x6041 = 0x%04X，实为 %s）"
                      % (want, last or 0, SW_STATES.get(last or 0, "unknown")))

    def set_mode(self, mode, timeout=1.0):
        self.write_i8(0x6060, mode)
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            disp = self.read_i8(0x6061)
            if disp == mode:
                return disp
            time.sleep(0.005)
        raise Timeout("0x6061 没有回显模式 %d（读到 %d）" % (mode, disp))

    def enable(self, mode, timeout=3.0):
        """三步使能（Shutdown -> Switch On -> Enable Operation），SDO 写控制字。"""
        self.nmt(NMT_START)
        self.set_mode(mode)
        self.write_u16(0x6040, CW_SHUTDOWN)
        self.wait_state("ready-to-switch-on", timeout)
        self.write_u16(0x6040, CW_SWITCH_ON)
        self.wait_state("switched-on", timeout)
        self.write_u16(0x6040, CW_ENABLE_OP)
        self.wait_state("operation-enabled", timeout)

    def disable(self, timeout=5.0):
        """Disable Operation -> Shutdown -> Disable Voltage（默认带减速斜坡）。"""
        try:
            self.write_u16(0x6040, CW_SWITCH_ON)        # 0x07 = disable operation
            self.wait_state("switched-on", timeout)
        except Timeout:
            pass
        self.write_u16(0x6040, CW_SHUTDOWN)
        self.write_u16(0x6040, CW_DISABLE_VOLTAGE)
        try:
            self.wait_state("switch-on-disabled", timeout)
        except Timeout:
            pass
        self.write_u16(0x6040, 0)

    def fault_reset(self, timeout=3.0):
        self.write_u16(0x6040, CW_FAULT_RESET)          # bit7 上升沿
        self.wait_state("switch-on-disabled", timeout)
        self.write_u16(0x6040, 0)

    def units_per_rev(self):
        inc = self.read_u32(0x608F, 1)
        rev = self.read_u32(0x608F, 2) or 1
        return inc / float(rev)

    def rated_torque_nm(self):
        return self.read_u32(0x6076) / 1000.0

    def stream(self, mode, value, duration, rate, controlword=CW_ENABLE_OP):
        """按默认 PDO 映射周期发目标值 + SYNC，返回采到的位置轨迹。"""
        idx, _obj, fmt = RPDO_FOR_MODE[mode]
        cob = RX_PDO_BASE[idx - 1] + self.node
        payload = struct.pack(fmt, controlword, mode, int(value))
        period = 1.0 / max(rate, 1.0)
        t0 = time.monotonic()
        self.pos_trace = []
        while True:
            t = time.monotonic() - t0
            if t >= duration:
                break
            self.send(cob, payload)
            self.sync()
            deadline = time.monotonic() + period
            while True:
                left = deadline - time.monotonic()
                if left <= 0:
                    break
                msg = self.bus.recv(left)
                if msg is None:
                    break
                self._classify(msg)
            tpd = self.tpdo.get(1)
            if tpd and len(tpd) >= 7:
                self.pos_trace.append((t, struct.unpack_from("<i", tpd, 3)[0]))
        return self.pos_trace


# ---------------------------------------------------------------- 假从站
class FakeSlave(threading.Thread):
    """照本固件（Core/Src/cia402.c）的行为回答 NMT/SDO/PDO 的最小从站。

    只覆盖 selftest 用得到的部分：状态机、默认 PDO、SDO expedited/分段上传、
    心跳、EMCY。故障注入用"令 0x6060 为不支持的 0、再请求使能"这条路 ——
    固件在那种情况上报 0x5530 并进 Fault。
    """

    def __init__(self, bus, node=1):
        super().__init__(daemon=True)
        self.bus = bus
        self.node = node
        self.state = "switch-on-disabled"
        self.cw = 0
        self.cw_prev = 0
        self.mode = 0
        self.mode_disp = 0
        self.pos = 0
        self.vel = 0
        self.fault = 0
        self.error_code = 0
        self.reaction_ms = 0
        self.hb_period = 500
        self.nmt_state = 127          # 上电默认 pre-operational
        self._next_hb = None
        self.stop = False
        self.rpdo = {}          # 序号 -> payload（等 SYNC 生效）
        self.rpdo_fresh = set()  # 自上次 SYNC 以来收到新帧的序号
        self.od = {
            (0x1000, 0): ("u32", 0x00020192, "ro"),
            (0x1001, 0): ("u8", 0, "ro"),
            (0x1008, 0): ("str", "robot_mc", "ro"),
            (0x1009, 0): ("str", "1.0", "ro"),
            (0x100A, 0): ("str", "1.1.4", "ro"),
            (0x1017, 0): ("u16", 500, "rw"),
            (0x1018, 1): ("u32", 0x16D0, "ro"),
            (0x1018, 2): ("u32", 473, "ro"),
            (0x1018, 3): ("u32", 1, "ro"),
            (0x1018, 4): ("u32", 0x12345678, "ro"),
            (0x200E, 1): ("u8", node, "ro"),
            (0x200E, 2): ("u32", 1000000, "ro"),
            (0x603F, 0): ("u16", 0, "ro"),
            (0x6040, 0): ("u16", 0, "rw"),
            (0x6041, 0): ("u16", 0x0240, "ro"),
            (0x605A, 0): ("i16", 2, "rw"),
            (0x605B, 0): ("i16", 1, "rw"),
            (0x605C, 0): ("i16", 1, "rw"),
            (0x6060, 0): ("i8", 0, "rw"),
            (0x6061, 0): ("i8", 0, "ro"),
            (0x6064, 0): ("i32", 0, "ro"),
            (0x606C, 0): ("i32", 0, "ro"),
            (0x6067, 0): ("u32", 20, "rw"),
            (0x6068, 0): ("u16", 10, "rw"),
            (0x606D, 0): ("u16", 20, "rw"),
            (0x606E, 0): ("u16", 10, "rw"),
            (0x6075, 0): ("u32", 4000, "rw"),
            (0x6076, 0): ("u32", 3600, "rw"),
            (0x6071, 0): ("i16", 0, "rw"),
            (0x6077, 0): ("i16", 0, "ro"),
            (0x607A, 0): ("i32", 0, "rw"),
            (0x607F, 0): ("u32", 655360, "rw"),
            (0x608F, 1): ("u32", 65536, "ro"),
            (0x608F, 2): ("u32", 1, "ro"),
            (0x6091, 1): ("u32", 1, "ro"),
            (0x6091, 2): ("u32", 1, "ro"),
            (0x60FF, 0): ("i32", 0, "rw"),
            (0x6502, 0): ("u32", 0x00000385, "ro"),
        }

    # -- 线程 ---------------------------------------------------------
    def run(self):
        last_tick = time.monotonic()
        self._next_hb = time.monotonic() + self.hb_period / 1000.0
        while not self.stop:
            msg = self.bus.recv(0.002)
            if msg is not None:
                self._handle(msg)
            now = time.monotonic()
            if now - last_tick >= 0.001:
                last_tick = now
                self._tick()
            if self.hb_period and now >= self._next_hb:
                self._next_hb = now + self.hb_period / 1000.0
                self._heartbeat()

    def _send(self, cob, data=b""):
        self.bus.send(can.Message(arbitration_id=cob, is_extended_id=False,
                                  is_fd=False, data=bytes(data)))

    def _handle(self, msg):
        cob = msg.arbitration_id
        data = bytes(msg.data)
        if cob == NMT_ID and len(data) >= 2:
            if data[1] not in (0, self.node):
                return
            if data[0] == NMT_START:
                self._set_nmt(5)
            elif data[0] == NMT_STOP:
                self._set_nmt(4)
            elif data[0] == NMT_PREOP:
                self._set_nmt(127)
            elif data[0] in (NMT_RESET_NODE, NMT_RESET_COMM):
                self._set_nmt(0)
                self._set_nmt(127)
            return
        if cob == SYNC_ID:
            self._apply_rpdo()
            self._publish_tpdo()
            return
        if cob == RX_SDO_BASE + self.node:
            self._sdo(data)
            return
        for i, base in enumerate(RX_PDO_BASE):
            if cob == base + self.node:
                self.rpdo[i + 1] = data
                self.rpdo_fresh.add(i + 1)
                return

    # -- SDO 服务器 ---------------------------------------------------
    def _sdo(self, data):
        cs = data[0]
        index = data[1] | (data[2] << 8)
        sub = data[3]
        key = (index, sub)
        if cs == 0x40:                                  # upload
            if key not in self.od:
                self._abort(index, sub, 0x06020000)
                return
            kind, value, _acc = self.od[key]
            raw = self._encode(kind, value)
            if len(raw) <= 4:
                n = 4 - len(raw)
                rsp = bytearray([0x43 | (n << 2), data[1], data[2], sub])
                rsp += raw + bytes(n)
                self._send(TX_SDO_BASE + self.node, rsp)
            else:
                self._send(TX_SDO_BASE + self.node,
                           bytes([0x41, data[1], data[2], sub, 0, 0, 0, 0]))
                self._seg_upload = [raw, 0, 0]
            return
        if cs in (0x2F, 0x2B, 0x27, 0x23):               # download
            if key not in self.od or self.od[key][2] == "ro":
                self._abort(index, sub, 0x06010002 if key in self.od else 0x06020000)
                return
            size = {0x2F: 1, 0x2B: 2, 0x27: 3, 0x23: 4}[cs]
            self.od[key] = (self.od[key][0], self._decode(self.od[key][0],
                                                          data[4:4 + size]),
                            self.od[key][2])
            if index == 0x1017:
                self.hb_period = self.od[key][1]
            self._send(TX_SDO_BASE + self.node,
                       bytes([0x60, data[1], data[2], sub, 0, 0, 0, 0]))
            return
        if (cs & 0xE0) == 0x60 and hasattr(self, "_seg_upload"):  # 分段上传：下一段
            raw, offset, toggle = self._seg_upload
            chunk = raw[offset:offset + 7]
            offset += len(chunk)
            toggle ^= 1
            n = 7 - len(chunk)
            last = offset >= len(raw)
            self._seg_upload = [raw, offset, toggle]
            rsp = bytearray(8)
            rsp[0] = (toggle << 4) | ((n if last else 0) << 1)
            rsp[1:1 + len(chunk)] = chunk
            self._send(TX_SDO_BASE + self.node, rsp)
            if last:
                del self._seg_upload
            return
        self._abort(index, sub, 0x05040001)

    def _abort(self, index, sub, code):
        self._send(TX_SDO_BASE + self.node,
                   bytes([SDO_ABORT, index & 0xFF, (index >> 8) & 0xFF, sub])
                   + struct.pack("<I", code))

    @staticmethod
    def _encode(kind, value):
        fmt = {"u8": "<B", "i8": "<b", "u16": "<H", "i16": "<h", "u32": "<I",
               "i32": "<i", "f32": "<f"}.get(kind)
        if kind == "str":
            return value.encode("ascii")
        return struct.pack(fmt, value)

    @staticmethod
    def _decode(kind, raw):
        fmt = {"u8": "<B", "i8": "<b", "u16": "<H", "i16": "<h", "u32": "<I",
               "i32": "<i", "f32": "<f"}.get(kind)
        return struct.unpack(fmt, raw)[0]

    # -- PDO ----------------------------------------------------------
    def _apply_rpdo(self):
        """只在收到新帧的那一拍生效（CANopenNode 的缓冲语义），否则 SDO 写进去的
        控制字会被上一帧 RPDO 在每个 SYNC 上反复覆盖。"""
        fresh, self.rpdo_fresh = self.rpdo_fresh, set()

        for idx in fresh:
            data = self.rpdo[idx]
            self.od[(0x6040, 0)] = ("u16", struct.unpack_from("<H", data, 0)[0], "rw")
            self.od[(0x6060, 0)] = ("i8", struct.unpack_from("<b", data, 2)[0], "rw")
            if idx == 1 and len(data) >= 7:
                self.od[(0x607A, 0)] = ("i32", struct.unpack_from("<i", data, 3)[0], "rw")
            elif idx == 2 and len(data) >= 7:
                self.od[(0x60FF, 0)] = ("i32", struct.unpack_from("<i", data, 3)[0], "rw")
            elif idx == 3 and len(data) >= 5:
                self.od[(0x6071, 0)] = ("i16", struct.unpack_from("<h", data, 3)[0], "rw")

    def _publish_tpdo(self):
        if not self._online():      # CiA 301：PDO 只在 operational 里收发
            return
        sw = self.od[(0x6041, 0)][1]
        self._send(TX_PDO_BASE[0] + self.node,
                   struct.pack("<Hbi", sw, self.mode_disp, self.pos))
        self._send(TX_PDO_BASE[1] + self.node,
                   struct.pack("<Hih", sw, self.vel, self.od[(0x6077, 0)][1]))

    # -- 状态机（对应 cia402_law.h） -----------------------------------
    def _tick(self):
        self.cw = self.od[(0x6040, 0)][1]
        self.mode = self.od[(0x6060, 0)][1]
        self._step()
        self.cw_prev = self.cw
        self.od[(0x6064, 0)] = ("i32", self.pos, "ro")
        self.od[(0x606C, 0)] = ("i32", self.vel, "ro")
        self.od[(0x6077, 0)] = ("i16", self._torque_pm(), "ro")
        self.od[(0x603F, 0)] = ("u16", self.error_code, "ro")
        self.od[(0x1001, 0)] = ("u8", 1 if self.error_code else 0, "ro")
        self.od[(0x6041, 0)] = ("u16", self._statusword(), "ro")
        self.mode_disp = self.mode if self.mode in MODE_NAMES else 0
        self.od[(0x6061, 0)] = ("i8", self.mode_disp, "ro")

    def _torque_pm(self):
        return self.od[(0x6071, 0)][1] if self.mode == MODE_CST else 0

    def _online(self):
        return self.nmt_state == 5

    def _set_nmt(self, state):
        self.nmt_state = state
        self._heartbeat()

    def _heartbeat(self):
        self._send(HB_BASE + self.node, bytes([self.nmt_state]))

    def _statusword(self):
        bits = {"switch-on-disabled": 0x40, "ready-to-switch-on": 0x21,
                "switched-on": 0x23, "operation-enabled": 0x27,
                "quick-stop-active": 0x07, "fault-reaction": 0x0F,
                "fault": 0x08}.get(self.state, 0x00)
        sw = 0x0200 | bits
        if self.state in ("switched-on", "operation-enabled"):
            sw |= 0x0010
        return sw

    def _fault(self, code):
        self.error_code = code
        self.state = "fault-reaction"
        self.reaction_ms = 0
        self._send(EMCY_BASE + self.node,
                   struct.pack("<HB", code, 0x01) + bytes(5))

    def _step(self):
        c = self.cw & 0x007F
        if (c & 0x0007) == 0x0006:
            cmd = "shutdown"
        elif (c & 0x000F) == 0x000F:
            cmd = "enable"
        elif (c & 0x0007) == 0x0007:
            cmd = "switch_on"
        elif (c & 0x0002) == 0x0000:
            cmd = "disable_voltage"
        else:
            cmd = "quick_stop"

        if self.state == "fault-reaction":
            self.reaction_ms += 1
            if self.reaction_ms >= 2:
                self.state = "fault"
            return
        if self.state == "fault":
            if (self.cw & CW_FAULT_RESET) and not (self.cw_prev & CW_FAULT_RESET):
                self.error_code = 0
                self.state = "switch-on-disabled"
            return

        if self.state == "switch-on-disabled":
            if cmd == "shutdown":
                self.state = "ready-to-switch-on"
        elif self.state == "ready-to-switch-on":
            if cmd == "switch_on":
                self.state = "switched-on"
            elif cmd == "disable_voltage":
                self.state = "switch-on-disabled"
        elif self.state == "switched-on":
            if cmd == "enable":
                if self.mode not in MODE_NAMES:      # 固件：0x5530 -> Fault
                    self._fault(0x5530)
                else:
                    self.state = "operation-enabled"
            elif cmd == "shutdown":
                self.state = "ready-to-switch-on"
            elif cmd == "disable_voltage":
                self.state = "switch-on-disabled"
        elif self.state == "operation-enabled":
            if cmd == "switch_on":                    # 0x07 = disable operation
                self.state = "switched-on"
            elif cmd == "quick_stop":
                # 0x605A 5..7 -> Quick Stop Active；其余 -> 停机后到 Switch On
                # Disabled（固件先走减速斜坡，这里为了自测直接跳）
                opt = self.od[(0x605A, 0)][1]
                self.state = "quick-stop-active" if 5 <= opt <= 7 else "switch-on-disabled"
            elif cmd == "shutdown":
                self.state = "ready-to-switch-on"
            elif cmd == "disable_voltage":
                self.state = "switch-on-disabled"
            else:
                self._run_mode()
        elif self.state == "quick-stop-active":
            if cmd == "enable":
                self.state = "operation-enabled"
            elif cmd == "disable_voltage":
                self.state = "switch-on-disabled"

    def _run_mode(self):
        """把当前模式的目标值走一步（够 tool 观察跟随即可）。"""
        target = self.od.get((0x607A, 0))[1] if self.mode in (MODE_CSP, MODE_PP) else None
        if target is not None:
            delta = target - self.pos
            step = 65536 // 100          # 约 10 ms 到达，纯为了 selftest 有变化
            self.pos += max(-step, min(step, delta))
            self.vel = self.pos * 10
        if self.mode in (MODE_CSV, MODE_PV):
            self.vel = self.od[(0x60FF, 0)][1]
            self.pos += self.vel // 40


# ---------------------------------------------------------------- 总线
def open_bus(args):
    if can is None:
        raise SystemExit("需要 python-can：pip install python-can")
    kwargs = {}
    if args.interface in ("slcan", "pcan", "kvaser", "ixxat", "etas", "nican"):
        kwargs["bitrate"] = args.bitrate
    if args.interface == "slcan" and not args.channel:
        raise SystemExit("slcan 需要 --channel COMx")
    if args.interface == "pcan" and not args.channel:
        args.channel = "PCAN_USBBUS1"
    try:
        return can.Bus(interface=args.interface, channel=args.channel, **kwargs)
    except (can.CanError, OSError, ValueError, ImportError) as e:
        raise SystemExit("打开 %s:%s 失败：%s" % (args.interface, args.channel, e))


def open_node(args):
    bus = open_bus(args)
    return bus, Node(bus, args.node, timeout=args.timeout)


# ---------------------------------------------------------------- 命令
def cmd_scan(args):
    bus = open_bus(args)
    found = []
    try:
        for node in range(1, 128):
            master = Node(bus, node, timeout=0.02)
            try:
                dev = master.read_u32(0x1000)
            except (Timeout, SdoAbort):
                continue
            found.append(node)
            print("node %3d: device type 0x%08X" % (node, dev))
    finally:
        bus.shutdown()
    if not found:
        print("没有节点应答（检查 config.can_prot=2、波特率、接线）")
        return 1
    return 0


def cmd_nmt(args):
    bus, node = open_node(args)
    try:
        code = {"start": NMT_START, "stop": NMT_STOP, "preop": NMT_PREOP,
                "reset-node": NMT_RESET_NODE, "reset-comm": NMT_RESET_COMM}[args.action]
        node.nmt(code)
        print("NMT %s -> node %d" % (args.action, args.node))
        time.sleep(0.2)
        node.drain()
        if node.hb:
            state, _t = node.hb[-1]
            print("心跳状态：%s" % NMT_NAMES.get(state, state))
    finally:
        bus.shutdown()
    return 0


def cmd_heartbeat(args):
    bus, node = open_node(args)
    try:
        node.nmt(NMT_START)
        t0 = time.monotonic()
        seen = 0
        while time.monotonic() - t0 < args.duration:
            msg = bus.recv(0.1)
            if msg is None:
                continue
            if node._classify(msg):
                if msg.arbitration_id == HB_BASE + node.node:
                    seen += 1
                    state = msg.data[0]
                    print("  %7.3f s  heartbeat %s" % (time.monotonic() - t0,
                                                       NMT_NAMES.get(state, state)))
            elif msg.arbitration_id == EMCY_BASE + node.node:
                code = msg.data[0] | (msg.data[1] << 8)
                print("  %7.3f s  EMCY 0x%04X" % (time.monotonic() - t0, code))
        print("共 %d 帧心跳" % seen)
    finally:
        bus.shutdown()
    return 0


def cmd_sdo_read(args):
    bus, node = open_node(args)
    try:
        raw = node.sdo_upload(args.index, args.sub)
        print("0x%04X:%02X = %s (%d 字节)" % (args.index, args.sub, raw.hex(" "), len(raw)))
        if len(raw) == 1:
            print("  u8  %d / i8 %d" % (raw[0], struct.unpack("<b", raw)[0]))
        elif len(raw) == 2:
            print("  u16 %d / i16 %d" % struct.unpack("<Hh", raw))
        elif len(raw) == 4:
            u, i, f = struct.unpack("<Iif", raw)
            print("  u32 %d / i32 %d / f32 %g" % (u, i, f))
        else:
            print("  ascii %r" % raw.decode("ascii", "replace"))
    finally:
        bus.shutdown()
    return 0


def cmd_sdo_write(args):
    bus, node = open_node(args)
    try:
        if args.float32:
            raw = struct.pack("<f", args.value)
        else:
            raw = int(args.value).to_bytes(args.size, "little", signed=args.value < 0)
        node.sdo_download(args.index, args.sub, raw)
        back = node.sdo_upload(args.index, args.sub)
        ok = back == raw
        print("0x%04X:%02X <- %s  读回 %s %s"
              % (args.index, args.sub, raw.hex(" "), back.hex(" "),
                 "OK" if ok else "不一致!"))
        return 0 if ok else 1
    finally:
        bus.shutdown()
    return 0


def cmd_pdo(args):
    bus, node = open_node(args)
    try:
        print("身份：%s / %s" % (node.read_string(0x1008), node.read_string(0x100A)))
        print("设备类型   0x%08X" % node.read_u32(0x1000))
        print("支持模式   0x%04X" % node.read_u32(0x6502))
        print("编码器     0x608F = %d / %d" % (node.read_u32(0x608F, 1),
                                               node.read_u32(0x608F, 2)))
        print("齿轮       0x6091 = %d / %d" % (node.read_u32(0x6091, 1),
                                               node.read_u32(0x6091, 2)))
        print("额定转矩   %d mN·m，额定电流 %d mA"
              % (node.read_u32(0x6076), node.read_u32(0x6075)))
        print("节点号     %d，波特率 %d" % (node.read_u8(0x200E, 1), node.read_u32(0x200E, 2)))
        node.nmt(NMT_START)
        base = len(node.tpdo)
        for _ in range(10):
            node.sync()
            node.pump(0.01)
        print("TPDO 收到：%s" % sorted(node.tpdo))
        for i in sorted(node.tpdo):
            print("  TPDO%d = %s" % (i, node.tpdo[i].hex(" ")))
        if len(node.tpdo) <= base:
            print("  ⚠ SYNC 之后没有 TPDO（检查是否 operational、PDO COB-ID 是否被关掉）")
    finally:
        bus.shutdown()
    return 0


def cmd_walk(args):
    bus, node = open_node(args)
    try:
        node.nmt(NMT_START)
        node.set_mode(args.mode)
        print("模式 %d (%s) 已被接受" % (args.mode, MODE_NAMES[args.mode]))
        steps = [
            ("Shutdown", CW_SHUTDOWN, "ready-to-switch-on"),
            ("Switch On", CW_SWITCH_ON, "switched-on"),
            ("Enable Operation", CW_ENABLE_OP, "operation-enabled"),
            ("Disable Operation", CW_SWITCH_ON, "switched-on"),
            ("Shutdown", CW_SHUTDOWN, "ready-to-switch-on"),
            ("Disable Voltage", CW_DISABLE_VOLTAGE, "switch-on-disabled"),
        ]
        for name, cw, want in steps:
            node.write_u16(0x6040, cw)
            sw = node.wait_state(want, timeout=args.state_timeout)
            print("  %-18s -> 0x6041 = 0x%04X  %s" % (name, sw, want))
        print("走位完成")
    finally:
        bus.shutdown()
    return 0


def cmd_fault_reset(args):
    bus, node = open_node(args)
    try:
        state, sw = node.state()
        print("当前 %s（0x6041 = 0x%04X）" % (state, sw))
        if state != "fault":
            print("不在 Fault，仍发送故障复位（bit7 上升沿），固件会忽略")
        node.fault_reset(args.state_timeout)
        state, sw = node.state()
        print("复位后 %s（0x6041 = 0x%04X，0x603F = 0x%04X）"
              % (state, sw, node.read_u16(0x603F)))
        return 0 if state == "switch-on-disabled" else 1
    finally:
        bus.shutdown()
    return 0


MODE_ARGS = {
    "csp": ("pos", MODE_CSP),
    "csv": ("vel", MODE_CSV),
    "cst": ("torque", MODE_CST),
    "pp": ("pos", MODE_PP),
    "pv": ("vel", MODE_PV),
}


def cmd_bus(args):
    """0x200F：CAN 收发诊断（TEC/REC/LEC/错误被动次数/被取消的发送）。"""
    bus, node = open_node(args)
    try:
        tec = node.read_u8(0x200F, 1)
        rec = node.read_u8(0x200F, 2)
        lec = node.read_u8(0x200F, 3)
        events = node.read_u32(0x200F, 4)
        aborted = node.read_u32(0x200F, 5)
        lec_name = {0: "no", 1: "stuff", 2: "form", 3: "ack", 4: "bit1", 5: "bit0",
                    6: "crc", 7: "none"}.get(lec, "?")
        print("  tec=%d rec=%d lec=%d(%s)" % (tec, rec, lec, lec_name))
        print("  error_passive_events=%d tx_aborted=%d" % (events, aborted))
        if args.duration > 0:
            time.sleep(args.duration)
            tec2 = node.read_u8(0x200F, 1)
            rec2 = node.read_u8(0x200F, 2)
            ev2 = node.read_u32(0x200F, 4)
            ab2 = node.read_u32(0x200F, 5)
            print("  %.1f s 后：tec=%d rec=%d error_passive_events=%d tx_aborted=%d"
                  % (args.duration, tec2, rec2, ev2, ab2))
            print("  增量：tec=%+d rec=%+d 错误被动=%+d 被取消发送=%+d"
                  % (tec2 - tec, rec2 - rec, ev2 - events, ab2 - aborted))
            ok = tec2 <= 127 and (ev2 - events) == 0 and (ab2 - aborted) == 0
            print("  判定：%s" % ("PASS（总线健康）" if ok else
                                "FAIL（有 ACK 错误 / 错误被动 / 发送被取消，检查接线与终端电阻）"))
            return 0 if ok else 1
        ok = tec <= 127 and aborted == 0
        print("  判定：%s" % ("PASS" if ok else "FAIL（错误被动或发送被取消过）"))
        return 0 if ok else 1
    finally:
        bus.shutdown()


def cmd_timing(args):
    """0x200C：ISR 预算（timing.h 的只读镜像）。"""
    bus, node = open_node(args)
    names = ["isr_total_max", "isr_seg_can_max", "isr_seg_fsm_max", "isr_seg_adc_max",
             "isr_seg_enc_max", "isr_seg_faults_max", "isr_overrun", "isr_count"]
    try:
        vals = {}
        for i, nm in enumerate(names, 1):
            vals[nm] = node.read_u32(0x200C, i)
        for nm in names:
            print("  %-16s %d" % (nm, vals[nm]))
        period = 6000          # 240 MHz / 40 kHz
        total, can, over = vals["isr_total_max"], vals["isr_seg_can_max"], vals["isr_overrun"]
        cnt = vals["isr_count"] or 1
        # 硬门禁 6400 = 仓库台架记录的"使能负载"基线（6155~6368，见 docs/DEV.md）+ 余量。
        # 5600 只适用于空闲/无 CAN 负载的窗口，用它会在正常使能时误判 FAIL。
        # total 是硬预算（含 SYNC 当拍的 RPDO + 主循环组包的 TPDO）；seg_can 只是分段
        # 参考值；overrun 按比例判，别用绝对值。
        over_pct = 100.0 * over / cnt
        ok = (total <= 6400) and (can <= 3200) and (over_pct < 0.1)
        # 错误被动期间 can_busoff_service() 要做有界 INIT 等待 + 取消挂起发送，
        # 这会把 seg_can（有时连带 total）抬高——不打印出来就没法解释一次 FAIL
        tec = node.read_u8(0x200F, 1)
        ep = node.read_u32(0x200F, 4)
        ab = node.read_u32(0x200F, 5)
        print("  CAN：tec=%d 错误被动=%d 取消发送=%d%s"
              % (tec, ep, ab,
                 "  ⚠ 错误被动/自愈在跑，本段 seg_can 与 total 含恢复开销" if (tec > 127 or ab > 0) else ""))
        print("  预算：total_max<=6400（%.1f%%）、seg_can_max<=3200（参考，%.1f%%）、"
              "overrun<0.1%%（%.3f%%）"
              % (100.0 * total / period, 100.0 * can / period, over_pct))
        print("  判定：%s" % ("PASS" if ok else "FAIL"))
        return 0 if ok else 1
    finally:
        bus.shutdown()
    return 0


# ---- EDS 默认值 vs 设备实测 逐对象比对 -----------------------------------

_EDS_DTYPES = {1: "bool", 2: "i8", 3: "i16", 4: "i32",
               5: "u8", 6: "u16", 7: "u32", 8: "f32", 9: "string"}

# 运行期本来就会变的对象，不和 EDS 默认值比较
_ODCHECK_SKIP = {
    0x1001,   # error register
    0x1003,   # error history
    0x6041,   # statusword
    0x6061,   # modes of operation display
    0x6062, 0x6064, 0x606B, 0x606C, 0x6074, 0x6077, 0x6078, 0x6079, 0x60F4,
    0x603F,   # 当前错误码
    0x2000,   # 系统信息（固件版本/序列号）
    0x2001,   # 编码器标定诊断（随标定结果变化）
    0x200A,   # 保护阈值（ro，但反映已保存的参数）
    0x200B,   # 温度/母线
    0x200C,   # ISR 预算
    0x200E,   # 节点号/波特率镜像
    0x200F,   # CAN 诊断
    0x2011,   # 标定命令（rw：写进去的签名会留在 OD 里）
    0x2012,   # 标定进度镜像（取决于是否已标定）
}

# 单值对象里按设计每块板/每次运行不同的子索引
_ODCHECK_SKIP_SUB = {
    (0x1018, 4),   # identity 序列号（芯片 UID）
    (0x2008, 2),   # 电流环派生增益（只读，随 i_bw/标定变化）
    (0x2008, 3),
    (0x2008, 4),
    (0x2008, 5),
}


_NODEID_EXPR = re.compile(r"^\$NODEID(?:\s*\+\s*(0x[0-9A-Fa-f]+|\d+))?$")


def _eds_int(dv, node_id):
    """解析整数形式的 EDS DefaultValue，支持节点相关的 $NODEID[+0x...]。"""
    m = _NODEID_EXPR.match(dv.strip())
    if m:
        base = int(m.group(1), 0) if m.group(1) else 0
        return node_id + base
    return int(dv, 0)


def _parse_eds(path):
    """解析 [XXXX] / [XXXXsubY] 段 -> {(index, sub): {key: value}}（单值对象记为 sub 0）"""
    out = {}
    cur = None
    with open(path, encoding="utf-8", errors="replace") as f:
        for raw in f:
            line = raw.strip()
            if not line or line.startswith(";"):
                continue
            m = re.match(r"^\[([0-9A-Fa-f]{4})(?:sub([0-9A-Fa-f]))?\]$", line)
            if m:
                idx = int(m.group(1), 16)
                cur = (idx, int(m.group(2), 16) if m.group(2) else 0)
                out.setdefault(cur, {})
                continue
            if cur is None or "=" not in line:
                continue
            k, v = line.split("=", 1)
            out[cur][k.strip()] = v.strip()
    return out


def cmd_odcheck(args):
    """EDS 声明的默认值 vs 设备实测值，逐对象比对。

    这是 CiA 一致性测试里最有效、也最容易被忽略的一条：EDS/OD 与固件不一致时，
    主站按 EDS 组态就会用错对象（本仓库就靠它抓出 0x6502 写错成 0x70F）。
    默认只比 ro/const 对象——rw 参数被用户改过属正常，用 --all 可强制全比。
    """
    ents = _parse_eds(args.eds)

    if args.dry_run:
        n = sum(1 for e in ents.values() if "DefaultValue" in e)
        print("EDS: %s   条目 %d（含 DefaultValue 的 %d）" % (args.eds, len(ents), n))
        for (idx, sub), e in sorted(ents.items()):
            if "DefaultValue" in e:
                kind = _EDS_DTYPES.get(int(e.get("DataType", "0"), 16), "?")
                print("    0x%04X:%-2d %-7s %s" % (idx, sub, kind, e["DefaultValue"]))
        return 0

    bus, node = open_node(args)
    ok = bad = aborted = skipped = unparsed = 0
    diffs = []
    try:
        for (idx, sub), e in sorted(ents.items()):
            if "DefaultValue" not in e:
                continue
            if (not args.all) and (e.get("AccessType", "ro").lower() not in ("ro", "const")):
                skipped += 1
                continue
            if idx in _ODCHECK_SKIP or (idx, sub) in _ODCHECK_SKIP_SUB:
                skipped += 1
                continue
            kind = _EDS_DTYPES.get(int(e.get("DataType", "0"), 16))
            if kind is None:
                skipped += 1
                continue
            try:
                got = getattr(node, "read_" + kind)(idx, sub)
            except Exception:
                got = None
            if got is None:
                aborted += 1
                diffs.append((idx, sub, e["DefaultValue"], "SDO abort / 无应答"))
                continue
            dv = e["DefaultValue"]
            if kind == "string":
                same = (str(got) == dv)
                exp = dv
            else:
                try:
                    exp = _eds_int(dv, node.node)
                except ValueError:
                    # real32 的 "1.1.4"、真/假、前导零十进制等 int(x, 0) 解不出来的写法。
                    # 以前算"一致"，会让 EDS 与固件不符的对象静默过门禁。
                    unparsed += 1
                    diffs.append((idx, sub, dv, "%r（EDS 默认值无法解析为整数）" % (got,)))
                    continue
                same = (got == exp)
            if same:
                ok += 1
            else:
                bad += 1
                diffs.append((idx, sub, exp, got))
        if (ok == 0) and (bad == 0) and (aborted > 0):
            print("设备对所有对象都无应答（%d 项 abort）：检查上电/接线/节点号/波特率" % aborted)
            return 2
        for idx, sub, exp, got in diffs:
            print("  [差异] 0x%04X:%-2d EDS=%-14s 设备=%s" % (idx, sub, exp, got))
        print("比对 %d 项：一致 %d / 不一致 %d / abort %d / 不可解析 %d / 跳过 %d"
              % (ok + bad + aborted + unparsed, ok, bad, aborted, unparsed, skipped))
        # ok == 0 不算 PASS：全部对象被跳过/abort 时什么都没验证
        ok_all = (ok > 0) and (bad == 0) and (aborted == 0) and (unparsed == 0)
        print("判定：%s" % ("PASS" if ok_all else "FAIL"))
        return 0 if ok_all else 1
    finally:
        bus.shutdown()


def cmd_move(args, mode):
    bus, node = open_node(args)
    try:
        upr = node.units_per_rev()
        value = resolve_target(args, mode, upr, node.rated_torque_nm())
        if mode in (MODE_CST,):
            print("模式 %s，目标 %d ‰ 额定转矩（%.4g N·m）"
                  % (MODE_NAMES[mode], value, value / 1000.0 * node.rated_torque_nm()))
        elif mode in (MODE_CSV, MODE_PV):
            print("模式 %s，目标 %d 用户单位/s（%.4g rev/s，%.4g rad/s）"
                  % (MODE_NAMES[mode], value, value / upr,
                     value / upr * 6.283185307179586))
        else:
            print("模式 %s，目标 %d 用户单位（%.4g rev，%.4g rad）"
                  % (MODE_NAMES[mode], value, value / upr,
                     value / upr * 6.283185307179586))
        node.enable(mode)
        print("已使能，开始发 %s @ %.0f Hz，持续 %.1f s"
              % (MODE_NAMES[mode], args.rate, args.duration))
        # PP 只在新设定点的 bit4 上升沿接受目标；使能时 cw 的 bit4 是 0，
        # 第一帧带 bit4 就构成上升沿。
        cw = CW_ENABLE_OP | (0x0010 if mode == MODE_PP else 0)
        trace = node.stream(mode, value, args.duration, args.rate, controlword=cw)
        start = trace[0][1] if trace else 0
        end = trace[-1][1] if trace else 0
        print("位置 %d -> %d（Δ %.3f rev）" % (start, end, (end - start) / upr))
        if node.emcy:
            print("EMCY: %s" % ["0x%04X/0x%02X" % e for e in node.emcy])
        node.disable()
        state, sw = node.state()
        print("停止后 %s（0x6041 = 0x%04X）" % (state, sw))
    finally:
        bus.shutdown()
    return 0


CAL_SIGNATURE = 0x494C4143      # "CALI"
CAL_STATE_NAMES = {0: "idle（未标定）", 1: "running（标定中）",
                   2: "done（已标定）", 3: "failed（失败）"}


def _cal_snapshot(node):
    """0x2012 的四次 SDO 不是原子的：状态读两次，一致才采信，
    否则会读到"已清零的段标志 + 还没变化的旧状态"这种不存在的组合。"""
    for _ in range(3):
        st1 = node.read_u8(0x2012, 1)
        stages = tuple(node.read_u8(0x2012, n) for n in (2, 3, 4))
        if node.read_u8(0x2012, 1) == st1:
            return st1, stages
    return st1, stages


def cmd_calibrate(args):
    """0x2011:00 = "CALI" 触发标定，轮询 0x2012 看进度。

    CANopen 模式下这是唯一的标定入口（没有串口菜单）。固件只在门极关闭、
    CiA 402 未使能时受理；标定期间电机自己转（相序/极对数、编码器零位、
    R/L/磁链），**期间不要发使能**（未标定会被 0x5530 拒绝并进 Fault）。
    """
    bus, node = open_node(args)
    try:
        try:
            state, _sw = node.state()
            if state == "operation-enabled":
                print("   先失能：当前 %s" % state)
                node.disable()
        except Exception:
            pass
        st0 = node.read_u8(0x2012, 1)
        if st0 == 1:
            print("  已经在标定中（0x2012:01=1），等它跑完再试")
            return 1
        print("写 0x2011:00 = \"CALI\"，开始标定…")
        try:
            node.write_u32(0x2011, CAL_SIGNATURE)
        except Exception as exc:
            print("  0x2011 写失败（%s）：固件可能没有标定入口（1.1.4 之前）" % exc)
            return 1
        t0 = time.time()
        # 写完立刻读到的 0x2012:01 可能是上一次留下的 2/3（镜像每 ~1 ms 才更新），
        # 必须先确认真的进了 running，否则会把"上一次已完成"当成本次结果
        deadline = t0 + args.start_timeout
        while True:
            st = node.read_u8(0x2012, 1)
            if st == 1:
                break
            if st == 3:
                print("  标定一开始就失败（0x2012:01=3）")
                return 1
            if time.time() > deadline:
                print("  没有进入标定中（0x2012:01=%d）：固件未受理——"
                      "门极是否已关、CiA 402 是否已失能？" % st)
                return 1
            time.sleep(0.02)
        last = None
        while True:
            st, stages = _cal_snapshot(node)
            key = (st, stages)
            if key != last:       # 状态或段进度变化都打（段进度是唯一的进度反馈）
                print("  %6.1f s  state=%d %-18s 段(相序/编码器/R-L)=%s"
                      % (time.time() - t0, st, CAL_STATE_NAMES.get(st, "?"),
                         "".join("+" if x else "-" for x in stages)))
                last = key
            if st != 1:
                break
            if (time.time() - t0) > args.timeout:
                print("  超时 %.0f s，仍在标定中（state=%d）" % (args.timeout, st))
                return 1
            time.sleep(0.2)
        ok = (st == 2)
        print("  判定：%s（用时 %.1f s）" % ("PASS" if ok else "FAIL", time.time() - t0))
        if ok:
            pre = node.read_u8(0x2000, 7)
            print("  0x2000:07 pre_calibrated = %d（已随标定一起存盘）" % pre)
            if pre != 1:
                print("  ⚠ pre_calibrated 不是 1：写 flash 可能失败，查 system.save_status")
                return 1
        else:
            print("  失败码看串口/SDO 日志；段标志显示停在哪一段")
        return 0 if ok else 1
    finally:
        bus.shutdown()


def resolve_target(args, mode, upr, rated_nm):
    field = MODE_ARGS[MODE_NAMES[mode]][0]
    if field == "pos":
        if args.pos_rev is not None:
            return int(round(args.pos_rev * upr))
        return int(args.pos_units or 0)
    if field == "vel":
        if args.vel_rpm is not None:
            return int(round(args.vel_rpm / 60.0 * upr))
        return int(args.vel_units or 0)
    if args.torque_nm is not None:
        return int(round(args.torque_nm * 1000.0 / rated_nm))
    return int(args.torque_pm or 0)


# ---------------------------------------------------------------- 自测
CHECKS = {"pass": 0, "fail": 0}


def check(name, cond, detail=""):
    if cond:
        CHECKS["pass"] += 1
        print("  [ OK ] %-38s %s" % (name, detail))
    else:
        CHECKS["fail"] += 1
        print("  [FAIL] %-38s %s" % (name, detail))
    return cond


def check_wire_format():
    """线上字面量（不依赖假从站实现，防止两边一起错）。"""
    print("[线上格式]")
    check("NMT = 0x000 / SYNC = 0x080", (NMT_ID, SYNC_ID) == (0x000, 0x080))
    check("TPDO1/TX_SDO/心跳 = 0x180/0x580/0x700 + node",
          (TX_PDO_BASE[0], TX_SDO_BASE, HB_BASE) == (0x180, 0x580, 0x700))
    check("RPDO1/RX_SDO = 0x200/0x600 + node",
          (RX_PDO_BASE[0], RX_SDO_BASE) == (0x200, 0x600))
    check("状态位掩码 0x6F，operation-enabled = 0x27", (SW_MASK & 0x27) == 0x27)
    check("状态表 8 个状态", len(SW_STATES) == 8)
    check("0x6041 operation-enabled 含 bit4 = 0x0037",
          (0x0200 | 0x0027 | 0x0010) == 0x0237)
    check("RPDO1 7 字节映射（控制字+模式+目标位置）",
          struct.pack("<HBi", 0x000F, 8, 0x11223344) == b"\x0f\x00\x08\x44\x33\x22\x11")
    check("TPDO1 7 字节映射", struct.pack("<Hbi", 0x0237, 8, 0x11223344)
          == b"\x37\x02\x08\x44\x33\x22\x11")


_EDS_COBID_NODEID = {
    (0x1014, 0): "$NODEID+0x80",
    (0x1200, 1): "$NODEID+0x600",
    (0x1200, 2): "$NODEID+0x580",
    (0x1400, 1): "$NODEID+0x200",
    (0x1401, 1): "$NODEID+0x300",
    (0x1402, 1): "$NODEID+0x400",
    (0x1403, 1): "$NODEID+0x500",
    (0x1800, 1): "$NODEID+0x180",
    (0x1801, 1): "$NODEID+0x280",
    (0x1802, 1): "$NODEID+0x380",
    (0x1803, 1): "$NODEID+0x80000480",
}


def check_eds_nodeid():
    """EDS 里的节点相关 COB-ID 必须用 $NODEID 表达式（主站组态会加节点号）。"""
    print("[EDS COB-ID]")
    path = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                         "..", "canopen", "robot_mc.eds"))
    ents = _parse_eds(path)
    for (idx, sub), want in sorted(_EDS_COBID_NODEID.items()):
        got = ents.get((idx, sub), {}).get("DefaultValue")
        check("0x%04X:%02d = %s" % (idx, sub, want), got == want, str(got))
    check("$NODEID+0x200 解析为节点相关 COB-ID",
          _eds_int("$NODEID+0x200", 5) == 0x205)


def _eds_header(path):
    sections = {}
    cur = None
    with open(path, encoding="utf-8", errors="replace") as f:
        for raw in f:
            line = raw.strip()
            if line.startswith("[") and line.endswith("]"):
                cur = line[1:-1]
                sections.setdefault(cur, {})
            elif cur and "=" in line:
                k, v = line.split("=", 1)
                sections[cur][k.strip()] = v.strip()
    return sections


def check_eds_version():
    """EDS 版本元数据由 od.json 的 device.eds_version/eds_date 生成。"""
    print("[EDS 版本]")
    root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    with open(os.path.join(root, "canopen", "od.json"), encoding="utf-8") as f:
        od = json.load(f)
    eds = _eds_header(os.path.join(root, "canopen", "robot_mc.eds"))
    info = od.get("device", {})
    ver = str(info.get("eds_version", ""))
    m = re.fullmatch(r"(\d+)\.(\d+)\.(\d+)", ver)
    check("od.json 有 SemVer eds_version", m is not None, ver)
    if m:
        fi = eds.get("FileInfo", {})
        check("EDS FileVersion/FileRevision = major/minor",
              (fi.get("FileVersion"), fi.get("FileRevision")) == (m.group(1), m.group(2)),
              "%s/%s" % (fi.get("FileVersion"), fi.get("FileRevision")))
        check("EDS Description 带完整版本", ("(EDS %s)" % ver) in fi.get("Description", ""))
    rev = int(info.get("revision", 1))
    check("EDS DeviceInfo RevisionNumber = device.revision",
          eds.get("DeviceInfo", {}).get("RevisionNumber") == str(rev))
    check("0x1018:03 default = device.revision",
          _parse_eds(os.path.join(root, "canopen", "robot_mc.eds")).get(
              (0x1018, 3), {}).get("DefaultValue") == str(rev))


def run_selftest():
    channel = "canopen_selftest"
    master_bus = can.Bus(interface="virtual", channel=channel)
    slave_bus = can.Bus(interface="virtual", channel=channel)
    slave = FakeSlave(slave_bus, node=1)
    slave.start()
    node = Node(master_bus, 1, timeout=0.5)
    try:
        print("[SDO / 身份]")
        node.nmt(NMT_START)
        time.sleep(0.02)
        check("SDO 上传 0x1000", node.read_u32(0x1000) == 0x00020192,
              "0x%08X" % node.read_u32(0x1000))
        check("SDO 分段上传字符串 0x1008", node.read_string(0x1008) == "robot_mc",
              node.read_string(0x1008))
        check("0x6502 支持 PP/PV/CSP/CSV/CST",
              node.read_u32(0x6502) & 0x385 == 0x385, "0x%04X" % node.read_u32(0x6502))
        check("0x608F = 65536/1", node.read_u32(0x608F, 1) == 65536)
        check("0x6091 = 1:1", (node.read_u32(0x6091, 1), node.read_u32(0x6091, 2)) == (1, 1))
        try:
            node.write_u32(0x6091, 1, 1)
            check("0x6091 只读拒绝写", False)
        except SdoAbort as e:
            check("0x6091 只读拒绝写 0x06010002", e.code == 0x06010002,
                  "0x%08X" % e.code)
        node.write_u32(0x6076, 5000)
        check("SDO 下载 + 读回", node.read_u32(0x6076) == 5000)
        try:
            node.read_u32(0x5555)
            check("未知对象 abort", False)
        except SdoAbort as e:
            check("未知对象 abort 0x06020000", e.code == 0x06020000, "0x%08X" % e.code)
        try:
            node.write_u32(0x1000, 1)
            check("只读对象拒绝写", False)
        except SdoAbort as e:
            check("只读对象拒绝写 0x06010002", e.code == 0x06010002, "0x%08X" % e.code)

        print("[NMT / 心跳 / PDO]")
        node.drain()
        check("心跳进入 operational", node.hb and node.hb[-1][0] == 5,
              str([s for s, _ in node.hb[-3:]]))
        node.tpdo.clear()
        for _ in range(5):
            node.sync()
            node.pump(0.02)
        tpdo1 = node.tpdo.get(1)
        check("SYNC 后收到 TPDO1", tpdo1 is not None)
        check("TPDO1 = 7 字节", tpdo1 is not None and len(tpdo1) == 7,
              "%d 字节" % (len(tpdo1) if tpdo1 else 0))
        check("TPDO2 收到", 2 in node.tpdo)

        print("[状态机走位]")
        node.set_mode(MODE_CSP)
        check("0x6061 回显 CSP", node.read_i8(0x6061) == MODE_CSP)
        node.write_u16(0x6040, CW_SHUTDOWN)
        check("Shutdown -> ready", (node.wait_state("ready-to-switch-on") & SW_MASK) == 0x21)
        node.write_u16(0x6040, CW_SWITCH_ON)
        check("Switch On -> switched-on",
              (node.wait_state("switched-on") & SW_MASK) == 0x23)
        node.write_u16(0x6040, CW_ENABLE_OP)
        sw = node.wait_state("operation-enabled")
        check("Enable Operation -> enabled", (sw & SW_MASK) == 0x27, "0x%04X" % sw)
        check("状态字 bit4 电压使能", bool(sw & 0x0010))
        node.write_u16(0x6040, CW_SWITCH_ON)
        check("Disable Operation -> switched-on",
              (node.wait_state("switched-on") & SW_MASK) == 0x23)
        node.write_u16(0x6040, CW_ENABLE_OP)
        node.wait_state("operation-enabled")
        node.write_i16(0x605A, 5)      # 选项 5~7 才进 Quick Stop Active
        node.write_u16(0x6040, CW_QUICK_STOP)
        check("Quick Stop(opt 5) -> quick-stop-active",
              (node.wait_state("quick-stop-active") & SW_MASK) == 0x07)
        node.write_u16(0x6040, CW_ENABLE_OP)
        check("Quick Stop 后可重新使能",
              (node.wait_state("operation-enabled") & SW_MASK) == 0x27)
        node.write_u16(0x6040, CW_DISABLE_VOLTAGE)
        check("Disable Voltage -> switch-on-disabled",
              (node.wait_state("switch-on-disabled") & SW_MASK) == 0x40)

        print("[五种模式的目标值]")
        node.write_i32(0x607A, 2 * 65536)
        node.enable(MODE_CSP)
        trace = node.stream(MODE_CSP, 3 * 65536, 0.05, 200.0)
        # 目标必须真的经 RPDO1 落到 0x607A：>= 比较在丢目标时会照样通过
        check("CSP 位置在动", len(trace) > 2 and trace[-1][1] > trace[0][1],
              "%d 帧，末位置 %d" % (len(trace), trace[-1][1] if trace else 0))
        check("CSP 目标经 RPDO1 落到 0x607A",
              slave.od.get((0x607A, 0), (None, None))[1] == 3 * 65536,
              str(slave.od.get((0x607A, 0))))
        node.disable()
        for mode, obj, val in ((MODE_CSV, 0x60FF, 65536), (MODE_PV, 0x60FF, 65536),
                               (MODE_CST, 0x6071, 100), (MODE_PP, 0x607A, 65536)):
            node.enable(mode)
            trace = node.stream(mode, val, 0.03, 200.0)
            check("%s 使能并出帧" % MODE_NAMES[mode].upper(), len(trace) > 0,
                  "%d 帧" % len(trace))
            node.disable()

        print("[故障 -> 复位]")
        node.set_mode(0)                     # 不支持的 0
        node.write_u16(0x6040, CW_SHUTDOWN)
        node.wait_state("ready-to-switch-on")
        node.write_u16(0x6040, CW_SWITCH_ON)
        node.wait_state("switched-on")
        node.write_u16(0x6040, CW_ENABLE_OP)
        sw = node.wait_state("fault", timeout=2.0)
        check("不支持的 0x6060 -> Fault", (sw & SW_MASK) == 0x08, "0x%04X" % sw)
        check("0x603F = 0x5530", node.read_u16(0x603F) == 0x5530,
              "0x%04X" % node.read_u16(0x603F))
        check("收到 EMCY 0x5530", any(c == 0x5530 for c, _r in node.emcy),
              str(node.emcy[-2:]))
        node.fault_reset()
        check("故障复位 -> switch-on-disabled",
              (node.state()[1] & SW_MASK) == 0x40)
        check("复位后 0x603F 清 0", node.read_u16(0x603F) == 0)
    finally:
        slave.stop = True
        slave.join(timeout=2.0)
        master_bus.shutdown()
        slave_bus.shutdown()


def cmd_selftest(args):
    if can is None:
        raise SystemExit("需要 python-can：pip install python-can")
    check_wire_format()
    check_eds_nodeid()
    check_eds_version()
    run_selftest()
    print("\n%d 通过 / %d 失败" % (CHECKS["pass"], CHECKS["fail"]))
    return 0 if CHECKS["fail"] == 0 else 1


# ---------------------------------------------------------------- main
def add_overrides(sp):
    """让 --node/--rate/--duration/--state-timeout/--fake 写在子命令后面也生效。"""
    sp.add_argument("--node", type=int, default=argparse.SUPPRESS, help="节点号")
    sp.add_argument("--state-timeout", type=float, default=argparse.SUPPRESS,
                    help="状态迁移等待秒数")
    sp.add_argument("--rate", type=float, default=argparse.SUPPRESS,
                    help="周期发送频率 Hz")
    sp.add_argument("--duration", type=float, default=argparse.SUPPRESS,
                    help="动作持续时间 s")
    sp.add_argument("--fake", action="store_true", default=argparse.SUPPRESS,
                    help="本机起假从站（自测用）")


def build_parser():
    p = argparse.ArgumentParser(
        description="CANopen (CiA 301) / CiA 402 台架工具",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog="先 python tools/canopen_test.py selftest 自检，再上台架。")
    p.add_argument("--interface", default="slcan",
                   help="python-can 接口：slcan|pcan|socketcan|virtual…（默认 slcan）")
    p.add_argument("--channel", default=None, help="COM12 / PCAN_USBBUS1 / can0 …")
    p.add_argument("--bitrate", type=int, default=1000000, help="默认 1 Mbit/s")
    p.add_argument("--node", type=int, default=1, help="节点号（config.can_id）")
    p.add_argument("--timeout", type=float, default=0.5, help="单帧等待秒数")
    p.add_argument("--state-timeout", type=float, default=3.0, help="状态迁移等待秒数")
    p.add_argument("--rate", type=float, default=200.0, help="周期发送频率 Hz")
    p.add_argument("--duration", type=float, default=2.0, help="动作持续时间 s")
    p.add_argument("--fake", action="store_true",
                   help="在本机 virtual 总线上起一台假从站（自测/演示，不需要硬件）")
    sub = p.add_subparsers(dest="cmd")

    sub.add_parser("selftest", help="virtual 总线帧级自测（不需要硬件）").set_defaults(fn=cmd_selftest)
    sub.add_parser("scan", help="扫 1..127 节点").set_defaults(fn=cmd_scan)
    sub.add_parser("pdo", help="读身份/单位并观察 SYNC 后的 TPDO").set_defaults(fn=cmd_pdo)
    sub.add_parser("timing", help="读 0x200C 的 ISR 预算").set_defaults(fn=cmd_timing)
    oc = sub.add_parser("odcheck", help="EDS 默认值 vs 设备实测 逐对象比对")
    oc.add_argument("--eds", default="canopen/robot_mc.eds", help="EDS 文件")
    oc.add_argument("--all", action="store_true", help="连可写(rw)对象也比对")
    oc.add_argument("--dry-run", action="store_true", help="只解析 EDS，不连设备")
    oc.set_defaults(fn=cmd_odcheck)
    b = sub.add_parser("bus", help="读 0x200F 的 CAN 总线诊断（错误被动/丢帧）")
    b.add_argument("--duration", type=float, default=0.0,
                   help="观察这么久再读一次，给出增量（秒）")
    b.set_defaults(fn=cmd_bus)
    sub.add_parser("fault-reset", help="发送故障复位").set_defaults(fn=cmd_fault_reset)

    c = sub.add_parser("calibrate", help="写 0x2011:00=CALI 触发标定并轮询 0x2012")
    add_overrides(c)
    c.add_argument("--timeout", type=float, default=180.0, help="等标定结束的最长秒数")
    c.add_argument("--start-timeout", type=float, default=5.0,
                   help="写完 CALI 后等它进入 running 的秒数")
    c.set_defaults(fn=cmd_calibrate)

    d = sub.add_parser("walk", help="状态机全走位")
    d.add_argument("--mode", type=int, default=MODE_CSP,
                   choices=sorted(MODE_NAMES), help="走位时用的模式（默认 CSP）")
    add_overrides(d)
    d.set_defaults(fn=cmd_walk)

    n = sub.add_parser("nmt", help="NMT 命令")
    n.add_argument("action", choices=["start", "stop", "preop", "reset-node", "reset-comm"])
    add_overrides(n)
    n.set_defaults(fn=cmd_nmt)

    h = sub.add_parser("heartbeat", help="观察心跳/EMCY")
    add_overrides(h)
    h.set_defaults(fn=cmd_heartbeat)

    r = sub.add_parser("sdo-read", help="SDO 上传")
    r.add_argument("index", type=lambda s: int(s, 0))
    r.add_argument("sub", type=lambda s: int(s, 0), nargs="?", default=0)
    add_overrides(r)
    r.set_defaults(fn=cmd_sdo_read)

    w = sub.add_parser("sdo-write", help="SDO 下载（自动读回校验）")
    w.add_argument("index", type=lambda s: int(s, 0))
    w.add_argument("sub", type=lambda s: int(s, 0))
    w.add_argument("value", type=float)
    w.add_argument("--size", type=int, choices=[1, 2, 4], default=4)
    w.add_argument("--float32", action="store_true", dest="float32")
    add_overrides(w)
    w.set_defaults(fn=cmd_sdo_write)

    for name, (field, mode) in MODE_ARGS.items():
        m = sub.add_parser(name, help="%s 模式（%d）" % (name.upper(), mode))
        if field == "pos":
            m.add_argument("--pos-rev", type=float, dest="pos_rev")
            m.add_argument("--pos-units", type=int, dest="pos_units")
        elif field == "vel":
            m.add_argument("--vel-rpm", type=float, dest="vel_rpm")
            m.add_argument("--vel-units", type=int, dest="vel_units")
        else:
            m.add_argument("--torque-nm", type=float, dest="torque_nm")
            m.add_argument("--torque-pm", type=int, dest="torque_pm")
        add_overrides(m)
        m.set_defaults(fn=lambda a, _m=mode: cmd_move(a, _m), mode=mode)
    return p


def _maybe_start_fake(args):
    """`--fake`：同一条命令也能在没有硬件时跑通（virtual 总线 + 假从站）。"""
    if not getattr(args, "fake", False) or args.cmd == "selftest":
        return None
    if can is None:
        raise SystemExit("需要 python-can：pip install python-can")
    args.interface = "virtual"
    args.channel = args.channel or "canopen_fake"
    bus = can.Bus(interface="virtual", channel=args.channel)
    slave = FakeSlave(bus, args.node)
    slave.start()
    slave._bus = bus
    return slave


def main(argv=None):
    parser = build_parser()
    args = parser.parse_args(argv)
    if not getattr(args, "cmd", None):
        parser.print_help()
        return 1
    slave = _maybe_start_fake(args)
    try:
        return args.fn(args) or 0
    except SdoAbort as e:
        print("[FAIL] %s" % e)
        return 1
    except Timeout as e:
        print("[FAIL] %s" % e)
        return 1
    except KeyboardInterrupt:
        print("\n中断")
        return 130
    finally:
        if slave is not None:
            slave.stop = True
            slave.join(timeout=1.0)
            slave._bus.shutdown()


if __name__ == "__main__":
    sys.exit(main())
