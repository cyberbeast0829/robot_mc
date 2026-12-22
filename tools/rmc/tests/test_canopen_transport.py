"""CANopen 合成描述符 + SDO（含分段）+ CSP RPDO/SYNC 的回归测试。"""

import struct

import pytest

from rmc import canopen, motion
from rmc.canopen import CanopenLink
from rmc.device import Device

NODE = 7
UNITS = 65536


class FakeCanopenBus(object):
    """够用的 SDO server + CiA 402 状态机 + 默认 RPDO/TPDO。"""

    def __init__(self):
        self.replies = []
        self.sent = []
        self.values = {
            (0x1000, 0): struct.pack("<I", 0x00020192),
            (0x1018, 4): struct.pack("<I", 0x12345678),
            (0x2000, 1): struct.pack("<f", 11.0),
            (0x2000, 2): struct.pack("<f", 0.03),
            (0x2000, 3): struct.pack("<f", 0.4),
            (0x2000, 4): struct.pack("<f", 2.1e-5),
            (0x2000, 8): struct.pack("<f", 9.0),
            (0x2000, 9): struct.pack("<f", 12.0),
            (0x2001, 1): struct.pack("<i", -123),
            (0x2001, 2): struct.pack("<i", 456),
            (0x2001, 3): struct.pack("<i", 1),
            (0x2008, 1): struct.pack("<f", 2000.0),
            (0x2008, 2): struct.pack("<f", 0.23),
            (0x2008, 3): struct.pack("<f", 0.29),
            (0x2008, 4): struct.pack("<f", 0.11),
            (0x2008, 5): struct.pack("<f", 0.12),
            (0x2008, 6): struct.pack("<f", 12.5),
            (0x2008, 7): struct.pack("<f", 50.0),
            (0x2008, 8): struct.pack("<f", 20.0),
            (0x200B, 1): struct.pack("<h", 250),      # 25.0 °C
            (0x200B, 2): struct.pack("<h", 240),
            (0x200B, 3): struct.pack("<h", 12),       # 1.2 A
            (0x200B, 4): struct.pack("<I", 24000),    # 24.0 V
            (0x603F, 0): struct.pack("<H", 0),
            (0x6040, 0): struct.pack("<H", 0),
            (0x6041, 0): struct.pack("<H", 0x21),
            (0x6060, 0): struct.pack("<b", 0),
            (0x6061, 0): struct.pack("<b", 8),
            (0x6064, 0): struct.pack("<i", UNITS),
            (0x606C, 0): struct.pack("<i", 0),
            (0x6071, 0): struct.pack("<h", 0),
            (0x6073, 0): struct.pack("<H", 1000),
            (0x6075, 0): struct.pack("<I", 4000),     # 4.0 A
            (0x6076, 0): struct.pack("<I", 3600),     # 3.6 N·m
            (0x6077, 0): struct.pack("<h", 0),
            (0x607A, 0): struct.pack("<i", UNITS),
            (0x607F, 0): struct.pack("<I", 655360),
            (0x608F, 1): struct.pack("<I", UNITS),
            (0x608F, 2): struct.pack("<I", 1),
            (0x60FF, 0): struct.pack("<i", 0),
        }
        self.actions = []
        self.rpdo = []
        self.status = 0x21
        self.mode = 8
        self.syncs = 0
        self.pending_upload = None
        self.pending_download = None

    # -- 发送 -------------------------------------------------------------

    def send(self, ident, data, extended=False):
        data = bytes(data)
        self.sent.append((ident, data, bool(extended)))
        if ident == canopen.NMT_ID and len(data) >= 2:
            if data[0] == canopen.NMT_START:
                self.status = 0x21
            return
        if ident == canopen.SYNC_ID:
            self.syncs += 1
            self._send_tpdo()
            return
        if canopen.RX_RPDO1_BASE <= ident <= canopen.RX_RPDO3_BASE + 0x7F:
            self._rpdo(ident, data)
            return
        if canopen.RX_SDO_BASE <= ident <= canopen.RX_SDO_BASE + 0x7F:
            self._sdo(ident - canopen.RX_SDO_BASE, data)

    def _rpdo(self, ident, data):
        self.rpdo.append((ident, data))
        if len(data) >= 7:
            cw, _mode = struct.unpack_from("<HB", data, 0)
            self._set_controlword(cw)
            if ident == canopen.RX_RPDO1_BASE + NODE:
                target = struct.unpack_from("<i", data, 3)[0]
                self.values[(0x607A, 0)] = struct.pack("<i", target)
                self.values[(0x6064, 0)] = struct.pack("<i", target)

    def _set_controlword(self, cw):
        self.values[(0x6040, 0)] = struct.pack("<H", cw)
        if cw == 0:
            self.status = 0x21
        elif cw == 0x06:
            self.status = 0x21
        elif cw == 0x07:
            self.status = 0x23
        elif cw == 0x0F:
            self.status = 0x27
        self.values[(0x6041, 0)] = struct.pack("<H", self.status)

    def _send_tpdo(self):
        pos = struct.unpack("<i", self.values[(0x6064, 0)])[0]
        vel = struct.unpack("<i", self.values[(0x606C, 0)])[0]
        torque = struct.unpack("<h", self.values[(0x6077, 0)])[0]
        self.replies.append((canopen.TX_TPDO1_BASE + NODE,
                             struct.pack("<HBi", self.status, self.mode, pos)))
        self.replies.append((canopen.TX_TPDO2_BASE + NODE,
                             struct.pack("<Hih", self.status, vel, torque)))

    # -- SDO --------------------------------------------------------------

    def _reply(self, data):
        self.replies.append((canopen.TX_SDO_BASE + NODE, bytes(data)))

    def _sdo(self, node, data):
        cmd = data[0]
        index = data[1] | (data[2] << 8)
        sub = data[3]
        if cmd == 0x40:
            if index == 0x100A:
                text = b"1.1.2"
                self._reply(bytes([0x41, 0x0A, 0x10, 0x00]) + struct.pack("<I", len(text)))
                self.pending_upload = (0, text)
                return
            value = self.values.get((index, sub), b"\x00\x00\x00\x00")
            command = {1: 0x4F, 2: 0x4B, 4: 0x43}.get(len(value), 0x43)
            self._reply(bytes([command, index & 0xFF, (index >> 8) & 0xFF, sub])
                        + value.ljust(4, b"\x00"))
        elif (cmd & 0xE0) == 0x60 and self.pending_upload is not None:
            pos, text = self.pending_upload
            toggle = (cmd >> 4) & 1
            chunk = text[pos:pos + 7]
            pos += len(chunk)
            last = pos >= len(text)
            unused = 7 - len(chunk) if last else 0
            self._reply(bytes([(toggle << 4) | (unused << 1) | (1 if last else 0)])
                        + chunk.ljust(7, b"\x00"))
            self.pending_upload = None if last else (pos, text)
        elif cmd == 0x21:
            self.pending_download = (index, sub, bytearray())
            self._reply(bytes([0x60, index & 0xFF, (index >> 8) & 0xFF, sub, 0, 0, 0, 0]))
        elif (cmd & 0xE0) == 0x00 and self.pending_download is not None:
            index, sub, buf = self.pending_download
            toggle = (cmd >> 4) & 1
            last = bool(cmd & 1)
            unused = (cmd >> 1) & 7
            buf.extend(data[1:8 - unused] if last else data[1:8])
            self._reply(bytes([0x20 | (toggle << 4), 0, 0, 0, 0, 0, 0, 0]))
            if last:
                self._store(index, sub, bytes(buf))
                self.pending_download = None
        elif cmd in (0x2F, 0x2B, 0x27, 0x23):
            length = {0x2F: 1, 0x2B: 2, 0x27: 3, 0x23: 4}[cmd]
            self._store(index, sub, data[4:4 + length])
            self._reply(bytes([0x60, index & 0xFF, (index >> 8) & 0xFF, sub, 0, 0, 0, 0]))

    def _store(self, index, sub, value):
        self.values[(index, sub)] = value
        if (index, sub) == (0x6040, 0):
            self._set_controlword(struct.unpack("<H", value)[0])
        elif (index, sub) == (0x6060, 0):
            self.mode = struct.unpack("<b", value)[0]
        elif (index, sub) == (0x1010, 1):
            self.actions.append("save")
        elif (index, sub) == (0x1011, 1):
            self.actions.append("reset")
        elif (index, sub) == (0x2010, 0):
            self.actions.append("erase")
        elif (index, sub) == (0x2011, 0):
            self.actions.append("calibrate")

    def recv(self, timeout=0):
        if not self.replies:
            return None
        return self.replies.pop(0)

    def close(self):
        pass


def _device():
    bus = FakeCanopenBus()
    link = CanopenLink(bus=bus, node_id=NODE, timeout=0.2)
    dev = Device(link=link)
    dev.fetch_descriptor()
    return dev, link, bus


def test_canopen_tree_aliases_and_sdo():
    dev, link, bus = _device()
    assert dev.read("system.serial_number") == 0x12345678
    assert dev.read("system.fw_version_major") == 1
    assert dev.read("system.fw_version_minor") == 1
    assert dev.read("system.fw_version_revision") == 2
    assert dev.read("config.ppairs") == pytest.approx(11.0)
    assert dev.read("config.gr") == pytest.approx(9.0)
    assert dev.read("config.i_max") == pytest.approx(12.0)
    assert dev.read("config.i_bw") == pytest.approx(2000.0)
    assert dev.read("config.l_q") == pytest.approx(2.1e-5)
    assert dev.read("config.e_zero") == -123
    assert dev.read("config.m_zero") == 456
    assert dev.read("config.phase_order") == 1
    assert dev.read("config.vel_gain") == pytest.approx(12.5)
    assert dev.read("config.pos_gain") == pytest.approx(20.0)
    assert dev.read("telemetry.current_k_d") == pytest.approx(0.23)
    assert dev.read("od.x2000.gear_ratio") == pytest.approx(9.0)
    assert dev.read("telemetry.position") == pytest.approx(6.283185307179586, rel=1e-6)
    assert dev.read("telemetry.v_bus") == pytest.approx(24.0)
    assert dev.read("telemetry.mos_temp") == pytest.approx(25.0)
    assert dev.read("telemetry.gate_drive") is False

    assert dev.write("config.vel_gain", 20.0) == pytest.approx(20.0)
    assert dev.write("config.pos_gain", 30.0) == pytest.approx(30.0)
    assert struct.unpack("<f", bus.values[(0x2008, 6)])[0] == pytest.approx(20.0)
    assert struct.unpack("<f", bus.values[(0x2008, 8)])[0] == pytest.approx(30.0)
    persist = {ep["name"] for ep in dev.persist_endpoints()}
    assert {"config.i_bw", "config.vel_gain", "config.vel_integrator_gain",
            "config.pos_gain"} <= persist

    dev.call("action.save")
    assert bus.actions[-1] == "save"
    dev.call("action.erase_config")
    assert bus.actions[-1] == "erase"
    dev.call("action.calibrate")
    assert bus.actions[-1] == "calibrate"
    assert bus.values[(0x2011, 0)] == struct.pack("<I", canopen.SDO_SIGNATURE_CALIBRATE)
    dev.call("action.nmt_stop")
    assert bus.sent[-1][0] == canopen.NMT_ID
    assert bus.sent[-1][1] == bytes([canopen.NMT_STOP, NODE])


def test_canopen_segmented_string_and_download():
    dev, link, bus = _device()
    # read_string 走分段上传
    assert canopen.read_string(bus, NODE, 0x100A, 0, 0.2) == "1.1.2"
    # 分段下载到 0x1008（8 字节）
    canopen.download(bus, NODE, 0x1008, 0, b"abcdefgh", timeout=0.2)
    assert bus.values[(0x1008, 0)] == b"abcdefgh"


def test_canopen_motion_csp_rpdo_and_sync():
    dev, link, bus = _device()
    rc = motion.run(dev, "csp", position=0.25, velocity=30.0, current=4.0,
                    duration=0.06, rate=100.0, enable=True, log=lambda *a: None)
    assert rc == 0
    assert bus.syncs >= 3

    rpdo = [data for ident, data in bus.rpdo
            if ident == canopen.RX_RPDO1_BASE + NODE]
    assert rpdo
    cw, mode, target = struct.unpack_from("<HBi", rpdo[0], 0)
    assert cw == 0x000F
    assert mode == canopen.MODE_CSP
    assert target == int(round(0.25 * UNITS))

    # 使能时写了速度限幅、电流限幅、目标位置；结束时失能
    assert struct.unpack("<I", bus.values[(0x607F, 0)])[0] == int(round(30 / 60 * UNITS))
    assert struct.unpack("<H", bus.values[(0x6073, 0)])[0] == 1000
    assert struct.unpack("<i", bus.values[(0x607A, 0)])[0] == int(round(0.25 * UNITS))
    assert struct.unpack("<H", bus.values[(0x6040, 0)])[0] == 0
    assert bus.status == 0x21


def test_canopen_motion_dry_run_no_frames():
    dev, link, bus = _device()
    before = len(bus.sent)
    motion.run(dev, "csv", velocity=10.0, duration=1.0, rate=10.0,
               enable=False, log=lambda *a: None)
    # 只读检查会发 SDO，但不会发 RPDO/SYNC/控制字
    assert not any(ident in (canopen.SYNC_ID,) or
                   canopen.RX_RPDO1_BASE <= ident <= canopen.RX_RPDO3_BASE + 0x7F
                   for ident, _data, _ext in bus.sent[before:])
