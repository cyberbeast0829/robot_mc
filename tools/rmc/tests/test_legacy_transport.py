"""LEGACY 合成描述符 + CSP/CSV 帧的回归测试（不需要硬件）。"""

import struct
import time

import pytest

from rmc import legacy, motion
from rmc.device import Device
from rmc.errors import EpError
from rmc.legacy import LegacyLink

NODE = 1

VALUES = {
    legacy.VAR_POSITION: 1.5,
    legacy.VAR_VELOCITY: 2.5,
    legacy.VAR_I_Q: 0.2,
    legacy.VAR_I_D: 0.1,
    legacy.VAR_TORQUE: 0.3,
    legacy.VAR_V_BUS: 24.0,
    legacy.VAR_V_Q: 1.0,
    legacy.VAR_V_D: 0.5,
    legacy.VAR_I_A: 1.0,
    legacy.VAR_I_B: 2.0,
    legacy.VAR_I_C: 3.0,
    legacy.VAR_THETA_ELEC: 0.7,
    legacy.VAR_FW_INT: 0.0,
    legacy.VAR_FAULT: 0.0,
    legacy.VAR_P_MAX: 12.5,
    legacy.VAR_V_MAX: 30.0,
    legacy.VAR_KP_MAX: 500.0,
    legacy.VAR_KD_MAX: 5.0,
    legacy.VAR_I_MAX: 12.0,
    legacy.VAR_KT: 0.03,
    legacy.VAR_GR: 9.0,
    legacy.VAR_CAN_TIMEOUT: 100.0,
    legacy.VAR_VERSION: 1.01,
    legacy.VAR_MODE: 0.0,
}


class FakeLegacyBus(object):
    def __init__(self):
        self.replies = []
        self.sent = []

    def _reply(self, data):
        self.replies.append((legacy.can_id(legacy.OP_TELEMETRY, NODE),
                             struct.pack("<ff", data[0], data[1])))

    def send(self, ident, data, extended=False):
        data = bytes(data)
        self.sent.append((ident, data, bool(extended)))
        opcode = (ident >> 7) & 0xF
        if opcode == legacy.OP_READ_VARS:
            a = VALUES.get(data[0], float("nan"))
            b = VALUES.get(data[1], float("nan")) if len(data) > 1 else float("nan")
            self._reply((a, b))
        elif opcode == legacy.OP_SET_REPLY_FORMAT:
            self._reply((VALUES[legacy.VAR_POSITION], VALUES[legacy.VAR_VELOCITY]))
        elif opcode in (legacy.OP_SET_PV, legacy.OP_SET_GAINS, legacy.OP_SET_TFF,
                        legacy.OP_POS_CONTROL, legacy.OP_VEL_CONTROL,
                        legacy.OP_TORQUE_CONTROL, legacy.OP_CURRENT_CONTROL):
            self._reply((VALUES[legacy.VAR_POSITION], VALUES[legacy.VAR_VELOCITY]))
        elif opcode == legacy.OP_CONTROL and data:
            if data[0] == legacy.CTRL_MOTOR:
                VALUES[legacy.VAR_MODE] = 2.0
            elif data[0] == legacy.CTRL_MENU:
                VALUES[legacy.VAR_MODE] = 0.0

    def recv(self, timeout=0):
        if not self.replies:
            return None
        return self.replies.pop(0)

    def close(self):
        pass


def _device():
    bus = FakeLegacyBus()
    link = LegacyLink(bus=bus, node_id=NODE, timeout=0.2)
    dev = Device(link=link)
    dev.fetch_descriptor()
    return dev, link, bus


def test_legacy_tree_and_commands():
    dev, link, bus = _device()
    assert len(dev.endpoints) >= 30
    assert dev.read("telemetry.position") == 1.5
    assert dev.read("telemetry.mode") == 0
    assert dev.read("telemetry.gate_drive") is False
    assert dev.read("config.i_max") == 12.0
    assert dev.read("system.fw_version_major") == 1
    assert dev.read("system.fw_version_minor") == 1
    # CAN_VAR_VERSION 只有 major + 0.01*minor：不要伪造 revision=0
    assert "system.fw_version_revision" not in dev.by_name
    from rmc.shell import _firmware_string
    assert _firmware_string(dev.info()) == "1.1.x"

    assert dev.write("command.p_des", 0.5) is None
    assert bus.sent[-1][0] == legacy.can_id(legacy.OP_SET_PV, NODE)
    assert struct.unpack("<ff", bus.sent[-1][1]) == (0.5, 0.0)

    assert dev.write("command.v_des", 1.25) is None
    assert struct.unpack("<ff", bus.sent[-1][1]) == (0.5, 1.25)

    assert dev.write("command.t_ff", 0.3) is None
    assert struct.unpack("<f", bus.sent[-1][1])[0] == pytest.approx(0.3)

    dev.call("action.motor_mode")
    assert bus.sent[-1][1] == bytes([legacy.CTRL_MOTOR])
    assert dev.read("telemetry.gate_drive") is True
    dev.call("action.idle_mode")
    assert bus.sent[-1][1] == bytes([legacy.CTRL_MENU])

    with pytest.raises(EpError):
        dev.write("telemetry.position", 1.0)


def test_legacy_motion_csp_frames():
    dev, link, bus = _device()
    values = dict(VALUES)
    try:
        rc = motion.run(dev, "csp", position=0.5, velocity=60.0, current=3.0,
                        duration=0.05, rate=200.0, enable=True, log=lambda *a: None)
        assert rc == 0
    finally:
        VALUES.update(values)

    controls = [data[0] for ident, data, _ext in bus.sent
                if ((ident >> 7) & 0xF) == legacy.OP_CONTROL and data]
    assert legacy.CTRL_MOTOR in controls
    assert controls[-1] == legacy.CTRL_MENU

    pos_frames = [data for ident, data, _ext in bus.sent
                  if ((ident >> 7) & 0xF) == legacy.OP_POS_CONTROL]
    assert pos_frames
    deg, rpm, amps = struct.unpack("<fhh", pos_frames[0])
    assert deg == pytest.approx(180.0)
    assert rpm == 60
    assert amps == 30          # 3.0 A -> 0.1 A/bit


def test_legacy_motion_csv_frames():
    dev, link, bus = _device()
    values = dict(VALUES)
    try:
        motion.run(dev, "csv", velocity=-30.0, current=2.0,
                   duration=0.03, rate=200.0, enable=True, log=lambda *a: None)
    finally:
        VALUES.update(values)
    vel_frames = [data for ident, data, _ext in bus.sent
                  if ((ident >> 7) & 0xF) == legacy.OP_VEL_CONTROL]
    assert vel_frames
    rpm, amps = struct.unpack("<ff", vel_frames[0])
    assert rpm == pytest.approx(-30.0)
    assert amps == pytest.approx(2.0)


def test_legacy_motion_torque_current_frames_are_little_endian():
    dev, link, bus = _device()
    values = dict(VALUES)
    try:
        motion.run(dev, "torque", torque=0.18, duration=0.03, rate=200.0,
                   enable=True, log=lambda *a: None)
        motion.run(dev, "current", current=2.0, duration=0.03, rate=200.0,
                   enable=True, log=lambda *a: None)
    finally:
        VALUES.update(values)

    torque_frames = [data for ident, data, _ext in bus.sent
                     if ((ident >> 7) & 0xF) == legacy.OP_TORQUE_CONTROL]
    current_frames = [data for ident, data, _ext in bus.sent
                      if ((ident >> 7) & 0xF) == legacy.OP_CURRENT_CONTROL]
    assert torque_frames and current_frames
    # 0.18 N·m 输出轴 / GR 9 = 0.02 N·m 电机端
    assert struct.unpack("<f", torque_frames[0])[0] == pytest.approx(0.02)
    assert struct.unpack("<f", current_frames[0])[0] == pytest.approx(2.0)


def test_legacy_dry_run_does_not_enable():
    dev, link, bus = _device()
    before = len(bus.sent)
    motion.run(dev, "csp", position=0.1, duration=1.0, rate=10.0,
               enable=False, log=lambda *a: None)
    # 只读检查会读参数（READ_VARS），但不发控制/命令帧
    control_ops = {legacy.OP_SET_PV, legacy.OP_SET_GAINS, legacy.OP_SET_TFF,
                   legacy.OP_POS_CONTROL, legacy.OP_VEL_CONTROL,
                   legacy.OP_TORQUE_CONTROL, legacy.OP_CURRENT_CONTROL,
                   legacy.OP_CONTROL}
    assert not any(((ident >> 7) & 0xF) in control_ops
                   for ident, _data, _ext in bus.sent[before:])
