"""LEGACY / CANopen 恢复出厂帧的回归测试（python-can virtual 总线）。"""

import struct
import threading
import time

import can
import pytest

from rmc import canopen, cli, legacy
from rmc.errors import EpError
from rmc.transport.can import PyCanBus


def _wait_for(predicate, timeout=1.0):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if predicate():
            return True
        time.sleep(0.005)
    return predicate()


class _FakeLegacy(threading.Thread):
    def __init__(self, bus, node=1, mode=0.0):
        super().__init__(daemon=True)
        self.bus = bus
        self.node = node
        self.mode = mode
        self.commands = []
        self._halted = False

    def stop(self):
        self._halted = True
        self.join(timeout=2.0)

    def run(self):
        read_id = (legacy.OP_READ_VARS << 7) | self.node
        control_id = (legacy.OP_CONTROL << 7) | self.node
        reply_id = (legacy.OP_TELEMETRY << 7) | self.node
        while not self._halted:
            msg = self.bus.recv(0.002)
            if msg is None:
                continue
            data = bytes(msg.data)
            if msg.arbitration_id == read_id and data == bytes([legacy.VAR_MODE]):
                payload = struct.pack("<ff", float(self.mode), float("nan"))
                self.bus.send(can.Message(arbitration_id=reply_id,
                                          is_extended_id=False, data=payload))
            elif msg.arbitration_id == control_id and data:
                self.commands.append(data[0])


class _FakeCanopen(threading.Thread):
    def __init__(self, bus, node=1):
        super().__init__(daemon=True)
        self.bus = bus
        self.node = node
        self.status = 0x0027        # operation enabled
        self.writes = []
        self._halted = False

    def stop(self):
        self._halted = True
        self.join(timeout=2.0)

    def _reply(self, index, sub, value):
        padding = 4 - len(value)
        command = 0x43 | (padding << 2)       # expedited, size indicated
        data = bytes([command, index & 0xFF, (index >> 8) & 0xFF, sub]) \
            + value + b"\x00" * padding
        self.bus.send(can.Message(arbitration_id=0x580 + self.node,
                                  is_extended_id=False, data=data))

    def _ack(self, index, sub):
        self.bus.send(can.Message(arbitration_id=0x580 + self.node,
                                  is_extended_id=False,
                                  data=bytes([0x60, index & 0xFF, (index >> 8) & 0xFF,
                                              sub, 0, 0, 0, 0])))

    def run(self):
        while not self._halted:
            msg = self.bus.recv(0.002)
            if msg is None or msg.arbitration_id != 0x600 + self.node:
                continue
            data = bytes(msg.data)
            command = data[0]
            index = data[1] | (data[2] << 8)
            sub = data[3]
            if command == 0x40:               # upload
                if index == canopen.OBJ_STATUSWORD:
                    self._reply(index, sub, struct.pack("<H", self.status))
                else:
                    self.bus.send(can.Message(
                        arbitration_id=0x580 + self.node, is_extended_id=False,
                        data=bytes([0x80, index & 0xFF, (index >> 8) & 0xFF, sub,
                                    0x00, 0x00, 0x02, 0x06])))
                continue
            size = {0x2F: 1, 0x2B: 2, 0x27: 3, 0x23: 4}.get(command)
            if size is None:
                continue
            value = data[4:4 + size]
            self.writes.append((index, sub, bytes(value)))
            if index == canopen.OBJ_CONTROLWORD and value == b"\x00\x00":
                self.status = 0x0040
            self._ack(index, sub)


def _pair(channel, fake_cls):
    slave_bus = can.Bus(interface="virtual", channel=channel)
    fake = fake_cls(slave_bus)
    fake.start()
    client = PyCanBus("virtual", channel, 1000000, False, 5000000)
    return client, fake, slave_bus


def test_legacy_factory_reset_sends_menu_then_erase():
    client, fake, slave_bus = _pair("rmc_legacy_erase", _FakeLegacy)
    try:
        legacy.factory_reset(client, 1, "erase")
        # CONTROL 没有应答：给从站线程一点时间把第二帧收进列表
        assert _wait_for(lambda: len(fake.commands) >= 2)
        assert fake.commands == [legacy.CTRL_MENU, legacy.CTRL_ERASE_CONFIG]
    finally:
        client.close()
        fake.stop()
        slave_bus.shutdown()


def test_legacy_factory_reset_defaults():
    client, fake, slave_bus = _pair("rmc_legacy_defaults", _FakeLegacy)
    try:
        legacy.factory_reset(client, 1, "defaults")
        assert _wait_for(lambda: len(fake.commands) >= 2)
        assert fake.commands == [legacy.CTRL_MENU, legacy.CTRL_RESET_CONFIG]
    finally:
        client.close()
        fake.stop()
        slave_bus.shutdown()


def test_legacy_refuses_when_not_in_menu():
    client, fake, slave_bus = _pair("rmc_legacy_motor", _FakeLegacy)
    fake.mode = 2.0                         # MOTOR_MODE
    try:
        with pytest.raises(EpError, match="MENU_MODE"):
            legacy.factory_reset(client, 1, "erase")
        assert legacy.CTRL_ERASE_CONFIG not in fake.commands
    finally:
        client.close()
        fake.stop()
        slave_bus.shutdown()


def test_canopen_erase_disables_then_writes_erase_signature():
    client, fake, slave_bus = _pair("rmc_canopen_erase", _FakeCanopen)
    try:
        canopen.factory_reset(client, 1, "erase")
        assert (canopen.OBJ_CONTROLWORD, 0, b"\x00\x00") in fake.writes
        assert (canopen.OBJ_ERASE_CONFIG, 0,
                struct.pack("<I", canopen.SDO_SIGNATURE_ERASE)) in fake.writes
    finally:
        client.close()
        fake.stop()
        slave_bus.shutdown()


def test_canopen_defaults_writes_load_signature():
    client, fake, slave_bus = _pair("rmc_canopen_defaults", _FakeCanopen)
    try:
        canopen.factory_reset(client, 1, "defaults")
        assert (canopen.OBJ_RESTORE_DEFAULTS, 1,
                struct.pack("<I", canopen.SDO_SIGNATURE_LOAD)) in fake.writes
    finally:
        client.close()
        fake.stop()
        slave_bus.shutdown()


def test_cli_legacy_erase_config_uses_raw_path():
    slave_bus = can.Bus(interface="virtual", channel="rmc_cli_legacy")
    fake = _FakeLegacy(slave_bus)
    fake.start()
    try:
        rc = cli.main(["erase-config", "--yes", "--protocol", "legacy",
                       "--interface", "virtual", "--channel", "rmc_cli_legacy",
                       "--can-id", "1", "--no-verify"])
        assert rc == 0
        assert _wait_for(lambda: len(fake.commands) >= 2)
        assert fake.commands == [legacy.CTRL_MENU, legacy.CTRL_ERASE_CONFIG]
    finally:
        fake.stop()
        slave_bus.shutdown()


def test_cli_canopen_defaults_uses_raw_path():
    slave_bus = can.Bus(interface="virtual", channel="rmc_cli_canopen")
    fake = _FakeCanopen(slave_bus)
    fake.start()
    try:
        rc = cli.main(["factory-reset", "--yes", "--defaults",
                       "--protocol", "canopen", "--interface", "virtual",
                       "--channel", "rmc_cli_canopen", "--can-id", "1",
                       "--no-verify"])
        assert rc == 0
        assert (canopen.OBJ_RESTORE_DEFAULTS, 1,
                struct.pack("<I", canopen.SDO_SIGNATURE_LOAD)) in fake.writes
    finally:
        fake.stop()
        slave_bus.shutdown()


def test_canopen_abort_is_reported():
    class _AbortSlave(_FakeCanopen):
        def run(self):
            while not self._halted:
                msg = self.bus.recv(0.002)
                if msg is None or msg.arbitration_id != 0x600 + self.node:
                    continue
                data = bytes(msg.data)
                self.bus.send(can.Message(
                    arbitration_id=0x580 + self.node, is_extended_id=False,
                    data=bytes([0x80, data[1], data[2], data[3],
                                0x00, 0x00, 0x02, 0x06])))

    client, fake, slave_bus = _pair("rmc_canopen_abort", _AbortSlave)
    try:
        with pytest.raises(EpError, match="SDO abort"):
            canopen.read_u16(client, 1, canopen.OBJ_STATUSWORD)
    finally:
        client.close()
        fake.stop()
        slave_bus.shutdown()
