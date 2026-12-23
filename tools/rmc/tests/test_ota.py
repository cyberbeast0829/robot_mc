"""`rmc.ota` 的回归测试：假 OpenBootloader 跑在 python-can virtual 总线上。

协议照 `Core/Src` 之外的 OpenBootloader（独立仓库）：11-bit 标准帧、500 kbit/s、
握手 ID 0x128；擦除/写入/读取/跳转的问答顺序与 tools/blcan.py 一致。
"""

import threading

import can
import pytest

from fake_device import PARAMS, FakeDevice
from rmc import ota
from rmc.device import Device
from rmc.errors import EpError
from rmc.transport.can import PyCanBus, SlcanBus, SlcanDisconnected

ACK = 0x79


class FakeBootloader:
    """最小 OpenBootloader：只实现 upgrade 流程用到的命令。"""

    def __init__(self, bus, size=0x80000, layout=None,
                 nack_repeated_sync=False):
        self.bus = bus
        self.memory = bytearray(b"\xFF" * size)
        self.synced = False
        self.nack_repeated_sync = nack_repeated_sync
        self.erased_pages = []
        self.ignore_erase_pages = set()
        self.erase_attempts = 0
        self.writes = []
        self.go_addr = None
        self.fail_first_erase = False
        self.corrupt_reads = False
        self.drop_next_write = False
        self.drop_next_read = False
        self.go_away_after_write_drop = False
        self.extended_frames = 0
        self._erase_pending = None
        self._erase_pages = []
        self._write_pending = None
        self._stop = False
        self._thread = threading.Thread(target=self._run, daemon=True)

    def start(self):
        self._thread.start()
        return self

    def stop(self):
        self._stop = True
        self._thread.join(timeout=2.0)

    def _send(self, can_id, data):
        self.bus.send(can.Message(arbitration_id=can_id, is_extended_id=False,
                                  data=data))

    def _run(self):
        while not self._stop:
            frame = self.bus.recv(0.002)
            if frame is None:
                continue
            if frame.is_extended_id:
                self.extended_frames += 1
                continue
            self._handle(frame.arbitration_id, bytes(frame.data))

    def _handle(self, can_id, data):
        if can_id == ota.SYNC_ID and data[:1] == bytes([ota.SYNC_BYTE]):
            if self.synced and self.nack_repeated_sync:
                # N32 OpenBootloader 在协议检测完成后会把再次收到的 SYNC 当成
                # 未知命令，回 NACK；这仍然是有效的“bootloader 在线”应答。
                self._send(can_id, bytes([ota.NACK]))
                return
            self.synced = True
            self._send(can_id, bytes([ACK]))
            return
        if not self.synced:
            return

        if can_id == ota.CMD_ERASE_MEMORY and self._erase_pending is None \
                and len(data) == 2:
            self.erase_attempts += 1
            if self.fail_first_erase and self.erase_attempts == 1:
                # 台架现象：第一个 erase 掉出升级模式，不回 ACK
                self.synced = False
                return
            self._erase_pending = (data[0] << 8) | data[1]
            self._erase_pages = []
            self._send(can_id, bytes([ACK]))     # start
            self._send(can_id, bytes([ACK]))     # list request
            return

        if can_id == ota.CMD_ERASE_MEMORY and self._erase_pending is not None:
            count = self._erase_pending
            for index in range(0, 2 * count, 2):
                page = (data[index] << 8) | data[index + 1]
                self.erased_pages.append(page)
                if page in self.ignore_erase_pages:
                    continue
                start = page * ota.PAGE_SIZE
                self.memory[start:start + ota.PAGE_SIZE] = b"\xFF" * ota.PAGE_SIZE
            self._erase_pending = None
            self._send(can_id, bytes([ACK]))     # end
            return

        if can_id == ota.CMD_WRITE_MEMORY and self._write_pending is None \
                and len(data) == 5:
            if self.drop_next_write:
                # 台架现象：bootloader 掉出升级模式，命令没人应答
                self.drop_next_write = False
                self.synced = False
                if self.go_away_after_write_drop:
                    self._stop = True     # 连 SYNC 也不再回（跳去跑坏镜像了）
                return
            self._write_pending = {
                "addr": int.from_bytes(data[:4], "big"),
                "size": data[4] + 1,
                "data": bytearray(),
            }
            self._send(can_id, bytes([ACK]))
            return

        if can_id == ota.CMD_WRITE_MEMORY and self._write_pending is not None:
            pending = self._write_pending
            need = pending["size"] - len(pending["data"])
            pending["data"].extend(data[:need])
            if len(pending["data"]) >= pending["size"]:
                start = pending["addr"] - ota.FLASH_BASE
                self.memory[start:start + pending["size"]] = pending["data"]
                self.writes.append((pending["addr"], bytes(pending["data"])))
                self._write_pending = None
                self._send(can_id, bytes([ACK]))
            return

        if can_id == ota.CMD_READ_MEMORY and len(data) == 5:
            if self.drop_next_read:
                # 台架现象：读回时丢帧/掉出升级模式 → 客户端超时
                self.drop_next_read = False
                self.synced = False
                return
            address = int.from_bytes(data[:4], "big")
            size = data[4] + 1
            self._send(can_id, bytes([ACK]))
            start = address - ota.FLASH_BASE
            chunk = bytearray(self.memory[start:start + size])
            if self.corrupt_reads and chunk:
                chunk[-1] ^= 0xFF
            for offset in range(0, size, 8):
                part = bytes(chunk[offset:offset + 8])
                if len(part) < 8:
                    part += b"\xFF" * (8 - len(part))
                self._send(can_id, part)
            self._send(can_id, bytes([ACK]))
            return

        if can_id == ota.CMD_GO and len(data) == 4:
            self.go_addr = int.from_bytes(data, "big")
            self._send(can_id, bytes([ACK]))
            self._send(can_id, bytes([ACK]))


def _bus(channel):
    return PyCanBus("virtual", channel, ota.BOOTLOADER_BITRATE)


MODE_EP = 21
ENTER_BOOT_EP = 22
IDLE_EP = 23


def _mode_params(mode=2):
    params = dict(PARAMS)
    params[ENTER_BOOT_EP] = ("action.enter_bootloader_mode", "function", "rw", None)
    params[IDLE_EP] = ("action.idle_mode", "function", "rw", None)
    params[MODE_EP] = ("telemetry.mode", "uint8", "r", mode)
    return params


class ModeAwareDevice(FakeDevice):
    """action.idle_mode 会把 telemetry.mode 置 0（像真固件那样关门极）。"""

    def _param_read(self, src, seq, data):
        ep = (data[1] << 8) | data[2]
        if self.params[ep][0] == "action.idle_mode":
            self.values[MODE_EP] = 0
        super()._param_read(src, seq, data)


def _spanning_image(size=0x2100):
    return bytes((index * 7 + 3) & 0xFF for index in range(size))


def _intel_hex_record(kind, address, data):
    payload = bytes([len(data), (address >> 8) & 0xFF, address & 0xFF, kind]) + data
    checksum = (-sum(payload)) & 0xFF
    return ":" + (payload + bytes([checksum])).hex().upper()


def _write_gapped_hex(path, base, chunks):
    """chunks = [(offset, data), ...]；offset 之间可以有空隙。"""
    whole, low = divmod(base, 0x10000)
    lines = [_intel_hex_record(0x04, 0, bytes([(whole >> 8) & 0xFF, whole & 0xFF]))]
    for offset, data in chunks:
        lines.append(_intel_hex_record(0x00, low + offset, data))
    lines.append(":00000001FF")
    path.write_text("\n".join(lines) + "\n", encoding="ascii")
    return str(path)


def _write_hex(path, base, data):
    return _write_gapped_hex(
        path, base, [(offset, data[offset:offset + 16])
                     for offset in range(0, len(data), 16)])


# ---- 镜像与页 ------------------------------------------------------------


def test_load_firmware_bin_requires_address(tmp_path):
    path = tmp_path / "fw.bin"
    path.write_bytes(b"\x01\x02")
    with pytest.raises(EpError):
        ota.load_firmware(str(path))
    segments = ota.load_firmware(str(path), ota.APP_BASE)
    assert segments[0].address == ota.APP_BASE
    assert segments[0].data == b"\x01\x02"


def test_load_firmware_intel_hex(tmp_path):
    data = bytes(range(1, 40))
    path = _write_hex(tmp_path / "fw.hex", ota.APP_BASE, data)
    segments = ota.load_firmware(path)
    assert [(segment.address, segment.data) for segment in segments] == \
        [(ota.APP_BASE, data)]
    merged = ota.load_firmware(path, ota.APP_BASE)
    assert merged[0].data == data


def test_pages_cover_image_spanning_two_pages():
    segments = [ota.FirmwareSegment(ota.APP_BASE, bytes(0x2100))]
    assert ota.pages_for(segments) == [4, 5]


@pytest.mark.parametrize("address,size", [
    (ota.APP_BASE - 1, 16),          # 压到 bootloader
    (ota.APP_END - 8, 16),           # 压到配置页 A
    (ota.FLASH_BASE, 0x8000 + 16),   # 整段 bootloader
])
def test_validate_image_rejects_dangerous_ranges(address, size):
    with pytest.raises(EpError):
        ota.validate_image([ota.FirmwareSegment(address, bytes(size))])


def test_parse_page_list():
    assert ota.parse_page_list("4, 5,0x06") == [4, 5, 6]


def test_validate_pages_only_allows_app_area():
    ota.validate_pages([4, 30, 61])
    for bad in (0, 3, 62, 63, 100):
        with pytest.raises(EpError):
            ota.validate_pages([bad])


# ---- slcan 11-bit 帧 -----------------------------------------------------


def test_slcan_standard_frame_encoding():
    bus = SlcanBus.__new__(SlcanBus)      # 不打开串口，只测编码/解析
    bus.fd = False
    assert bus._frame(0x128, b"\x7f", extended=False) == "t12817F"
    assert bus._frame(0x128, b"\x7f") == "T0000012817F"
    assert SlcanBus._parse("t12817F") == (0x128, b"\x7f")
    assert SlcanBus._parse("T0000012817F") == (0x128, b"\x7f")
    assert SlcanBus._parse("t000100") == (0x000, b"\x00")
    with pytest.raises(EpError):
        bus._frame(0x1234, b"\x7f", extended=False)


# ---- 完整升级 ------------------------------------------------------------


def test_upgrade_writes_verifies_and_goes(tmp_path):
    channel = "rmc_ota_upgrade"
    device_bus = can.Bus(interface="virtual", channel=channel)
    fake = FakeBootloader(device_bus).start()
    image = _spanning_image()
    path = tmp_path / "fw.bin"
    path.write_bytes(image)
    client_bus = _bus(channel)
    messages = []
    try:
        result = ota.upgrade(str(path), bus=client_bus, verify=True,
                             timeout=0.5, log=messages.append)
    finally:
        client_bus.close()
        fake.stop()
        device_bus.shutdown()

    assert result["bytes"] == len(image)
    assert result["pages"] == [4, 5]
    assert result["verified"] is True
    assert result["go_addr"] == ota.APP_BASE
    assert fake.go_addr == ota.APP_BASE
    assert fake.extended_frames == 0          # 全部是 11-bit 标准帧
    start = ota.APP_BASE - ota.FLASH_BASE
    assert bytes(fake.memory[start:start + len(image)]) == image
    assert any("bootloader 握手成功" in message for message in messages)
    assert any("校验" in message for message in messages)


def test_upgrade_hex_keeps_file_addresses_across_gaps(tmp_path):
    """回归：.hex 里有空洞时不能压平（压平后从空洞起所有字节都写错 8 字节）。"""
    channel = "rmc_ota_hex_gap"
    device_bus = can.Bus(interface="virtual", channel=channel)
    fake = FakeBootloader(device_bus).start()
    first = bytes(range(16))
    second = bytes(range(0x80, 0x90))
    path = _write_gapped_hex(tmp_path / "fw.hex", ota.APP_BASE,
                             [(0, first), (0x20, second)])
    client_bus = _bus(channel)
    try:
        result = ota.upgrade(str(path), bus=client_bus, timeout=0.5)
    finally:
        client_bus.close()
        fake.stop()
        device_bus.shutdown()

    start = ota.APP_BASE - ota.FLASH_BASE
    assert result["bytes"] == len(first) + len(second)
    assert result["verified"] is True
    assert bytes(fake.memory[start:start + 0x10]) == first
    assert bytes(fake.memory[start + 0x10:start + 0x20]) == b"\xFF" * 0x10
    assert bytes(fake.memory[start + 0x20:start + 0x30]) == second


@pytest.mark.parametrize("pages", ([0], [3], [62], [63]))
def test_upgrade_rejects_erase_pages_outside_app_area(tmp_path, pages):
    channel = "rmc_ota_pages_guard"
    device_bus = can.Bus(interface="virtual", channel=channel)
    fake = FakeBootloader(device_bus).start()
    path = tmp_path / "fw.bin"
    path.write_bytes(bytes(16))
    client_bus = _bus(channel)
    try:
        with pytest.raises(EpError) as info:
            ota.upgrade(str(path), bus=client_bus, erase="pages", pages=pages,
                        verify=False, timeout=0.5)
        assert "App 区" in str(info.value)
        assert fake.erased_pages == []        # bootloader / 配置页一行都没擦
    finally:
        client_bus.close()
        fake.stop()
        device_bus.shutdown()


def test_upgrade_retries_write_after_bootloader_dropout(tmp_path):
    """写入途中断线（bootloader 掉出升级模式）：重新握手后重试当前块。"""
    channel = "rmc_ota_write_retry"
    device_bus = can.Bus(interface="virtual", channel=channel)
    fake = FakeBootloader(device_bus).start()
    fake.drop_next_write = True
    image = bytes(range(256)) * 2
    path = tmp_path / "fw.bin"
    path.write_bytes(image)
    client_bus = _bus(channel)
    messages = []
    try:
        result = ota.upgrade(str(path), bus=client_bus, timeout=0.2,
                             log=messages.append)
    finally:
        client_bus.close()
        fake.stop()
        device_bus.shutdown()
    start = ota.APP_BASE - ota.FLASH_BASE
    assert result["verified"] is True
    assert bytes(fake.memory[start:start + len(image)]) == image
    assert any("重新握手成功" in message for message in messages)


def test_upgrade_retries_verify_block_after_read_timeout(tmp_path):
    """回读校验超时（台架上的 "期望 ID 0x000, 0x011"）：重新握手后重试该块。"""
    channel = "rmc_ota_read_retry"
    device_bus = can.Bus(interface="virtual", channel=channel)
    fake = FakeBootloader(device_bus).start()
    fake.drop_next_read = True
    image = bytes(range(128))
    path = tmp_path / "fw.bin"
    path.write_bytes(image)
    client_bus = _bus(channel)
    messages = []
    try:
        result = ota.upgrade(str(path), bus=client_bus, timeout=0.2,
                             log=messages.append)
    finally:
        client_bus.close()
        fake.stop()
        device_bus.shutdown()
    start = ota.APP_BASE - ota.FLASH_BASE
    assert result["verified"] is True
    assert bytes(fake.memory[start:start + len(image)]) == image
    assert any("校验 0x" in message and "重试" in message for message in messages)


def test_upgrade_reports_left_bootloader_hint(tmp_path):
    """bootloader 真的走了（连 SYNC 都不回）时给出 rmc recover 的提示。"""
    channel = "rmc_ota_went_away"
    device_bus = can.Bus(interface="virtual", channel=channel)
    fake = FakeBootloader(device_bus).start()
    fake.drop_next_write = True
    fake.go_away_after_write_drop = True
    path = tmp_path / "fw.bin"
    path.write_bytes(bytes(64))
    client_bus = _bus(channel)
    try:
        with pytest.raises(EpError) as info:
            ota.upgrade(str(path), bus=client_bus, timeout=0.15, sync_attempts=1)
        assert "rmc recover" in str(info.value)
    finally:
        client_bus.close()
        device_bus.shutdown()


def test_upgrade_rejects_image_below_app_area(tmp_path):
    channel = "rmc_ota_bad_image"
    device_bus = can.Bus(interface="virtual", channel=channel)
    fake = FakeBootloader(device_bus).start()
    path = tmp_path / "fw.bin"
    path.write_bytes(b"\x00" * 32)
    client_bus = _bus(channel)
    try:
        with pytest.raises(EpError):
            ota.upgrade(str(path), bus=client_bus, addr=ota.FLASH_BASE, timeout=0.5)
        assert fake.erased_pages == []        # 一行都没擦
    finally:
        client_bus.close()
        fake.stop()
        device_bus.shutdown()


def test_upgrade_retries_sync_after_first_erase_timeout(tmp_path):
    """台架现象：进 bootloader 后第一个 erase ACK 超时 → 重新握手再擦。"""
    channel = "rmc_ota_erase_retry"
    device_bus = can.Bus(interface="virtual", channel=channel)
    fake = FakeBootloader(device_bus).start()
    fake.fail_first_erase = True
    image = bytes(range(256)) * 4
    path = tmp_path / "fw.bin"
    path.write_bytes(image)
    client_bus = _bus(channel)
    messages = []
    try:
        result = ota.upgrade(str(path), bus=client_bus, timeout=0.2,
                             erase_timeout=0.3, log=messages.append)
    finally:
        client_bus.close()
        fake.stop()
        device_bus.shutdown()

    assert fake.erase_attempts == 2
    assert result["verified"] is True
    assert any("擦除失败" in message for message in messages)
    start = ota.APP_BASE - ota.FLASH_BASE
    assert bytes(fake.memory[start:start + len(image)]) == image


def test_upgrade_fails_when_readback_differs(tmp_path):
    channel = "rmc_ota_verify_fail"
    device_bus = can.Bus(interface="virtual", channel=channel)
    fake = FakeBootloader(device_bus).start()
    fake.corrupt_reads = True
    path = tmp_path / "fw.bin"
    path.write_bytes(bytes(0x100))
    client_bus = _bus(channel)
    try:
        with pytest.raises(EpError) as info:
            ota.upgrade(str(path), bus=client_bus, timeout=0.5)
        assert "校验失败" in str(info.value)
        assert fake.go_addr is None           # 校验失败不跳转
    finally:
        client_bus.close()
        fake.stop()
        device_bus.shutdown()


def test_wait_for_sync_finds_powering_bootloader():
    channel = "rmc_ota_wait_sync"
    device_bus = can.Bus(interface="virtual", channel=channel)
    fake = FakeBootloader(device_bus).start()
    client_bus = _bus(channel)
    try:
        assert ota.wait_for_sync(client_bus, 1.0, timeout=0.2) is True
    finally:
        client_bus.close()
        fake.stop()
        device_bus.shutdown()


def test_repeated_sync_nack_means_bootloader_already_in_command_mode():
    channel = "rmc_ota_repeated_sync_nack"
    device_bus = can.Bus(interface="virtual", channel=channel)
    fake = FakeBootloader(device_bus, nack_repeated_sync=True).start()
    client_bus = _bus(channel)
    messages = []
    client = ota.Bootloader(client_bus, timeout=0.2, log=messages.append)
    try:
        client.sync()       # first handshake: ACK
        client.sync()       # N32 bootloader in command mode: NACK, still valid
    finally:
        client_bus.close()
        fake.stop()
        device_bus.shutdown()
    assert any("SYNC 返回 NACK" in message for message in messages)


def test_wait_for_sync_times_out_without_device():
    channel = "rmc_ota_wait_sync_empty"
    device_bus = can.Bus(interface="virtual", channel=channel)
    client_bus = _bus(channel)
    try:
        assert ota.wait_for_sync(client_bus, 0.3, timeout=0.1) is False
    finally:
        client_bus.close()
        device_bus.shutdown()


# ---- 命令行 --------------------------------------------------------------

def _run_cli(argv):
    import io
    from contextlib import redirect_stderr, redirect_stdout

    from rmc.cli import main

    out, err = io.StringIO(), io.StringIO()
    with redirect_stdout(out), redirect_stderr(err):
        code = main(argv)
    return code, out.getvalue(), err.getvalue()


def _cli_flash(channel, path, *extra):
    code, output, _err = _run_cli(["--interface", "virtual", "--channel", channel,
                                   "flash", str(path), "--no-enter", "--no-check",
                                   *extra])
    return code, output


def test_cli_flash_no_enter(tmp_path):
    channel = "rmc_ota_cli"
    device_bus = can.Bus(interface="virtual", channel=channel)
    fake = FakeBootloader(device_bus).start()
    image = bytes(range(255))
    path = tmp_path / "fw.bin"
    path.write_bytes(image)
    try:
        code, output = _cli_flash(channel, path, "--go-addr", "0")
    finally:
        fake.stop()
        device_bus.shutdown()
    assert code == 0
    assert "升级完成" in output
    start = ota.APP_BASE - ota.FLASH_BASE
    assert bytes(fake.memory[start:start + len(image)]) == image
    assert fake.go_addr is None          # --go-addr 0 = 不跳转


def test_cli_flash_falls_back_to_bootloader_when_app_unreachable(tmp_path, monkeypatch):
    """上次升级失败后设备停在 bootloader：flash 不能卡在“连 App”上。"""
    channel = "rmc_ota_cli_fallback"
    device_bus = can.Bus(interface="virtual", channel=channel)
    fake = FakeBootloader(device_bus, nack_repeated_sync=True).start()
    image = bytes(range(64))
    path = tmp_path / "fw.bin"
    path.write_bytes(image)
    monkeypatch.setattr("rmc.cli.connect", lambda **kwargs: (_ for _ in ()).throw(
        EpError("设备没有回应描述符请求")))
    try:
        code, out, _err = _run_cli(
            ["--interface", "virtual", "--channel", channel, "flash", str(path),
             "--no-check", "--go-addr", "0"])
    finally:
        fake.stop()
        device_bus.shutdown()
    assert code == 0
    assert "连不上 App" in out
    start = ota.APP_BASE - ota.FLASH_BASE
    assert bytes(fake.memory[start:start + len(image)]) == image


def test_cli_recover_flashes_device_stuck_in_bootloader(tmp_path):
    channel = "rmc_ota_cli_recover"
    device_bus = can.Bus(interface="virtual", channel=channel)
    fake = FakeBootloader(device_bus, nack_repeated_sync=True).start()
    image = bytes(range(96))
    path = tmp_path / "fw.bin"
    path.write_bytes(image)
    try:
        code, out, _err = _run_cli(
            ["--interface", "virtual", "--channel", channel, "recover", str(path),
             "--wait", "2", "--no-check", "--go-addr", "0"])
    finally:
        fake.stop()
        device_bus.shutdown()
    assert code == 0
    assert "恢复模式" in out and "升级完成" in out
    start = ota.APP_BASE - ota.FLASH_BASE
    assert bytes(fake.memory[start:start + len(image)]) == image


def test_cli_recover_without_firmware_stops_in_bootloader():
    channel = "rmc_ota_cli_recover_only"
    device_bus = can.Bus(interface="virtual", channel=channel)
    fake = FakeBootloader(device_bus).start()
    try:
        code, out, _err = _run_cli(
            ["--interface", "virtual", "--channel", channel, "recover",
             "--wait", "2"])
    finally:
        fake.stop()
        device_bus.shutdown()
    assert code == 0
    assert "bootloader 已接管" in out
    assert fake.writes == []          # 只握手，没写 flash
    assert fake.go_addr is None


def test_cli_recover_times_out_with_hint():
    channel = "rmc_ota_cli_recover_none"
    device_bus = can.Bus(interface="virtual", channel=channel)
    try:
        code, _out, err = _run_cli(
            ["--interface", "virtual", "--channel", channel, "recover",
             "--wait", "0.4"])
    finally:
        device_bus.shutdown()
    assert code == 2
    assert "恢复提示" in err


def test_cli_flash_requires_pages_for_pages_mode(tmp_path):
    from rmc.cli import build_parser, cmd_flash

    path = tmp_path / "fw.bin"
    path.write_bytes(bytes(16))
    args = build_parser().parse_args(["flash", str(path), "--erase", "pages"])
    with pytest.raises(EpError):
        cmd_flash(args)


def test_cli_flash_socketcan_needs_two_step_when_bitrates_differ(tmp_path):
    """socketcan 的速率归内核管：App(1M) → bootloader(500k) 必须分两步。"""
    from rmc.cli import build_parser, cmd_flash

    path = tmp_path / "fw.bin"
    path.write_bytes(bytes(16))
    args = build_parser().parse_args(
        ["flash", str(path), "--interface", "socketcan", "--channel", "can0"])
    with pytest.raises(EpError) as info:
        cmd_flash(args)
    message = str(info.value)
    assert "ip link" in message and "--no-enter" in message


def test_cli_flash_socketcan_same_bitrate_skips_two_step_guard(tmp_path, monkeypatch):
    from rmc.cli import build_parser, cmd_flash

    path = tmp_path / "fw.bin"
    path.write_bytes(bytes(16))
    args = build_parser().parse_args(
        ["flash", str(path), "--interface", "socketcan", "--channel", "can0",
         "--bitrate", "500000"])
    monkeypatch.setattr("rmc.cli.connect", lambda **kwargs: (_ for _ in ()).throw(
        EpError("连接点已到，测试到此为止")))
    with pytest.raises(EpError) as info:
        cmd_flash(args)
    assert "ip link" not in str(info.value)


# ---- 进 bootloader 的状态机 ----------------------------------------------

def test_enter_bootloader_idles_motor_mode_first():
    channel = "rmc_ota_enter_idle"
    device_bus = can.Bus(interface="virtual", channel=channel)
    fake = ModeAwareDevice(device_bus, False, params=_mode_params(2)).start()
    device = None
    messages = []
    try:
        device = Device(can_interface="virtual", can_channel=channel, timeout=0.5)
        device.fetch_descriptor()
        ota.enter_bootloader(device, log=messages.append)
        assert fake.actions == ["idle_mode", "enter_bootloader_mode"]
        assert fake.values[MODE_EP] == 0
        assert any("idle_mode" in message for message in messages)
    finally:
        if device is not None:
            device.close()
        fake.stop()
        device_bus.shutdown()


def test_enter_bootloader_refuses_during_calibration():
    channel = "rmc_ota_enter_cal"
    device_bus = can.Bus(interface="virtual", channel=channel)
    fake = ModeAwareDevice(device_bus, False, params=_mode_params(1)).start()
    device = None
    try:
        device = Device(can_interface="virtual", can_channel=channel, timeout=0.5)
        device.fetch_descriptor()
        with pytest.raises(EpError) as info:
            ota.enter_bootloader(device)
        assert "标定" in str(info.value)
        assert fake.actions == []
    finally:
        if device is not None:
            device.close()
        fake.stop()
        device_bus.shutdown()


# ---- 交互 shell ----------------------------------------------------------

def test_shell_flash_without_connected_device_uses_cli_channel(tmp_path):
    """变砖恢复：shell 里没有设备时用 connect_kwargs 的通道刷已在 bootloader 的板子。"""
    from rmc import shell

    channel = "rmc_shell_flash_recovery"
    device_bus = can.Bus(interface="virtual", channel=channel)
    fake = FakeBootloader(device_bus, nack_repeated_sync=True).start()
    session = shell.ShellSession(
        connect_kwargs={"interface": "virtual", "channel": channel})
    namespace = shell.build_namespace(session, lambda: {})
    image = bytes(range(32))
    path = tmp_path / "fw.bin"
    path.write_bytes(image)
    try:
        with pytest.raises(EpError):
            namespace["flash"](str(path))           # 没有设备时不能 enter
        result = namespace["flash"](str(path), enter=False, go_addr=0)
    finally:
        fake.stop()
        device_bus.shutdown()
    assert result["verified"] is True
    start = ota.APP_BASE - ota.FLASH_BASE
    assert bytes(fake.memory[start:start + len(image)]) == image


def test_shell_flash_enters_bootloader_and_disconnects(tmp_path, monkeypatch):
    from fake_device import PARAMS, FakeDevice
    from rmc import shell
    from rmc.device import Device
    from rmc.transport.can import CanBusManager

    monkeypatch.setattr(ota, "RESET_SETTLE", 0.0)
    params = dict(PARAMS)
    params[21] = ("action.enter_bootloader_mode", "function", "rw", None)

    channel = "rmc_shell_flash"
    app_bus = can.Bus(interface="virtual", channel=channel)
    boot_bus = can.Bus(interface="virtual", channel=channel)
    app = FakeDevice(app_bus, False, params=params).start()
    fake = FakeBootloader(boot_bus).start()
    manager = CanBusManager()
    image = bytes(range(64)) * 3
    path = tmp_path / "fw.bin"
    path.write_bytes(image)
    try:
        device = Device(link=manager.link(interface="virtual", channel=channel,
                                          timeout=0.5))
        device.fetch_descriptor()
        session = shell.ShellSession(can_manager=manager)
        name, _registered, _added = session.register(device)
        live = {}
        namespace = shell.build_namespace(session, lambda: live)
        assert name == "m0"

        result = namespace["flash"](str(path), go_addr=0)

        assert app.actions == ["enter_bootloader_mode"]
        assert result["bytes"] == len(image)
        assert session.snapshot() == []          # 升级期间全部断开（名称保留）
        start = ota.APP_BASE - ota.FLASH_BASE
        assert bytes(fake.memory[start:start + len(image)]) == image
    finally:
        manager.close()
        app.stop()
        fake.stop()
        app_bus.shutdown()
        boot_bus.shutdown()


# ---- 恢复出厂：擦两页配置 -------------------------------------------------

def test_config_pages_are_the_two_sectors_after_app():
    assert list(ota.CONFIG_PAGES) == [62, 63]
    assert ota.CONFIG_BASE == 0x0807C000
    assert ota.CONFIG_END == 0x08080000
    assert ota.CONFIG_END - ota.CONFIG_BASE == 2 * ota.PAGE_SIZE


def test_erase_config_pages_touches_only_config_sectors():
    channel = "rmc_ota_erase_config"
    device_bus = can.Bus(interface="virtual", channel=channel)
    fake = FakeBootloader(device_bus).start()
    fake.memory[0x1000] = 0xAA                      # bootloader 区标记
    app = ota.APP_BASE - ota.FLASH_BASE
    fake.memory[app] = 0x55                         # App 区标记
    client_bus = _bus(channel)
    try:
        result = ota.erase_config_pages(client_bus, go_addr=ota.APP_BASE,
                                        log=lambda _message: None)
    finally:
        client_bus.close()
        fake.stop()
        device_bus.shutdown()
    assert fake.erased_pages == [62, 63]
    assert result["pages"] == [62, 63]
    assert result["verified"] is True
    assert result["go_addr"] == ota.APP_BASE
    start = ota.CONFIG_BASE - ota.FLASH_BASE
    assert set(fake.memory[start:]) == {0xFF}       # 两页配置全 FF
    assert fake.memory[0x1000] == 0xAA              # bootloader 没动
    assert fake.memory[app] == 0x55                 # App 没动
    assert fake.go_addr == ota.APP_BASE


def test_erase_config_pages_reports_bootloader_that_refuses_config_pages():
    channel = "rmc_ota_erase_config_refused"
    device_bus = can.Bus(interface="virtual", channel=channel)
    fake = FakeBootloader(device_bus).start()
    fake.ignore_erase_pages = {62, 63}              # 只允许 App 区的 bootloader
    start = ota.CONFIG_BASE - ota.FLASH_BASE
    fake.memory[start:] = b"\x00" * (ota.CONFIG_END - ota.CONFIG_BASE)
    client_bus = _bus(channel)
    try:
        with pytest.raises(EpError) as info:
            ota.erase_config_pages(client_bus, log=lambda _message: None)
    finally:
        client_bus.close()
        fake.stop()
        device_bus.shutdown()
    assert "没有被擦掉" in str(info.value)
    assert "J-Link" in str(info.value)


def test_cli_erase_config_requires_yes():
    code, _out, err = _run_cli(
        ["--interface", "virtual", "--channel", "rmc_ota_cli_erase_config_no",
         "erase-config"])
    assert code == 2
    assert "--yes" in err


def test_cli_erase_config_from_bootloader():
    channel = "rmc_ota_cli_erase_config"
    device_bus = can.Bus(interface="virtual", channel=channel)
    fake = FakeBootloader(device_bus, nack_repeated_sync=True).start()
    try:
        code, out, _err = _run_cli(
            ["--interface", "virtual", "--channel", channel, "erase-config",
             "--yes", "--no-enter", "--wait", "2", "--no-check"])
    finally:
        fake.stop()
        device_bus.shutdown()
    assert code == 0
    assert fake.erased_pages == [62, 63]
    assert fake.go_addr == ota.APP_BASE
    assert "已擦除配置页" in out


def test_cli_erase_config_falls_back_when_app_unreachable(monkeypatch):
    channel = "rmc_ota_cli_erase_config_fallback"
    device_bus = can.Bus(interface="virtual", channel=channel)
    fake = FakeBootloader(device_bus, nack_repeated_sync=True).start()
    monkeypatch.setattr("rmc.cli.connect", lambda **kwargs: (_ for _ in ()).throw(
        EpError("设备没有回应描述符请求")))
    try:
        code, out, _err = _run_cli(
            ["--interface", "virtual", "--channel", channel, "erase-config",
             "--yes", "--wait", "2", "--no-check"])
    finally:
        fake.stop()
        device_bus.shutdown()
    assert code == 0
    assert "连不上 App" in out
    assert fake.erased_pages == [62, 63]


def test_cli_erase_config_socketcan_needs_two_step():
    """socketcan 的速率归内核管：不能一条命令从 App 速率切到 bootloader 500k。"""
    code, _out, err = _run_cli(
        ["--interface", "socketcan", "--channel", "can0", "erase-config",
         "--yes"])
    assert code == 2
    assert "ip link" in err
    assert "erase-config --yes --no-enter" in err


def test_cli_erase_config_socketcan_no_enter_skips_guard(monkeypatch):
    """--no-enter 时内核已经是 500 kbit/s（bootloader），不应再拦。"""
    monkeypatch.setattr(
        "rmc.ota.open_bootloader_bus",
        lambda *args, **kwargs: (_ for _ in ()).throw(EpError("bus-open-sentinel")))
    code, _out, err = _run_cli(
        ["--interface", "socketcan", "--channel", "can0", "erase-config",
         "--yes", "--no-enter", "--wait", "0.2", "--no-check"])
    assert code == 2
    assert "ip link" not in err
    assert "bus-open-sentinel" in err


def test_shell_erase_config_from_bootloader():
    from rmc import shell

    channel = "rmc_shell_erase_config"
    device_bus = can.Bus(interface="virtual", channel=channel)
    fake = FakeBootloader(device_bus, nack_repeated_sync=True).start()
    session = shell.ShellSession(
        connect_kwargs={"interface": "virtual", "channel": channel})
    namespace = shell.build_namespace(session, lambda: {})
    try:
        with pytest.raises(EpError):
            namespace["erase_config"]()                 # 没有 yes=True
        with pytest.raises(EpError):
            namespace["erase_config"](yes=True)         # 没有设备时不能 enter
        result = namespace["erase_config"](yes=True, enter=False, wait=2,
                                           go_addr=0)
    finally:
        fake.stop()
        device_bus.shutdown()
    assert result["verified"] is True
    assert fake.erased_pages == [62, 63]
    assert fake.go_addr is None


# ---- USB-CDC SLCAN bootloader: re-enumeration after App reset --------------

def test_open_bootloader_bus_wait_retries_open_and_sync(monkeypatch):
    buses = []
    sync_calls = []

    class FakeBus:
        def __init__(self, index):
            self.index = index
            self.closed = False

        def close(self):
            self.closed = True

    class FakeBootloader:
        def __init__(self, bus, timeout=1.5, log=None):
            self.bus = bus

        def sync(self, timeout=None):
            sync_calls.append(self.bus.index)
            if len(sync_calls) == 1:
                raise ota.BootloaderError("still the App / old handle")

    def fake_open(interface, channel, tty_baudrate, log=None):
        if not buses:
            raise EpError("could not open port COM_TEST")
        if len(buses) == 1:
            bus = FakeBus(0)
            buses.append(bus)
            return bus
        bus = FakeBus(1)
        buses.append(bus)
        return bus

    monkeypatch.setattr(ota, "open_bootloader_bus", fake_open)
    monkeypatch.setattr(ota, "Bootloader", FakeBootloader)
    # first open succeeds but the old handle fails SYNC; second open+sync works
    buses = [None]
    bus, channel = ota.open_bootloader_bus_wait(
        "slcan", "COM_TEST", 115200, 2.0, timeout=0.05)
    assert channel == "COM_TEST"
    assert bus.index == 1
    assert len(sync_calls) == 2
    assert buses[1].closed is True          # failed-handle was closed
    assert bus.closed is False


def test_open_bootloader_bus_wait_resolves_missing_slcan_channel(monkeypatch):
    guesses = []
    opened = []

    class FakeBus:
        def close(self):
            pass

    class FakeBootloader:
        def __init__(self, bus, timeout=1.5, log=None):
            pass

        def sync(self, timeout=None):
            pass

    def fake_guess(interface):
        guesses.append(interface)
        if len(guesses) == 1:
            raise EpError("no CANable port yet")
        return "COM9"

    def fake_open(interface, channel, tty_baudrate, log=None):
        opened.append(channel)
        return FakeBus()

    monkeypatch.setattr(ota, "guess_can_channel", fake_guess)
    monkeypatch.setattr(ota, "open_bootloader_bus", fake_open)
    monkeypatch.setattr(ota, "Bootloader", FakeBootloader)
    bus, channel = ota.open_bootloader_bus_wait(
        "slcan", None, 115200, 1.0, timeout=0.05)
    assert channel == "COM9"
    assert opened == ["COM9"]
    assert guesses == ["slcan", "slcan"]


def test_go_tolerates_slcan_disconnect_after_command():
    """USB-CDC bootloader jumps and drops D+ right after GO; the ACK read may
    race the re-enumeration and raise SlcanDisconnected / ClearCommError."""
    sent = []

    class FakeBus:
        def __init__(self):
            self.command_sent = False

        def send(self, can_id, data, extended=True):
            sent.append((can_id, bytes(data), extended))
            self.command_sent = True

        def recv(self, timeout=0.0):
            if self.command_sent:
                raise SlcanDisconnected("ClearCommError failed (13)")
            return None

    ota.Bootloader(FakeBus(), timeout=0.1).go(ota.APP_BASE)
    assert sent == [(ota.CMD_GO, ota.APP_BASE.to_bytes(4, "big"), False)]


def test_slcan_recv_converts_serial_disconnect_to_slcan_disconnected():
    class DeadSerial:
        @property
        def in_waiting(self):
            raise OSError("ClearCommError failed (13)")

    bus = object.__new__(SlcanBus)
    bus.buf = b""
    bus.ser = DeadSerial()
    with pytest.raises(SlcanDisconnected):
        bus.recv(0)
