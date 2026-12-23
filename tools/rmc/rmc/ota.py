"""CAN OTA：通过 OpenBootloader 升级 App 固件（`rmc flash` 的实现）。

协议契约（握手 ID、擦除范围、IWDG 喂狗）见 `docs/DEV.md`「Flash 布局与 OTA 契约」
「进入/使用 OpenBootloader」。要点：

  · bootloader 在 `0x08000000`，固定 **500 kbit/s、Classic、11-bit 标准帧**；
    App 运行时的速率/协议是另一套配置，两者不能同时在线。
  · 上电后只有 200 ms 的握手窗口（`ID 0x128` + `0x7F`），收到就停在升级模式；
    `action.enter_bootloader_mode` 用 magic cookie 让 App 复位后直接停在升级模式。
  · **只擦/写 `0x08008000..0x0807BFFF`**：整片擦会连 bootloader 和两页配置一起清掉。
    唯一的例外是 `erase_config_pages()`：它只擦 `CONFIG_PAGES`（0x0807C000/
    0x0807E000）两页配置，用来在 App 连不上时做"恢复出厂"。

`tools/blcan.py` 是 bootloader 仓库里的独立脚本；本模块是 rmc 内置的同功能实现，
命令行入口是 `rmc flash`，库入口是 `rmc.ota.upgrade()` / `rmc.ota.enter_bootloader()`。
"""

from __future__ import annotations

import math
import os
import time
from dataclasses import dataclass
from typing import Callable, Dict, List, Optional, Sequence, Tuple

from .errors import EpError
from .protocol import DEFAULT_CAN_INTERFACE
from .transport.can import PyCanBus, SlcanBus, SlcanDisconnected, guess_can_channel

# ---- OpenBootloader 协议常量 ---------------------------------------------

BOOTLOADER_BITRATE = 500_000    # 固定，不跟随 config.can_baud
SYNC_ID = 0x128                 # 上电 200 ms 窗口内发 0x7F 即停在升级模式
SYNC_BYTE = 0x7F
ACK = 0x79
NACK = 0x1F

CMD_GET = 0x00
CMD_GET_VERSION = 0x01
CMD_GET_ID = 0x02
CMD_READ_MEMORY = 0x11
CMD_GO = 0x21
CMD_WRITE_MEMORY = 0x31
CMD_ERASE_MEMORY = 0x44

# ---- N32H473CE flash 布局（与 N32H473CE_FLASH.ld / ODrive_N32.sct 一致）----

FLASH_BASE = 0x08000000
PAGE_SIZE = 0x2000              # 8 KB 页
APP_BASE = 0x08008000           # 32 KB 的 OpenBootloader 之后
APP_END = 0x0807C000            # 配置页 A 的起点（app 区到 0x0807BFFF）

# 恢复出厂要擦的两页配置（A/B ping-pong，见 preference_writer.c）。
# 页号从 FLASH_BASE 起按 PAGE_SIZE 编号：62 = 0x0807C000，63 = 0x0807E000。
CONFIG_PAGE_START = (APP_END - FLASH_BASE) // PAGE_SIZE
CONFIG_PAGE_COUNT = 2
CONFIG_PAGES = tuple(range(CONFIG_PAGE_START, CONFIG_PAGE_START + CONFIG_PAGE_COUNT))
CONFIG_BASE = APP_END
CONFIG_END = FLASH_BASE + (CONFIG_PAGE_START + CONFIG_PAGE_COUNT) * PAGE_SIZE

RESET_SETTLE = 0.8              # enter_bootloader 应答后多久认为 App 已经停住
VERIFY_BLOCK = 64               # 回读校验的块大小：帧突发越长越容易被适配器丢帧
RECOVERY_WAIT = 15.0            # 连不上 App 时自动改按 bootloader 恢复的等待秒数

# 写入/校验途中断线时的统一提示：bootloader 还在，不需要 J-Link。
LEFT_BOOTLOADER_HINT = (
    "\n  设备可能已经离开升级模式（bootloader 跳去跑坏镜像了），也可能只是丢了一帧。\n"
    "  按提示给板子上电/复位，然后：\n"
    "    rmc recover <固件> --wait 60\n"
    "  这条命令会一直发 SYNC，等着抓 bootloader 每次复位后 200 ms 的握手窗口，"
    "不需要 J-Link。")


class BootloaderError(EpError):
    """bootloader 协议错误或 CAN 通信失败。"""


def _no_log(_message: str) -> None:
    pass


Log = Callable[[str], None]


@dataclass
class FirmwareSegment:
    address: int
    data: bytes


# ---- 镜像读取 ------------------------------------------------------------


def parse_intel_hex(path: str) -> List[FirmwareSegment]:
    upper = 0
    memory: Dict[int, int] = {}

    with open(path, "r", encoding="ascii", errors="strict") as handle:
        for lineno, line in enumerate(handle, start=1):
            line = line.strip()
            if not line:
                continue
            if not line.startswith(":"):
                raise BootloaderError("%s:%d: HEX 行缺少 ':'" % (path, lineno))
            raw = bytes.fromhex(line[1:])
            if len(raw) < 5:
                raise BootloaderError("%s:%d: HEX 行太短" % (path, lineno))
            byte_count = raw[0]
            address = (raw[1] << 8) | raw[2]
            rec_type = raw[3]
            data = raw[4:4 + byte_count]
            checksum = raw[4 + byte_count]
            if ((sum(raw[:-1]) + checksum) & 0xFF) != 0:
                raise BootloaderError("%s:%d: HEX 校验和错误" % (path, lineno))
            if rec_type == 0x00:
                base = (upper << 16) + address
                for index, value in enumerate(data):
                    memory[base + index] = value
            elif rec_type == 0x01:
                break
            elif rec_type == 0x04:
                if byte_count != 2:
                    raise BootloaderError("%s:%d: 扩展地址记录长度不对" % (path, lineno))
                upper = (data[0] << 8) | data[1]
            # 其它记录类型（02/03/05）与刷写无关，忽略

    if not memory:
        return []
    addresses = sorted(memory)
    segments: List[FirmwareSegment] = []
    start = last = addresses[0]
    buf = bytearray([memory[start]])
    for address in addresses[1:]:
        if address == last + 1:
            buf.append(memory[address])
        else:
            segments.append(FirmwareSegment(start, bytes(buf)))
            start = address
            buf = bytearray([memory[address]])
        last = address
    segments.append(FirmwareSegment(start, bytes(buf)))
    return segments


def load_firmware(path: str, base_addr: Optional[int] = None) -> List[FirmwareSegment]:
    """读 .bin / .hex，返回 [{地址, 数据}]。

    .bin 必须给 base_addr（`rmc flash` 默认 0x08008000）；.hex 自带地址，
    给了 base_addr 就把它当作合并后的加载地址（与 blcan.py 一致）。
    """
    if not os.path.isfile(path):
        raise BootloaderError("固件文件不存在: %s" % path)
    lower = path.lower()
    if lower.endswith(".bin"):
        if base_addr is None:
            raise BootloaderError(".bin 需要指定加载地址（--addr 0x08008000）")
        with open(path, "rb") as handle:
            data = handle.read()
        if not data:
            raise BootloaderError("固件文件是空的: %s" % path)
        return [FirmwareSegment(base_addr, data)]
    if lower.endswith(".hex"):
        segments = parse_intel_hex(path)
        if not segments:
            raise BootloaderError("HEX 里没有数据记录: %s" % path)
        if base_addr is None:
            return segments
        return [FirmwareSegment(base_addr, b"".join(seg.data for seg in segments))]
    raise BootloaderError("固件必须是 .bin 或 .hex：%s" % path)


def validate_image(segments: Sequence[FirmwareSegment],
                   app_base: int = APP_BASE, app_end: int = APP_END) -> None:
    """拒绝会覆盖 bootloader 或配置页的镜像（这两个区域擦掉就要 J-Link 才能救）。"""
    for segment in segments:
        if not segment.data:
            continue
        start = segment.address
        end = start + len(segment.data)
        if start < app_base:
            raise BootloaderError(
                "镜像从 0x%08X 开始，低于 App 区 0x%08X：\n"
                "  0x%08X..0x%08X 是 OpenBootloader，写进去就再也进不了升级模式。\n"
                "  .bin 用 --addr 0x%08X；.hex 里不要包含 bootloader 段。"
                % (start, app_base, FLASH_BASE, app_base, app_base))
        if end > app_end:
            raise BootloaderError(
                "镜像结束于 0x%08X，超过 App 区上限 0x%08X：\n"
                "  0x%08X..0x0807FFFF 是两页配置（参数/零点/标定 LUT），不能擦。"
                % (end, app_end, app_end))


def pages_for(segments: Sequence[FirmwareSegment],
              flash_base: int = FLASH_BASE,
              page_size: int = PAGE_SIZE) -> List[int]:
    pages = set()
    for segment in segments:
        if not segment.data:
            continue
        if segment.address < flash_base:
            raise BootloaderError("段地址 0x%08X 低于 flash 基址 0x%08X"
                                  % (segment.address, flash_base))
        first = (segment.address - flash_base) // page_size
        last = (segment.address + len(segment.data) - 1 - flash_base) // page_size
        pages.update(range(first, last + 1))
    return sorted(pages)


def validate_pages(pages: Sequence[int], app_base: int = APP_BASE,
                   app_end: int = APP_END, flash_base: int = FLASH_BASE,
                   page_size: int = PAGE_SIZE) -> None:
    """手工页表必须落在 App 区内（0..3 是 bootloader，62/63 是配置页）。"""
    first = (app_base - flash_base) // page_size
    last = (app_end - flash_base) // page_size          # 不含
    bad = [page for page in pages if not first <= page < last]
    if bad:
        raise BootloaderError(
            "页 %s 不在 App 区（只允许 %d..%d）：\n"
            "  0..%d 是 OpenBootloader（0x%08X..），>= %d 是配置页（到 0x0807FFFF）。\n"
            "  这两块擦掉就只能用 J-Link 重烧，参数/零点/标定也会全丢。"
            % (bad, first, last - 1, max(first - 1, 0), flash_base, last))


def parse_page_list(text: str) -> List[int]:
    return [int(item.strip(), 0) for item in str(text).split(",") if item.strip()]


# ---- bootloader 客户端 ----------------------------------------------------


class Bootloader:
    """在一条 500 kbit/s Classic 总线对象上跑 OpenBootloader 命令。

    bus 只需 `send(can_id, data, extended=...)` 与 `recv(timeout)`，
    即 `SlcanBus` / `PyCanBus`（见 `open_bootloader_bus()`）。
    """

    def __init__(self, bus, sync_id: int = SYNC_ID, timeout: float = 1.0,
                 log: Optional[Log] = None):
        self.bus = bus
        self.sync_id = sync_id
        self.timeout = timeout
        self.log = log or _no_log

    # -- 帧 ---------------------------------------------------------------

    def _send(self, can_id: int, data: bytes) -> None:
        if len(data) > 8:
            raise BootloaderError("bootloader 只支持 Classic 8 字节帧")
        self.bus.send(can_id, data, extended=False)

    def _recv(self, expected, timeout: Optional[float] = None) -> Tuple[int, bytes]:
        allowed = set(expected)
        end = time.time() + (self.timeout if timeout is None else timeout)
        while True:
            left = end - time.time()
            frame = self.bus.recv(left if left > 0 else 0)
            if frame is None:
                if time.time() >= end:
                    raise BootloaderError(
                        "等待 CAN 帧超时（期望 ID %s）"
                        % ", ".join("0x%03X" % value for value in sorted(allowed)))
                continue
            can_id, data = frame
            if can_id in allowed:
                return can_id, bytes(data)

    def flush(self) -> None:
        while self.bus.recv(0) is not None:
            pass

    def _command(self, can_id: int, payload: bytes) -> None:
        """发命令头；先冲掉上一条命令可能迟到的帧（同 blcan.py 的 flush_rx）。"""
        self.flush()
        self._send(can_id, payload)

    def expect_ack(self, can_id: int, stage: str, timeout: Optional[float] = None,
                   allow_id0: bool = False) -> None:
        expected = (can_id, 0x000) if allow_id0 else (can_id,)
        _rx, data = self._recv(expected, timeout=timeout)
        if not data:
            raise BootloaderError("%s: 收到的帧没有数据" % stage)
        value = data[0]
        if value == ACK:
            return
        if value == NACK:
            raise BootloaderError("%s: 设备返回 NACK" % stage)
        raise BootloaderError("%s: 期望 ACK/NACK，收到 0x%02X" % (stage, value))

    # -- 命令 -------------------------------------------------------------

    def sync(self, timeout: Optional[float] = None) -> None:
        """握手。老 bootloader 的 ACK 发在 ID 0x000（TxHeader 未更新），两种都认。

        N32 OpenBootloader 在协议检测完成后再收到 SYNC（ID 0x128）会把它当成
        未知命令并回 NACK；这表示 bootloader 已经在命令模式，可以继续，不应
        当作握手失败。HPM 版本也兼容这个处理。
        """
        self.flush()
        self._send(self.sync_id, bytes([SYNC_BYTE]))
        _rx, data = self._recv((self.sync_id, 0x000), timeout=timeout)
        if not data:
            raise BootloaderError("SYNC 没有拿到 ACK/NACK（无数据）")
        if data[0] == NACK:
            self.log("SYNC 返回 NACK（bootloader 已在命令模式），继续")
            return
        if data[0] != ACK:
            raise BootloaderError("SYNC 没有拿到 ACK（%s）"
                                  % ("0x%02X" % data[0]))

    def get_version(self) -> Tuple[int, bytes]:
        self._command(CMD_GET_VERSION, b"")
        self.expect_ack(CMD_GET_VERSION, "get_version:start")
        _rx, version = self._recv((CMD_GET_VERSION,))
        _rx, extra = self._recv((CMD_GET_VERSION,))
        self.expect_ack(CMD_GET_VERSION, "get_version:end")
        return (version[0] if version else 0), extra

    def get_id(self) -> int:
        self._command(CMD_GET_ID, b"")
        self.expect_ack(CMD_GET_ID, "get_id:start")
        _rx, data = self._recv((CMD_GET_ID,))
        self.expect_ack(CMD_GET_ID, "get_id:end")
        if len(data) < 2:
            raise BootloaderError("GET ID 应答长度 < 2")
        return (data[0] << 8) | data[1]

    def read_memory(self, address: int, size: int) -> bytes:
        if not 1 <= size <= 256:
            raise ValueError("读取长度必须是 1..256")
        self._command(CMD_READ_MEMORY, address.to_bytes(4, "big") + bytes([size - 1]))
        self.expect_ack(CMD_READ_MEMORY, "read:start", allow_id0=True)
        ids = (CMD_READ_MEMORY, 0x000)
        out = bytearray()
        for _ in range(int(math.ceil(size / 8.0))):
            _rx, data = self._recv(ids)
            out.extend(data)
        _rx, data = self._recv(ids)
        if not data or data[0] != ACK:
            raise BootloaderError("read:end 没有 ACK")
        return bytes(out[:size])

    def write_memory(self, address: int, data: bytes) -> None:
        if not 1 <= len(data) <= 256:
            raise ValueError("写入长度必须是 1..256")
        self._command(CMD_WRITE_MEMORY, address.to_bytes(4, "big") + bytes([len(data) - 1]))
        self.expect_ack(CMD_WRITE_MEMORY, "write:start")
        for offset in range(0, len(data), 8):
            part = data[offset:offset + 8]
            if len(part) < 8:
                part += b"\xFF" * (8 - len(part))
            self._send(CMD_WRITE_MEMORY, part)
        self.expect_ack(CMD_WRITE_MEMORY, "write:end")

    def erase_pages(self, pages: Sequence[int], timeout: float = 30.0) -> None:
        if not pages:
            raise ValueError("页号列表为空")
        if len(pages) > 4:
            raise ValueError("一条擦除命令最多 4 页（8 字节 CAN 帧）")
        self._command(CMD_ERASE_MEMORY, len(pages).to_bytes(2, "big"))
        self.expect_ack(CMD_ERASE_MEMORY, "erase:start")
        self.expect_ack(CMD_ERASE_MEMORY, "erase:list")
        payload = bytearray()
        for page in pages:
            if not 0 <= page <= 0xFFFF:
                raise ValueError("页号非法: %r" % page)
            payload.extend(page.to_bytes(2, "big"))
        payload.extend(b"\x00" * (8 - len(payload)))
        self._send(CMD_ERASE_MEMORY, bytes(payload))
        self.expect_ack(CMD_ERASE_MEMORY, "erase:end", timeout=timeout)

    def erase_pages_batched(self, pages: Sequence[int], timeout: float = 30.0,
                            log: Optional[Log] = None) -> None:
        log = log or self.log
        total = int(math.ceil(len(pages) / 4.0))
        for index in range(0, len(pages), 4):
            batch = list(pages[index:index + 4])
            log("擦除 %d/%d 页：%s" % (index // 4 + 1, total, batch))
            self.erase_pages(batch, timeout=timeout)

    def go(self, address: int) -> None:
        self._command(CMD_GO, address.to_bytes(4, "big"))
        try:
            self.expect_ack(CMD_GO, "go:start")
            self.expect_ack(CMD_GO, "go:end")
        except SlcanDisconnected as error:
            # USB-CDC bootloader：GO 的两帧 ACK 发出后马上断开 D+、App 重新
            # 枚举成同一个 COM 口。Windows usbser 可能还没被主循环读走 ACK
            # 就已失效，GO 之后的断开应视为「已跳转」；是否真的回来由后面的
            # _post_flash_check 重连 App 判定。
            self.log("GO 后串口断开（设备重新枚举，继续等待 App）：%s" % error)


# ---- 总线 ----------------------------------------------------------------


def open_bootloader_bus(interface: str = DEFAULT_CAN_INTERFACE,
                        channel: Optional[str] = None,
                        tty_baudrate: int = 115200,
                        log: Optional[Log] = None):
    """按 bootloader 的固定速率（500 kbit/s、Classic）打开一个原始总线对象。

    支持所有 python-can 后端：slcan / pcan / gs_usb / kvaser / vector / … 由构造
    参数直接设置 500 kbit/s；**socketcan 例外**——它的速率归内核管，python-can 只
    负责收发，必须先用 `ip link` 配成 500 kbit/s。
    """
    if not channel:
        channel = guess_can_channel(interface)
    if interface == "socketcan":
        (log or _no_log)(
            "提示: socketcan 的速率由内核设置（python-can 不会改），bootloader 需要 "
            "500 kbit/s：\n"
            "  sudo ip link set %s down && sudo ip link set %s up type can bitrate 500000"
            % (channel, channel))
    if interface == "slcan":
        return SlcanBus(channel, BOOTLOADER_BITRATE, False, BOOTLOADER_BITRATE,
                        tty_baudrate)
    return PyCanBus(interface, channel, BOOTLOADER_BITRATE, False, BOOTLOADER_BITRATE)


def open_bootloader_bus_wait(interface: str = DEFAULT_CAN_INTERFACE,
                             channel: Optional[str] = None,
                             tty_baudrate: int = 115200,
                             seconds: float = 0.0,
                             timeout: float = 0.5,
                             log: Optional[Log] = None):
    """Open the bootloader bus and wait until its SYNC handshake succeeds.

    With a USB-CDC SLCAN bootloader, resetting from the App makes the COM
    port disappear and come back after USB re-enumeration.  A single
    ``open_bootloader_bus()`` right after ``RESET_SETTLE`` can fail (or open
    the old App handle), so retry open+SYNC here.  ``seconds`` is the wall
    clock budget; ``channel=None`` re-guesses the SLCAN port on every try
    (useful for ``recover`` while the board is still powering up).

    Returns ``(bus, channel)`` -- the SYNC has already been acknowledged.
    """
    deadline = time.time() + max(0.0, float(seconds))
    last = None
    sync_timeout = min(0.5, max(0.05, float(timeout)))
    while True:
        bus = None
        try:
            used_channel = channel
            if not used_channel:
                used_channel = guess_can_channel(interface)
            bus = open_bootloader_bus(interface, used_channel, tty_baudrate,
                                      log=log)
            Bootloader(bus, timeout=sync_timeout, log=log).sync(
                timeout=sync_timeout)
            return bus, used_channel
        except Exception as error:      # serial/EpError/USB re-enumeration
            last = error
            if bus is not None:
                try:
                    bus.close()
                except Exception:
                    pass
            if time.time() >= deadline:
                raise EpError(
                    "在 %.1f s 内没能打开并与 bootloader 握手（通道 %s）：%s"
                    % (float(seconds), channel or "(自动)", last))
            time.sleep(0.15)


def wait_for_sync(bus, seconds: float, timeout: float = 0.15,
                  log: Optional[Log] = None) -> bool:
    """持续发 SYNC 直到握手成功。

    变砖恢复用：让板子上电/复位，bootloader 只有 200 ms 的握手窗口。命令行的
    `rmc flash --wait 30` 就是它。每次尝试的等待要明显短于 200 ms，否则可能整段
    窗口都错过（每 ~150 ms 打一次 SYNC）。
    """
    log = log or _no_log
    client = Bootloader(bus, timeout=timeout, log=log)
    deadline = time.time() + max(0.0, seconds)
    last_report = 0.0
    while True:
        try:
            client.sync(timeout=timeout)
            log("bootloader 握手成功")
            return True
        except BootloaderError:
            pass
        now = time.time()
        if now >= deadline:
            return False
        if now - last_report >= 2.0:
            last_report = now
            log("等待 SYNC …（给板子上电/复位，剩 %.0f s）" % (deadline - now))


# ---- 上层流程 ------------------------------------------------------------


def enter_bootloader(device, log: Optional[Log] = None,
                     timeout: float = 3.0) -> None:
    """让运行中的 App 停下来进 OpenBootloader（要求门极关闭）。

    调用后设备约 0.5 s 复位；返回时 App 可能还在跑最后几拍，**调用方要马上
    关掉 App 速率的适配器**，再按 `RESET_SETTLE` 等它停下来。
    """
    log = log or _no_log
    if not device.by_name:
        device.fetch_descriptor()
    if "action.enter_bootloader_mode" not in device.by_name:
        raise EpError("固件没有 action.enter_bootloader_mode（版本太旧，用串口菜单 'b'）")
    if "telemetry.mode" in device.by_name:
        try:
            mode = int(device.read("telemetry.mode"))
        except EpError:
            mode = None
        if mode == 1:
            raise EpError("设备正在标定（CALIBRATION_MODE，门极使能），不能进 bootloader："
                          "等标定结束，或先 `rmc call action.idle_mode` 退出标定")
        if mode not in (None, 0):
            log("设备在 mode=%d（非菜单态）：先 action.idle_mode 关门极" % mode)
            device.call("action.idle_mode")
            deadline = time.time() + timeout
            while time.time() < deadline:
                try:
                    if int(device.read("telemetry.mode")) == 0:
                        break
                except EpError:
                    pass
                time.sleep(0.05)
            else:
                raise EpError("设备没有回到 MENU_MODE，门极未关，不能进 bootloader")
    device.call("action.enter_bootloader_mode")
    log("已请求进入 OpenBootloader（应答后约 0.5 s 复位，不再回到 App）")


def _sync_with_retry(client: Bootloader, attempts: int, log: Log,
                     timeout: Optional[float] = None) -> None:
    last = None
    for index in range(max(1, attempts)):
        try:
            client.sync(timeout=timeout)
            log("bootloader 握手成功")
            return
        except BootloaderError as error:
            last = error
            log("SYNC 失败（第 %d/%d 次）：%s" % (index + 1, max(1, attempts), error))
            time.sleep(0.1)
    raise BootloaderError(
        "%s\n"
        "  · 设备可能没停在 bootloader：确认门极已关（`rmc call action.idle_mode`）后"
        "重跑，或用 `rmc flash --wait 20` 配合上电/复位\n"
        "  · 刚进 bootloader 时第一次 SYNC 常丢帧，直接重试即可\n"
        "  · 确认 --channel 指向 CANable/PCAN 所在的通道（bootloader 固定 500 kbit/s）"
        % last)


def _erase_with_retry(client: Bootloader, pages: Sequence[int],
                      erase_timeout: float, attempts: int, log: Log) -> None:
    """擦除，失败就重新握手再试。

    台架实测：刚进 bootloader 后的**第一个 erase 经常 ACK 超时**，bootloader 会
    掉出升级模式；重新 `SYNC` 把它拉回来再擦就必成功（见 docs/DEV.md）。
    """
    last = None
    for index in range(max(1, attempts)):
        try:
            client.erase_pages_batched(pages, timeout=erase_timeout, log=log)
            return
        except BootloaderError as error:
            last = error
            log("擦除失败（第 %d/%d 次）：%s" % (index + 1, max(1, attempts), error))
            if index + 1 >= max(1, attempts):
                break
            log("重新握手后重试擦除 …")
            _sync_with_retry(client, 1, log)
    raise BootloaderError("擦除始终失败：%s\n"
                          "  · 加 `--wait 20` 并在提示时给板子上电/复位，"
                          "或断电重进 bootloader" % last)


def _resync(client: Bootloader, log: Log, attempts: int = 2) -> bool:
    """写入/校验出错后尝试重新握手；设备已经离开升级模式时返回 False。"""
    for _ in range(max(1, attempts)):
        try:
            client.sync()
            log("重新握手成功，继续 …")
            return True
        except BootloaderError:
            time.sleep(0.05)
    return False


def _write_chunk(client: Bootloader, address: int, part: bytes, log: Log) -> None:
    for attempt in range(2):
        try:
            client.write_memory(address, part)
            return
        except BootloaderError as error:
            if attempt or not _resync(client, log):
                raise BootloaderError(
                    "写入 0x%08X 失败：%s%s" % (address, error, LEFT_BOOTLOADER_HINT))
            log("重试写入 0x%08X …" % address)


def _verify_chunk(client: Bootloader, address: int, expected: bytes,
                  log: Log) -> None:
    detail = "读回数据不一致"
    for attempt in range(2):
        actual = None
        try:
            actual = client.read_memory(address, len(expected))
        except BootloaderError as error:
            detail = "读取超时（%s）" % error
        if actual == expected:
            return
        if actual is not None:
            for index, (got, want) in enumerate(zip(actual, expected)):
                if got != want:
                    detail = ("读回 0x%02X，期望 0x%02X @ 0x%08X"
                              % (got, want, address + index))
                    break
        log("校验 0x%08X 失败（%s）%s"
            % (address, detail, "，重新握手后重试 …" if attempt == 0 else ""))
        if attempt == 0 and not _resync(client, log):
            break
    raise BootloaderError("回读校验失败：%s%s" % (detail, LEFT_BOOTLOADER_HINT))


def _verify_config_page(client: Bootloader, address: int, log: Log) -> None:
    """整页回读确认已擦成 0xFF（256 字节一块，bootloader 单次读取上限）。"""
    erased = b"\xFF" * 256
    for offset in range(0, PAGE_SIZE, 256):
        chunk_address = address + offset
        try:
            data = client.read_memory(chunk_address, 256)
        except BootloaderError as error:
            if not _resync(client, log):
                raise BootloaderError(
                    "回读配置页 0x%08X 失败：%s%s"
                    % (chunk_address, error, LEFT_BOOTLOADER_HINT))
            data = client.read_memory(chunk_address, 256)
        if data != erased:
            index = next(pos for pos, value in enumerate(data) if value != 0xFF)
            raise BootloaderError(
                "配置页 0x%08X 没有被擦掉（0x%08X 读到 0x%02X，期望 0xFF）。\n"
                "  这个 bootloader 可能只允许擦 App 区；这种情况只能用 J-Link"
                " 只擦 0x%08X..0x%08X，\n"
                "  不要整片擦（会连 OpenBootloader 一起清掉）。"
                % (address, chunk_address + index, data[index],
                   CONFIG_BASE, CONFIG_END - 1))


def erase_config_pages(bus, *, timeout: float = 1.5, erase_timeout: float = 120.0,
                       verify: bool = True, go_addr: Optional[int] = None,
                       log: Optional[Log] = None) -> Dict:
    """在 OpenBootloader 里擦掉两页配置（`rmc erase-config` 的实现）。

    只擦 `CONFIG_PAGES`（0x0807C000/0x0807E000），**不碰 bootloader 和 App 区**，
    也不做 mass erase。擦完 App 下次启动会看到 `prefs_loaded=false`，参数/零点/
    标定全部走默认值。`go_addr` 非 None 时擦完直接跳转（默认 `APP_BASE`）。

    调用前设备必须停在 bootloader；握手失败会抛 `BootloaderError`。
    返回 `{"pages", "addresses", "verified", "go_addr"}`。
    """
    log = log or _no_log
    client = Bootloader(bus, timeout=timeout, log=log)
    _sync_with_retry(client, 3, log)
    pages = list(CONFIG_PAGES)
    log("擦除配置页 %s（0x%08X..0x%08X）…" % (pages, CONFIG_BASE, CONFIG_END - 1))
    _erase_with_retry(client, pages, erase_timeout, 2, log)
    if verify:
        for page in pages:
            _verify_config_page(client, FLASH_BASE + page * PAGE_SIZE, log)
        log("配置页回读确认：已全部擦成 0xFF")
    if go_addr is not None:
        client.go(go_addr)
        log("已跳转到 0x%08X" % go_addr)
    return {
        "pages": pages,
        "addresses": [FLASH_BASE + page * PAGE_SIZE for page in pages],
        "verified": bool(verify),
        "go_addr": go_addr,
    }


def upgrade(firmware: str, *, bus=None,
            interface: str = DEFAULT_CAN_INTERFACE,
            channel: Optional[str] = None, tty_baudrate: int = 115200,
            addr: Optional[int] = None, erase: str = "auto",
            pages: Optional[Sequence[int]] = None, chunk_size: int = 256,
            verify: bool = True, go_addr: Optional[int] = APP_BASE,
            timeout: float = 1.5, erase_timeout: float = 120.0,
            verify_block: int = VERIFY_BLOCK, sync_attempts: int = 3,
            log: Optional[Log] = None,
            app_base: int = APP_BASE, app_end: int = APP_END) -> Dict:
    """擦除 + 分块写 + 回读校验 + 跳转，一次完整的 OTA。

    `bus` 为 None 时按 `interface`/`channel` 自己开一条 500 kbit/s 总线并负责关闭。
    `erase`：``auto``（按镜像覆盖的页）/ ``pages``（用 `pages`）/ ``none``。
    写入和校验遇到丢帧会自动重新握手并重试当前块；真的掉了升级模式才抛错。
    返回 ``{"firmware", "bytes", "pages", "verified", "go_addr", "elapsed"}``。
    """
    log = log or _no_log
    if not 1 <= chunk_size <= 256:
        raise EpError("--chunk-size 必须是 1..256")
    if not 1 <= verify_block <= 256:
        raise EpError("verify_block 必须是 1..256")
    if erase not in ("auto", "pages", "none"):
        raise EpError("未知的擦除模式: %r" % (erase,))

    started = time.time()
    # 只给 .bin 补默认加载地址；.hex 必须保留自己的段地址（否则镜像里的空隙会被
    # 压平，从第一个空洞起所有字节都写错，而且回读校验用的也是同一份压平数据）。
    base_addr = addr
    if base_addr is None and firmware.lower().endswith(".bin"):
        base_addr = app_base
    segments = load_firmware(firmware, base_addr)
    validate_image(segments, app_base, app_end)
    total = sum(len(segment.data) for segment in segments)
    log("镜像 %s：%d 字节，%d 段" % (os.path.basename(firmware), total, len(segments)))

    owns_bus = bus is None
    if owns_bus:
        bus = open_bootloader_bus(interface, channel, tty_baudrate)
    client = Bootloader(bus, timeout=timeout, log=log)
    result = {"firmware": firmware, "bytes": total, "pages": [], "verified": False,
              "go_addr": None, "elapsed": 0.0}
    try:
        _sync_with_retry(client, sync_attempts, log)

        if erase == "auto":
            page_list = pages_for(segments)
            validate_pages(page_list, app_base, app_end)
            log("按镜像擦除 %d 页（0x%X 字节/页）：%s"
                % (len(page_list), PAGE_SIZE, page_list))
            _erase_with_retry(client, page_list, erase_timeout, 2, log)
            result["pages"] = page_list
        elif erase == "pages":
            page_list = sorted({int(page) for page in (pages or [])})
            if not page_list:
                raise EpError("--erase pages 需要 --pages 4,5,...")
            validate_pages(page_list, app_base, app_end)
            _erase_with_retry(client, page_list, erase_timeout, 2, log)
            result["pages"] = page_list
        else:
            log("跳过擦除（--erase none）")

        written = 0
        reported = -5.0
        for segment in segments:
            address = segment.address
            for offset in range(0, len(segment.data), chunk_size):
                part = segment.data[offset:offset + chunk_size]
                _write_chunk(client, address, part, log)
                address += len(part)
                written += len(part)
                percent = 100.0 * written / total
                if percent - reported >= 5.0 or written == total:
                    reported = percent
                    log("写入 %d/%d 字节（%.0f%%）" % (written, total, percent))

        if verify:
            log("回读校验 …（%d 字节/块）" % verify_block)
            checked = 0
            reported = -5.0
            for segment in segments:
                address = segment.address
                for offset in range(0, len(segment.data), verify_block):
                    expected = segment.data[offset:offset + verify_block]
                    _verify_chunk(client, address, expected, log)
                    address += len(expected)
                    checked += len(expected)
                    percent = 100.0 * checked / total
                    if percent - reported >= 10.0 or checked == total:
                        reported = percent
                        log("校验 %d/%d 字节（%.0f%%）" % (checked, total, percent))
            result["verified"] = True

        if go_addr is not None:
            client.go(go_addr)
            result["go_addr"] = go_addr
            log("已跳转到 0x%08X" % go_addr)
    finally:
        if owns_bus:
            bus.close()
        result["elapsed"] = time.time() - started
    return result


__all__ = [
    "APP_BASE", "APP_END", "PAGE_SIZE", "FLASH_BASE", "BOOTLOADER_BITRATE",
    "SYNC_ID", "RESET_SETTLE", "VERIFY_BLOCK", "RECOVERY_WAIT",
    "CONFIG_PAGE_START", "CONFIG_PAGE_COUNT", "CONFIG_PAGES", "CONFIG_BASE",
    "CONFIG_END", "LEFT_BOOTLOADER_HINT", "BootloaderError", "Bootloader",
    "FirmwareSegment", "load_firmware", "parse_intel_hex", "validate_image",
    "validate_pages", "pages_for", "parse_page_list", "open_bootloader_bus",
    "open_bootloader_bus_wait", "wait_for_sync", "enter_bootloader",
    "erase_config_pages", "upgrade",
]
