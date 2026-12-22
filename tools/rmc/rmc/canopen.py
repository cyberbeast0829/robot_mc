"""CANopen（CiA 301 / CiA 402）客户端。

除了恢复出厂用的 SDO/NMT 子集，现在提供完整的 rmc 传输：

* **SDO**：expedited + segmented（upload/download），读 0x100A 版本字符串、
  写任意 OD 对象；
* **参数树**：`canopen_od.py`（由 `tools/gen_canopen_od.py` 从 `od.json`
  生成）→ 合成描述符；常用对象另有与 CYBERBEAST 同名的别名
  （`config.vel_gain` / `telemetry.position` …）；
* **动作**：save / reset / erase / reboot / fault reset / NMT；
* **CiA 402**：CSP/CSV/CST 的 RPDO + SYNC 流，以及使能/失能。

`bus` 是 `SlcanBus` / `PyCanBus`（`send(id, data, extended=)` /
`recv(timeout) -> (id, data)`）。`CanopenLink` 是给 `Device` 用的 link。
"""

import struct
import time

from .errors import EpError
from .synthetic import DescriptorLink, type_size

NMT_ID = 0x000
SYNC_ID = 0x080
RX_SDO_BASE = 0x600       # master -> slave
TX_SDO_BASE = 0x580       # slave -> master
TX_TPDO1_BASE = 0x180
TX_TPDO2_BASE = 0x280
RX_RPDO1_BASE = 0x200
RX_RPDO2_BASE = 0x300
RX_RPDO3_BASE = 0x400
RX_RPDO4_BASE = 0x500

NMT_START = 1
NMT_STOP = 2
NMT_PREOP = 0x80
NMT_RESET_NODE = 0x81
NMT_RESET_COMM = 0x82

SDO_ABORT = 0x80
SDO_SIGNATURE_ERASE = 0x53415245      # "ERAS"
SDO_SIGNATURE_LOAD = 0x64616F6C       # "load"
SDO_SIGNATURE_SAVE = 0x65766173       # "save"
SDO_SIGNATURE_CALIBRATE = 0x494C4143  # "CALI"

OBJ_DEVICE_TYPE = 0x1000
OBJ_ERROR_REGISTER = 0x1001
OBJ_MANUFACTURER_SW_VERSION = 0x100A
OBJ_SERIAL_NUMBER = 0x1018
OBJ_RESTORE_DEFAULTS = 0x1011
OBJ_SAVE = 0x1010
OBJ_ERASE_CONFIG = 0x2010
OBJ_CALIBRATE = 0x2011
OBJ_CALIBRATION_STATUS = 0x2012
OBJ_ERROR_CODE = 0x603F
OBJ_CONTROLWORD = 0x6040
OBJ_STATUSWORD = 0x6041
OBJ_MODES_OF_OPERATION = 0x6060
OBJ_MODES_DISPLAY = 0x6061
OBJ_POSITION_ACTUAL = 0x6064
OBJ_VELOCITY_ACTUAL = 0x606C
OBJ_TARGET_TORQUE = 0x6071
OBJ_MAX_CURRENT = 0x6073
OBJ_MOTOR_RATED_CURRENT = 0x6075
OBJ_MOTOR_RATED_TORQUE = 0x6076
OBJ_TORQUE_ACTUAL = 0x6077
OBJ_TARGET_POSITION = 0x607A
OBJ_MAX_PROFILE_VELOCITY = 0x607F
OBJ_POSITION_UNITS = 0x608F
OBJ_TARGET_VELOCITY = 0x60FF

SW_STATE_MASK = 0x006F
SW_OPERATION_ENABLED = 0x0027

MODE_PP = 1
MODE_PV = 3
MODE_CSP = 8
MODE_CSV = 9
MODE_CST = 10


def _send(bus, cob, data):
    bus.send(cob, bytes(data), extended=False)


def _drain(bus):
    while bus.recv(0) is not None:
        pass


def nmt(bus, node, command):
    _send(bus, NMT_ID, bytes([command, int(node) & 0x7F]))


def sync(bus):
    _send(bus, SYNC_ID, b"")


def _wait_sdo(bus, node, index, sub, timeout):
    want = TX_SDO_BASE + node
    end = time.time() + max(timeout, 0.0)
    while True:
        left = end - time.time()
        frame = bus.recv(left if left > 0 else 0)
        if frame is None:
            return None
        frame_id, data = frame
        if frame_id != want or len(data) < 4:
            continue
        if (data[1] | (data[2] << 8)) == index and data[3] == (sub & 0xFF):
            return data


def _wait_sdo_segment(bus, node, toggle, timeout):
    want = TX_SDO_BASE + node
    end = time.time() + max(timeout, 0.0)
    while True:
        left = end - time.time()
        frame = bus.recv(left if left > 0 else 0)
        if frame is None:
            return None
        frame_id, data = frame
        if frame_id != want or len(data) < 8:
            continue
        if data[0] == SDO_ABORT:
            return data
        # upload segment response: scs=0, bit4=toggle
        if (data[0] & 0xE0) == 0 and ((data[0] >> 4) & 1) == (toggle & 1):
            return data


def _wait_sdo_download_segment(bus, node, toggle, timeout):
    want = TX_SDO_BASE + node
    end = time.time() + max(timeout, 0.0)
    while True:
        left = end - time.time()
        frame = bus.recv(left if left > 0 else 0)
        if frame is None:
            return None
        frame_id, data = frame
        if frame_id != want or len(data) < 4:
            continue
        if data[0] == SDO_ABORT:
            return data
        # download segment response: scs=1 (0x20), bit4=toggle
        if (data[0] & 0xE0) == 0x20 and ((data[0] >> 4) & 1) == (toggle & 1):
            return data


def _abort(index, sub, data):
    code = struct.unpack_from("<I", data, 4)[0] if len(data) >= 8 else 0
    return EpError("SDO abort 0x%04X:%02X -> 0x%08X" % (index, sub, code))


def _upload_initiate(bus, node, index, sub, timeout):
    _send(bus, RX_SDO_BASE + node,
          bytes([0x40, index & 0xFF, (index >> 8) & 0xFF, sub & 0xFF, 0, 0, 0, 0]))
    rsp = _wait_sdo(bus, node, index, sub, timeout)
    if rsp is None:
        raise EpError("CANopen 节点 %d 的 SDO 读 0x%04X:%02X 超时" % (node, index, sub))
    if rsp[0] == SDO_ABORT:
        raise _abort(index, sub, rsp)
    return rsp


def upload(bus, node, index, sub=0, timeout=0.5):
    """SDO upload（expedited 或 segmented），返回原始字节。"""
    _drain(bus)
    rsp = _upload_initiate(bus, node, index, sub, timeout)
    if (rsp[0] & 0xE0) == 0x40 and (rsp[0] & 0x02):
        length = 4 - ((rsp[0] >> 2) & 0x03)
        return bytes(rsp[4:4 + length])

    # segmented upload：initiate 响应可能带总长度（bit0 = size indicated）
    total = None
    if rsp[0] & 0x01:
        total = struct.unpack_from("<I", rsp, 4)[0]
    data = bytearray()
    toggle = 0
    for _ in range(1024):
        _send(bus, RX_SDO_BASE + node, bytes([0x60 | (toggle << 4), 0, 0, 0, 0, 0, 0, 0]))
        rsp = _wait_sdo_segment(bus, node, toggle, timeout)
        if rsp is None:
            raise EpError("CANopen 节点 %d 的 SDO 分段读 0x%04X:%02X 超时"
                          % (node, index, sub))
        if rsp[0] == SDO_ABORT:
            raise _abort(index, sub, rsp)
        last = bool(rsp[0] & 0x01)
        unused = (rsp[0] >> 1) & 0x07
        # SDO 分段帧的数据在 [1..7]（7 字节），不是 [4..7]（expedited 才是 [4..7]）。
        data.extend(rsp[1:8 - unused] if last else rsp[1:8])
        toggle ^= 1
        if last:
            break
    else:
        raise EpError("SDO 分段读 0x%04X:%02X 段数过多" % (index, sub))
    if total is not None:
        data = data[:total]
    return bytes(data)


def download(bus, node, index, sub, data, timeout=0.5):
    """SDO download（1..4 字节 expedited，>4 字节 segmented）。"""
    data = bytes(data)
    _drain(bus)
    if 1 <= len(data) <= 4:
        command = {1: 0x2F, 2: 0x2B, 3: 0x27, 4: 0x23}[len(data)]
        payload = bytearray(8)
        payload[0] = command
        payload[1] = index & 0xFF
        payload[2] = (index >> 8) & 0xFF
        payload[3] = sub & 0xFF
        payload[4:4 + len(data)] = data
        _send(bus, RX_SDO_BASE + node, payload)
        rsp = _wait_sdo(bus, node, index, sub, timeout)
        if rsp is None:
            raise EpError("CANopen 节点 %d 的 SDO 写 0x%04X:%02X 超时" % (node, index, sub))
        if rsp[0] == SDO_ABORT:
            raise _abort(index, sub, rsp)
        if rsp[0] != 0x60:
            raise EpError("SDO 下载应答异常（0x%02X）" % rsp[0])
        return

    if not data:
        raise EpError("SDO 分段写不接受空数据")
    payload = bytearray(8)
    payload[0] = 0x21          # e=0, s=1, n=0（后面还有数据）
    payload[1] = index & 0xFF
    payload[2] = (index >> 8) & 0xFF
    payload[3] = sub & 0xFF
    payload[4:8] = struct.pack("<I", len(data))
    _send(bus, RX_SDO_BASE + node, payload)
    rsp = _wait_sdo(bus, node, index, sub, timeout)
    if rsp is None:
        raise EpError("CANopen 节点 %d 的 SDO 分段写 0x%04X:%02X 超时"
                      % (node, index, sub))
    if rsp[0] == SDO_ABORT:
        raise _abort(index, sub, rsp)
    if rsp[0] != 0x60:
        raise EpError("SDO 分段写初始化应答异常（0x%02X）" % rsp[0])

    toggle = 0
    pos = 0
    while pos < len(data):
        chunk = data[pos:pos + 7]
        pos += len(chunk)
        last = pos >= len(data)
        unused = 7 - len(chunk) if last else 0
        command = (toggle << 4) | (unused << 1) | (1 if last else 0)
        payload = bytearray(8)
        payload[0] = command
        payload[1:1 + len(chunk)] = chunk
        _send(bus, RX_SDO_BASE + node, payload)
        rsp = _wait_sdo_download_segment(bus, node, toggle, timeout)
        if rsp is None:
            raise EpError("CANopen 节点 %d 的 SDO 分段写 0x%04X:%02X 超时"
                          % (node, index, sub))
        if rsp[0] == SDO_ABORT:
            raise _abort(index, sub, rsp)
        toggle ^= 1


def _unpack(fmt, data):
    size = struct.calcsize(fmt)
    if len(data) < size:
        data = data + b"\0" * (size - len(data))
    return struct.unpack(fmt, data[:size])[0]


def read_u8(bus, node, index, sub=0, timeout=0.5):
    return _unpack("<B", upload(bus, node, index, sub, timeout))


def read_i8(bus, node, index, sub=0, timeout=0.5):
    return _unpack("<b", upload(bus, node, index, sub, timeout))


def read_u16(bus, node, index, sub=0, timeout=0.5):
    return _unpack("<H", upload(bus, node, index, sub, timeout))


def read_i16(bus, node, index, sub=0, timeout=0.5):
    return _unpack("<h", upload(bus, node, index, sub, timeout))


def read_u32(bus, node, index, sub=0, timeout=0.5):
    return _unpack("<I", upload(bus, node, index, sub, timeout))


def read_i32(bus, node, index, sub=0, timeout=0.5):
    return _unpack("<i", upload(bus, node, index, sub, timeout))


def read_string(bus, node, index, sub=0, timeout=0.5):
    return upload(bus, node, index, sub, timeout).split(b"\0", 1)[0].decode(
        "ascii", "replace").strip()


def write_u8(bus, node, index, sub, value, timeout=0.5):
    download(bus, node, index, sub, struct.pack("<B", int(value) & 0xFF), timeout)


def write_i8(bus, node, index, sub, value, timeout=0.5):
    download(bus, node, index, sub, struct.pack("<b", int(value)), timeout)


def write_u16(bus, node, index, sub, value, timeout=0.5):
    download(bus, node, index, sub, struct.pack("<H", int(value) & 0xFFFF), timeout)


def write_i16(bus, node, index, sub, value, timeout=0.5):
    download(bus, node, index, sub, struct.pack("<h", int(value)), timeout)


def write_u32(bus, node, index, sub, value, timeout=0.5):
    download(bus, node, index, sub, struct.pack("<I", int(value) & 0xFFFFFFFF), timeout)


def write_i32(bus, node, index, sub, value, timeout=0.5):
    download(bus, node, index, sub, struct.pack("<i", int(value)), timeout)


def stop_if_enabled(bus, node, timeout=0.5, log=None):
    """确保节点不在 Operation Enabled（门极关闭），否则擦写标志会被固件忽略。"""
    try:
        status = read_u16(bus, node, OBJ_STATUSWORD, timeout=timeout)
    except EpError:
        # 节点被 NMT stop 过时 SDO 仍应应答；真的不应答就只能交给调用方处理。
        raise
    if (status & SW_STATE_MASK) != SW_OPERATION_ENABLED:
        return status
    if log:
        log("节点处于 Operation Enabled（0x6041=0x%04X），先失能……" % status)
    write_u16(bus, node, OBJ_CONTROLWORD, 0, 0x0000, timeout=timeout)
    for _ in range(40):
        status = read_u16(bus, node, OBJ_STATUSWORD, timeout=timeout)
        if (status & SW_STATE_MASK) != SW_OPERATION_ENABLED:
            return status
        time.sleep(0.05)
    raise EpError("节点仍在 Operation Enabled（0x6041=0x%04X）：先停机/清故障，"
                  "再恢复出厂。" % status)


def factory_reset(bus, node, mode="erase", timeout=0.5, log=None):
    """`mode="erase"` 写 0x2010:00="ERAS"；`mode="defaults"` 写 0x1011:01="load"。"""
    try:
        stop_if_enabled(bus, node, timeout=timeout, log=log)
    except EpError:
        # SDO 只在 pre-operational / operational 应答；节点被 NMT stop 过时先拉回
        # operational（CiA 402 仍是 switch-on-disabled，门极不会打开）。
        nmt(bus, node, NMT_START)
        time.sleep(0.05)
        stop_if_enabled(bus, node, timeout=timeout, log=log)
    if mode == "erase":
        # 0x2010 是 VAR（od.json 里 sub=0），只有 :00。
        write_u32(bus, node, OBJ_ERASE_CONFIG, 0, SDO_SIGNATURE_ERASE, timeout=timeout)
    else:
        # 0x1011 是 RECORD，sub 0 是只读的条目数，真正触发回调的是 :01。
        write_u32(bus, node, OBJ_RESTORE_DEFAULTS, 1, SDO_SIGNATURE_LOAD,
                  timeout=timeout)


# ---- 合成描述符 ---------------------------------------------------------

def _make_entries():
    from .canopen_od import ENTRIES

    out = []
    next_id = [0x8000]

    def add(name, type_name, access, **meta):
        ep_id = next_id[0]
        next_id[0] += 1
        meta.update({"id": ep_id, "name": name, "type": type_name, "access": access})
        out.append(meta)

    add("system.fw_version_major", "uint8", "r", _src=("version", "major"))
    add("system.fw_version_minor", "uint8", "r", _src=("version", "minor"))
    add("system.fw_version_revision", "uint8", "r", _src=("version", "revision"))
    add("system.serial_number", "uint64", "r", _src=("serial",))

    for item in ENTRIES:
        if "action" in item:
            add(item["path"], "function", "w", _action=item["action"])
            continue
        if "derive" in item:
            add(item["path"], item["type"], item["access"], _derive=item["derive"])
            continue
        src = ("od", int(item["index"]), int(item["sub"]))
        extra = {"persist": True} if item.get("persist") else {}
        add(item["path"], item["type"], item["access"], _src=src, **extra)
        if item.get("alias"):
            add(item["alias"], item["type"], item["access"], _src=src, **extra)
    return out


class CanopenLink(DescriptorLink):
    """把 CANopen OD 包装成 endpoint link。"""

    is_can = True

    def __init__(self, interface="slcan", channel=None, bitrate=1000000,
                 node_id=1, tty_baudrate=115200, timeout=0.5, bus=None):
        self.interface = interface
        self.channel = channel
        self.bitrate = int(bitrate)
        self.node_id = int(node_id)
        self.timeout = timeout
        self.tty_baudrate = tty_baudrate
        self._owns_bus = bus is None
        if bus is None:
            from .realtime import open_bus
            if not channel:
                from .transport.can import guess_can_channel
                channel = guess_can_channel(interface)
                self.channel = channel
            bus = open_bus(interface=interface, channel=channel, bitrate=bitrate,
                           tty_baudrate=tty_baudrate)
        self.bus = bus
        self._version = None
        self._version_at = 0.0
        self._units = None
        self._units_at = 0.0
        self._rated_torque = None
        self._rated_torque_at = 0.0
        self._rated_current = None
        self._rated_current_at = 0.0
        super(CanopenLink, self).__init__(_make_entries())

    def close(self):
        if self._owns_bus:
            self.bus.close()

    def describe(self):
        return "CANopen %s %s @ %d bit/s，node %d" % (
            self.interface, self.channel or "", self.bitrate, self.node_id)

    # -- 缓存/换算 --------------------------------------------------------

    def _cached(self, attr, age_attr, max_age, reader):
        now = time.time()
        value = getattr(self, attr)
        if value is None or now - getattr(self, age_attr) > max_age:
            value = reader()
            setattr(self, attr, value)
            setattr(self, age_attr, now)
        return value

    def units_per_rev(self):
        return self._cached("_units", "_units_at", 5.0,
                            lambda: max(1, read_u32(self.bus, self.node_id,
                                                    OBJ_POSITION_UNITS, 1,
                                                    self.timeout)))

    def rated_torque(self):
        return self._cached(
            "_rated_torque", "_rated_torque_at", 5.0,
            lambda: max(1e-6, read_u32(self.bus, self.node_id,
                                       OBJ_MOTOR_RATED_TORQUE, 0,
                                       self.timeout) * 0.001))

    def rated_current(self):
        return self._cached(
            "_rated_current", "_rated_current_at", 5.0,
            lambda: max(1e-6, read_u32(self.bus, self.node_id,
                                       OBJ_MOTOR_RATED_CURRENT, 0,
                                       self.timeout) * 0.001))

    def version_parts(self):
        cached = self._version
        if cached is not None and time.time() - self._version_at < 2.0:
            return cached
        try:
            text = read_string(self.bus, self.node_id,
                               OBJ_MANUFACTURER_SW_VERSION, 0, self.timeout)
            parts = [int(part) for part in text.split(".")[:3]]
            while len(parts) < 3:
                parts.append(0)
            cached = tuple(parts)
        except (EpError, ValueError):
            cached = (0, 0, 0)
        self._version = cached
        self._version_at = time.time()
        return cached

    def statusword(self):
        return read_u16(self.bus, self.node_id, OBJ_STATUSWORD, 0, self.timeout)

    def is_operation_enabled(self):
        return (self.statusword() & SW_STATE_MASK) == SW_OPERATION_ENABLED

    # -- link 接口 --------------------------------------------------------

    def read_value(self, ep_id, size):
        entry = self.by_id[ep_id]
        src = entry.get("_src")
        if src and src[0] == "od":
            _, index, sub = src
            data = upload(self.bus, self.node_id, index, sub, self.timeout)
            expected = type_size(entry["type"])
            if len(data) < expected:
                data = data + b"\0" * (expected - len(data))
            return data[:expected]
        if src and src[0] == "serial":
            serial = read_u32(self.bus, self.node_id, OBJ_SERIAL_NUMBER, 4,
                              self.timeout)
            return struct.pack("<Q", serial)
        if src and src[0] == "version":
            value = self.version_parts()[("major", "minor", "revision").index(src[1])]
            return struct.pack("<B", value & 0xFF)
        derive = entry.get("_derive")
        if derive:
            return self._derive(entry["type"], derive)
        raise EpError("%s: 不支持的读来源" % entry["name"])

    def _derive(self, type_name, kind):
        bus, node = self.bus, self.node_id
        if kind in ("position", "velocity"):
            index = OBJ_POSITION_ACTUAL if kind == "position" else OBJ_VELOCITY_ACTUAL
            raw = read_i32(bus, node, index, 0, self.timeout)
            value = raw * (2.0 * 3.141592653589793 / self.units_per_rev())
            return struct.pack("<f", value)
        if kind == "torque":
            permille = read_i16(bus, node, OBJ_TORQUE_ACTUAL, 0, self.timeout)
            value = permille * 0.001 * self.rated_torque()
            return struct.pack("<f", value)
        if kind == "v_bus":
            raw = read_u32(bus, node, 0x200B, 4, self.timeout)
            return struct.pack("<f", raw * 0.001)
        if kind == "i_bus":
            raw = read_i16(bus, node, 0x200B, 3, self.timeout)
            return struct.pack("<f", raw * 0.1)
        if kind == "mos_temp":
            raw = read_i16(bus, node, 0x200B, 1, self.timeout)
            return struct.pack("<f", raw * 0.1)
        if kind == "mot_temp":
            raw = read_i16(bus, node, 0x200B, 2, self.timeout)
            return struct.pack("<f", raw * 0.1)
        if kind == "mode":
            raw = read_i8(bus, node, OBJ_MODES_DISPLAY, 0, self.timeout)
            return struct.pack("<B", raw & 0xFF)
        if kind == "fault":
            raw = read_u16(bus, node, OBJ_ERROR_CODE, 0, self.timeout)
            return struct.pack("<H", raw)
        if kind == "gate_drive":
            raw = self.statusword()
            enabled = (raw & SW_STATE_MASK) == SW_OPERATION_ENABLED
            return struct.pack("<B", 1 if enabled else 0)
        raise EpError("未知的派生量: %s" % kind)

    def write_value(self, ep_id, data, read_back=False):
        entry = self.by_id[ep_id]
        src = entry.get("_src")
        if not src or src[0] != "od":
            raise EpError("%s 不支持写入" % entry["name"])
        _, index, sub = src
        download(self.bus, self.node_id, index, sub, data, self.timeout)
        if read_back:
            return upload(self.bus, self.node_id, index, sub, self.timeout)
        return b""

    def call_action(self, ep_id, via_read=False):
        entry = self.by_id[ep_id]
        action_name = entry.get("_action")
        if not action_name:
            raise EpError("%s 不是动作端点" % entry["name"])
        bus, node = self.bus, self.node_id
        if action_name == "save":
            stop_if_enabled(bus, node, timeout=self.timeout)
            write_u32(bus, node, OBJ_SAVE, 1, SDO_SIGNATURE_SAVE, self.timeout)
        elif action_name == "reset_config":
            stop_if_enabled(bus, node, timeout=self.timeout)
            write_u32(bus, node, OBJ_RESTORE_DEFAULTS, 1, SDO_SIGNATURE_LOAD,
                      self.timeout)
        elif action_name == "erase_config":
            stop_if_enabled(bus, node, timeout=self.timeout)
            write_u32(bus, node, OBJ_ERASE_CONFIG, 0, SDO_SIGNATURE_ERASE,
                      self.timeout)
        elif action_name == "calibrate":
            # 固件只在门极关闭且停在菜单态时受理（CiA 402 失能即可）
            stop_if_enabled(bus, node, timeout=self.timeout)
            write_u32(bus, node, OBJ_CALIBRATE, 0, SDO_SIGNATURE_CALIBRATE,
                      self.timeout)
        elif action_name == "reboot":
            nmt(bus, node, NMT_RESET_NODE)
        elif action_name == "fault_reset":
            nmt(bus, node, NMT_START)
            time.sleep(0.05)
            write_u16(bus, node, OBJ_CONTROLWORD, 0, 0x0000, self.timeout)
            write_u16(bus, node, OBJ_CONTROLWORD, 0, 0x0080, self.timeout)
            sync(bus)
            time.sleep(0.1)
            write_u16(bus, node, OBJ_CONTROLWORD, 0, 0x0000, self.timeout)
        elif action_name == "nmt_start":
            nmt(bus, node, NMT_START)
        elif action_name == "nmt_stop":
            nmt(bus, node, NMT_STOP)
        elif action_name == "motor_mode":
            enable_drive(self, MODE_CSP)
        elif action_name == "idle_mode":
            disable_drive(self)
        else:
            raise EpError("未知动作: %s" % action_name)

    # -- 发现 -------------------------------------------------------------

    def sniff(self, seconds=2.0):
        """被动监听心跳/EMCY，返回 `{(node, kind): count}`。"""
        counts = {}
        end = time.time() + max(seconds, 0.0)
        while True:
            left = end - time.time()
            frame = self.bus.recv(left if left > 0 else 0)
            if frame is None:
                break
            can_id, data = frame
            if not data:
                continue
            if 0x700 <= can_id <= 0x77F:
                key = (can_id - 0x700, "heartbeat")
            elif 0x081 <= can_id <= 0x0FF:
                # 0x080 是 SYNC，不是 node 0 的 EMCY
                key = (can_id - 0x080, "emcy")
            else:
                continue
            counts[key] = counts.get(key, 0) + 1
        return counts

    def probe(self, timeout=0.2):
        try:
            read_u32(self.bus, self.node_id, OBJ_DEVICE_TYPE, 0, timeout)
            return True
        except EpError:
            return False


def set_controlword(link, value, do_sync=True):
    write_u16(link.bus, link.node_id, OBJ_CONTROLWORD, 0, value, link.timeout)
    if do_sync:
        sync(link.bus)


def wait_status(link, mask=SW_STATE_MASK, want=None, timeout=1.0):
    end = time.time() + timeout
    while time.time() < end:
        status = link.statusword()
        if want is None or (status & mask) == want:
            return status
        time.sleep(0.02)
    return link.statusword()


def enable_drive(link, mode, current_permille=None):
    """CiA 402 使能到 Operation Enabled（CSP/CSV/CST 都先走同一条链）。"""
    bus, node = link.bus, link.node_id
    nmt(bus, node, NMT_START)
    time.sleep(0.05)
    if current_permille is not None:
        # 0x6073 是 0x6075 额定电流的千分比；固件会再按 I_MAX 收口，所以这里
        # 允许 >1000（例如 12 A / 4 A 额定 = 3000）。
        write_u16(bus, node, OBJ_MAX_CURRENT, 0,
                  max(1, min(4000, int(current_permille))), link.timeout)
    write_i8(bus, node, OBJ_MODES_OF_OPERATION, 0, mode, link.timeout)
    if mode == MODE_CSP:
        pos = read_i32(bus, node, OBJ_POSITION_ACTUAL, 0, link.timeout)
        write_i32(bus, node, OBJ_TARGET_POSITION, 0, pos, link.timeout)
    elif mode == MODE_CSV:
        write_i32(bus, node, OBJ_TARGET_VELOCITY, 0, 0, link.timeout)
    elif mode == MODE_CST:
        write_i16(bus, node, OBJ_TARGET_TORQUE, 0, 0, link.timeout)
    for value in (0x0006, 0x0007, 0x000F):
        set_controlword(link, value)
        time.sleep(0.03)
    status = wait_status(link, want=SW_OPERATION_ENABLED, timeout=1.5)
    if (status & SW_STATE_MASK) != SW_OPERATION_ENABLED:
        raise EpError("CANopen 节点 %d 没有进入 Operation Enabled（0x6041=0x%04X）"
                      % (node, status))


def disable_drive(link):
    try:
        set_controlword(link, 0x0000)
        wait_status(link, want=None, timeout=0.5)
        # 等待状态离开 Operation Enabled（不是必须，但便于紧接着写 flash）
        end = time.time() + 1.0
        while time.time() < end:
            if not link.is_operation_enabled():
                return
            time.sleep(0.02)
    except EpError:
        pass


def read_tpdo(bus, node, timeout=0.05):
    """收一帧 TPDO1/2，返回 `{"statusword","mode","position","velocity","torque"}`。"""
    out = {}
    end = time.time() + max(timeout, 0.0)
    while True:
        left = end - time.time()
        frame = bus.recv(left if left > 0 else 0)
        if frame is None:
            break
        can_id, data = frame
        if can_id == TX_TPDO1_BASE + node and len(data) >= 7:
            status, mode, pos = struct.unpack_from("<HBi", data, 0)
            out["statusword"] = status
            out["mode"] = mode
            out["position"] = pos
        elif can_id == TX_TPDO2_BASE + node and len(data) >= 8:
            status, vel, torque = struct.unpack_from("<Hih", data, 0)
            out["statusword"] = status
            out["velocity"] = vel
            out["torque"] = torque
    return out


__all__ = [
    "NMT_START", "NMT_STOP", "NMT_PREOP", "NMT_RESET_NODE", "NMT_RESET_COMM",
    "SDO_SIGNATURE_ERASE", "SDO_SIGNATURE_LOAD", "SDO_SIGNATURE_SAVE",
    "OBJ_STATUSWORD", "OBJ_CONTROLWORD", "OBJ_SAVE", "OBJ_RESTORE_DEFAULTS",
    "OBJ_ERASE_CONFIG", "MODE_PP", "MODE_PV", "MODE_CSP", "MODE_CSV", "MODE_CST",
    "SW_OPERATION_ENABLED", "nmt", "sync", "upload", "download", "read_u8",
    "read_i8", "read_u16", "read_i16", "read_u32", "read_i32", "read_string",
    "write_u8", "write_i8", "write_u16", "write_i16", "write_u32", "write_i32",
    "stop_if_enabled", "factory_reset", "CanopenLink", "set_controlword",
    "wait_status", "enable_drive", "disable_drive", "read_tpdo",
]
