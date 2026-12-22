"""LEGACY（11-bit 标准帧，`ID = (opcode << 7) | node`）客户端。

固件的 LEGACY 协议本来就有遥测/命令的 float 帧，只是没有参数树。这里把
它包装成 endpoint 协议的样子（合成描述符）：

* 遥测/配置用 `READ_VARS(0x5)` 轮询一两个 `CAN_VAR_*`；
* 命令用 `SET_PV(0x1)` / `SET_GAINS(0x2)` / `SET_TFF(0x3)`；
* CSP/CSV/TORQUE/CURRENT 用固件新增的 `0x7/0x8/0x9/0xA`。**LEGACY 的所有
  浮点/整数字段都是小端**（布局与 CYBERBEAST 同名帧相同，但 CYBERBEAST 是大端）；
* `CONTROL(0x6)` 的 `1..6` 做进电机/待机/清零/恢复默认/擦除/重启。

`bus` 只要是 `SlcanBus` / `PyCanBus`（`send(id, data, extended=)` /
`recv(timeout) -> (id, data)`）即可。
"""

import struct
import time

from .errors import EpError
from .synthetic import DescriptorLink

OP_SET_PV = 0x1
OP_SET_GAINS = 0x2
OP_SET_TFF = 0x3
OP_SET_REPLY_FORMAT = 0x4
OP_READ_VARS = 0x5
OP_CONTROL = 0x6
OP_POS_CONTROL = 0x7
OP_VEL_CONTROL = 0x8
OP_TORQUE_CONTROL = 0x9
OP_CURRENT_CONTROL = 0xA
OP_TELEMETRY = 0xF

CTRL_MOTOR = 1
CTRL_MENU = 2
CTRL_ZERO = 3
CTRL_RESET_CONFIG = 4
CTRL_ERASE_CONFIG = 5
CTRL_REBOOT = 6

VAR_POSITION = 0
VAR_VELOCITY = 1
VAR_I_Q = 2
VAR_I_D = 3
VAR_TORQUE = 4
VAR_V_BUS = 5
VAR_V_Q = 6
VAR_V_D = 7
VAR_I_A = 8
VAR_I_B = 9
VAR_I_C = 10
VAR_THETA_ELEC = 11
VAR_FW_INT = 12
VAR_FAULT = 13
VAR_P_MAX = 14
VAR_V_MAX = 15
VAR_KP_MAX = 16
VAR_KD_MAX = 17
VAR_I_MAX = 18
VAR_KT = 19
VAR_GR = 20
VAR_CAN_TIMEOUT = 21
VAR_VERSION = 22          # CAN_VAR_VERSION
VAR_MODE = 23             # CAN_VAR_MODE, fsm.h 的 MENU_MODE = 0

FSM_MOTOR_MODE = 2


def can_id(opcode, node):
    return ((opcode & 0xF) << 7) | (int(node) & 0x7F)


def _drain(bus):
    while bus.recv(0) is not None:
        pass


def _settle_drain(bus, delay=0.01):
    """等上一个请求的遥测应答落地再清掉，避免下一次读把旧帧当成新应答。"""
    time.sleep(delay)
    _drain(bus)


def _wait_telemetry(bus, node, timeout):
    want = can_id(OP_TELEMETRY, node)
    end = time.time() + max(timeout, 0.0)
    while True:
        left = end - time.time()
        frame = bus.recv(left if left > 0 else 0)
        if frame is None:
            return None
        frame_id, data = frame
        if frame_id == want and len(data) >= 8:
            return data


def read_vars(bus, node, var_a, var_b=None, timeout=0.5):
    """读一个或两个 `CAN_VAR_*`，返回 `(a, b)`；`b` 缺省为 NaN。"""
    payload = bytes([int(var_a)]) if var_b is None else bytes([int(var_a), int(var_b)])
    _drain(bus)
    bus.send(can_id(OP_READ_VARS, node), payload, extended=False)
    data = _wait_telemetry(bus, node, timeout)
    if data is None:
        raise EpError("LEGACY 节点 %d 没有应答（检查 --can-id / --bitrate / 接线）" % node)
    a = struct.unpack_from("<f", data, 0)[0]
    b = struct.unpack_from("<f", data, 4)[0]
    return a, b


def control(bus, node, command):
    bus.send(can_id(OP_CONTROL, node), bytes([int(command)]), extended=False)


def set_reply_format(bus, node, var_a=VAR_POSITION, var_b=VAR_VELOCITY):
    bus.send(can_id(OP_SET_REPLY_FORMAT, node),
             bytes([int(var_a) & 0xFF, int(var_b) & 0xFF]), extended=False)


def send_set_pv(bus, node, position, velocity):
    bus.send(can_id(OP_SET_PV, node),
             struct.pack("<ff", float(position), float(velocity)), extended=False)


def send_set_gains(bus, node, kp, kd):
    bus.send(can_id(OP_SET_GAINS, node),
             struct.pack("<ff", float(kp), float(kd)), extended=False)


def send_set_tff(bus, node, torque):
    bus.send(can_id(OP_SET_TFF, node), struct.pack("<f", float(torque)), extended=False)


def _finite(value, label):
    value = float(value)
    if value != value or value in (float("inf"), float("-inf")):
        raise EpError("%s 不接受 NaN/Inf" % label)
    return value


def pack_pos(deg, rpm=0.0, amps=0.0):
    """LEGACY CSP：`<f32 度><i16 RPM><i16 0.1A>`，全部小端。"""
    deg = _finite(deg, "position")
    rpm = _finite(rpm, "velocity")
    amps = _finite(amps, "current")
    rpm_i = max(-32768, min(32767, int(round(rpm))))
    amp_i = max(-32768, min(32767, int(round(amps * 10.0))))
    return struct.pack("<fhh", deg, rpm_i, amp_i)


def pack_vel(rpm, amps):
    """LEGACY CSV：`<f32 RPM><f32 电机 A>`，全部小端。"""
    return struct.pack("<ff", _finite(rpm, "velocity"), _finite(amps, "current"))


def send_pos(bus, node, deg, rpm=0.0, amps=0.0):
    bus.send(can_id(OP_POS_CONTROL, node), pack_pos(deg, rpm, amps), extended=False)


def send_vel(bus, node, rpm, amps):
    bus.send(can_id(OP_VEL_CONTROL, node), pack_vel(rpm, amps), extended=False)


def send_torque(bus, node, torque_motor_nm):
    bus.send(can_id(OP_TORQUE_CONTROL, node),
             struct.pack("<f", _finite(torque_motor_nm, "torque")), extended=False)


def send_current(bus, node, amps_motor):
    bus.send(can_id(OP_CURRENT_CONTROL, node),
             struct.pack("<f", _finite(amps_motor, "current")), extended=False)


def wait_telemetry(bus, node, timeout=0.5):
    """等到一帧遥测，返回 `(pos, vel)`（rad / rad·s⁻¹，输出轴）。"""
    data = _wait_telemetry(bus, node, timeout)
    if data is None:
        return None
    return (struct.unpack_from("<f", data, 0)[0],
            struct.unpack_from("<f", data, 4)[0])


def probe(bus, node, timeout=0.2):
    """节点在线就返回版本号，离线返回 None。"""
    try:
        version, _ = read_vars(bus, node, VAR_VERSION, timeout=timeout)
        return version
    except EpError:
        return None


def stop_and_check_menu(bus, node, timeout=1.0):
    """先发 MENU（停机/清锁存故障），再确认 FSM 已回到 MENU_MODE。

    门极只在 MOTOR_MODE 打开，所以 MENU 就等于门极关闭；erase/reset 两个
    固件标志都只在门极关闭时生效。
    """
    control(bus, node, CTRL_MENU)
    time.sleep(0.15)
    mode, _ = read_vars(bus, node, VAR_MODE, timeout=timeout)
    if int(round(mode)) != 0:
        raise EpError(
            "LEGACY 节点 %d 仍在模式 %d（MENU_MODE = 0）：先停机/清故障，"
            "再恢复出厂。" % (node, int(round(mode))))


def factory_reset(bus, node, mode="erase"):
    """`mode="erase"` 删除配置区；`mode="defaults"` 写默认值。"""
    stop_and_check_menu(bus, node)
    control(bus, node, CTRL_ERASE_CONFIG if mode == "erase" else CTRL_RESET_CONFIG)


# ---- 合成描述符 ---------------------------------------------------------

def _entries():
    out = []
    next_id = [0x8000]

    def add(name, type_name, access, **meta):
        ep_id = next_id[0]
        next_id[0] += 1
        meta.update({"id": ep_id, "name": name, "type": type_name, "access": access})
        out.append(meta)
        return ep_id

    def act(name, control_code):
        ep_id = next_id[0]
        next_id[0] += 1
        out.append({"id": ep_id, "name": name, "type": "function", "access": "w",
                    "_action": ("control", control_code)})

    # 遥测
    add("telemetry.position", "float", "r", _src=("var_f", VAR_POSITION),
        unit="rad", brief="输出轴多圈位置")
    add("telemetry.velocity", "float", "r", _src=("var_f", VAR_VELOCITY),
        unit="rad/s", brief="输出轴速度")
    add("telemetry.i_q", "float", "r", _src=("var_f", VAR_I_Q), unit="A",
        brief="q 轴电流（滤波）")
    add("telemetry.i_d", "float", "r", _src=("var_f", VAR_I_D), unit="A",
        brief="d 轴电流（滤波）")
    add("telemetry.torque", "float", "r", _src=("var_f", VAR_TORQUE), unit="N·m",
        brief="转矩估计（输出轴）")
    add("telemetry.v_bus", "float", "r", _src=("var_f", VAR_V_BUS), unit="V",
        brief="母线电压")
    add("telemetry.v_q", "float", "r", _src=("var_f", VAR_V_Q))
    add("telemetry.v_d", "float", "r", _src=("var_f", VAR_V_D))
    add("telemetry.i_a", "float", "r", _src=("var_f", VAR_I_A), unit="A")
    add("telemetry.i_b", "float", "r", _src=("var_f", VAR_I_B), unit="A")
    add("telemetry.i_c", "float", "r", _src=("var_f", VAR_I_C), unit="A")
    add("telemetry.theta_elec", "float", "r", _src=("var_f", VAR_THETA_ELEC),
        unit="rad")
    add("telemetry.fw_int", "float", "r", _src=("var_f", VAR_FW_INT), unit="A",
        brief="弱磁电流")
    add("telemetry.fault", "uint16", "r", _src=("var_u16", VAR_FAULT),
        brief="锁存故障位")
    add("telemetry.mode", "uint8", "r", _src=("var_u8", VAR_MODE),
        brief="FSM 状态（0 = MENU，2 = MOTOR）")
    add("telemetry.gate_drive", "bool", "r", _src=("gate",),
        brief="门极使能（MOTOR_MODE = 2）")

    # 只读配置/状态
    add("config.p_max", "float", "r", _src=("var_f", VAR_P_MAX), unit="rad")
    add("config.v_max", "float", "r", _src=("var_f", VAR_V_MAX), unit="rad/s")
    add("config.kp_max", "float", "r", _src=("var_f", VAR_KP_MAX))
    add("config.kd_max", "float", "r", _src=("var_f", VAR_KD_MAX))
    add("config.i_max", "float", "r", _src=("var_f", VAR_I_MAX), unit="A")
    add("config.kt", "float", "r", _src=("var_f", VAR_KT), unit="N·m/A")
    add("config.gr", "float", "r", _src=("var_f", VAR_GR))
    add("config.can_timeout", "float", "r", _src=("var_f", VAR_CAN_TIMEOUT),
        unit="ms")

    # 版本（老协议只有 major + 0.01*minor，没有 revision/unreleased；
    # 不伪造 system.fw_version_revision，显示层会写成 1.1.x）
    add("system.fw_version_major", "uint8", "r", _src=("version", "major"))
    add("system.fw_version_minor", "uint8", "r", _src=("version", "minor"))

    # 命令（只写）。p_des / v_des 是两个一组，写其中一个时另一个保持缓存值。
    add("command.p_des", "float", "w", _src=("cmd_p",), unit="rad",
        brief="位置目标（输出轴）")
    add("command.v_des", "float", "w", _src=("cmd_v",), unit="rad/s",
        brief="速度目标（输出轴）")
    add("command.kp", "float", "w", _src=("cmd_kp",))
    add("command.kd", "float", "w", _src=("cmd_kd",))
    add("command.t_ff", "float", "w", _src=("cmd_tff",), unit="N·m")

    # 动作
    act("action.motor_mode", CTRL_MOTOR)
    act("action.idle_mode", CTRL_MENU)
    act("action.clear_fault", CTRL_MENU)
    act("action.zero", CTRL_ZERO)
    act("action.reset_config", CTRL_RESET_CONFIG)
    act("action.erase_config", CTRL_ERASE_CONFIG)
    act("action.reboot", CTRL_REBOOT)
    return out


class LegacyLink(DescriptorLink):
    """把 LEGACY 帧包装成 endpoint link。"""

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
        self._p_des = 0.0
        self._v_des = 0.0
        self._kp = 0.0
        self._kd = 0.0
        self._version = None
        self._version_at = 0.0
        super(LegacyLink, self).__init__(_entries())
        # 遥测应答固定为位置/速度；这也是一个“节点在线”的轻量探测。
        try:
            _drain(self.bus)
            set_reply_format(self.bus, self.node_id)
            _settle_drain(self.bus)
        except Exception:
            pass

    def close(self):
        if self._owns_bus:
            self.bus.close()

    def describe(self):
        return "LEGACY %s %s @ %d bit/s，node %d" % (
            self.interface, self.channel or "", self.bitrate, self.node_id)

    def _version_parts(self):
        now = time.time()
        if self._version is not None and now - self._version_at < 1.0:
            return self._version
        version, _ = read_vars(self.bus, self.node_id, VAR_VERSION,
                               timeout=self.timeout)
        major = int(version)
        minor = int(round((version - major) * 100.0))
        if minor < 0:
            minor = 0
        self._version = (major, minor)
        self._version_at = now
        return self._version

    def read_value(self, ep_id, size):
        entry = self.by_id[ep_id]
        src = entry.get("_src")
        if not src:
            raise EpError("%s 不是可读端点" % entry["name"])
        kind = src[0]
        if kind == "version":
            value = self._version_parts()[("major", "minor").index(src[1])]
            return struct.pack("<B", value & 0xFF)
        if kind == "var_u8":
            value, _ = read_vars(self.bus, self.node_id, src[1], timeout=self.timeout)
            return struct.pack("<B", int(round(value)) & 0xFF)
        if kind == "var_u16":
            value, _ = read_vars(self.bus, self.node_id, src[1], timeout=self.timeout)
            return struct.pack("<H", int(round(value)) & 0xFFFF)
        if kind == "var_f":
            value, _ = read_vars(self.bus, self.node_id, src[1], timeout=self.timeout)
            return struct.pack("<f", float(value))
        if kind == "gate":
            value, _ = read_vars(self.bus, self.node_id, VAR_MODE,
                                 timeout=self.timeout)
            return struct.pack("<B", 1 if int(round(value)) == FSM_MOTOR_MODE else 0)
        raise EpError("%s: 不支持的读来源 %r" % (entry["name"], src))

    def write_value(self, ep_id, data, read_back=False):
        entry = self.by_id[ep_id]
        src = entry.get("_src")
        if not src or src[0] not in ("cmd_p", "cmd_v", "cmd_kp", "cmd_kd", "cmd_tff"):
            raise EpError("%s 不支持写入" % entry["name"])
        value = struct.unpack("<f", data)[0]
        kind = src[0]
        if kind == "cmd_p":
            self._p_des = value
            send_set_pv(self.bus, self.node_id, self._p_des, self._v_des)
        elif kind == "cmd_v":
            self._v_des = value
            send_set_pv(self.bus, self.node_id, self._p_des, self._v_des)
        elif kind == "cmd_kp":
            self._kp = value
            send_set_gains(self.bus, self.node_id, self._kp, self._kd)
        elif kind == "cmd_kd":
            self._kd = value
            send_set_gains(self.bus, self.node_id, self._kp, self._kd)
        else:
            send_set_tff(self.bus, self.node_id, value)
        _settle_drain(self.bus)
        return b""

    def call_action(self, ep_id, via_read=False):
        entry = self.by_id[ep_id]
        src = entry.get("_action")
        if not src or src[0] != "control":
            raise EpError("%s 不是动作端点" % entry["name"])
        _drain(self.bus)
        control(self.bus, self.node_id, src[1])
        _settle_drain(self.bus)


__all__ = [
    "OP_SET_PV", "OP_SET_GAINS", "OP_SET_TFF", "OP_SET_REPLY_FORMAT",
    "OP_READ_VARS", "OP_CONTROL", "OP_POS_CONTROL", "OP_VEL_CONTROL",
    "OP_TORQUE_CONTROL", "OP_CURRENT_CONTROL", "OP_TELEMETRY",
    "CTRL_MOTOR", "CTRL_MENU", "CTRL_ZERO", "CTRL_RESET_CONFIG",
    "CTRL_ERASE_CONFIG", "CTRL_REBOOT",
    "VAR_POSITION", "VAR_VELOCITY", "VAR_I_Q", "VAR_I_D", "VAR_TORQUE",
    "VAR_V_BUS", "VAR_I_MAX", "VAR_VERSION", "VAR_MODE", "FSM_MOTOR_MODE",
    "can_id", "read_vars", "control", "set_reply_format", "send_set_pv",
    "send_set_gains", "send_set_tff", "pack_pos", "pack_vel", "send_pos",
    "send_vel", "send_torque", "send_current", "wait_telemetry", "probe",
    "stop_and_check_menu", "factory_reset", "LegacyLink",
]
