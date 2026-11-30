"""CYBERBEAST 帧级实时层：编解码 + 单读线程分发 + 100 Hz 伺服环。

`Device`/`CanLink` 走 SDO，一次读写一个往返，适合配置和标定，不适合 30–100 Hz
的闭环（6 轴 30 Hz 光读位置就要 12 帧）。这里补的是**控制帧**那条路：

    MIT      0x00  8B   pos/vel/kp/kd/tau 12–16 bit 位域（输出端单位）
    CSP      0x01  8B   f32 度 + int16 RPM + int16 0.1A
    CSV      0x02  8B   f32 RPM + f32 A（电机端）
    TORQUE   0x03  4B   f32 N·m（电机端）
    CURRENT  0x04  4B   f32 A（电机端）
    响应     同 msgtype  8B  pos/vel/Iq/错误/模式/两路温度

一条单播控制帧就回一条 8B 响应，所以 N 轴一拍 = 2N 帧。6 轴 @1 Mbit Classic
≈ 1.7 ms，30 Hz 只占 5% 总线。

与 SDO 共存的规则：`CyberBeastMaster` 独占物理总线的 recv，控制帧/心跳进状态
缓存，**其余帧（SDO/查询/描述符）进 FIFO**，`CanLink` 通过 `master.bus_view`
取用。这样一个读线程、一条总线，不会互相抢帧。

        bus ──► CyberBeastMaster._reader ──┬─► states[node]（控制帧、心跳）
                                           └─► sdo queue ──► CanLink/Device

    ServoLoop（线程）─► master.send_csp/send_mit ─► bus
                     ◄─ states[node]（非阻塞读缓存）

固件侧的对应实现：Core/Src/can_cyberbeast.c、Core/Inc/can_cyberbeast_codec.h。
改这里必须同时改那边，`tests/test_realtime.py` 里有位级对照用例。
"""

import logging
import math
import threading
import time
from queue import Empty, Full, Queue

from .protocol import cb_id, cb_id_fields

_LOGGER = logging.getLogger(__name__)

# ---- 协议常量（与固件一致）------------------------------------------------

CB_PRI_CRITICAL = 0
CB_PRI_EMERGENCY = 1
CB_PRI_HIGH_CTRL = 2
CB_PRI_CTRL = 3
CB_PRI_CONFIG = 4
CB_PRI_QUERY = 5
CB_PRI_STATUS = 6

CB_MSG_MIT = 0x00
CB_MSG_CSP = 0x01
CB_MSG_CSV = 0x02
CB_MSG_TORQUE = 0x03
CB_MSG_CURRENT = 0x04
CB_MSG_HEARTBEAT = 0x48
CB_MSG_ESTOP = 0xC0
CB_MSG_FAULT_ALERT = 0xC1
CB_MSG_SET_ZERO = 0x61
CB_MSG_START = 0x62
CB_MSG_STOP = 0x63
CB_MSG_CLEAR_ERRORS = 0x65

# 固件 can_cyberbeast.c: CB_MIT_POS_MAX —— config.p_max=0（关软限位）时 MIT
# 位置位域的满量程。上位机必须用同一个值，否则位置按比例缩错。
CB_MIT_POS_MAX = 12.5

# MIT 响应里的 ModeState nibble
CB_MODE_CALIBRATING = 1
CB_MODE_IDLE = 2
CB_MODE_CLOSED_LOOP = 3
CB_MODE_MIT = 4
CB_MODE_POSITION = 5
CB_MODE_VELOCITY = 6
CB_MODE_TORQUE = 7

CB_MODE_NAMES = {
    0: "none", 1: "calibrating", 2: "idle", 3: "closed_loop",
    4: "mit", 5: "position", 6: "velocity", 7: "torque",
}

# MIT 响应错误码（cb_error_code）
CB_ERR_NAMES = {
    0x0: "none", 0x3: "controller", 0x4: "voltage", 0x6: "over_current",
    0x9: "can_timeout", 0xF: "multiple",
}

MODE_NAMES = CB_MODE_NAMES

#: 目标位置的绝对上限（rad）。只是防"NaN/离谱值"的兜底；真正的行程由驱动器的
#: config.p_min/p_max 软限位负责。
_TARGET_ABS_LIMIT = 1.0e4


def _finite(value, label, name):
    """拒绝 NaN/Inf。固件的 NaN 语义是"非法帧丢弃"或"映射到下界"，都不能靠。"""
    value = float(value)
    if value != value or value in (float("inf"), float("-inf")):
        raise ValueError("%s: %s 是 NaN/Inf，拒绝下发" % (name, label))
    return value


# ---- 定标与编解码 ---------------------------------------------------------


def float_to_uint(value, low, high, bits):
    """与固件 cb_float_to_uint 同式：先钳位、NaN→0、截断取整。"""
    if not (high > low):
        return 0
    if value != value:                      # NaN
        return 0
    if value < low:
        value = low
    elif value > high:
        value = high
    span = high - low
    return int((value - low) * ((1 << bits) - 1) / span)


def uint_to_float(raw, low, high, bits):
    """与固件 cb_uint_to_float 同式。"""
    if not (high > low):
        return low
    span = high - low
    return raw * span / ((1 << bits) - 1) + low


class MitRanges(object):
    """MIT 帧的满量程。必须和设备的 config.* 一致（连接期读回）。"""

    __slots__ = ("pos_max", "vel_max", "kp_max", "kd_max", "tau_max", "cur_max")

    def __init__(self, pos_max=CB_MIT_POS_MAX, vel_max=65.0, kp_max=500.0,
                 kd_max=5.0, tau_max=5.0, cur_max=None):
        self.pos_max = float(pos_max) if pos_max > 0 else CB_MIT_POS_MAX
        self.vel_max = float(vel_max) if vel_max > 0 else 1.0
        self.kp_max = float(kp_max) if kp_max > 0 else 1.0
        self.kd_max = float(kd_max) if kd_max > 0 else 1.0
        self.tau_max = float(tau_max) if tau_max > 0 else 1.0
        # 响应帧电流位域的量程 = I_MAX × GR（电机端 A），与固件 cb_mit_range 一致
        self.cur_max = float(cur_max) if cur_max else self.tau_max

    def __repr__(self):
        return ("MitRanges(pos=±%g, vel=±%g, kp=%g, kd=%g, tau=±%g)"
                % (self.pos_max, self.vel_max, self.kp_max, self.kd_max,
                   self.tau_max))


def pack_mit_cmd(ranges, pos, vel=0.0, kp=0.0, kd=0.0, tau=0.0):
    """MIT 8 字节命令（大端位域），与 cb_mit_unpack_cmd 逐位对齐。

    [0-1] pos int16  [2-3] vel 12b|kp 高 4b  [4] kp 低 8b
    [5-6] kd 12b|tau 高 4b  [7] tau 低 8b
    """
    for label, value in (("pos", pos), ("vel", vel), ("kp", kp),
                         ("kd", kd), ("tau", tau)):
        _finite(value, label, "pack_mit_cmd")
    p_i = float_to_uint(pos, -ranges.pos_max, ranges.pos_max, 16)
    v_i = float_to_uint(vel, -ranges.vel_max, ranges.vel_max, 12)
    kp_i = float_to_uint(kp, 0.0, ranges.kp_max, 12)
    kd_i = float_to_uint(kd, 0.0, ranges.kd_max, 12)
    t_i = float_to_uint(tau, -ranges.tau_max, ranges.tau_max, 12)
    return bytes((
        (p_i >> 8) & 0xFF, p_i & 0xFF,
        (v_i >> 4) & 0xFF, ((v_i & 0x0F) << 4) | ((kp_i >> 8) & 0x0F),
        kp_i & 0xFF,
        (kd_i >> 4) & 0xFF, ((kd_i & 0x0F) << 4) | ((t_i >> 8) & 0x0F),
        t_i & 0xFF,
    ))


def unpack_mit_rsp(data, ranges):
    """MIT 8 字节响应 → dict（输出端 rad / rad·s⁻¹，电流是电机端 A）。"""
    if len(data) < 8:
        raise ValueError("MIT 响应需要 8 字节，收到 %d" % len(data))
    p_i = (data[0] << 8) | data[1]
    v_i = (data[2] << 4) | (data[3] >> 4)
    err = data[3] & 0x0F
    c_i = (data[4] << 4) | (data[5] >> 4)
    mode = data[5] & 0x0F
    cur_max = ranges.cur_max
    return {
        "pos": uint_to_float(p_i, -ranges.pos_max, ranges.pos_max, 16),
        "vel": uint_to_float(v_i, -ranges.vel_max, ranges.vel_max, 12),
        "current": uint_to_float(c_i, -cur_max, cur_max, 12),
        "err": err,
        "err_name": CB_ERR_NAMES.get(err, "0x%X" % err),
        "mode": mode,
        "mode_name": CB_MODE_NAMES.get(mode, "0x%X" % mode),
        "mot_temp": data[6] - 50.0,
        "mos_temp": data[7] - 50.0,
    }


def unpack_mit_cmd(data, ranges):
    """MIT 8 字节命令 → dict（设备侧解码；假设备/仿真器用，也用来做位级对照）。"""
    if len(data) < 8:
        raise ValueError("MIT 命令需要 8 字节，收到 %d" % len(data))
    p_i = (data[0] << 8) | data[1]
    v_i = (data[2] << 4) | (data[3] >> 4)
    kp_i = ((data[3] & 0x0F) << 8) | data[4]
    kd_i = (data[5] << 4) | (data[6] >> 4)
    t_i = ((data[6] & 0x0F) << 8) | data[7]
    return {
        "pos": uint_to_float(p_i, -ranges.pos_max, ranges.pos_max, 16),
        "vel": uint_to_float(v_i, -ranges.vel_max, ranges.vel_max, 12),
        "kp": uint_to_float(kp_i, 0.0, ranges.kp_max, 12),
        "kd": uint_to_float(kd_i, 0.0, ranges.kd_max, 12),
        "tau": uint_to_float(t_i, -ranges.tau_max, ranges.tau_max, 12),
    }


def pack_mit_rsp(ranges, pos, vel=0.0, current=0.0, err=0x0, mode=CB_MODE_IDLE,
                 mot_temp=25.0, mos_temp=25.0):
    """MIT 8 字节响应（假设备/仿真器用），与固件 cb_mit_pack_rsp 逐位对齐。

    温度编码 = °C + 50（0 → −50 °C，255 → +205 °C）。
    """
    p_i = float_to_uint(pos, -ranges.pos_max, ranges.pos_max, 16)
    v_i = float_to_uint(vel, -ranges.vel_max, ranges.vel_max, 12)
    c_i = float_to_uint(current, -ranges.cur_max, ranges.cur_max, 12)
    mt = mot_temp + 50.0
    ft = mos_temp + 50.0
    if mt != mt:
        mt = 0.0
    if ft != ft:
        ft = 0.0
    mt = 0 if mt < 0 else (255 if mt > 255 else int(mt))
    ft = 0 if ft < 0 else (255 if ft > 255 else int(ft))
    return bytes((
        (p_i >> 8) & 0xFF, p_i & 0xFF,
        (v_i >> 4) & 0xFF, ((v_i & 0x0F) << 4) | (err & 0x0F),
        (c_i >> 4) & 0xFF, ((c_i & 0x0F) << 4) | (mode & 0x0F),
        mt, ft,
    ))


def _pack_be_f32(value):
    import struct
    return struct.pack(">f", float(value))


def pack_csp(deg, rpm=0.0, amps=0.0, fd=False):
    """CSP：Classic 8B（f32 度 + int16 RPM + int16 0.1A）/ FD 12B（3×f32）。

    ⚠ amps 是**电机端**电流限幅，0 会被固件当成真的 0 A（`cb_cur_limit()`
    只对 NaN 回退 I_MAX）——所以调用方必须显式给 config.i_max。
    FD 帧允许 amps=NaN（固件按 I_MAX 处理）；Classic 帧是 int16，不能是 NaN。
    """
    import struct
    deg = _finite(deg, "deg", "pack_csp")
    rpm = _finite(rpm, "rpm", "pack_csp")
    if fd:
        return (struct.pack(">f", float(deg)) + struct.pack(">f", float(rpm))
                + struct.pack(">f", float(amps)))
    amps = _finite(amps, "amps", "pack_csp")
    rpm_i = max(-32768, min(32767, int(round(rpm))))
    amp_i = max(-32768, min(32767, int(round(amps * 10.0))))
    return struct.pack(">fhh", float(deg), rpm_i, amp_i)


def pack_csv(rpm, amps):
    import struct
    return struct.pack(">ff", float(rpm), float(amps))


def pack_torque(torque_motor_nm):
    """TORQUE 0x03：电机端 N·m（固件内部 ×GR 换成输出端）。"""
    return _pack_be_f32(torque_motor_nm)


def pack_current(amps_motor):
    """CURRENT 0x04：电机端 A（固件 ×KT×GR）。"""
    return _pack_be_f32(amps_motor)


def unpack_heartbeat(data, gear_ratio=1.0):
    """心跳 → dict（位置/速度换成**输出轴** rad、rad/s）。

    Classic 8B：只有 pos/vel（电机端 turns，×100）和 0.5 A/bit 的 iq。
    FD 19B：另加母线电压/电流、MOS 温度、完整 AxisState。
    """
    if len(data) < 8:
        raise ValueError("心跳至少 8 字节，收到 %d" % len(data))
    out = {
        "life": (data[0] >> 5) & 0x07,
        "err_flags": data[0] & 0x1F,
        "axis_state": (data[1] >> 4) & 0x0F,
        "control_mode": data[1] & 0x0F,
        "mot_temp": data[2] - 50.0,
        "fd": len(data) >= 19,
    }
    inv_gr = 1.0 / gear_ratio if gear_ratio else 1.0
    if out["fd"]:
        import struct
        out["mos_temp"] = data[3] - 50.0
        out["v_bus"] = ((data[4] << 8) | data[5]) * 0.1
        out["i_bus"] = struct.unpack(">h", bytes(data[6:8]))[0] * 0.01
        pos_turns = struct.unpack(">i", bytes(data[8:12]))[0] * 1e-4
        vel_turns = struct.unpack(">i", bytes(data[12:16]))[0] * 1e-4
        out["current"] = struct.unpack(">h", bytes(data[16:18]))[0] * 0.01
        out["axis_state_full"] = data[18]
    else:
        import struct
        pos_turns = struct.unpack(">h", bytes(data[3:5]))[0] * 0.01
        vel_turns = struct.unpack(">h", bytes(data[5:7]))[0] * 0.01
        iq = struct.unpack(">b", bytes([data[7]]))[0]
        out["current"] = iq * 0.5
    out["pos"] = pos_turns * 2.0 * math.pi * inv_gr
    out["vel"] = vel_turns * 2.0 * math.pi * inv_gr
    return out


# ---- 总线分发 -------------------------------------------------------------


class _BusView(object):
    """给 CanLink 用的只读视图：recv 从主站分出来的 SDO FIFO 取帧。

    一个节点一个视图（`_BusView(master, node)`），因为 `CanLink._wait()` 会丢掉
    不属于自己节点的帧——多节点共用一条队列会互相吃掉应答。`node=None` 的视图
    收全部 SDO 帧（单节点/诊断用）。

    物理总线由 CyberBeastMaster 独占，所以这里 close() 不动硬件。
    """

    is_can = True

    def __init__(self, master, node=None):
        self._master = master
        self._node = node
        # 每个视图自己的事务锁：CanLink 的 `_synchronized` 会把 send+recv 整段
        # 包住（最长 timeout）。如果共用主站的发送锁，一次 SDO 读就会把
        # ServoLoop 的发送卡住，超过固件 can_timeout 就掉力矩。
        self._rmc_transaction_lock = threading.RLock()
        self.interface = getattr(master.bus, "interface", "?")
        self.channel = ""

    def describe(self):
        return getattr(self._master.bus, "describe", lambda: "?")()

    def send(self, can_id, data):
        with self._master._send_lock:
            self._master.bus.send(can_id, data)

    def recv(self, timeout=0.0):
        queue = self._master._sdo_queue(self._node)
        try:
            if timeout and timeout > 0:
                return queue.get(timeout=timeout)
            return queue.get_nowait()
        except Empty:
            return None

    def close(self):
        pass


class CyberBeastMaster(object):
    """CYBERBEAST 主站：一个读线程 + 状态缓存 + 控制帧发送。

    `bus` 只要实现 `send(can_id, data)` / `recv(timeout) -> (id, bytes) | None`
    即可（`rmc.transport.can` 的 `PyCanBus` / `SlcanBus` 就是这个形状），
    所以测试里可以直接塞一个 python-can virtual 的壳。
    """

    def __init__(self, bus, master_id=0xFE, gear_ratio=1.0, queue_size=8192,
                 heartbeat=True):
        self.bus = bus
        self.master_id = master_id & 0xFF
        self.gear_ratio = float(gear_ratio) or 1.0
        self._states = {}
        self._state_lock = threading.Lock()
        self._send_lock = threading.RLock()
        self._sdo = Queue(maxsize=queue_size)
        # 全局队列只在有人用 `bus_view`（单节点/诊断）时才喂；多节点走
        # `view_for(node)`，否则每条 SDO 帧会同时进两份队列，白占内存并让
        # `frames_dropped` 虚高（真机上见过 2000+ 的假丢弃）。
        self._sdo_all_active = False
        self._ranges_default = None
        self._ranges_by_node = {}
        self._sdo_by_src = {}
        self._sdo_lock = threading.Lock()
        self._views = {}
        self._seq = 0
        self._stop = threading.Event()
        self._thread = None
        self._bus_view = _BusView(self)
        self.frames_rx = 0
        self.frames_dropped = 0
        self.frames_other = 0
        self.heartbeats = 0
        self.keep_heartbeat = heartbeat
        self.started_at = None

    # -- 生命周期 ---------------------------------------------------------

    def start(self):
        if self._thread is not None:
            return self
        self._stop.clear()
        self._thread = threading.Thread(target=self._reader, name="cb-master",
                                        daemon=True)
        self._thread.start()
        self.started_at = time.time()
        return self

    def stop(self):
        self._stop.set()
        if self._thread is not None:
            self._thread.join(1.0)
            self._thread = None

    def close(self):
        self.stop()

    def __enter__(self):
        return self.start()

    def __exit__(self, *exc):
        self.close()

    @property
    def bus_view(self):
        self._sdo_all_active = True
        return self._bus_view

    def _sdo_queue(self, node):
        """node=None → 全局队列；否则该节点的专用队列（懒创建）。"""
        if node is None:
            return self._sdo
        with self._sdo_lock:
            queue = self._sdo_by_src.get(node)
            if queue is None:
                queue = Queue(maxsize=self._sdo.maxsize)
                self._sdo_by_src[node] = queue
            return queue

    def view_for(self, node):
        """给某个节点专用的 CanLink 视图（多节点 SDO 必需）。"""
        with self._sdo_lock:
            view = self._views.get(node)
            if view is None:
                view = _BusView(self, node)
                self._views[node] = view
            return view

    # -- 发送 -------------------------------------------------------------

    def _next_seq(self):
        self._seq = (self._seq + 1) & 0x03
        return self._seq

    def send_raw(self, msgtype, data, node, pri=CB_PRI_CTRL, seq=None):
        if seq is None:
            seq = self._next_seq()
        cid = cb_id(pri, msgtype, node, self.master_id, seq)
        with self._send_lock:
            self.bus.send(cid, bytes(data))
        return cid

    def send_mit(self, node, ranges, pos, vel=0.0, kp=0.0, kd=0.0, tau=0.0):
        return self.send_raw(CB_MSG_MIT, pack_mit_cmd(ranges, pos, vel, kp, kd, tau), node)

    def send_csp(self, node, deg, rpm=0.0, amps=0.0, fd=False):
        return self.send_raw(CB_MSG_CSP, pack_csp(deg, rpm, amps, fd), node)

    def send_csv(self, node, rpm, amps):
        return self.send_raw(CB_MSG_CSV, pack_csv(rpm, amps), node)

    def send_torque(self, node, torque_motor_nm):
        return self.send_raw(CB_MSG_TORQUE, pack_torque(torque_motor_nm), node)

    def send_current(self, node, amps_motor):
        return self.send_raw(CB_MSG_CURRENT, pack_current(amps_motor), node)

    def start_motor(self, node, pri=CB_PRI_CRITICAL):
        return self.send_raw(CB_MSG_START, b"", node, pri)

    def stop_motor(self, node, pri=CB_PRI_CRITICAL):
        return self.send_raw(CB_MSG_STOP, b"", node, pri)

    def clear_errors(self, node, pri=CB_PRI_CRITICAL):
        return self.send_raw(CB_MSG_CLEAR_ERRORS, b"", node, pri)

    def zero(self, node):
        return self.send_raw(CB_MSG_SET_ZERO, b"", node, CB_PRI_CONFIG)

    def estop(self, node=None, pri=CB_PRI_EMERGENCY):
        """0xC0 急停：固件把 FAULT_ESTOP 锁进 controller.fault，下一拍进
        FAULT_MODE 关栅。node=None 时用 0xFF 全局广播。"""
        return self.send_raw(CB_MSG_ESTOP, b"", 0xFF if node is None else node, pri)

    # -- 状态 -------------------------------------------------------------

    def state(self, node):
        with self._state_lock:
            item = self._states.get(node)
            return dict(item) if item else None

    def position(self, node, default=float("nan")):
        item = self.state(node)
        return (item or {}).get("pos", default)

    def state_age(self, node):
        item = self.state(node)
        return None if not item else time.time() - item["ts"]

    def states(self):
        with self._state_lock:
            return {k: dict(v) for k, v in self._states.items()}

    def _update(self, node, values):
        now = time.time()
        with self._state_lock:
            item = self._states.setdefault(node, {})
            item.update(values)
            item["ts"] = now
            item["age"] = 0.0
            return item

    # -- 收 ---------------------------------------------------------------

    def _reader(self):
        while not self._stop.is_set():
            try:
                frame = self.bus.recv(0.05)
            except Exception:
                if self._stop.is_set():
                    break
                time.sleep(0.005)
                continue
            if frame is None:
                continue
            try:
                cid, data = frame
            except (TypeError, ValueError):
                continue
            self.frames_rx += 1
            pri, msgtype, dest, src, seq = cb_id_fields(cid)
            try:
                self._route(cid, msgtype, dest, src, data)
            except Exception:
                self.frames_other += 1

    def _route(self, cid, msgtype, dest, src, data):
        if dest != self.master_id:
            self.frames_other += 1
            return
        if msgtype in (CB_MSG_MIT, CB_MSG_CSP, CB_MSG_CSV, CB_MSG_TORQUE):
            self._update(src, {
                "rsp": unpack_mit_rsp(data, self._rsp_ranges(src)),
                "last_control_ts": time.time(),
            })
            self._merge_control_rsp(src)
            return
        if msgtype == CB_MSG_HEARTBEAT:
            self.heartbeats += 1
            hb = unpack_heartbeat(data, self.gear_ratio)
            self._update(src, {"hb": hb, "hb_ts": time.time()})
            return
        if msgtype == CB_MSG_FAULT_ALERT:
            self._update(src, {"fault_alert": bytes(data)})
            return
        # 其余交给 CanLink（SDO / 查询 / 描述符 / 配置应答）
        item = (cid, bytes(data))
        if self._sdo_all_active:
            try:
                self._sdo.put_nowait(item)
            except Full:
                self.frames_dropped += 1
        if src in self._views:
            # 没有 view 的节点不要建队列：否则整份 JSON 描述符会留在没人读的
            # 队列里，还会把 frames_dropped 冲高
            try:
                self._sdo_queue(src).put_nowait(item)
            except Full:
                self.frames_dropped += 1

    def _rsp_ranges(self, node):
        """每个节点可能有自己的 p_max/i_max（不同关节行程不同），不能共用一份。"""
        rng = self._ranges_by_node.get(node)
        if rng is None:
            rng = self._ranges_default
        if rng is None:
            rng = MitRanges()
            self._ranges_default = rng
        return rng

    def set_ranges(self, ranges, node=None):
        """把连接期读回的 config.* 装进响应解码器（电流量程 = i_max×GR）。

        `node=None` 设默认（单节点/台架）；多轴时按节点各设一份。
        """
        with self._state_lock:
            if node is None:
                self._ranges_default = ranges
            else:
                self._ranges_by_node[node] = ranges

    def _merge_control_rsp(self, node):
        """把 8B 响应摊平到 state 顶层，方便直接读 pos/vel/err。"""
        with self._state_lock:
            item = self._states.get(node)
            if not item or "rsp" not in item:
                return
            rsp = item["rsp"]
            item.update({
                "pos": rsp["pos"],
                "vel": rsp["vel"],
                "current": rsp["current"],
                "err": rsp["err"],
                "err_name": rsp["err_name"],
                "mode": rsp["mode"],
                "mode_name": rsp["mode_name"],
                "mot_temp": rsp["mot_temp"],
                "mos_temp": rsp["mos_temp"],
            })


# ---- 伺服环 ---------------------------------------------------------------


class ServoLoop(object):
    """把"30 Hz 策略"和"100 Hz 伺服"解耦。

    - `set_target()` 只改目标（非阻塞）；主线程卡住时这里照样按最后一拍目标
      继续下发，等于 keepalive，固件的 `config.can_timeout` 不会触发卸力。
    - 目标之间按 `vel_limit` 做线性插值，避免 30 Hz 阶梯变成位置阶跃。
    - 读全部走 `master.state()` 缓存，主线程零总线等待。
    """

    def __init__(self, master, nodes, rate=100.0, mode="csp", gear_ratio=1.0,
                 i_max=10.0, ranges=None, vel_limit=None, logger=None,
                 fd=False):
        """
        nodes: {name: node_id}
        mode:  "csp"（默认，纯位置语义）或 "mit"（阻抗，需 kp/kd）
        ranges: 一个 `MitRanges`，或 {name: MitRanges}（不同关节量程不同时）
        fd:  True 时发 12 字节 FD 版 CSP 帧（固件 FD 路径只认 12 字节）
        """
        if mode not in ("csp", "mit"):
            raise ValueError("mode 只能是 csp / mit")
        rate = float(rate)
        if not (0.0 < rate <= 500.0):
            # rate=0 会让 `1/rate` 抛异常把线程打死；负值会忙等；太大（>500）
            # 在 1 Mbit 总线上根本发不出去。
            raise ValueError("rate 必须在 (0, 500] Hz 之间，收到 %r" % rate)
        self.master = master
        self.nodes = dict(nodes)
        self.rate = rate
        self.mode = mode
        self.fd = bool(fd)
        self.gear_ratio = float(gear_ratio) or 1.0
        self.i_max = ({k: float(v) for k, v in i_max.items()}
                      if isinstance(i_max, dict) else float(i_max))
        self.ranges = ranges or MitRanges()
        self.vel_limit = vel_limit            # 插值速度上限 rad/s（None=用 ranges.vel_max）
        self.logger = logger or _LOGGER.warning
        self._targets = {}
        self._current = {}
        self._kp = 0.0
        self._kd = 0.0
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._thread = None
        self._sent = 0
        self._late = 0
        self._errors = 0
        self._last_error = None
        self._max_gap = 0.0
        self._last_tick = None
        self._started_at = None

    # -- 目标 -------------------------------------------------------------

    def set_target(self, name, pos=None, vel=0.0, tau=0.0, kp=None, kd=None):
        # 外部（CAN/串口/策略）进来的数必须先过 NaN/Inf 关。只查 pos 不够：
        # MIT 帧里 NaN 会被 `float_to_uint` 映射成 0，而 0 是有符号 12 位域的
        # **下界**（−vel_max / −tau_max）——NaN 会变成满速反向指令。
        if pos is not None:
            pos = _finite(pos, "pos", name)
            pos = max(-_TARGET_ABS_LIMIT, min(_TARGET_ABS_LIMIT, pos))
        vel = _finite(vel if vel is not None else 0.0, "vel", name)
        tau = _finite(tau if tau is not None else 0.0, "tau", name)
        if kp is not None:
            kp = _finite(kp, "kp", name)
        if kd is not None:
            kd = _finite(kd, "kd", name)
        with self._lock:
            cur = self._targets.get(name)
            if cur is None:
                if pos is None:
                    # 只给了 vel/tau、还没有位置目标：没有可插值的起点，
                    # 不能存 {"pos": None}（下一拍会 None - None 把线程打死）
                    return
                cur = {"pos": self._current.get(name, pos)}
                self._targets[name] = cur
            if pos is not None:
                cur["pos"] = pos
            cur["vel"] = vel
            cur["tau"] = tau
            if kp is not None:
                cur["kp"] = kp
            if kd is not None:
                cur["kd"] = kd

    def set_gains(self, kp=None, kd=None):
        with self._lock:
            if kp is not None:
                self._kp = _finite(kp, "kp", "gains")
            if kd is not None:
                self._kd = _finite(kd, "kd", "gains")

    def seed(self, name, pos):
        """把插值状态播种到实测位置（上电/切模式时避免从 0 冲过去）。"""
        pos = _finite(pos, "pos", name)
        with self._lock:
            self._current[name] = pos
            self._targets.setdefault(name, {})["pos"] = pos

    def snapshot(self):
        with self._lock:
            return {k: dict(v) for k, v in self._targets.items()}

    # -- 生命周期 ---------------------------------------------------------

    def start(self):
        if self._thread is not None:
            return self
        self._stop.clear()
        self._started_at = time.time()
        self._thread = threading.Thread(target=self._run, name="cb-servo",
                                        daemon=True)
        self._thread.start()
        return self

    def stop(self):
        self._stop.set()
        if self._thread is not None:
            self._thread.join(1.0)
            self._thread = None

    def __enter__(self):
        return self.start()

    def __exit__(self, *exc):
        self.stop()

    # -- 循环 -------------------------------------------------------------

    def _run(self):
        period = 1.0 / self.rate
        next_tick = time.perf_counter()
        while not self._stop.is_set():
            tick = time.perf_counter()
            if self._last_tick is not None:
                gap = tick - self._last_tick
                self._max_gap = max(self._max_gap, gap)
            self._last_tick = tick
            try:
                self._step(period)
            except Exception as exc:          # 总线异常不能把线程打死
                self._errors += 1
                self._last_error = "%s: %s" % (type(exc).__name__, exc)
                # 默认就是 logging.warning：静默的线程是排查噩梦
                self.logger("ServoLoop: %s" % self._last_error)
                time.sleep(period)
                continue
            next_tick += period
            delay = next_tick - time.perf_counter()
            if delay > 0:
                time.sleep(delay)
            else:
                self._late += 1
                next_tick = time.perf_counter()

    def _step(self, dt):
        with self._lock:
            targets = {k: dict(v) for k, v in self._targets.items()}
            current = dict(self._current)
            kp, kd = self._kp, self._kd
        for name, node in self.nodes.items():
            tgt = targets.get(name)
            if tgt is None or tgt.get("pos") is None:
                continue
            rng = (self.ranges.get(name, MitRanges())
                   if isinstance(self.ranges, dict) else self.ranges)
            vmax = self.vel_limit if self.vel_limit else rng.vel_max
            pos = current.get(name, tgt["pos"])
            delta = tgt["pos"] - pos
            step = vmax * dt
            if delta > step:
                pos += step
            elif delta < -step:
                pos -= step
            else:
                pos = tgt["pos"]
            current[name] = pos
            amps = (self.i_max.get(name, next(iter(self.i_max.values())))
                    if isinstance(self.i_max, dict) else self.i_max)
            if self.mode == "csp":
                self.master.send_csp(node, deg=pos * 180.0 / math.pi,
                                     rpm=0.0, amps=amps, fd=self.fd)
            else:
                self.master.send_mit(node, rng, pos,
                                     vel=tgt.get("vel", 0.0),
                                     kp=tgt.get("kp", kp),
                                     kd=tgt.get("kd", kd),
                                     tau=tgt.get("tau", 0.0))
            self._sent += 1
        with self._lock:
            self._current = current

    # -- 统计 -------------------------------------------------------------

    def stats(self):
        elapsed = (time.time() - self._started_at) if self._started_at else 0.0
        return {
            "sent": self._sent,
            "late": self._late,
            "errors": self._errors,
            "last_error": self._last_error,
            "max_gap_ms": self._max_gap * 1000.0,
            "rate_hz": (self._sent / elapsed) if elapsed > 0 else 0.0,
            "elapsed": elapsed,
        }


def open_bus(interface="slcan", channel=None, bitrate=1000000, fd=False,
             data_bitrate=5000000, tty_baudrate=115200):
    """按 rmc 的约定开一个物理总线对象（与 CanLink 用的是同一个壳）。"""
    from .transport.can import PyCanBus, SlcanBus
    if interface == "slcan":
        return SlcanBus(channel, bitrate, fd, data_bitrate, tty_baudrate)
    return PyCanBus(interface, channel, bitrate, fd, data_bitrate)
