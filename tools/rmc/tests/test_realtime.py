"""realtime.py 的位级与时序测试（不需要硬件，也不需要 python-can）。

跑法（repo 里没有 pytest 时）：

    python tests/test_realtime.py

pytest 也可以直接收（都是 test_* 函数）。
"""

import math
import os
import sys
import threading
import time
from queue import Empty, Queue

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))

from rmc.protocol import cb_id, cb_id_fields                      # noqa: E402
from rmc import realtime as rt                                   # noqa: E402


# ---------------------------------------------------------------- 假总线


class FakeBus(object):
    """一对 FakeBus 互为对端，send 的帧进对方 rx 队列。"""

    def __init__(self):
        self.rx = Queue()
        self.sent = []
        self.peer = None

    def send(self, can_id, data):
        self.sent.append((can_id, bytes(data)))
        if self.peer is not None:
            self.peer.rx.put((can_id, bytes(data)))

    def recv(self, timeout=0.0):
        try:
            if timeout and timeout > 0:
                return self.rx.get(timeout=timeout)
            return self.rx.get_nowait()
        except Empty:
            return None

    def describe(self):
        return "fake"

    def close(self):
        pass


def make_pair():
    a, b = FakeBus(), FakeBus()
    a.peer, b.peer = b, a
    return a, b


class FakeSlave(threading.Thread):
    """最小设备侧：解 MIT/CSP，回 8B 响应；记录收到的命令。"""

    def __init__(self, bus, node=1, master_id=0xFE, ranges=None, gear_ratio=9.0):
        super().__init__(daemon=True)
        self.bus = bus
        self.node = node
        self.master_id = master_id
        self.ranges = ranges or rt.MitRanges(cur_max=12.0 * gear_ratio)
        self.gear_ratio = gear_ratio
        self.cmds = []
        self.pos = 0.0
        self._stop_event = threading.Event()

    def run(self):
        while not self._stop_event.is_set():
            frame = self.bus.recv(0.05)
            if frame is None:
                continue
            cid, data = frame
            _pri, msgtype, dest, _src, seq = cb_id_fields(cid)
            if dest != self.node:
                continue
            if msgtype == rt.CB_MSG_MIT:
                cmd = rt.unpack_mit_cmd(data, self.ranges)
                self.cmds.append(cmd)
                self.pos = cmd["pos"]
                rsp = rt.pack_mit_rsp(self.ranges, self.pos, cmd["vel"],
                                      current=0.0, err=0, mode=rt.CB_MODE_MIT)
                self.bus.send(cb_id(rt.CB_PRI_HIGH_CTRL, rt.CB_MSG_MIT,
                                    self.master_id, self.node, seq), rsp)
            elif msgtype == rt.CB_MSG_CSP:
                import struct
                deg = struct.unpack(">f", bytes(data[0:4]))[0]
                self.cmds.append({"deg": deg})
                self.pos = math.radians(deg)
                rsp = rt.pack_mit_rsp(self.ranges, self.pos, 0.0, 0.0, 0,
                                      rt.CB_MODE_POSITION)
                self.bus.send(cb_id(rt.CB_PRI_HIGH_CTRL, rt.CB_MSG_MIT,
                                    self.master_id, self.node, seq), rsp)

    def stop(self):
        self._stop_event.set()
        self.join(1.0)


# ---------------------------------------------------------------- 编解码


def test_mit_cmd_known_vector():
    """pos=0 在 ±12.5 的 16 bit 域里是 32767（0x7FFF），不是 32768。

    注意固件是**截断**取整（cb_float_to_uint 的 int32 强转），所以 0 落在
    32767/65535 而不是中点：零位偏 −1 LSB ≈ 0.19 mrad，零速偏 −1 LSB
    ≈ 0.016 rad/s。这是 MIT 位域的固有误差，CSP 浮点帧没有这个问题。
    """
    rng = rt.MitRanges()
    raw = rt.pack_mit_cmd(rng, 0.0, 0.0, 0.0, 0.0, 0.0)
    assert raw[0:2] == b"\x7f\xff", raw.hex()
    dec = rt.unpack_mit_cmd(raw, rng)
    assert abs(dec["pos"]) < 3e-4
    assert abs(dec["vel"]) < 0.02
    # 位域边界：满量程/下限
    assert rt.pack_mit_cmd(rng, 12.5)[0:2] == b"\xff\xff"
    assert rt.pack_mit_cmd(rng, -12.5)[0:2] == b"\x00\x00"
    # kp 12 bit 在 [0, 500]
    assert rt.pack_mit_cmd(rng, 0, kp=500.0)[3] & 0x0F == 0x0F
    assert rt.pack_mit_cmd(rng, 0, kp=500.0)[4] == 0xFF


def test_mit_roundtrip_within_one_lsb():
    import random
    rng = rt.MitRanges(pos_max=12.5, vel_max=65.0, kp_max=500.0, kd_max=5.0,
                       tau_max=5.0, cur_max=108.0)
    rand = random.Random(1234)
    for _ in range(500):
        p = rand.uniform(-12.5, 12.5)
        v = rand.uniform(-65, 65)
        kp = rand.uniform(0, 500)
        kd = rand.uniform(0, 5)
        t = rand.uniform(-5, 5)
        dec = rt.unpack_mit_cmd(rt.pack_mit_cmd(rng, p, v, kp, kd, t), rng)
        assert abs(dec["pos"] - p) <= 25.0 / 65535 + 1e-9
        assert abs(dec["vel"] - v) <= 130.0 / 4095 + 1e-9
        assert abs(dec["kp"] - kp) <= 500.0 / 4095 + 1e-9
        assert abs(dec["kd"] - kd) <= 5.0 / 4095 + 1e-9
        assert abs(dec["tau"] - t) <= 10.0 / 4095 + 1e-9


def test_mit_rsp_roundtrip_and_temperature():
    rng = rt.MitRanges(cur_max=108.0)
    raw = rt.pack_mit_rsp(rng, pos=1.0, vel=-2.0, current=30.0, err=0x9,
                          mode=rt.CB_MODE_MIT, mot_temp=41.0, mos_temp=38.0)
    dec = rt.unpack_mit_rsp(raw, rng)
    assert abs(dec["pos"] - 1.0) < 1e-3
    assert abs(dec["vel"] + 2.0) < 1e-1
    assert abs(dec["current"] - 30.0) < 0.1
    assert dec["err"] == 0x9 and dec["err_name"] == "can_timeout"
    assert dec["mode"] == rt.CB_MODE_MIT and dec["mode_name"] == "mit"
    assert abs(dec["mot_temp"] - 41.0) < 1.0
    assert abs(dec["mos_temp"] - 38.0) < 1.0


def test_csp_classic_layout():
    import struct
    raw = rt.pack_csp(deg=12.3, rpm=-100.0, amps=4.5)
    assert len(raw) == 8
    deg, rpm, amps10 = struct.unpack(">fhh", raw)
    assert abs(deg - 12.3) < 1e-6
    assert rpm == -100
    assert amps10 == 45                      # 0.1 A/LSB


def test_heartbeat_classic_and_fd():
    import struct
    # Classic 8B：pos=1.0 turn（×100 = 100），vel=−0.5 turn/s（×100 = −50）
    data = bytes((0, 0x12, 75, 0, 100, 0xFF, 0xCE, 0x0A))
    hb = rt.unpack_heartbeat(data, gear_ratio=10.0)
    assert hb["mot_temp"] == 25.0
    assert abs(hb["pos"] - 2 * math.pi / 10.0) < 1e-9
    assert abs(hb["vel"] + 2 * math.pi * 0.5 / 10.0) < 1e-9
    assert hb["current"] == 5.0
    assert not hb["fd"]
    # FD 19B
    fd = bytearray(19)
    fd[0] = (3 << 5) | 0x01
    fd[1] = (8 << 4) | 3
    fd[2] = 75
    fd[3] = 70
    fd[4:6] = struct.pack(">H", 368)          # 36.8 V
    fd[6:8] = struct.pack(">h", 120)          # 1.20 A
    fd[8:12] = struct.pack(">i", 20000)       # 2 turns
    fd[12:16] = struct.pack(">i", -5000)      # −0.5 turn/s
    fd[16:18] = struct.pack(">h", 250)        # 2.50 A
    fd[18] = 8
    hb = rt.unpack_heartbeat(bytes(fd), gear_ratio=2.0)
    assert hb["fd"] and hb["axis_state"] == 8
    assert abs(hb["v_bus"] - 36.8) < 1e-6
    assert abs(hb["pos"] - 2 * math.pi) < 1e-6        # 2 turns / GR 2 → 1 输出圈
    assert abs(hb["current"] - 2.5) < 1e-6


# ---------------------------------------------------------------- 分发


def test_master_caches_control_reply():
    a, b = make_pair()
    master = rt.CyberBeastMaster(a, master_id=0xFE)
    slave = FakeSlave(b)
    master.start()
    slave.start()
    try:
        master.send_mit(1, slave.ranges, 0.25, vel=1.0, kp=20.0, kd=1.0, tau=0.0)
        deadline = time.time() + 1.0
        while time.time() < deadline and master.state(1) is None:
            time.sleep(0.005)
        st = master.state(1)
        assert st is not None, "没有收到 MIT 响应"
        assert abs(st["pos"] - 0.25) < 1e-3
        assert st["mode_name"] == "mit"
        assert st["err"] == 0
        assert master.heartbeats == 0
    finally:
        master.stop()
        slave.stop()


def test_master_routes_sdo_frames_to_link():
    a, b = make_pair()
    master = rt.CyberBeastMaster(a, master_id=0xFE).start()
    try:
        # 假装是 SDO 应答：PARAM_READ 0x20，dest=master，src=1，seq=2
        cid = cb_id(rt.CB_PRI_CONFIG, 0x20, 0xFE, 1, 2)
        b.send(cid, b"\x00\x00\x08\x04\x00\x00\x80\x3f")
        got = master.bus_view.recv(1.0)
        assert got is not None
        assert got[0] == cid                    # seq 必须原样保留
        assert got[1][:2] == b"\x00\x00"
        # 控制帧不进 SDO 队列
        b.send(cb_id(rt.CB_PRI_HIGH_CTRL, rt.CB_MSG_MIT, 0xFE, 1, 1),
               rt.pack_mit_rsp(rt.MitRanges(), 0.0))
        time.sleep(0.05)
        assert master.bus_view.recv(0.05) is None
    finally:
        master.stop()


def test_per_node_sdo_views_do_not_steal():
    """两个节点各自的 SDO 应答不能互相吃掉（CanLink._wait 会丢弃不匹配的帧）。"""
    a, b = make_pair()
    master = rt.CyberBeastMaster(a, master_id=0xFE).start()
    try:
        # 真实用法是先 view_for(node)（建 CanLink 时）再收发；分帧队列是按需创建的
        view1 = master.view_for(1)
        view2 = master.view_for(2)
        cid1 = cb_id(rt.CB_PRI_CONFIG, 0x20, 0xFE, 1, 1)
        cid2 = cb_id(rt.CB_PRI_CONFIG, 0x20, 0xFE, 2, 1)
        b.send(cid2, b"\x00\x02\x08\x04\x00\x00\x80\x3f")   # 先来 node 2 的
        b.send(cid1, b"\x00\x01\x08\x04\x00\x00\x80\x3f")
        time.sleep(0.1)
        got1 = view1.recv(1.0)
        got2 = view2.recv(1.0)
        assert got1 is not None and got1[0] == cid1
        assert got2 is not None and got2[0] == cid2
        # 各自的队列已空，不会把对方的帧留给自己
        assert view1.recv(0.05) is None
        assert view2.recv(0.05) is None
    finally:
        master.stop()


# ---------------------------------------------------------------- 伺服环


def test_servo_ramps_and_keeps_alive():
    a, b = make_pair()
    master = rt.CyberBeastMaster(a, master_id=0xFE).start()
    ranges = rt.MitRanges(cur_max=108.0)
    slave = FakeSlave(b, ranges=ranges)
    slave.start()
    loop = rt.ServoLoop(master, {"j1": 1}, rate=100.0, mode="csp",
                        i_max=12.0, ranges=ranges, vel_limit=2.0)
    try:
        loop.seed("j1", 0.0)
        loop.set_target("j1", 0.2)
        loop.start()
        time.sleep(0.5)                      # 0.2 rad / 2 rad/s → 0.1 s 到底
        n_first = len(slave.cmds)
        time.sleep(0.2)                      # 目标不变，仍应继续发（keepalive）
        n_second = len(slave.cmds)
        assert n_second > n_first + 10, "keepalive 没有生效"
        degs = [c["deg"] for c in slave.cmds]
        assert all(b_ >= a_ - 1e-9
                   for a_, b_ in zip(degs, degs[1:])), "插值不单调"  # noqa: B905
        assert abs(degs[-1] - math.degrees(0.2)) < 0.5
        st = loop.stats()
        assert st["sent"] > 40
        # 只是"线程没被卡死"的体检；这台机器上有其他负载时 50 ms 会偶发
        # （实测被 pytest 自己的编译/杀毒拖到 51 ms），所以放宽到 150 ms。
        assert st["max_gap_ms"] < 150.0, st
    finally:
        loop.stop()
        master.stop()
        slave.stop()


def test_servo_mit_mode_reaches_target():
    a, b = make_pair()
    master = rt.CyberBeastMaster(a, master_id=0xFE).start()
    ranges = rt.MitRanges(cur_max=108.0)
    slave = FakeSlave(b, ranges=ranges)
    slave.start()
    loop = rt.ServoLoop(master, {"j1": 1}, rate=100.0, mode="mit",
                        ranges=ranges, vel_limit=5.0)
    try:
        loop.seed("j1", 0.0)
        loop.set_target("j1", -0.3, kp=30.0, kd=2.0)
        loop.start()
        time.sleep(0.3)
        assert slave.cmds, "没有下发 MIT 命令"
        last = slave.cmds[-1]
        assert abs(last["pos"] + 0.3) < 1e-3
        assert abs(last["kp"] - 30.0) < 0.2
        assert abs(last["kd"] - 2.0) < 0.01
    finally:
        loop.stop()
        master.stop()
        slave.stop()


def test_master_estop_broadcast():
    a, b = make_pair()
    master = rt.CyberBeastMaster(a).start()
    try:
        master.estop()
        cid, data = a.sent[-1]
        _pri, mt, dest, src, _seq = cb_id_fields(cid)
        assert mt == rt.CB_MSG_ESTOP and dest == 0xFF
        assert data == b""
    finally:
        master.stop()


def test_bench_ranges_from_device():
    """p_max=0（无限位）时必须退回 CB_MIT_POS_MAX，不能是 1.0 或 0。"""
    from rmc.cli import _bench_ranges

    class StubDevice(object):
        values = {
            "config.p_max": 0.0, "config.v_max": 65.0,
            "config.kp_max": 500.0, "config.kd_max": 5.0,
            "config.i_max": 12.0, "config.gr": 9.0, "config.kt": 0.0335,
            "config.mit_tau_max": 5.0,
        }

        def read(self, name):
            return self.values[name]

    lim = _bench_ranges(StubDevice())
    assert lim["ranges"].pos_max == rt.CB_MIT_POS_MAX == 12.5
    assert abs(lim["ranges"].cur_max - 108.0) < 1e-9      # i_max × gr
    assert lim["ranges"].tau_max == 5.0

    StubDevice.values["config.p_max"] = 3.0
    assert _bench_ranges(StubDevice())["ranges"].pos_max == 3.0


# ---------------------------------------------------------------- 输入校验


def _target_loop(**kwargs):
    """不启动线程的 ServoLoop，用来测目标校验。"""
    a, b = make_pair()
    master = rt.CyberBeastMaster(a).start()
    loop = rt.ServoLoop(master, {"j1": 1}, rate=100.0, **kwargs)
    return master, loop


def test_servo_rejects_nan_vel_and_tau():
    """NaN 进 MIT 位域会被映射成 0，而 0 是 −max 的下界：必须拒绝。"""
    master, loop = _target_loop()
    try:
        loop.seed("j1", 0.0)
        for bad in (float("nan"), float("inf"), float("-inf")):
            with pytest_raises(ValueError):
                loop.set_target("j1", 0.0, vel=bad)
            with pytest_raises(ValueError):
                loop.set_target("j1", 0.0, tau=bad)
            with pytest_raises(ValueError):
                loop.set_target("j1", bad)
    finally:
        master.stop()


def test_servo_ignores_vel_only_target_without_seed():
    """只给 vel、没有位置目标的调用不能把 {"pos": None} 存进去（线程会死）。"""
    master, loop = _target_loop()
    try:
        loop.set_target("j1", vel=1.0)
        assert loop.snapshot() == {}
        loop.seed("j1", 0.1)
        loop.set_target("j1", vel=1.0)
        assert loop.snapshot()["j1"]["pos"] == 0.1
    finally:
        master.stop()


def test_servo_rate_validation():
    a, b = make_pair()
    master = rt.CyberBeastMaster(a).start()
    try:
        for bad in (0, -10, 1000):
            with pytest_raises(ValueError):
                rt.ServoLoop(master, {"j1": 1}, rate=bad)
    finally:
        master.stop()


def test_csp_fd_frame_is_12_bytes():
    """FD 模式必须发 12 字节（固件 FD 路径只认 12B，8B 会被丢掉）。"""
    a, b = make_pair()
    master = rt.CyberBeastMaster(a).start()
    loop = rt.ServoLoop(master, {"j1": 1}, rate=100.0, mode="csp", fd=True)
    try:
        loop.seed("j1", 0.0)
        loop.set_target("j1", 0.0)
        loop._step(0.01)
        cid, data = a.sent[-1]
        assert len(data) == 12, len(data)
        assert cb_id_fields(cid)[1] == rt.CB_MSG_CSP
    finally:
        loop.stop()
        master.stop()


def pytest_raises(exc_type):
    """pytest.raises 的极简替身，让本文件在没有 pytest 时也能跑。"""
    class _Ctx(object):
        def __enter__(self):
            return self

        def __exit__(self, typ, value, tb):
            if typ is None:
                raise AssertionError("期望 %s，但没有抛异常" % exc_type.__name__)
            return issubclass(typ, exc_type)

    return _Ctx()


# ---------------------------------------------------------------- runner


def main():
    tests = [(name, obj) for name, obj in sorted(globals().items())
             if name.startswith("test_") and callable(obj)]
    failed = 0
    for name, fn in tests:
        started = time.time()
        try:
            fn()
        except Exception as exc:
            failed += 1
            print("FAIL %-40s %s: %s" % (name, type(exc).__name__, exc))
        else:
            print("ok   %-40s %.2fs" % (name, time.time() - started))
    print("\n%d/%d passed" % (len(tests) - failed, len(tests)))
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
