"""三种协议统一的 CSP/CSV（外加 torque/current）运动入口。

命令行走 `rmc motion csp|csv|...`；三种协议的控制律都在固件里，这里只负责
把目标换成各自的帧：

* **CYBERBEAST**：`CyberBeastMaster` 的 CSP/CSV/TORQUE/CURRENT 帧；
* **LEGACY**：同样的 8/4 字节帧，opcode 0x7/0x8/0x9/0xA；
* **CANopen**：CiA 402 的 RPDO1/2/3 + SYNC，状态从 TPDO1/2 取。

单位：`--position` 是**输出轴转**，`--velocity` 是**输出轴 RPM**，
`--torque` 是**输出轴 N·m**，`--current` 是**电机端 A**。固件内部会按
`GR`/`KT` 换算，所以三种协议对用户是同一套单位。
"""

import csv
import math
import struct
import time

from .errors import EpError

TWO_PI = 2.0 * math.pi


def _read(device, name, default=None):
    if name not in device.by_name:
        return default
    try:
        return device.read(name)
    except EpError:
        return default


def _protocol(device):
    from .canopen import CanopenLink
    from .legacy import LegacyLink

    link = device.link
    if isinstance(link, LegacyLink):
        return "legacy"
    if isinstance(link, CanopenLink):
        return "canopen"
    return "cyberbeast"


def _config(device, protocol):
    cfg = {
        "i_max": _read(device, "config.i_max", None),
        "p_max": _read(device, "config.p_max", None),
        "v_max": _read(device, "config.v_max", None),
        "gr": _read(device, "config.gr", 1.0) or 1.0,
        "kt": _read(device, "config.kt", None),
        "position": _read(device, "telemetry.position", 0.0) or 0.0,
        "velocity": _read(device, "telemetry.velocity", 0.0) or 0.0,
    }
    if protocol == "canopen":
        link = device.link
        if cfg["i_max"] is None:
            cfg["i_max"] = link.rated_current()
        if cfg["p_max"] is None:
            cfg["p_max"] = TWO_PI * 100.0
        if cfg["v_max"] is None:
            cfg["v_max"] = 30.0
    if cfg["i_max"] is None:
        cfg["i_max"] = 12.0
    if cfg["v_max"] is None:
        cfg["v_max"] = 30.0
    return cfg


def _summary(samples, started, elapsed=None):
    if elapsed is None:
        elapsed = time.time() - started
    if not samples:
        return {"samples": 0, "elapsed": elapsed}
    pos = [s[1] for s in samples if s[1] == s[1]]
    vel = [s[2] for s in samples if s[2] == s[2]]
    cur = [s[3] for s in samples if s[3] == s[3]]
    return {
        "samples": len(samples),
        "elapsed": elapsed,
        "pos_min": min(pos) if pos else float("nan"),
        "pos_max": max(pos) if pos else float("nan"),
        "vel_min": min(vel) if vel else float("nan"),
        "vel_max": max(vel) if vel else float("nan"),
        "cur_min": min(cur) if cur else float("nan"),
        "cur_max": max(cur) if cur else float("nan"),
    }


def _write_csv(path, samples):
    with open(path, "w", newline="", encoding="utf-8") as handle:
        writer = csv.writer(handle)
        writer.writerow(["t", "position_rad", "velocity_rad_s", "current_a"])
        for row in samples:
            writer.writerow(["%.6f" % row[0], "%.9g" % row[1],
                             "%.9g" % row[2], "%.9g" % row[3]])


def _print_summary(summary, log):
    if not summary["samples"]:
        log("没有采到样本：检查节点是否在发 TPDO/遥测。")
        return
    log("样本 %d，用时 %.2f s（%.1f Hz）"
        % (summary["samples"], summary["elapsed"],
           summary["samples"] / max(summary["elapsed"], 1e-6)))
    log("位置 %.4f .. %.4f rad" % (summary["pos_min"], summary["pos_max"]))
    log("速度 %.3f .. %.3f rad/s" % (summary["vel_min"], summary["vel_max"]))
    if summary["cur_min"] == summary["cur_min"]:
        log("电流 %.3f .. %.3f A（电机端）"
            % (summary["cur_min"], summary["cur_max"]))


# --------------------------------------------------------------------------
# CYBERBEAST
# --------------------------------------------------------------------------


def _run_cyberbeast(device, mode, target, cfg, duration, rate, csv_path, log):
    from .realtime import CyberBeastMaster, MitRanges

    link = device.link
    node = link.node_id
    ranges = MitRanges(
        pos_max=cfg["p_max"] or 12.5,
        vel_max=cfg["v_max"] or 30.0,
        kp_max=_read(device, "config.kp_max", 500.0) or 500.0,
        kd_max=_read(device, "config.kd_max", 5.0) or 5.0,
        tau_max=_read(device, "config.mit_tau_max", 5.0) or 5.0,
        cur_max=(cfg["i_max"] or 12.0) * cfg["gr"],
    )
    master = CyberBeastMaster(link.bus, master_id=link.master_id,
                              gear_ratio=cfg["gr"]).start()
    samples = []
    try:
        master.set_ranges(ranges, node)
        master.start_motor(node)
        time.sleep(0.5)
        started = time.time()
        period = 1.0 / rate if rate > 0 else 0.0
        next_t = time.time()
        while time.time() - started < duration:
            if mode == "csp":
                master.send_csp(node, target["deg"], target["rpm_limit"],
                                target["amps"])
            elif mode == "csv":
                master.send_csv(node, target["rpm"], target["amps"])
            elif mode == "torque":
                master.send_torque(node, target["torque_motor"])
            else:
                master.send_current(node, target["amps"])
            state = master.state(node) or {}
            rsp = state.get("rsp") or {}
            samples.append((time.time() - started,
                            rsp.get("pos", float("nan")),
                            rsp.get("vel", float("nan")),
                            rsp.get("current", float("nan"))))
            next_t += period
            delay = next_t - time.time()
            if delay > 0:
                time.sleep(delay)
            else:
                next_t = time.time()
        elapsed = time.time() - started
    finally:
        try:
            master.stop_motor(node)
            time.sleep(0.2)
        finally:
            master.stop()
    if csv_path:
        _write_csv(csv_path, samples)
    return _summary(samples, started, elapsed)


# --------------------------------------------------------------------------
# LEGACY
# --------------------------------------------------------------------------


def _run_legacy(device, mode, target, cfg, duration, rate, csv_path, log):
    from . import legacy

    link = device.link
    bus, node = link.bus, link.node_id
    samples = []
    legacy.control(bus, node, legacy.CTRL_MOTOR)
    time.sleep(0.4)
    try:
        mode_now, _ = legacy.read_vars(bus, node, legacy.VAR_MODE, timeout=0.5)
        if int(round(mode_now)) != legacy.FSM_MOTOR_MODE:
            raise EpError("LEGACY 节点没有进入 MOTOR_MODE（当前 %d）：先确认已标定"
                          "（pre_calibrated）且没有故障" % int(round(mode_now)))
        started = time.time()
        period = 1.0 / rate if rate > 0 else 0.0
        next_t = time.time()
        while time.time() - started < duration:
            if mode == "csp":
                legacy.send_pos(bus, node, target["deg"], target["rpm_limit"],
                                target["amps"])
            elif mode == "csv":
                legacy.send_vel(bus, node, target["rpm"], target["amps"])
            elif mode == "torque":
                legacy.send_torque(bus, node, target["torque_motor"])
            else:
                legacy.send_current(bus, node, target["amps"])
            telemetry = legacy.wait_telemetry(bus, node,
                                              timeout=min(max(period, 0.01), 0.05))
            if telemetry is not None:
                samples.append((time.time() - started, telemetry[0], telemetry[1],
                                float("nan")))
            next_t += period
            delay = next_t - time.time()
            if delay > 0:
                time.sleep(delay)
            else:
                next_t = time.time()
        elapsed = time.time() - started
    finally:
        legacy.control(bus, node, legacy.CTRL_MENU)
    if csv_path:
        _write_csv(csv_path, samples)
    return _summary(samples, started, elapsed)


# --------------------------------------------------------------------------
# CANopen
# --------------------------------------------------------------------------


def _run_canopen(device, mode, target, cfg, duration, rate, csv_path, log):
    from . import canopen

    link = device.link
    bus, node = link.bus, link.node_id
    units = link.units_per_rev()
    rated_i = link.rated_current()
    rated_t = link.rated_torque()

    if mode == "csp":
        mode_code = canopen.MODE_CSP
        target_user = int(round(target["rev"] * units))
        if target["rpm_limit"] > 0:
            limit = int(round(target["rpm_limit"] / 60.0 * units))
            canopen.write_u32(bus, node, canopen.OBJ_MAX_PROFILE_VELOCITY, 0,
                              max(1, limit), link.timeout)
    elif mode == "csv":
        mode_code = canopen.MODE_CSV
        target_user = int(round(target["rpm"] / 60.0 * units))
    elif mode == "torque":
        mode_code = canopen.MODE_CST
        target_user = int(round(target["torque_out"] / rated_t * 1000.0))
    else:
        mode_code = canopen.MODE_CST
        kt = cfg["kt"]
        if not kt:
            raise EpError("CANopen 的 current 模式需要 config.kt（0x2000:02）")
        target_user = int(round(target["amps"] * kt * cfg["gr"] / rated_t * 1000.0))

    current_permille = int(round(target["amps"] / rated_i * 1000.0))
    samples = []
    canopen.enable_drive(link, mode_code, current_permille=current_permille)
    try:
        started = time.time()
        period = 1.0 / rate if rate > 0 else 0.0
        next_t = time.time()
        cob = {canopen.MODE_CSP: canopen.RX_RPDO1_BASE,
               canopen.MODE_CSV: canopen.RX_RPDO2_BASE,
               canopen.MODE_CST: canopen.RX_RPDO3_BASE}[mode_code] + node
        while time.time() - started < duration:
            if mode_code == canopen.MODE_CST:
                payload = struct.pack("<HBh", 0x000F, mode_code,
                                      max(-32768, min(32767, target_user)))
            else:
                payload = struct.pack("<HBi", 0x000F, mode_code,
                                      max(-2147483648, min(2147483647, target_user)))
            bus.send(cob, payload, extended=False)
            canopen.sync(bus)
            tpdo = canopen.read_tpdo(bus, node, timeout=min(max(period, 0.01), 0.05))
            if "position" in tpdo:
                pos = tpdo["position"] * TWO_PI / units
                vel = (tpdo.get("velocity", 0) * TWO_PI / units
                       if "velocity" in tpdo else float("nan"))
                torque = (tpdo.get("torque", 0) * 0.001 * rated_t
                          if "torque" in tpdo else float("nan"))
                amps = (torque / (cfg["kt"] * cfg["gr"])
                        if (cfg["kt"] and cfg["gr"]) else float("nan"))
                samples.append((time.time() - started, pos, vel, amps))
            next_t += period
            delay = next_t - time.time()
            if delay > 0:
                time.sleep(delay)
            else:
                next_t = time.time()
        elapsed = time.time() - started
    finally:
        canopen.disable_drive(link)
    if csv_path:
        _write_csv(csv_path, samples)
    return _summary(samples, started, elapsed)


# --------------------------------------------------------------------------
# 入口
# --------------------------------------------------------------------------


def run(device, mode, position=None, velocity=0.0, torque=0.0, current=None,
        duration=3.0, rate=50.0, enable=False, csv_path=None, log=print):
    protocol = _protocol(device)
    if mode not in ("csp", "csv", "torque", "current"):
        raise EpError("mode 必须是 csp/csv/torque/current")
    if duration <= 0:
        raise EpError("--duration 必须 > 0")
    if rate <= 0:
        raise EpError("--rate 必须 > 0")
    cfg = _config(device, protocol)
    if current is None:
        current = cfg["i_max"]
    if current <= 0:
        raise EpError("--current 必须 > 0")

    rev = (position if position is not None else
           cfg["position"] / TWO_PI)
    target = {
        "rev": rev,
        "deg": rev * 360.0,
        "rpm": velocity,
        "rpm_limit": max(0.0, velocity),
        "amps": current,
        "torque_out": torque,
        "torque_motor": torque / cfg["gr"] if cfg["gr"] else torque,
    }

    log("协议 %s，模式 %s" % (protocol, mode))
    log("目标：位置 %.4f 转 / 速度 %.2f RPM / 转矩 %.3f N·m（输出轴）/ 电流 %.2f A（电机端）"
        % (target["rev"], target["rpm"], target["torque_out"], target["amps"]))
    log("时长 %.2f s，命令频率 %.1f Hz，%s" % (duration, rate,
                                                "使能" if enable else "dry-run"))
    if not enable:
        log("未加 --enable：只做只读检查，不发使能/控制帧。")
        log("当前位置 %.4f rad（%.4f 转），速度 %.3f rad/s"
            % (cfg["position"], cfg["position"] / TWO_PI, cfg["velocity"]))
        return 0

    started = time.time()
    if protocol == "cyberbeast":
        summary = _run_cyberbeast(device, mode, target, cfg, duration, rate,
                                  csv_path, log)
    elif protocol == "legacy":
        summary = _run_legacy(device, mode, target, cfg, duration, rate,
                              csv_path, log)
    else:
        summary = _run_canopen(device, mode, target, cfg, duration, rate,
                               csv_path, log)
    _print_summary(summary, log)
    if csv_path:
        log("采样已写入 %s" % csv_path)
    return 0


__all__ = ["run"]
