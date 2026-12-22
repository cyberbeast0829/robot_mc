#!/usr/bin/env python3
"""S 曲线（input_mode=10）的 CYBERBEAST 台架测试。

真机通过 CANable (slcan) 连接，控制帧走 CyberBeastMaster，遥测读 endpoint。
步骤：保存原配置 -> 写 input_mode=10 + trap_* 限值 -> 进 MOTOR_MODE ->
把 CSP 目标从当前位置阶跃到 +step，等稳定 -> 再阶跃回起点 -> 退出并恢复配置。

用法：
  python tools/scurve_bench.py --channel COM7 --step 0.2 \
      --vel 1.0 --accel 10 --decel 10 --jerk 100 --log run.csv

⚠ 会真的转动电机。发生故障、模式不对、跟踪误差过大时立即中止，并在 finally
里执行 action.idle_mode（关栅）后恢复原配置。
"""

import argparse
import math
import os
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "rmc"))

from rmc.device import Device  # noqa: E402
from rmc.realtime import CyberBeastMaster, MitRanges, open_bus  # noqa: E402
from rmc.transport.can import CanLink  # noqa: E402

TRAP_KEYS = ("config.input_mode", "config.trap_vel_limit",
             "config.trap_accel_limit", "config.trap_decel_limit",
             "config.trap_jerk_limit")


def _read(dev, name, default=None):
    try:
        return dev.read(name)
    except Exception:
        return default


def _wait_mode(dev, want, timeout):
    end = time.perf_counter() + timeout
    while time.perf_counter() < end:
        mode = _read(dev, "telemetry.mode", None)
        if mode is not None and int(mode) == want:
            return True
        time.sleep(0.05)
    return False


def _stats(samples, phase):
    sel = [s for s in samples if s["phase"] == phase]
    if len(sel) < 2:
        return None
    p = [s["position"] for s in sel]
    v = [s["velocity"] for s in sel]
    vsp = [s["v_setpoint"] for s in sel]
    t = [s["t"] for s in sel]
    dt = max(t[-1] - t[0], 1e-9)
    acc = []
    for i in range(1, len(sel)):
        dti = t[i] - t[i - 1]
        if dti > 1e-4:
            acc.append((vsp[i] - vsp[i - 1]) / dti)
    tgt = sel[0]["target"]
    over = max(0.0, max(p) - tgt) if tgt >= p[0] else max(0.0, tgt - min(p))
    return {
        "n": len(sel),
        "duration": dt,
        "p_start": p[0],
        "p_end": p[-1],
        "target": tgt,
        "dist": p[-1] - p[0],
        "overshoot": over,
        "peak_v": max(abs(x) for x in v),
        "peak_vsp": max(abs(x) for x in vsp),
        "peak_acc": max(abs(x) for x in acc) if acc else 0.0,
        "max_pos_err": max(abs(s["pos_err"]) for s in sel),
        "peak_iq": max(abs(s["i_q_des"]) for s in sel),
        "end_pos_err": sel[-1]["pos_err"],
        "end_vel": v[-1],
        "end_vsp": vsp[-1],
    }


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--interface", default="slcan")
    ap.add_argument("--channel", default="COM7")
    ap.add_argument("--bitrate", type=int, default=1000000)
    ap.add_argument("--node-id", type=int, default=1)
    ap.add_argument("--master-id", type=lambda s: int(s, 0), default=0xFE)
    ap.add_argument("--fd", action="store_true")
    ap.add_argument("--data-bitrate", type=int, default=5000000)
    ap.add_argument("--timeout", type=float, default=1.0)
    ap.add_argument("--step", type=float, default=0.2, help="位置阶跃 rad（输出轴）")
    ap.add_argument("--input-mode", type=int, default=10,
                    help="config.input_mode（默认 10 = S 曲线；5 = 梯形对照）")
    ap.add_argument("--vel", type=float, default=1.0, help="trap_vel_limit rad/s")
    ap.add_argument("--accel", type=float, default=10.0, help="trap_accel_limit rad/s^2")
    ap.add_argument("--decel", type=float, default=10.0, help="trap_decel_limit rad/s^2")
    ap.add_argument("--jerk", type=float, default=100.0, help="trap_jerk_limit rad/s^3")
    ap.add_argument("--amps", type=float, default=8.0, help="CSP 帧电流限幅（电机端 A）")
    ap.add_argument("--rpm-limit", type=float, default=200.0,
                    help="CSP 帧速度限幅（输出轴 RPM）")
    ap.add_argument("--rate", type=float, default=150.0, help="控制帧频率 Hz")
    ap.add_argument("--hold", type=float, default=0.3, help="每段开始/结束保持 s")
    ap.add_argument("--move-timeout", type=float, default=6.0, help="单段超时 s")
    ap.add_argument("--settle-pos", type=float, default=0.01, help="到位判据 rad")
    ap.add_argument("--settle-vel", type=float, default=0.05, help="到位判据 rad/s")
    ap.add_argument("--abort-vel", type=float, default=5.0, help="超速中止 rad/s")
    ap.add_argument("--abort-pos-err", type=float, default=0.5, help="跟踪误差中止 rad")
    ap.add_argument("--min-bus", type=float, default=15.0)
    ap.add_argument("--log", default=None, help="采样 CSV")
    ap.add_argument("--keep-config", action="store_true", help="结束后不恢复原配置")
    ap.add_argument("--dry-run", action="store_true", help="只连接/读状态，不写配置也不动电机")
    ap.add_argument("--timing", action="store_true",
                    help="进入电机模式前重置 ISR timing，结束后读出各段最大值")
    ap.add_argument("--sample-every", type=int, default=1,
                    help="每 N 个控制循环读一次 endpoint 遥测（默认 1；调大可减 CAN 负载）")
    args = ap.parse_args(argv)

    if not (args.rate > 0.0) or args.rate > 500.0:
        raise SystemExit("--rate 必须在 (0, 500] Hz")
    if args.step == 0.0:
        raise SystemExit("--step 不能为 0")

    bus = master = dev = None
    saved = {}
    entered = False
    wrote = False
    samples = []
    timing_result = None
    try:
        bus = open_bus(args.interface, args.channel, args.bitrate, args.fd,
                       args.data_bitrate)
        master = CyberBeastMaster(bus, master_id=args.master_id).start()
        link = CanLink(interface=args.interface, channel=args.channel,
                       bitrate=args.bitrate, fd=args.fd,
                       data_bitrate=args.data_bitrate, node_id=args.node_id,
                       master_id=args.master_id, timeout=args.timeout,
                       bus=master.bus_view)
        dev = Device(link=link)
        dev.fetch_descriptor()
        dev.read_serial_number()
        print("设备: %s node=%d serial=%s" % (
            dev.describe(), args.node_id, dev.serial_number_hex or "?"))

        for key in TRAP_KEYS:
            if key in dev.by_name:
                saved[key] = dev.read(key)
        print("原配置: " + ", ".join("%s=%s" % (k.split(".")[-1], v)
                                     for k, v in saved.items()))

        fault = _read(dev, "telemetry.fault", 0) or 0
        mode = _read(dev, "telemetry.mode", -1)
        vbus = _read(dev, "telemetry.v_bus", 0.0) or 0.0
        pos0 = float(_read(dev, "telemetry.position", 0.0))
        print("当前: mode=%s fault=%s v_bus=%.2f pos=%.4f" % (mode, fault, vbus, pos0))
        if vbus < args.min_bus:
            raise SystemExit("REFUSE: v_bus=%.2f < %.1f V" % (vbus, args.min_bus))
        if args.dry_run:
            print("dry-run: 不写配置、不使能电机")
            return 0

        # 回 MENU（同时清锁存故障），再进 MOTOR_MODE
        dev.call("action.idle_mode")
        if not _wait_mode(dev, 0, 1.5):
            raise SystemExit("REFUSE: 清故障后没有回到 MENU_MODE")

        # 读取量程（给实时帧解码用；位置响应在本机超出 ±12.5 会饱和，
        # 所以实际位置只读 endpoint telemetry.position）
        gr = float(_read(dev, "config.gr", 1.0) or 1.0)
        i_max = float(_read(dev, "config.i_max", 12.0) or 12.0)
        ranges = MitRanges(
            pos_max=float(_read(dev, "config.p_max", 0.0) or 0.0),
            vel_max=float(_read(dev, "config.v_max", 30.0) or 30.0),
            kp_max=float(_read(dev, "config.kp_max", 500.0) or 500.0),
            kd_max=float(_read(dev, "config.kd_max", 5.0) or 5.0),
            tau_max=float(_read(dev, "config.mit_tau_max", 5.0) or 5.0),
            cur_max=i_max * gr,
        )
        master.set_ranges(ranges, args.node_id)
        master.gear_ratio = gr

        dev.write("config.input_mode", args.input_mode, verify=True)
        dev.write("config.trap_vel_limit", args.vel, verify=True)
        dev.write("config.trap_accel_limit", args.accel, verify=True)
        dev.write("config.trap_decel_limit", args.decel, verify=True)
        dev.write("config.trap_jerk_limit", args.jerk, verify=True)
        wrote = True
        print("测试配置: input_mode=%d vel=%g accel=%g decel=%g jerk=%g" % (
            args.input_mode, args.vel, args.accel, args.decel, args.jerk))

        if args.timing:
            dev.call("action.reset_timing")
        dev.call("action.motor_mode")
        if not _wait_mode(dev, 2, 2.0):
            raise SystemExit("REFUSE: 没能进入 MOTOR_MODE（fault=%s）"
                             % _read(dev, "telemetry.fault", "?"))
        entered = True

        pos0 = float(dev.read("telemetry.position"))
        target = pos0
        period = 1.0 / args.rate
        next_tick = time.perf_counter()
        t0 = time.perf_counter()
        phase = "hold0"
        phase_end = t0 + max(args.hold, 0.2)
        targets = [pos0 + args.step, pos0]
        phase_seq = ["hold0", "move1", "hold1", "move2", "hold2"]
        phase_i = 0
        settle_since = None
        loop_i = 0

        while True:
            now = time.perf_counter()
            master.send_csp(args.node_id, math.degrees(target),
                            args.rpm_limit, args.amps)
            st = master.state(args.node_id) or {}
            err = st.get("err", 0)
            if err:
                raise SystemExit("ABORT: 控制帧反馈 err=%s" % st.get("err_name"))
            if st.get("age", 0.0) > 0.5:
                raise SystemExit("ABORT: 控制帧反馈中断")

            if (loop_i % max(args.sample_every, 1)) == 0:
                row = {
                    "t": now - t0,
                    "phase": phase,
                    "target": target,
                    "position": float(dev.read("telemetry.position")),
                    "velocity": float(dev.read("telemetry.velocity")),
                    "v_setpoint": float(dev.read("telemetry.v_setpoint")),
                    "pos_err": float(dev.read("telemetry.pos_err")),
                    "i_q_des": float(dev.read("telemetry.i_q_des")),
                    "fault": float(dev.read("telemetry.fault")),
                    "mode": float(dev.read("telemetry.mode")),
                }
                samples.append(row)
                if row["fault"] != 0.0:
                    raise SystemExit("ABORT: fault=0x%X phase=%s" % (
                        int(row["fault"]), phase))
                if int(row["mode"]) != 2:
                    raise SystemExit("ABORT: 离开 MOTOR_MODE (mode=%s phase=%s)"
                                     % (row["mode"], phase))
                if abs(row["velocity"]) > args.abort_vel:
                    raise SystemExit("ABORT: |velocity|=%.3f > %.3f (phase=%s)" % (
                        abs(row["velocity"]), args.abort_vel, phase))
                if abs(row["pos_err"]) > args.abort_pos_err:
                    raise SystemExit("ABORT: |pos_err|=%.3f > %.3f (phase=%s)" % (
                        abs(row["pos_err"]), args.abort_pos_err, phase))
                if abs(row["v_setpoint"]) > args.abort_vel:
                    raise SystemExit("ABORT: |v_setpoint|=%.3f > %.3f (phase=%s)" % (
                        abs(row["v_setpoint"]), args.abort_vel, phase))

                # ---- 状态机：hold → move → settle ----
                if phase.startswith("move"):
                    if (abs(row["pos_err"]) < args.settle_pos
                            and abs(row["velocity"]) < args.settle_vel
                            and abs(row["v_setpoint"]) < args.settle_vel):
                        if settle_since is None:
                            settle_since = now
                        elif now - settle_since >= 0.25:
                            phase_i += 1
                            if phase_i >= len(phase_seq):
                                break
                            phase = phase_seq[phase_i]
                            phase_end = now + args.hold
                            settle_since = None
                    else:
                        settle_since = None
                    if now > phase_end:
                        raise SystemExit("ABORT: %s 超时未到位" % phase)
                elif now >= phase_end:
                    phase_i += 1
                    if phase_i >= len(phase_seq):
                        break
                    phase = phase_seq[phase_i]
                    if phase.startswith("move"):
                        target = targets[int(phase[4:]) - 1]
                        phase_end = now + args.move_timeout
                        settle_since = None
                    else:
                        phase_end = now + args.hold
            loop_i += 1

            next_tick += period
            delay = next_tick - time.perf_counter()
            if delay > 0:
                time.sleep(delay)
            else:
                next_tick = time.perf_counter()
    finally:
        if dev is not None and entered:
            try:
                dev.call("action.idle_mode")
                if not _wait_mode(dev, 0, 1.5):
                    print("警告: idle_mode 后未确认回到 MENU_MODE", file=sys.stderr)
            except Exception as exc:
                print("警告: 退出时关闭门极失败: %s" % exc, file=sys.stderr)
        if dev is not None and args.timing:
            timing_result = {}
            for name in ("timing.total_max", "timing.total_avg", "timing.overrun",
                         "timing.count", "timing.seg_fsm_max", "timing.seg_can_max"):
                timing_result[name] = _read(dev, name, None)
        if dev is not None and saved and wrote and not args.keep_config:
            for key, value in saved.items():
                try:
                    dev.write(key, value, verify=True)
                except Exception as exc:
                    print("警告: 恢复 %s 失败: %s" % (key, exc), file=sys.stderr)
        if dev is not None:
            try:
                dev.close()
            except Exception:
                pass
        if master is not None:
            try:
                master.stop()
            except Exception:
                pass
        if bus is not None:
            try:
                bus.close()
            except Exception:
                pass

    if samples:
        print("\n  阶段统计:")
        for ph in ("move1", "move2"):
            st = _stats(samples, ph)
            if st is None:
                continue
            print("  %s: %.3fs  行程=%+.4f rad  目标=%+.4f  终点=%+.4f  "
                  "超调=%.4f  |v|peak=%.3f  |v_sp|peak=%.3f  |a_sp|peak=%.2f  "
                  "pos_err_max=%.4f  |i_q|peak=%.2f  end_err=%.4f end_v=%.3f"
                  % (ph, st["duration"], st["dist"], st["target"],
                     st["p_end"], st["overshoot"], st["peak_v"], st["peak_vsp"],
                     st["peak_acc"], st["max_pos_err"], st["peak_iq"],
                     st["end_pos_err"], st["end_vel"]))
        if args.log:
            keys = list(samples[0].keys())
            with open(args.log, "w", encoding="utf-8", newline="") as fh:
                fh.write(",".join(keys) + "\n")
                for s in samples:
                    fh.write(",".join(str(s[k]) for k in keys) + "\n")
            print("  log -> %s (%d rows)" % (args.log, len(samples)))
    if timing_result:
        print("  timing: " + ", ".join("%s=%s" % (k.split(".")[-1], v)
                                      for k, v in timing_result.items()))
    return 0


if __name__ == "__main__":
    sys.exit(main())
