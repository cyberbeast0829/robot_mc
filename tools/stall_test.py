#!/usr/bin/env python3
"""
stall_test.py

堵转 / 卡死保护（FAULT_STALL）的台架工具。默认走 CAN（CYBERBEAST SDO + 实时帧），
出货板只有 CAN；开发板可用 `--port COMx`（CDC）或 `--usb`。

子命令：
  status   只读：打印 stall 参数、当前 fault / stall_timer / stall_flags
  csv      速度模式顶到电流限幅（或真实卡住），等 FAULT_STALL，报告跳闸延迟
  csp      位置模式长行程 + 小电流限幅，等 FAULT_STALL
  verify   正常 CSV 往返，确认打开保护后**不**误报

用法：
  python tools/stall_test.py --channel COM7 status
  python tools/stall_test.py --channel COM7 verify --vel 0.5 --time 1.5
  python tools/stall_test.py --channel COM7 csv --vel 2.0 --amps 0.3 --time 3
  python tools/stall_test.py --channel COM7 csp --step 1.0 --amps 0.3 --time 4
  python tools/stall_test.py --port COM6 csv --vel 2.0 --time 3

⚠ 会真的转电机。母线/行程/机械止挡自己先确认；脚本退出时一定回菜单并恢复原来
  的 stall 参数。真机测试前先取得负责人授权。
"""

import argparse
import math
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

PARAMS = [
    "config.stall_enable",
    "config.stall_impedance_en",
    "config.stall_time_ms",
    "config.stall_v_min",
    "config.stall_err_frac",
    "config.stall_err_min",
    "config.stall_i_frac",
]

FAULT_STALL = 1 << 7
HB_ERR_CONTROLLER = 0x08          # 心跳 err_flags：FAULT_POS | FAULT_STALL


class Runner:
    def __init__(self, args):
        self.a = args
        self.saved = {}
        self.master = None
        self.bus = None
        self.node = args.can_id

        from rmc.device import Device

        if args.port or args.usb:
            self.dev = Device(port=args.port, use_usb=args.usb, timeout=args.timeout)
            self.can = False
        else:
            from rmc.realtime import CyberBeastMaster, open_bus
            from rmc.transport.can import CanLink

            if not args.channel:
                raise SystemExit("REFUSE: CAN 模式需要 --channel（slcan 用 COMx）")
            self.bus = open_bus(args.interface, args.channel, args.bitrate,
                                args.fd, args.data_bitrate, args.tty_baudrate)
            self.master = CyberBeastMaster(self.bus, master_id=args.master_id).start()
            self.dev = Device(link=CanLink(
                interface=args.interface, channel=args.channel,
                bitrate=args.bitrate, fd=args.fd,
                data_bitrate=args.data_bitrate, node_id=args.can_id,
                master_id=args.master_id, timeout=args.timeout,
                bus=self.master.bus_view))
            self.can = True

        self.dev.fetch_descriptor()
        if self.can:
            self.master.gear_ratio = float(self.dev.read("config.gr"))

    # ---- 生命周期 ------------------------------------------------------

    def close(self):
        try:
            self.dev.call("action.idle_mode")
        except Exception as exc:  # noqa: BLE001 - 收尾尽力而为
            print("WARN idle_mode failed: %s" % exc)
        for name, value in self.saved.items():
            try:
                self.dev.write(name, value)
            except Exception as exc:  # noqa: BLE001
                print("WARN restore %s failed: %s" % (name, exc))
        if self.saved:
            print("restored: %s" % ", ".join(sorted(self.saved)))
        if self.master is not None:
            try:
                self.master.stop()
            except Exception:  # noqa: BLE001
                pass
        if self.bus is not None:
            try:
                self.bus.close()
            except Exception:  # noqa: BLE001
                pass

    def save_and_apply(self):
        for name in PARAMS:
            self.saved[name] = self.dev.read(name)
        if (not self.can) and (self.a.amps is not None):
            # CDC 没有帧内电流限幅：用 config.i_max 代替（退出时恢复），
            # 否则 --amps 不生效、G3 门限会按 0.85*I_MAX 算
            cur = float(self.dev.read("config.i_max"))
            if abs(cur - self.a.amps) > 1e-6:
                self.saved["config.i_max"] = cur
                self.dev.write("config.i_max", self.a.amps)
                print("CDC 无帧内限流：临时把 config.i_max 设为 %.2f A（退出时恢复）"
                      % self.a.amps)
        self.dev.write("config.stall_enable", 1)
        if self.a.impedance:
            self.dev.write("config.stall_impedance_en", 1)
        if self.a.time_ms is not None:
            self.dev.write("config.stall_time_ms", self.a.time_ms)
        print("stall enabled: time_ms=%s v_min=%s err_frac=%s err_min=%s i_frac=%s"
              % (self.dev.read("config.stall_time_ms"), self.dev.read("config.stall_v_min"),
                 self.dev.read("config.stall_err_frac"), self.dev.read("config.stall_err_min"),
                 self.dev.read("config.stall_i_frac")))

    def check_ready(self):
        try:
            self.dev.call("action.idle_mode")
        except Exception:  # noqa: BLE001
            pass
        time.sleep(0.2)
        fault = self.dev.read("telemetry.fault")
        vbus = self.dev.read("telemetry.v_bus")
        print("fault=%s v_bus=%.2f V gate=%s mode=%s" % (
            fault, vbus, self.dev.read("telemetry.gate_drive"),
            self.dev.read("telemetry.mode")))
        if fault:
            raise SystemExit("REFUSE: 已锁存故障 %s，先 action.idle_mode 清故障" % fault)
        if vbus < self.a.min_bus:
            raise SystemExit("REFUSE: v_bus=%.2f V < %.1f V，主电源没上电"
                             "（--allow-low-bus 只验证逻辑）" % (vbus, self.a.min_bus))

    def enter_motor(self):
        self.dev.call("action.motor_mode")
        end = time.time() + 2.0
        while time.time() < end:
            if self.dev.read("telemetry.gate_drive"):
                return
            time.sleep(0.05)
        raise SystemExit("REFUSE: 进不了 MOTOR_MODE（pre_calibrated？仍有故障？）")

    # ---- 控制帧 / 遥测 --------------------------------------------------

    def send_velocity(self, v_rad_s, amps):
        if self.can:
            self.master.send_csv(self.node, v_rad_s * 60.0 / (2.0 * math.pi), amps)
        else:
            self.dev.write("command.mode", 1)
            self.dev.write("command.v_des", v_rad_s)

    def send_position(self, p_rad, amps):
        if self.can:
            self.master.send_csp(self.node, p_rad * 180.0 / math.pi, 0.0, amps)
        else:
            self.dev.write("command.mode", 2)
            self.dev.write("command.p_des", p_rad)

    def live(self):
        """心跳/控制应答里的实时位置、速度与 err_flags（心跳嵌在 'hb' 下）。"""
        if self.can:
            st = self.master.state(self.node) or {}
            merged = dict(st.get("hb") or {})
            merged.update({k: v for k, v in st.items() if k != "hb"})
            return merged
        return {"vel": self.dev.read("telemetry.velocity"),
                "pos": self.dev.read("telemetry.position"),
                "err_flags": 0}

    def poll_state(self):
        return (int(self.dev.read("telemetry.fault")),
                float(self.dev.read("telemetry.stall_timer")),
                int(self.dev.read("telemetry.stall_flags")),
                float(self.dev.read("telemetry.i_q_filt")),
                float(self.dev.read("telemetry.velocity")))

    # ---- 场景 ----------------------------------------------------------

    def run_until_fault(self, target, keep_position=False):
        """~50 Hz 下发控制帧 + 轮询 fault，返回 (t_trip, rows)。"""
        t0 = time.time()
        next_poll = 0.0
        tick = 1.0 / self.a.rate
        rows = []
        while True:
            now = time.time() - t0
            if now >= self.a.time:
                return None, rows
            if keep_position:
                self.send_position(target, self.a.amps)
            else:
                self.send_velocity(target, self.a.amps)
            live = self.live()
            if int(live.get("err_flags", 0)) & HB_ERR_CONTROLLER:
                return now, rows
            if now >= next_poll:
                next_poll = now + self.a.poll
                fault, timer, flags, iq, vel = self.poll_state()
                rows.append((now, vel, fault, timer, flags, iq))
                if fault & FAULT_STALL:
                    return now, rows
                if fault:
                    raise SystemExit("ABORT: 其他故障 fault=%s（%.2fs）" % (fault, now))
                if abs(vel) > self.a.abort_vel:
                    raise SystemExit("ABORT: 超速 %.2f rad/s" % vel)
            time.sleep(tick)

    def report(self, t_trip, rows, label):
        print("\n  t[s]   vel[rad/s]   i_q[A]  fault  timer[s]  flags")
        for now, vel, fault, timer, flags, iq in rows[-10:]:
            print("  %5.2f  %+9.3f  %+7.2f  %5d  %7.3f   %d"
                  % (now, vel, iq, fault, timer, flags))
        if t_trip is None:
            print("RESULT(%s): 保护未触发（%.1f s 内），检查负载/门限/电流限幅"
                  % (label, self.a.time))
        else:
            print("RESULT(%s): FAULT_STALL @ %.3f s（stall_time_ms=%s，期望 ≈ 去抖 + 轮询）"
                  % (label, t_trip, self.dev.read("config.stall_time_ms")))

    def cmd_status(self):
        for name in PARAMS:
            print("  %-28s %s" % (name, self.dev.read(name)))
        fault, timer, flags, iq, vel = self.poll_state()
        live = self.live()
        print("  fault=%s stall_timer=%.3f stall_flags=%s vel=%+.3f i_q=%+.2f pos=%+.4f err_flags=%s"
              % (fault, timer, flags, vel, iq, live.get("pos", float("nan")),
                 live.get("err_flags", 0)))

    def cmd_csv(self):
        self.save_and_apply()
        self.check_ready()
        self.enter_motor()
        t_trip, rows = self.run_until_fault(self.a.vel)
        self.report(t_trip, rows, "csv vel=%+.2f amps=%s" % (self.a.vel, self.a.amps))

    def cmd_csp(self):
        self.save_and_apply()
        self.check_ready()
        self.enter_motor()
        p0 = float(self.dev.read("telemetry.position"))
        target = p0 + self.a.step
        print("start pos=%+.4f rad → target %+.4f rad (amps=%s)"
              % (p0, target, self.a.amps))
        t_trip, rows = self.run_until_fault(target, keep_position=True)
        self.report(t_trip, rows, "csp step=%+.2f amps=%s" % (self.a.step, self.a.amps))

    def cmd_verify(self):
        """打开保护跑正常往返，必须不跳闸。"""
        self.save_and_apply()
        self.check_ready()
        self.enter_motor()
        for v in (self.a.vel, 0.0, -self.a.vel, 0.0):
            t_trip, rows = self.run_until_fault(v)
            if t_trip is not None:
                self.report(t_trip, rows, "verify vel=%+.2f" % v)
                print("RESULT: FAIL — 正常往返被误判为堵转")
                raise SystemExit(1)
        fault, timer, flags, iq, vel = self.poll_state()
        print("RESULT: OK — 正常往返（±%.2f rad/s）未误报，fault=%s timer=%.3f flags=%s i_q=%+.2f"
              % (self.a.vel, fault, timer, flags, iq))


DEFAULTS = dict(
    port=None, usb=False, timeout=1.0,
    can_id=1, master_id=0xFE, interface="slcan", channel=None,
    bitrate=1000000, fd=False, data_bitrate=5000000, tty_baudrate=115200,
    min_bus=15.0, allow_low_bus=False,
    time=3.0, vel=1.0, step=1.0, amps=None, time_ms=None, impedance=False,
    rate=50.0, poll=0.04, abort_vel=8.0,
)


def add_common_args(p):
    sup = argparse.SUPPRESS
    p.add_argument("--port", default=sup, help="CDC 串口（开发板）；给了就走 CDC")
    p.add_argument("--usb", action="store_true", default=sup,
                   help="vendor interface（需要 pyusb/WinUSB）")
    p.add_argument("--timeout", type=float, default=sup, help="单次请求超时 s")
    p.add_argument("--interface", default=sup, help="CAN 后端（默认 slcan）")
    p.add_argument("--channel", default=sup, help="CAN 通道（slcan 用 COMx）")
    p.add_argument("--bitrate", type=int, default=sup, help="仲裁域速率")
    p.add_argument("--fd", action="store_true", default=sup, help="CAN FD")
    p.add_argument("--data-bitrate", type=int, default=sup, help="FD 数据域速率")
    p.add_argument("--tty-baudrate", type=int, default=sup, help="slcan 适配器速率")
    p.add_argument("--can-id", type=int, default=sup, help="设备节点 ID")
    p.add_argument("--master-id", type=lambda s: int(s, 0), default=sup, help="主站 ID")
    p.add_argument("--min-bus", type=float, default=sup, help="低于此母线电压拒绝运动")
    p.add_argument("--allow-low-bus", action="store_true", default=sup,
                   help="无功率级时只验证逻辑")
    p.add_argument("--time", type=float, default=sup, help="每个工况的最长时间 (s)")
    p.add_argument("--vel", type=float, default=sup, help="速度指令 (输出轴 rad/s)")
    p.add_argument("--step", type=float, default=sup, help="CSP 位置增量 (rad)")
    p.add_argument("--amps", type=float, default=sup,
                   help="电流限幅 (A)：制造“力矩顶满但跟不上”的堵转工况；"
                        "CAN 用帧内限流，CDC 临时改 config.i_max（退出时恢复）；"
                        "不给则用 config.i_max")
    p.add_argument("--time-ms", type=int, default=sup,
                   help="临时覆盖 config.stall_time_ms")
    p.add_argument("--impedance", action="store_true", default=sup,
                   help="同时打开 config.stall_impedance_en")
    p.add_argument("--rate", type=float, default=sup, help="控制帧频率 Hz")
    p.add_argument("--poll", type=float, default=sup, help="SDO 遥测轮询周期 s")
    p.add_argument("--abort-vel", type=float, default=sup, help="超此速度立即中止")


def main():
    common = argparse.ArgumentParser(add_help=False)
    add_common_args(common)

    ap = argparse.ArgumentParser(parents=[common], description="堵转保护台架工具")
    sub = ap.add_subparsers(dest="cmd", required=True)
    for name in ("status", "csv", "csp", "verify"):
        sub.add_parser(name, parents=[common])
    args = ap.parse_args()

    for key, value in DEFAULTS.items():
        if not hasattr(args, key):
            setattr(args, key, value)
    if args.allow_low_bus:
        args.min_bus = 0.0

    runner = Runner(args)
    try:
        if args.amps is None:
            args.amps = float(runner.dev.read("config.i_max"))
        {"status": runner.cmd_status, "csv": runner.cmd_csv,
         "csp": runner.cmd_csp, "verify": runner.cmd_verify}[args.cmd]()
    finally:
        runner.close()


if __name__ == "__main__":
    main()
