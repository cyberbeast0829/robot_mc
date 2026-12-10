#!/usr/bin/env python3
"""
overload_test.py

过载保护（FAULT_OVERLOAD / I²t 热模型）的台架工具。默认走 CAN（CYBERBEAST SDO +
实时帧），出货板只有 CAN；开发板可用 `--port COMx`（CDC）或 `--usb`。

子命令：
  status    只读：打印 overload 参数/遥测与 fault
  observe   安全第一步：低电流让 h 上升但不跳闸，确认模型在跑（期望无 TRIP）
  verify    临时打开保护跑正常往返，确认不误报（WARN 可以有，TRIP 不行）
  trip      临时把 I_c/tau 调小、顶住电流限幅，等 FAULT_OVERLOAD，报告跳闸时间
  foldback  打开 fold-back（并把 i_max 临时调到与帧限流同量级），确认 cap 平滑下降且不跳闸

用法：
  python tools/overload_test.py --channel COM7 status
  python tools/overload_test.py --channel COM7 observe --current 2 --tau 5 --amps 1.5 --time 8
  python tools/overload_test.py --channel COM7 trip --current 1 --tau 5 --amps 1.5 --time 20
  python tools/overload_test.py --channel COM7 trip --current 1 --tau 5 --amps 2.0 --time 20
  python tools/overload_test.py --channel COM7 foldback --current 1.5 --tau 5 --amps 2 --time 20
  python tools/overload_test.py --channel COM7 verify --vel 0.5 --time 2   # 仅自由关节

⚠ 会真的转电机并可能让绕组发热。母线/行程/机械止挡自己先确认；脚本退出时一定回菜单
  并恢复原来的 overload 参数。真机测试前先取得负责人授权。

注意：`--current`（= config.overload_current）是**峰值相电流幅值**，与 `i_q` 同量纲；
数据手册的连续 RMS 电流要 ×√2 再乘 0.8~1.0。
"""

import argparse
import math
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

PARAMS = [
    "config.overload_enable",
    "config.overload_current",
    "config.overload_tau",
    "config.overload_cool_tau",
    "config.overload_warn",
    "config.overload_foldback",
]

FAULT_OVERLOAD = 1 << 8
HB_ERR_MOTOR = 0x02
OL_WARN = 1 << 1
OL_FOLD = 1 << 2
OL_TRIP = 1 << 3


def analytic_trip(ic, amps, tau):
    if ic <= 0.0 or amps <= ic:
        return float("inf")
    s = (amps / ic) ** 2
    return tau * math.log(s / (s - 1.0))


class Runner:
    def __init__(self, args):
        self.a = args
        self.saved = {}
        self.master = None
        self.bus = None
        self.node = args.can_id
        self.p_start = None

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
        if self.a.amps is not None and (self.a.set_imax or not self.can):
            # 热 fold-back 从 i_lim_base（= config.i_max 经温度/转矩限幅）插值，
            # 帧内限流（CAN）不会让它动；要看到 cap 真的压下来，临时把 i_max 调到
            # 与帧限流同量级。CDC 没有帧内限流，一直这么做。
            cur = float(self.dev.read("config.i_max"))
            if abs(cur - self.a.amps) > 1e-6:
                self.saved["config.i_max"] = cur
                self.dev.write("config.i_max", self.a.amps)
                print("临时把 config.i_max 设为 %.2f A（退出时恢复）" % self.a.amps)
        self.dev.write("config.overload_current", self.a.current)
        self.dev.write("config.overload_tau", self.a.tau)
        self.dev.write("config.overload_foldback", self.a.foldback)
        self.dev.write("config.overload_enable", 1)
        print("overload enabled: I_c=%.2f A tau=%.1f s foldback=%.2f"
              % (self.a.current, self.a.tau, self.a.foldback))

    def check_ready(self):
        try:
            self.dev.call("action.idle_mode")
        except Exception:  # noqa: BLE001
            pass
        time.sleep(0.2)
        fault = int(self.dev.read("telemetry.fault"))
        vbus = float(self.dev.read("telemetry.v_bus"))
        print("fault=%s v_bus=%.2f V gate=%s mode=%s" % (
            fault, vbus, self.dev.read("telemetry.gate_drive"),
            self.dev.read("telemetry.mode")))
        if fault:
            raise SystemExit("REFUSE: 已锁存故障 %s，先 action.idle_mode 清故障" % fault)
        if vbus < self.a.min_bus:
            raise SystemExit("REFUSE: v_bus=%.2f V < %.1f V，主电源没上电"
                             "（--allow-low-bus 只验证逻辑）" % (vbus, self.a.min_bus))

    def wait_cool(self, limit=0.10):
        """进电机模式前把 q 冷却到 h<limit：否则测到的是热态跳闸时间，没法对比解析解。"""
        h = float(self.dev.read("telemetry.overload_h"))
        end = time.time() + self.a.cool_timeout
        while h >= limit:
            if time.time() > end:
                raise SystemExit("REFUSE: 热状态未冷却（h=%.2f），先停机等一会儿" % h)
            print("  pre-cool: h=%.3f" % h)
            time.sleep(1.0)
            h = float(self.dev.read("telemetry.overload_h"))
        print("  start from cold: h=%.3f" % h)

    def enter_motor(self):
        self.dev.call("action.motor_mode")
        end = time.time() + 2.0
        while time.time() < end:
            if self.dev.read("telemetry.gate_drive"):
                self.p_start = float(self.dev.read("telemetry.position"))
                return
            time.sleep(0.05)
        raise SystemExit("REFUSE: 进不了 MOTOR_MODE（pre_calibrated？仍有故障？）")

    # ---- 控制帧 / 遥测 --------------------------------------------------

    def send_velocity(self, v_rad_s):
        if self.can:
            self.master.send_csv(self.node, v_rad_s * 60.0 / (2.0 * math.pi), self.a.amps)
        else:
            self.dev.write("command.mode", 1)
            self.dev.write("command.v_des", v_rad_s)

    def live(self):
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
                int(self.dev.read("telemetry.overload_state")),
                float(self.dev.read("telemetry.overload_h")),
                float(self.dev.read("telemetry.overload_cap")),
                float(self.dev.read("telemetry.i_q_filt")),
                float(self.dev.read("telemetry.velocity")))

    def wait_ready(self):
        """回到菜单、等热状态冷却到预警线以下（最多 --cool-timeout）。"""
        self.dev.call("action.idle_mode")
        end = time.time() + self.a.cool_timeout
        while time.time() < end:
            st = int(self.dev.read("telemetry.overload_state"))
            h = float(self.dev.read("telemetry.overload_h"))
            print("  cooling: h=%.3f state=%d" % (h, st))
            if not (st & OL_WARN):
                return True
            time.sleep(max(0.2, min(2.0, self.a.tau / 5.0)))
        print("WARN: 冷却超时（h 未降到预警线以下），继续可能立刻再跳")
        return False

    # ---- 场景 ----------------------------------------------------------

    def run_until(self, target, stop_on_fault=True):
        t0 = time.time()
        next_poll = 0.0
        tick = 1.0 / self.a.rate
        rows = []
        while True:
            now = time.time() - t0
            if now >= self.a.time:
                return None, rows
            self.send_velocity(target)
            live = self.live()
            pos = live.get("pos")
            if (pos is not None) and (self.p_start is not None) and (self.a.max_travel > 0.0):
                if abs(pos - self.p_start) > self.a.max_travel:
                    raise SystemExit("ABORT: 行程超限（pos=%+.3f, start=%+.3f, limit %.2f rad）"
                                     % (pos, self.p_start, self.a.max_travel))
            if int(live.get("err_flags", 0)) & HB_ERR_MOTOR and stop_on_fault:
                return now, rows
            if now >= next_poll:
                next_poll = now + self.a.poll
                fault, st, h, cap, iq, vel = self.poll_state()
                rows.append((now, vel, fault, st, h, cap, iq))
                if fault & FAULT_OVERLOAD:
                    return now, rows
                if fault:
                    raise SystemExit("ABORT: 其他故障 fault=%s（%.2fs）" % (fault, now))
                if abs(vel) > self.a.abort_vel:
                    raise SystemExit("ABORT: 超速 %.2f rad/s" % vel)
            time.sleep(tick)

    def report(self, t_trip, rows, label):
        print("\n  t[s]   vel[rad/s]   i_q[A]  fault  state   h      cap[A]")
        show = rows if len(rows) <= 40 else (rows[:6] + rows[-20:])
        for idx, (now, vel, fault, st, h, cap, iq) in enumerate(show):
            if len(rows) > 40 and idx == 6:
                print("  ...")
            print("  %5.2f  %+9.3f  %+7.2f  %5d  %5d  %.3f  %6.2f"
                  % (now, vel, iq, fault, st, h, cap))
        print("  analytic t_trip (cold, I=%.2f A) = %.2f s"
              % (self.a.amps, analytic_trip(self.a.current, self.a.amps, self.a.tau)))
        if t_trip is None:
            print("RESULT(%s): 未跳闸（%.1f s 内）" % (label, self.a.time))
        else:
            print("RESULT(%s): FAULT_OVERLOAD @ %.3f s" % (label, t_trip))

    def cmd_status(self):
        for name in PARAMS:
            print("  %-32s %s" % (name, self.dev.read(name)))
        fault, st, h, cap, iq, vel = self.poll_state()
        print("  fault=%s state=%s h=%.3f cap=%.2f vel=%+.3f i_q=%+.2f"
              % (fault, st, h, cap, vel, iq))
        print("  v_bus=%.2f V  mos=%.1f C  mot=%.1f C  i_max=%.2f A  gate=%s  mode=%s"
              % (self.dev.read("telemetry.v_bus"), self.dev.read("telemetry.mos_temp"),
                 self.dev.read("telemetry.mot_temp"), self.dev.read("config.i_max"),
                 self.dev.read("telemetry.gate_drive"), self.dev.read("telemetry.mode")))

    def cmd_verify(self):
        self.save_and_apply()
        self.check_ready()
        self.wait_cool()
        self.enter_motor()
        print("start pos=%+.3f rad" % self.p_start)
        for v in (self.a.vel, 0.0, -self.a.vel, 0.0):
            t_trip, rows = self.run_until(v)
            if t_trip is not None:
                self.report(t_trip, rows, "verify vel=%+.2f" % v)
                raise SystemExit("RESULT: FAIL — 正常往返被误判为过载")
            pos = float(self.dev.read("telemetry.position"))
            fault, st, h, cap, iq, vel = self.poll_state()
            print("  %+0.2f rad/s -> pos=%+.3f (Δ%+.3f) vel=%+.3f i_q=%+.2f h=%.3f state=%s"
                  % (v, pos, pos - self.p_start, vel, iq, h, st))
        fault, st, h, cap, iq, vel = self.poll_state()
        print("RESULT: OK — 正常往返未跳闸，fault=%s state=%s h=%.3f cap=%.2f"
              % (fault, st, h, cap))

    def cmd_observe(self):
        """安全第一步：让 h 上升但不期望跳闸（I < I_c），验证模型在跑。"""
        self.save_and_apply()
        self.check_ready()
        self.wait_cool()
        self.enter_motor()
        t_trip, rows = self.run_until(self.a.vel, stop_on_fault=False)
        self.report(t_trip, rows, "observe")
        fault, st, h, cap, iq, vel = self.poll_state()
        print("RESULT: fault=%s state=%s h=%.3f cap=%.2f（期望：无 TRIP）"
              % (fault, st, h, cap))
        if fault & FAULT_OVERLOAD:
            raise SystemExit("FAIL: 观察阶段就跳闸了 —— 把 --amps 调小或 --time 调短")
        if h <= 0.0:
            raise SystemExit("FAIL: h 一直为 0 —— 检查 overload_enable/overload_current、"
                             "门极是否使能、i_q 是否真有电流")

    def cmd_trip(self):
        self.save_and_apply()
        self.check_ready()
        self.wait_cool()
        self.enter_motor()
        t_trip, rows = self.run_until(self.a.vel)
        self.report(t_trip, rows, "trip I_c=%.2f tau=%.1f amps=%.2f"
                    % (self.a.current, self.a.tau, self.a.amps))
        if t_trip is None:
            raise SystemExit("FAIL: 未在 %.1f s 内跳闸" % self.a.time)
        self.wait_ready()

    def cmd_foldback(self):
        self.save_and_apply()
        self.check_ready()
        self.wait_cool()
        self.enter_motor()
        t_trip, rows = self.run_until(self.a.vel, stop_on_fault=False)
        min_cap = min((r[5] for r in rows), default=float("nan"))
        max_h = max((r[4] for r in rows), default=float("nan"))
        self.report(t_trip, rows, "foldback")
        fault, st, h, cap, iq, vel = self.poll_state()
        print("RESULT: fault=%s state=%s h=%.3f cap=%.2f min_cap=%.2f max_h=%.3f"
              % (fault, st, h, cap, min_cap, max_h))
        if fault & FAULT_OVERLOAD:
            raise SystemExit("FAIL: fold-back 模式下仍然跳闸（把 foldback 调低或 tau 调大）")
        if not (st & OL_FOLD):
            raise SystemExit("FAIL: 没看到 FOLD（h 未超过 warn，或 time/amps 不够）")


DEFAULTS = dict(
    port=None, usb=False, timeout=1.0,
    can_id=1, master_id=0xFE, interface="slcan", channel=None,
    bitrate=1000000, fd=False, data_bitrate=5000000, tty_baudrate=115200,
    min_bus=15.0, allow_low_bus=False,
    time=30.0, vel=1.0, amps=None, current=2.0, tau=5.0, foldback=0.0,
    rate=50.0, poll=0.04, abort_vel=8.0, cool_timeout=120.0, set_imax=False,
    max_travel=0.5,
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
    p.add_argument("--amps", type=float, default=sup,
                   help="电流限幅 (A)；CAN 用帧内限流，CDC 临时改 config.i_max（退出时恢复）")
    p.add_argument("--current", type=float, default=sup,
                   help="临时 config.overload_current（默认 2 A，便于几秒内看到跳闸）")
    p.add_argument("--tau", type=float, default=sup,
                   help="临时 config.overload_tau（默认 5 s）")
    p.add_argument("--foldback", type=float, default=sup,
                   help="临时 config.overload_foldback（0 = 关闭）")
    p.add_argument("--set-imax", action="store_true", default=sup,
                   help="临时把 config.i_max 设为 --amps（foldback 会自动打开）："
                        "热 fold-back 从 i_lim_base 插值，帧内限流不会让它动")
    p.add_argument("--rate", type=float, default=sup, help="控制帧频率 Hz")
    p.add_argument("--poll", type=float, default=sup, help="SDO 遥测轮询周期 s")
    p.add_argument("--abort-vel", type=float, default=sup, help="超此速度立即中止")
    p.add_argument("--max-travel", type=float, default=sup,
                   help="相对进入电机模式时的位置允许偏离多少 rad（0 = 不检查）；默认 0.5")
    p.add_argument("--cool-timeout", type=float, default=sup, help="跳闸后等冷却的最长时间 s")


def main():
    common = argparse.ArgumentParser(add_help=False)
    add_common_args(common)

    ap = argparse.ArgumentParser(parents=[common], description="过载保护台架工具")
    sub = ap.add_subparsers(dest="cmd", required=True)
    for name in ("status", "observe", "verify", "trip", "foldback"):
        sub.add_parser(name, parents=[common])
    args = ap.parse_args()

    for key, value in DEFAULTS.items():
        if not hasattr(args, key):
            setattr(args, key, value)
    if args.allow_low_bus:
        args.min_bus = 0.0
    if args.amps is None:
        args.amps = 12.0
    if args.cmd == "foldback":
        if args.foldback <= 0.0:
            args.foldback = 0.9
        args.set_imax = True

    runner = Runner(args)
    try:
        if args.cmd != "status":
            args.amps = float(args.amps)
        {"status": runner.cmd_status, "observe": runner.cmd_observe,
         "verify": runner.cmd_verify, "trip": runner.cmd_trip,
         "foldback": runner.cmd_foldback}[args.cmd]()
    finally:
        runner.close()


if __name__ == "__main__":
    main()
