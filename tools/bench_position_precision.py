"""Bench check: exact multi-turn position after CSV spin -> CSP hold.

Rebuilds the true absolute motor count from the exact integer telemetry
(encoder_turns * CPR + (count - m_zero) & (CPR-1)) and compares the physical
position with the float32 CSP target actually sent on the wire.

Usage:
  py -3 tools/bench_position_precision.py --channel COM7 --spin-rpm 600 \
      --spin-seconds 10 --delta-turns 0.0005
"""

import argparse
import math
import struct
import sys
import time

import numpy as np

from rmc import CyberBeastMaster, connect

CPR = 65536.0


def hold_send(master, node, deg, amps):
    master.send_csp(node, deg, 30.0, amps)


def read_exact(dev, keepalive, m_zero, gr):
    """Read the exact count while keeping the command lease alive."""
    for _ in range(4):
        keepalive()
        turns = int(dev.read("telemetry.encoder_turns"))
        keepalive()
        count = int(dev.read("telemetry.count"))
        if turns > 0 and count == 0:
            continue
        wrapped = (count - m_zero) & (int(CPR) - 1)
        counts = turns * int(CPR) + wrapped
        rad = counts * (2.0 * math.pi) / (CPR * gr)
        return counts, rad, turns, wrapped
    raise RuntimeError("exact position read failed")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--channel", default="COM7")
    ap.add_argument("--spin-rpm", type=float, default=300.0,
                    help="CSV speed limit / target, output shaft RPM")
    ap.add_argument("--spin-seconds", type=float, default=5.0)
    ap.add_argument("--delta-turns", type=float, default=0.001,
                    help="CSP target offset from the exact stopped position, output turns")
    ap.add_argument("--hold-seconds", type=float, default=3.0)
    ap.add_argument("--amps", type=float, default=6.0)
    ap.add_argument("--rate", type=float, default=100.0)
    args = ap.parse_args()

    dev = connect(channel=args.channel)
    node = int(dev.link.node_id)
    gr = float(dev.read("config.gr"))
    m_zero = int(dev.read("config.m_zero"))
    orig_bus = dev.link.bus
    master = CyberBeastMaster(orig_bus, master_id=dev.link.master_id,
                              gear_ratio=gr).start()
    # Route endpoint reads through the master's SDO queue so the master thread
    # owns recv and control frames keep flowing.
    view = master.view_for(node)
    dev.link.bus = view
    dev.link._lock = view._rmc_transaction_lock
    try:
        master.start_motor(node)
        time.sleep(0.3)

        # --- CSV spin -----------------------------------------------------
        t0 = time.time()
        next_t = time.time()
        while time.time() - t0 < args.spin_seconds:
            master.send_csv(node, args.spin_rpm, args.amps)
            next_t += 1.0 / args.rate
            time.sleep(max(0.0, next_t - time.time()))
        # stop in CSV and let the velocity loop settle
        t1 = time.time()
        while time.time() - t1 < 1.2:
            master.send_csv(node, 0.0, args.amps)
            time.sleep(1.0 / args.rate)

        # --- read exact stopped position ---------------------------------
        master.send_csv(node, 0.0, args.amps)
        c0, rad0, turns0, wrapped0 = read_exact(
            dev, lambda: master.send_csv(node, 0.0, args.amps), m_zero, gr)
        out_turns0 = c0 / (CPR * gr)

        # --- CSP target: exact current + delta, quantised to float32 deg ---
        target_out_turns = out_turns0 + args.delta_turns
        target_deg_in = target_out_turns * 360.0
        target_deg_f32 = float(np.float32(target_deg_in))
        # What the firmware does with the wire value: float32 deg * float32(pi/180)
        p_des_rad = float(np.float32(np.float32(target_deg_f32)
                                     * np.float32(math.pi / 180.0)))

        # --- CSP hold -----------------------------------------------------
        t2 = time.time()
        next_t = time.time()
        while time.time() - t2 < args.hold_seconds:
            master.send_csp(node, target_deg_f32, 30.0, args.amps)
            next_t += 1.0 / args.rate
            time.sleep(max(0.0, next_t - time.time()))

        c1, rad1, turns1, wrapped1 = read_exact(
            dev, lambda: hold_send(master, node, target_deg_f32, args.amps),
            m_zero, gr)
        hold_send(master, node, target_deg_f32, args.amps)
        p_des_fw = float(dev.read("telemetry.p_des"))
        hold_send(master, node, target_deg_f32, args.amps)
        pos_err = float(dev.read("telemetry.pos_err"))
        # Note: reading takes a few ms; stop holding after the read.
        master.stop_motor(node)
        time.sleep(0.2)

        err_rad = rad1 - p_des_fw
        err_counts = err_rad * CPR * gr / (2.0 * math.pi)
        target_counts = p_des_fw * CPR * gr / (2.0 * math.pi)
        print("GR=%.6g" % gr)
        print("spin: %.1f RPM output for %.2f s" % (args.spin_rpm, args.spin_seconds))
        print("stopped: motor_turns=%d wrapped=%d abs_counts=%d out_turns=%.9f"
              % (turns0, wrapped0, c0, out_turns0))
        print("target_deg_input=%.9f target_deg_f32=%.9f p_des_rad=%.9f"
              % (target_deg_in, target_deg_f32, p_des_rad))
        print("firmware p_des readback=%.9f (wire->rad)" % p_des_fw)
        print("target_counts=%.2f" % target_counts)
        print("actual: motor_turns=%d wrapped=%d abs_counts=%d out_turns=%.9f"
              % (turns1, wrapped1, c1, c1 / (CPR * gr)))
        print("residual: %.6f rad = %.3f motor counts = %.6f deg output (telemetry.pos_err=%.6g)"
              % (err_rad, err_counts, math.degrees(err_rad), pos_err))
    finally:
        try:
            master.stop_motor(node)
        except Exception:
            pass
        master.stop()
        try:
            orig_bus.close()
        except Exception:
            pass


if __name__ == "__main__":
    sys.exit(main())
