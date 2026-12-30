"""CANopen bench check: CSV spin -> exact CSP target, compare 0x6064.

Uses the CiA 402 int32 user-unit interface (default 65536 units per output
revolution), so both the target and the actual position are exact integer
values independent of float32.

Usage:
  py -3 tools/bench_canopen_position.py --channel COM7 --spin-rps 5 \
      --spin-seconds 10 --delta-units 100
"""

import argparse
import math
import sys
import time

from rmc import canopen, connect


def spin(bus, node, units, rev_per_s, seconds, rate, timeout):
    canopen.write_i32(bus, node, canopen.OBJ_TARGET_VELOCITY, 0,
                      int(round(rev_per_s * units)), timeout)
    t0 = time.time()
    next_t = time.time()
    while time.time() - t0 < seconds:
        canopen.sync(bus)
        next_t += 1.0 / rate
        time.sleep(max(0.0, next_t - time.time()))


def hold_csp(bus, node, target, seconds, rate):
    canopen.write_i32(bus, node, canopen.OBJ_TARGET_POSITION, 0, target, 0.5)
    canopen.write_i8(bus, node, canopen.OBJ_MODES_OF_OPERATION, 0,
                     canopen.MODE_CSP, 0.5)
    canopen.sync(bus)
    t0 = time.time()
    next_t = time.time()
    while time.time() - t0 < seconds:
        canopen.sync(bus)
        next_t += 1.0 / rate
        time.sleep(max(0.0, next_t - time.time()))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--channel", default="COM7")
    ap.add_argument("--node-id", type=int, default=1)
    ap.add_argument("--spin-rps", type=float, default=5.0,
                    help="CSV speed in output revolutions/second")
    ap.add_argument("--spin-seconds", type=float, default=5.0)
    ap.add_argument("--delta-units", type=int, default=100,
                    help="CSP target offset in CiA402 user units")
    ap.add_argument("--hold-seconds", type=float, default=4.0)
    ap.add_argument("--rate", type=float, default=100.0)
    args = ap.parse_args()

    dev = connect(protocol="canopen", channel=args.channel, node_id=args.node_id)
    link = dev.link
    bus, node = link.bus, link.node_id
    units = link.units_per_rev()
    try:
        canopen.enable_drive(link, canopen.MODE_CSV)
        spin(bus, node, units, args.spin_rps, args.spin_seconds,
             args.rate, link.timeout)
        # stop on the CSV ramp, then let velocity settle
        canopen.write_i32(bus, node, canopen.OBJ_TARGET_VELOCITY, 0, 0, 0.5)
        t1 = time.time()
        while time.time() - t1 < 1.5:
            canopen.sync(bus)
            time.sleep(1.0 / args.rate)
        canopen.sync(bus)
        pos0 = canopen.read_i32(bus, node, canopen.OBJ_POSITION_ACTUAL, 0,
                                link.timeout)
        vel0 = canopen.read_i32(bus, node, canopen.OBJ_VELOCITY_ACTUAL, 0,
                                link.timeout)
        target = pos0 + args.delta_units
        hold_csp(bus, node, target, args.hold_seconds, args.rate)
        pos1 = canopen.read_i32(bus, node, canopen.OBJ_POSITION_ACTUAL, 0,
                                link.timeout)
        canopen.sync(bus)
        pos2 = canopen.read_i32(bus, node, canopen.OBJ_POSITION_ACTUAL, 0,
                                link.timeout)
        print("units_per_rev=%d" % units)
        print("spin: %.3f rev/s output for %.2f s (%.1f RPM)"
              % (args.spin_rps, args.spin_seconds, args.spin_rps * 60.0))
        print("stopped: position_user=%d velocity_user_s=%d" % (pos0, vel0))
        print("target_user=%d (delta=%d)" % (target, args.delta_units))
        gr = float(dev.read("config.gr"))
        counts_per_user = 65536.0 * gr / units
        print("actual_user=%d / %d residual=%+d user units = %+.2f motor counts"
              % (pos1, pos2, pos2 - target, (pos2 - target) * counts_per_user))
        # read status word and position error
        print("statusword=0x%04X" % canopen.read_u16(bus, node,
                                                     canopen.OBJ_STATUSWORD, 0,
                                                     link.timeout))
    finally:
        try:
            canopen.disable_drive(link)
        except Exception:
            pass
        dev.close()


if __name__ == "__main__":
    sys.exit(main())
