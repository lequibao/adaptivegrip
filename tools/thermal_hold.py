#!/usr/bin/env python3
"""Measure how much the motor winding warms up during a long hold, from its own resistance.

  python tools/thermal_hold.py build/ra6t3_sfmini --current 0.5 --minutes 9 --out build/thermal

The board must be enabled and OPEN with nothing touching the rotor. The script starts a close, turns it into a
manual hold at once, and then only changes the hold current and reads the current-loop black box (g_trace) over
SWD. At standstill the applied voltage vector is R x I plus a fixed error from the driver, so:

- cold, the voltage at 0.3 / 0.4 / 0.5 A gives the incremental resistance (the copper, without that error);
- during the hold, the change of the voltage at constant current is the change of the copper resistance;
- temperature rise = dR / (0.00393 per K x R_copper).

`ident` is run before and after as a second opinion. The hold stays inside the firmware's grip limit; any fault
or an unexpected state ends the run with a release. Uses the board's own J-Link (never a COM port).
"""
import argparse
import csv
import math
import os
import re
import statistics
import subprocess
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
ALPHA_CU = 0.00393


def console(commands, listen=0.5, gap=None):
    cmd = [sys.executable, os.path.join(HERE, "rtt_console.py")]
    for c in commands:
        cmd += ["-c", c]
    cmd += ["-t", str(listen)]
    if gap is not None:
        cmd += ["--gap", str(gap)]
    out = subprocess.run(cmd, capture_output=True, text=True, errors="replace").stdout
    return [line.strip() for line in out.splitlines() if line.startswith(("ok", "err", "#"))]


def field(lines, key):
    for line in lines:
        m = re.search(r"\b%s=([^\s]+)" % re.escape(key), line)
        if m:
            return m.group(1)
    return None


def voltage(build, path):
    """Amplitude of the applied voltage vector and the bus voltage, medians over the black box."""
    subprocess.run([sys.executable, os.path.join(HERE, "trace_dump.py"), build, "-n", "1", "--csv", path],
                   capture_output=True, text=True)
    amps, buses = [], []
    with open(path) as handle:
        for row in csv.DictReader(handle):
            duty = [float(row["du"]), float(row["dv"]), float(row["dw"])]
            vbus = float(row["vbus"])
            mean = sum(duty) / 3.0
            v = [(d - mean) * vbus for d in duty]
            amps.append(math.sqrt(2.0 / 3.0 * sum(x * x for x in v)))
            buses.append(vbus)
    if len(amps) < 100:
        raise RuntimeError("black box returned %d samples" % len(amps))
    return statistics.median(amps), statistics.median(buses), statistics.pstdev(amps)


def ident():
    console(["ident"], listen=4.0)
    lines = console(["get motor_r", "get motor_l", "status"], listen=0.5)
    r = field(lines, "motor_r")
    return (float(r) if r else float("nan")), (field(lines, "msg") or "")


def healthy(expect_state):
    lines = console(["status", "faults"], listen=0.4)
    state = field(lines, "state")
    faults = field(lines, "faults")
    return (state == expect_state and faults in ("0x0", "0x00000000")), state, faults


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("build")
    ap.add_argument("--current", type=float, default=0.5, help="hold current, A")
    ap.add_argument("--minutes", type=float, default=9.0, help="time at that current (the grip limit is 10 min)")
    ap.add_argument("--every", type=float, default=45.0, help="seconds between readings")
    ap.add_argument("--copper", type=float, default=0.0, help="copper resistance to use, ohm (0 = the cold incremental value)")
    ap.add_argument("--out", default="thermal", help="prefix for the result files")
    args = ap.parse_args()
    if not 0.1 <= args.current <= 0.8 or args.minutes > 9.5:
        sys.exit("current 0.1 .. 0.8 A, at most 9.5 minutes")
    tmp = args.out + "_trace.csv"
    log = open(args.out + "_log.csv", "w")
    log.write("phase,t_s,current_a,v_amp,vbus,v_spread,r_apparent\n")

    def record(phase, t_s, current):
        v, vbus, spread = voltage(args.build, tmp)
        log.write("%s,%.1f,%.2f,%.4f,%.3f,%.4f,%.4f\n" % (phase, t_s, current, v, vbus, spread, v / current))
        log.flush()
        print("%-8s t=%6.1f s  I=%.2f A  V=%.4f V  (spread %.4f)  V/I=%.3f ohm  bus %.2f V" % (
            phase, t_s, current, v, spread, v / current, vbus), flush=True)
        return v

    ok, state, faults = healthy("OPEN")
    if not ok:
        sys.exit("board not ready: state=%s faults=%s (need OPEN, no faults)" % (state, faults))
    console(["telemetry off"])

    r_ident_cold = [ident()[0] for _ in range(2)]
    print("ident, cold: %.3f and %.3f ohm" % tuple(r_ident_cold), flush=True)

    console(["close", "hold"], listen=1.5, gap=0.25)
    ok, state, faults = healthy("HOLD")
    if not ok:
        console(["release"])
        sys.exit("could not enter HOLD: state=%s faults=%s" % (state, faults))
    try:
        cold = {}
        for amps in (0.3, 0.4, args.current):
            console(["set_current %.2f" % amps], listen=2.0)
            cold[amps] = record("cold", 0.0, amps)
        lo, hi = 0.3, args.current
        r_inc = (cold[hi] - cold[lo]) / (hi - lo) if hi > lo else float("nan")
        v_err = cold[hi] - r_inc * hi
        print("cold: incremental resistance %.3f ohm, fixed voltage error %.3f V (apparent %.3f ohm at %.2f A)" % (
            r_inc, v_err, cold[hi] / hi, hi), flush=True)

        start = time.time()
        v0 = cold[args.current]
        v_last = v0
        while time.time() - start < args.minutes * 60.0:
            time.sleep(max(0.0, args.every - 6.0))
            ok, state, faults = healthy("HOLD")
            if not ok:
                print("stopping: state=%s faults=%s" % (state, faults), flush=True)
                break
            v_last = record("hold", time.time() - start, args.current)
        t_hold = time.time() - start
        console(["set_current 0.30"], listen=2.0)
        v_hot_lo = record("hot", t_hold, 0.3)
    finally:
        console(["release"], listen=2.0)

    r_ident_hot, msg = ident()
    print("ident, %d s after the hold: %.3f ohm (%s)" % (time.time() - start - t_hold, r_ident_hot, msg), flush=True)
    cool = []
    for wait in (120.0, 180.0):
        time.sleep(wait)
        cool.append((time.time() - start - t_hold, ident()[0]))
        print("ident, %d s after the hold: %.3f ohm" % cool[-1], flush=True)

    d_r = (v_last - v0) / args.current
    d_r_lo = (v_hot_lo - cold[0.3]) / 0.3
    copper = args.copper if args.copper > 0.0 else r_inc
    print()
    print("held %.2f A for %.0f s" % (args.current, t_hold))
    print("resistance rise from the voltage at %.2f A: %+.3f ohm; at 0.30 A: %+.3f ohm" % (args.current, d_r, d_r_lo))
    print("resistance rise by ident (0.25 A): %+.3f ohm" % (r_ident_hot - statistics.mean(r_ident_cold)))
    if copper > 0.2:
        print("with %.2f ohm of copper: %+.1f K (voltage method), %+.1f K (ident)" % (
            copper, d_r / (ALPHA_CU * copper), (r_ident_hot - statistics.mean(r_ident_cold)) / (ALPHA_CU * copper)))
    log.close()


if __name__ == "__main__":
    main()
