#!/usr/bin/env python3
"""Read the firmware's contact traces (g_contact_trace) over SWD: fast-loop signals and encoder around each contact.

  python tools/contact_dump.py build/ra6t3_sfmini              summary of every stored contact
  python tools/contact_dump.py build/ra6t3_sfmini --rows       plus the samples around each latch
  python tools/contact_dump.py build/ra6t3_sfmini --csv build/ct   writes build/ct_1.csv, build/ct_2.csv, ...

Each trace holds about 100 ms at 2.5 kHz ending 10 ms after the contact latch: what the estimator believed
(load angle, back-EMF ratio, debounce counter, hit flags), where the applied field was, and the raw count of the
reference encoder, i.e. what the rotor really did. `ctrace clear` on the console frees the four slots.
"""
import argparse
import math
import os
import struct
import subprocess
import sys
import tempfile

from rtt_console import DEFAULT_DEVICE, DEFAULT_SERIAL, find_jlink
from trace_dump import symbols

MAGIC = 0x43545232                       # "CTR2"
MAGIC_V1 = 0x43545231
HEADER = struct.Struct("<5I")            # magic, used, sample_period_us, slots, length
# t_latch_us, next, count, latch_index, direction, done, result, object_class, reserved,
# travel_rad, delta0_rad, delta1_rad, raw_rad_per_a, object_rad_per_a
SLOT_HEADER = struct.Struct("<I3HbBBBH5f")
R_REPORTED, R_RISE_VALID = 1, 2
CLASS_NAMES = ["unknown", "soft", "medium", "rigid"]
SAMPLE = struct.Struct("<hhHhHBB")       # delta_mrad, ratio_milli, enc_raw, field_mrad, reflex, flags, spare
F_DELTA, F_RATIO, F_LOAD, F_STALL, F_LATCHED, F_RISE = 1, 2, 4, 8, 16, 32


def read_memory(args, address, length):
    out_path = tempfile.NamedTemporaryFile(suffix=".bin", delete=False).name
    with tempfile.NamedTemporaryFile("w", suffix=".jlink", delete=False) as script:
        script.write('connect\nsavebin "%s" 0x%X 0x%X\nqc\n' % (out_path.replace("\\", "/"), address, length))
        script_path = script.name
    try:
        subprocess.run([find_jlink(args.jlink), "-USB", args.serial, "-device", args.device, "-if", "SWD",
                        "-speed", "4000", "-autoconnect", "1", "-ExitOnError", "1", "-NoGui", "1",
                        "-CommandFile", script_path], capture_output=True, text=True)
        with open(out_path, "rb") as handle:
            data = handle.read()
    finally:
        for path in (script_path, out_path):
            try:
                os.remove(path)
            except OSError:
                pass
    if len(data) != length:
        sys.exit("read %d of %d bytes from the target" % (len(data), length))
    return data


def s16(value):
    value &= 0xFFFF
    return value - 0x10000 if value & 0x8000 else value


def decode_slot(blob, length, period_s, cpr, pole_pairs):
    (t_latch_us, nxt, count, latch_index, direction, done, result, object_class, _reserved,
     travel, delta0, delta1, raw_c, object_c) = SLOT_HEADER.unpack_from(blob, 0)
    reading = None
    if result & R_REPORTED:
        reading = {"rise_valid": bool(result & R_RISE_VALID), "travel_rad": travel, "d0": delta0, "d1": delta1,
                   "raw_rad_per_a": raw_c, "object_rad_per_a": object_c,
                   "class": CLASS_NAMES[object_class] if object_class < len(CLASS_NAMES) else str(object_class)}
    raw = [SAMPLE.unpack_from(blob, SLOT_HEADER.size + k * SAMPLE.size) for k in range(length)]
    order = [(nxt + k) % length for k in range(length)] if count >= length else list(range(count))
    samples = [raw[k] for k in order]
    latch_pos = order.index(latch_index) if latch_index in order else len(order)
    rows = []
    enc_acc = 0.0
    field_acc = 0.0
    for k, (delta, ratio, enc, field, reflex, flags, _) in enumerate(samples):
        if k > 0:
            enc_acc += s16(enc - samples[k - 1][2]) * (2.0 * math.pi / cpr)
            field_acc += s16(field - samples[k - 1][3]) / 1000.0
        rows.append({
            "t_ms": (k - latch_pos) * period_s * 1000.0,
            "delta": direction * delta / 1000.0,        # positive = rotor lagging in the direction of travel
            "ratio": ratio / 1000.0,
            "enc_rad": enc_acc,                          # encoder's own sign
            "field_rad": direction * field_acc,          # positive = forward
            "reflex": reflex,
            "flags": flags,
        })
    # encoder speed, forward-positive: its sign is whatever agrees with the field over the first third
    third = max(4, len(rows) // 3)
    enc_dir = 1.0
    if len(rows) > third and rows[third]["field_rad"] != 0.0:
        enc_dir = 1.0 if (rows[third]["enc_rad"] * rows[third]["field_rad"]) >= 0.0 else -1.0
    for k, row in enumerate(rows):
        row["rotor_rad"] = enc_dir * row["enc_rad"]
        lo = max(0, k - 2)
        hi = min(len(rows) - 1, k + 2)
        span = (hi - lo) * period_s
        row["speed"] = enc_dir * (rows[hi]["enc_rad"] - rows[lo]["enc_rad"]) / span if span > 0 else 0.0
        fspan = rows[hi]["field_rad"] - rows[lo]["field_rad"]
        row["field_speed"] = fspan / span if span > 0 else 0.0
        # true load angle relative to the start of the window (electrical)
        row["true_delta_rel"] = pole_pairs * ((row["field_rad"] - rows[0]["field_rad"]) - (row["rotor_rad"] - rows[0]["rotor_rad"]))
    return {"t_latch_us": t_latch_us, "direction": direction, "done": done, "count": count, "latch_pos": latch_pos,
            "rows": rows, "reading": reading}


def first_time(rows, predicate, start=0):
    for row in rows[start:]:
        if predicate(row):
            return row["t_ms"]
    return None


def summarise(index, slot, start_rad):
    rows = slot["rows"]
    lp = slot["latch_pos"]
    if not rows or lp == 0:
        print("contact %d: empty" % index)
        return
    early = rows[:max(8, lp // 4)]
    cruise = sum(r["speed"] for r in early) / len(early)
    base_delta = sum(r["delta"] for r in early if r["flags"] & F_DELTA) / max(1, sum(1 for r in early if r["flags"] & F_DELTA))
    base_true = sum(r["true_delta_rel"] for r in early) / len(early)
    path = "load angle" if any(r["flags"] & F_LOAD for r in rows[max(0, lp - 6):lp + 1]) else "stall"
    t90 = first_time(rows, lambda r: r["speed"] < 0.9 * cruise, len(early))
    t50 = first_time(rows, lambda r: r["speed"] < 0.5 * cruise, len(early))
    t10 = first_time(rows, lambda r: r["speed"] < 0.1 * cruise, len(early))
    t_est = first_time(rows, lambda r: (r["flags"] & F_DELTA) and r["delta"] >= start_rad, len(early))
    t_true = first_time(rows, lambda r: (r["true_delta_rel"] - base_true) >= start_rad - base_delta, len(early))
    at = rows[min(lp, len(rows) - 1)]
    before = rows[lp - 1]

    def fmt(t):
        return "%+6.1f ms" % t if t is not None else "   never"

    print("contact %d: direction %+d, latched by %s path, %d samples, window %.0f ms before / %.0f ms after the latch" % (
        index, slot["direction"], path, slot["count"], -rows[0]["t_ms"], rows[-1]["t_ms"]))
    print("   rotor (encoder): cruise %.1f rad/s; below 90%% at %s, 50%% at %s, 10%% at %s (relative to the latch)" % (
        cruise, fmt(t90), fmt(t50), fmt(t10)))
    if t90 is not None and t10 is not None:
        print("   rotor stopped in %.1f ms (90%% -> 10%% of cruise)" % (t10 - t90))
    print("   estimate: free-running %+.2f rad; reached %.2f rad at %s; %+.2f rad just before the latch; back-EMF ratio %.2f there" % (
        base_delta, start_rad, fmt(t_est), before["delta"], before["ratio"]))
    print("   truth from the encoder: load angle grew by %+.2f rad (electrical) up to the latch; passed the same threshold at %s" % (
        before["true_delta_rel"] - base_true, fmt(t_true)))
    reading = slot["reading"]
    if reading is None:
        print("   firmware reading: none (not a grip contact, e.g. the homing stop)")
    elif not reading["rise_valid"]:
        print("   firmware reading: no load rise measured, class %s" % reading["class"])
    else:
        print("   firmware reading: field travel %.4f rad while the load angle rose %.2f -> %.2f rad; "
              "object compliance %.2f rad/A (raw %.2f); class %s" % (
                  reading["travel_rad"], reading["d0"], reading["d1"], reading["object_rad_per_a"],
                  reading["raw_rad_per_a"], reading["class"]))
    if t90 is not None:
        r90 = next(r for r in rows if r["t_ms"] == t90)
        print("   from the rotor starting to slow to the latch: field moved %.3f rad, rotor moved %.3f rad (at the motor)" % (
            at["field_rad"] - r90["field_rad"], at["rotor_rad"] - r90["rotor_rad"]))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("build", help="build directory (for adaptivegrip.elf) of the firmware that is running")
    ap.add_argument("--rows", action="store_true", help="print the samples from 40 ms before to 10 ms after each latch")
    ap.add_argument("--csv", help="prefix for one CSV file per contact")
    ap.add_argument("--cpr", type=float, default=4096.0, help="encoder counts per revolution")
    ap.add_argument("--pole-pairs", type=float, default=7.0)
    ap.add_argument("--start", type=float, default=0.4, help="load-angle threshold used in the summary, rad")
    ap.add_argument("--serial", default=DEFAULT_SERIAL)
    ap.add_argument("--device", default=DEFAULT_DEVICE)
    ap.add_argument("--jlink")
    args = ap.parse_args()

    address = symbols(os.path.join(args.build, "adaptivegrip.elf"), ["g_contact_trace"])["g_contact_trace"]
    magic, used, period_us, slots, length = HEADER.unpack(read_memory(args, address, HEADER.size))
    if magic == MAGIC_V1:
        sys.exit("the firmware on the board has the older trace layout (CTR1): flash this build first, or use the "
                 "contact_dump.py of that commit")
    if magic != MAGIC:
        sys.exit("no contact trace at 0x%08X (magic 0x%08X): wrong build directory or firmware without it" % (address, magic))
    print("%d of %d contact traces stored, %d samples each at %.1f ms" % (used, slots, length, period_us / 1000.0))
    slot_size = SLOT_HEADER.size + length * SAMPLE.size
    readings = []
    for k in range(min(used, slots)):
        blob = read_memory(args, address + HEADER.size + k * slot_size, slot_size)
        slot = decode_slot(blob, length, period_us * 1e-6, args.cpr, args.pole_pairs)
        summarise(k + 1, slot, args.start)
        readings.append((k + 1, slot))
        if args.rows:
            print("      t_ms   rotor rad/s  field rad/s  est_delta  true_delta(rel)  ratio  reflex  flags")
            for row in slot["rows"]:
                if -40.0 <= row["t_ms"] <= 10.0 and (int(round(row["t_ms"] / (period_us / 1000.0))) % 4 == 0 or abs(row["t_ms"]) < 3.0):
                    f = row["flags"]
                    names = "".join(c if f & bit else "." for c, bit in (("d", F_DELTA), ("r", F_RATIO), ("L", F_LOAD), ("S", F_STALL), ("R", F_RISE), ("*", F_LATCHED)))
                    print("    %+6.1f   %8.2f    %8.2f     %+6.3f      %+6.3f       %5.2f  %5d   %s" % (
                        row["t_ms"], row["speed"], row["field_speed"], row["delta"], row["true_delta_rel"], row["ratio"], row["reflex"], names))
        if args.csv:
            path = "%s_%d.csv" % (args.csv, k + 1)
            with open(path, "w") as handle:
                handle.write("t_ms,rotor_speed,field_speed,est_delta,true_delta_rel,ratio,reflex,flags,rotor_rad,field_rad\n")
                for row in slot["rows"]:
                    handle.write("%.2f,%.3f,%.3f,%.4f,%.4f,%.3f,%d,%d,%.5f,%.5f\n" % (
                        row["t_ms"], row["speed"], row["field_speed"], row["delta"], row["true_delta_rel"], row["ratio"],
                        row["reflex"], row["flags"], row["rotor_rad"], row["field_rad"]))
            print("   written " + path)
    if args.csv and readings:
        path = "%s_readings.csv" % args.csv
        with open(path, "w") as handle:
            handle.write("contact,t_latch_us,direction,reported,rise_valid,travel_rad,d0,d1,raw_rad_per_a,object_rad_per_a,class\n")
            for index, slot in readings:
                r = slot["reading"]
                if r is None:
                    handle.write("%d,%d,%d,0,0,,,,,,\n" % (index, slot["t_latch_us"], slot["direction"]))
                else:
                    handle.write("%d,%d,%d,1,%d,%.4f,%.3f,%.3f,%.3f,%.3f,%s\n" % (
                        index, slot["t_latch_us"], slot["direction"], 1 if r["rise_valid"] else 0, r["travel_rad"],
                        r["d0"], r["d1"], r["raw_rad_per_a"], r["object_rad_per_a"], r["class"]))
        print("written " + path)


if __name__ == "__main__":
    main()
