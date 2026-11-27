#!/usr/bin/env python3
"""Read the firmware's current-loop black box (g_trace in hal_ra6t3.c) over SWD and print it.

  python tools/trace_dump.py build/ra6t3_sfmini            last 40 samples
  python tools/trace_dump.py build/ra6t3_sfmini -n 256 --csv trace.csv

The buffer holds the last 256 samples (12.8 ms at 20 kHz) taken while the outputs were enabled and freezes when
the stage is switched off, so after a fault it shows the run-up to the trip. To catch a sense glitch instead:

  python tools/trace_dump.py build/ra6t3_sfmini --glitch-trigger on     freeze 96 samples after the next glitch
  python tools/trace_dump.py build/ra6t3_sfmini --around-glitch         look at it
  python tools/trace_dump.py build/ra6t3_sfmini --glitch-trigger off    back to normal (also after a reset)

A buffer frozen by the trigger starts running again at the next enable. Columns: ADC volts per phase, the
same as amps relative to --zero volts at --gain V/A, and the commanded duty per phase.
"""
import argparse
import os
import struct
import subprocess
import sys
import tempfile

from rtt_console import DEFAULT_DEVICE, DEFAULT_SERIAL, find_jlink

TRACE_LEN = 256
SAMPLE_BYTES = 16


def toolchain_tools(elf, name):
    """Where arm-none-eabi-<name> may be: the toolchain the build next to @p elf was configured with (its
    CMakeCache.txt), then the ARM_TOOLCHAIN_DIR environment variable, then the PATH."""
    found = []
    cache = os.path.join(os.path.dirname(os.path.abspath(elf)), "CMakeCache.txt")
    try:
        with open(cache, encoding="utf-8", errors="replace") as handle:
            for line in handle:
                if line.startswith("ARM_TOOLCHAIN_DIR:"):
                    found.append(line.split("=", 1)[1].strip())
    except OSError:
        pass
    if os.environ.get("ARM_TOOLCHAIN_DIR"):
        found.append(os.environ["ARM_TOOLCHAIN_DIR"])
    tool = "arm-none-eabi-" + name
    return [os.path.join(folder, tool) for folder in found if folder] + [tool]


def symbols(elf, names):
    for nm in toolchain_tools(elf, "nm"):
        try:
            out = subprocess.run([nm, elf], capture_output=True, text=True, check=True).stdout
        except (OSError, subprocess.CalledProcessError):
            continue
        found = {}
        for line in out.splitlines():
            parts = line.split()
            if len(parts) == 3 and parts[2] in names:
                found[parts[2]] = int(parts[0], 16)
        missing = [n for n in names if n not in found]
        if missing:
            sys.exit("symbols not in %s: %s" % (elf, ", ".join(missing)))
        return found
    sys.exit("arm-none-eabi-nm not found")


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


def write_byte(args, address, value):
    with tempfile.NamedTemporaryFile("w", suffix=".jlink", delete=False) as script:
        script.write("connect\nw1 0x%X 0x%02X\nqc\n" % (address, value))
        script_path = script.name
    try:
        done = subprocess.run([find_jlink(args.jlink), "-USB", args.serial, "-device", args.device, "-if", "SWD",
                               "-speed", "4000", "-autoconnect", "1", "-ExitOnError", "1", "-NoGui", "1",
                               "-CommandFile", script_path], capture_output=True, text=True)
        if done.returncode != 0:
            sys.exit("J-Link could not write to the target:\n" + done.stdout[-400:])
    finally:
        try:
            os.remove(script_path)
        except OSError:
            pass


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("build", help="build directory (for adaptivegrip.elf) of the firmware that is running")
    ap.add_argument("-n", type=int, default=40, help="samples to print, newest last (default 40)")
    ap.add_argument("--zero", type=float, default=1.658, help="ADC volts at zero current")
    ap.add_argument("--gain", type=float, default=0.15, help="volts per amp at the ADC pin")
    ap.add_argument("--period", type=int, default=2500, help="PWM period in timer counts")
    ap.add_argument("--csv", help="also write every sample to this file")
    ap.add_argument("--around-glitch", action="store_true", help="print from 12 samples before the first glitch sample")
    ap.add_argument("--glitch-trigger", choices=["on", "off"],
                    help="set whether the buffer freezes after the next glitch sample, then exit")
    ap.add_argument("--serial", default=DEFAULT_SERIAL)
    ap.add_argument("--device", default=DEFAULT_DEVICE)
    ap.add_argument("--jlink")
    args = ap.parse_args()

    elf = os.path.join(args.build, "adaptivegrip.elf")
    if args.glitch_trigger:
        address = symbols(elf, ["g_trace_glitch_trigger"])["g_trace_glitch_trigger"]
        write_byte(args, address, 1 if args.glitch_trigger == "on" else 0)
        print("glitch trigger %s" % args.glitch_trigger)
        return
    sym = symbols(elf, ["g_trace", "g_trace_count", "g_trace_glitches"])
    count = struct.unpack("<I", read_memory(args, sym["g_trace_count"], 4))[0]
    blob = read_memory(args, sym["g_trace"], TRACE_LEN * SAMPLE_BYTES)
    count2 = struct.unpack("<I", read_memory(args, sym["g_trace_count"], 4))[0]
    if count2 != count:
        print("note: the trace is still running (outputs enabled); samples may be torn", file=sys.stderr)

    valid = min(count, TRACE_LEN)
    rows = []
    for k in range(valid):
        index = (count - valid + k) % TRACE_LEN
        raw = struct.unpack_from("<8H", blob, index * SAMPLE_BYTES)
        volts = [r * 3.3 / 4095.0 for r in raw[:3]]
        amps = [(v - args.zero) / args.gain for v in volts]
        duty = [h / float(args.period) for h in raw[3:6]]
        rows.append((count - valid + k, volts, amps, duty, raw[6], raw[7]))

    glitches = struct.unpack("<I", read_memory(args, sym["g_trace_glitches"], 4))[0]
    print("%d samples recorded since reset, %d in the buffer, %d glitch samples counted" % (count, valid, glitches))
    print("%8s  %-17s  %-23s  %-17s  %5s  %s" % ("sample", "volts U V W", "amps U V W", "duty U V W", "bus V", "EN PWM(UVW) dir"))
    shown = rows[-args.n:] if not args.around_glitch else []
    if args.around_glitch:
        hits = [k for k, row in enumerate(rows) if min(row[1]) < args.zero - 0.12]
        if hits:
            shown = rows[max(0, hits[0] - 12):hits[0] + args.n]
        else:
            print("(no glitch sample in the buffer)")
            shown = rows[-args.n:]
    for number, volts, amps, duty, gtcnt, pins in shown:
        mark = "  <--" if min(volts) < args.zero - 0.12 else ""
        print("%8d  %.3f %.3f %.3f  %+6.2f %+6.2f %+6.2f  %.3f %.3f %.3f  %5.2f  %d  %d%d%d  %s%s" %
              (number, volts[0], volts[1], volts[2], amps[0], amps[1], amps[2], duty[0], duty[1], duty[2], gtcnt * 3.3 / 4095.0 * 11.0,
               pins & 1, (pins >> 1) & 1, (pins >> 2) & 1, (pins >> 3) & 1, "up" if pins & 16 else "down", mark))
    if args.csv:
        with open(args.csv, "w") as handle:
            handle.write("sample,vu,vv,vw,iu,iv,iw,du,dv,dw,vbus,pins\n")
            for number, volts, amps, duty, vbus_raw, pins in rows:
                handle.write("%d,%s,%.3f,%d\n" % (number, ",".join("%.4f" % x for x in volts + amps + duty),
                                                 vbus_raw * 3.3 / 4095.0 * 11.0, pins))


if __name__ == "__main__":
    main()
