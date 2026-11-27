#!/usr/bin/env python3
"""Read the learned friction map (g_app.motor.fmap) over SWD: the load angle the mechanism alone reads at each
position of the travel.

  python tools/fmap_dump.py build/ra6t3_finger                  summary of the map on the board
  python tools/fmap_dump.py build/ra6t3_finger --csv FILE       plus one line per learned bin

The map lives in RAM and is learned again after every enable: read it after a learning pass, while the board is
still enabled. Nothing is written to the board and it is not halted.

Where the map sits inside g_app comes from the debug information of the build (arm-none-eabi-gdb, offline), so the
build directory has to be the one whose image is running.
"""
import argparse
import os
import struct
import subprocess
import sys

from contact_dump import read_memory
from rtt_console import DEFAULT_DEVICE, DEFAULT_SERIAL
from trace_dump import toolchain_tools

EMPTY = -32768
# After base_mrad[]: origin_rad, dir, bin_rad, valid, learning, (2 pad), acc_bin, acc_sum, acc_n, learned, first, last
TAIL = struct.Struct("<3f2B2xif2H2i")


def locate(elf):
    """Address and size of g_app.motor.fmap, from the ELF's debug information."""
    for gdb in toolchain_tools(elf, "gdb"):
        try:
            out = subprocess.run([gdb, "-batch", "-ex", "print/x (unsigned)&g_app.motor.fmap",
                                  "-ex", "print sizeof(g_app.motor.fmap)", elf],
                                 capture_output=True, text=True, check=True).stdout
        except (OSError, subprocess.CalledProcessError):
            continue
        values = [line.split("=", 1)[1].strip() for line in out.splitlines() if line.startswith("$")]
        if len(values) == 2:
            return int(values[0], 16), int(values[1])
    sys.exit("arm-none-eabi-gdb not found, or %s has no g_app.motor.fmap: give --address and --bins" % elf)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("build", help="build directory (for adaptivegrip.elf) of the firmware that is running")
    ap.add_argument("--csv", help="file for one line per learned bin: bin, position (motor rad), level (rad)")
    ap.add_argument("--address", type=lambda s: int(s, 0), help="address of the map, if gdb is not available")
    ap.add_argument("--bins", type=int, default=640, help="bins in the map, with --address")
    ap.add_argument("--serial", default=DEFAULT_SERIAL)
    ap.add_argument("--device", default=DEFAULT_DEVICE)
    ap.add_argument("--jlink")
    args = ap.parse_args()

    if args.address is not None:
        address, bins = args.address, args.bins
    else:
        address, size = locate(os.path.join(args.build, "adaptivegrip.elf"))
        bins = (size - TAIL.size) // 2
    blob = read_memory(args, address, 2 * bins + TAIL.size)
    base = struct.unpack("<%dh" % bins, blob[:2 * bins])
    origin, direction, bin_rad, valid, learning, _, _, _, learned, first, last = TAIL.unpack(blob[2 * bins:])

    print("map at 0x%08X: valid=%d learning=%d bins=%d of %d, bin %.4f rad, direction %+.0f"
          % (address, valid, learning, learned, bins, bin_rad, direction))
    if not valid:
        sys.exit("no valid map on the board: run a learning pass first (first close after an enable) and leave "
                 "the board enabled")
    rows = [(k, (k + 0.5) * bin_rad, 0.001 * base[k]) for k in range(first, last + 1) if base[k] != EMPTY]
    levels = [level for _, _, level in rows]
    print("learned from %.2f to %.2f rad of travel: level %.3f / %.3f / %.3f rad (lowest / mean / highest)"
          % (first * bin_rad, (last + 1) * bin_rad, min(levels), sum(levels) / len(levels), max(levels)))
    if args.csv:
        with open(args.csv, "w", newline="\n") as handle:
            handle.write("# friction map read from the board; position = middle of the bin, motor rad from the "
                         "open stop, in the closing direction\n")
            handle.write("bin,pos_rad,level_rad\n")
            for k, pos, level in rows:
                handle.write("%d,%.4f,%.3f\n" % (k, pos, level))
        print("wrote %d bins to %s" % (len(rows), args.csv))


if __name__ == "__main__":
    main()
