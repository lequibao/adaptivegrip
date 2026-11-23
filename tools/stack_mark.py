#!/usr/bin/env python3
"""Read the high-water mark of the firmware's main stack over SWD.

  python tools/stack_mark.py build/ra6t3_sfmini

The firmware paints the unused stack with 0xA5A5A5A5 at start-up (Stack_Paint in hal_ra6t3.c). The first word
above __StackLimit that no longer holds the pattern is the deepest the stack has been since reset, interrupts
included (they run on the same stack). Run it after exercising whatever is to be measured; the target keeps
running.
"""
import argparse
import os
import struct
import sys

from rtt_console import DEFAULT_DEVICE, DEFAULT_SERIAL
from trace_dump import read_memory, symbols

FILL = 0xA5A5A5A5


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("build", help="build directory (for adaptivegrip.elf) of the firmware that is running")
    ap.add_argument("--serial", default=DEFAULT_SERIAL)
    ap.add_argument("--device", default=DEFAULT_DEVICE)
    ap.add_argument("--jlink")
    args = ap.parse_args()

    sym = symbols(os.path.join(args.build, "adaptivegrip.elf"), ["__StackLimit", "__StackTop"])
    limit, top = sym["__StackLimit"], sym["__StackTop"]
    size = top - limit
    if size <= 0 or size > 0x10000:
        sys.exit("implausible stack: 0x%08X .. 0x%08X" % (limit, top))
    words = struct.unpack("<%dI" % (size // 4), read_memory(args, limit, size - size % 4))
    untouched = 0
    for word in words:
        if word != FILL:
            break
        untouched += 1
    used = size - 4 * untouched
    print("main stack 0x%08X .. 0x%08X, %d bytes" % (limit, top, size))
    if untouched == 0:
        print("no fill pattern left at the bottom: the stack has overflowed, or this firmware does not paint it")
        sys.exit(1)
    print("deepest use since reset: %d bytes (%.0f %%), %d bytes never touched" % (used, 100.0 * used / size, 4 * untouched))


if __name__ == "__main__":
    main()
