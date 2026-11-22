#!/usr/bin/env python3
"""Program an AdaptiveGrip build into the FPB-RA6T3 through its on-board J-Link and start it.

  python tools/flash.py build/ra6t3_sfmini        (build directory, or a .hex file)

The probe is always selected by serial number so another J-Link on the same PC is never touched.
"""
import argparse
import os
import subprocess
import sys
import tempfile

from rtt_console import DEFAULT_DEVICE, DEFAULT_SERIAL, find_jlink


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("image", help="build directory containing adaptivegrip.hex, or the .hex itself")
    ap.add_argument("--serial", default=DEFAULT_SERIAL, help="J-Link serial number (default %(default)s)")
    ap.add_argument("--device", default=DEFAULT_DEVICE)
    ap.add_argument("--jlink", help="path to JLink.exe")
    args = ap.parse_args()

    image = args.image
    if os.path.isdir(image):
        image = os.path.join(image, "adaptivegrip.hex")
    image = os.path.abspath(image)
    if not os.path.isfile(image):
        sys.exit("no such image: " + image)
    if not image.lower().endswith(".hex"):
        sys.exit("flash the .hex only: a raw binary would span code flash and the option-setting memory")

    with tempfile.NamedTemporaryFile("w", suffix=".jlink", delete=False) as script:
        script.write('r\nh\nloadfile "%s"\nr\ng\nqc\n' % image.replace("\\", "/"))
        script_path = script.name
    try:
        result = subprocess.run(
            [find_jlink(args.jlink), "-USB", args.serial, "-device", args.device, "-if", "SWD", "-speed", "4000",
             "-autoconnect", "1", "-ExitOnError", "1", "-NoGui", "1", "-CommandFile", script_path],
            capture_output=True, text=True)
    finally:
        os.remove(script_path)

    wanted = ("Flash download", "O.K.", "rror", "Cannot", "Could not", "Skipped")
    for line in result.stdout.splitlines():
        if any(key in line for key in wanted):
            print(line.strip())
    ok = (result.returncode == 0) and ("O.K." in result.stdout)
    print(("flashed " if ok else "FAILED ") + image)
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
