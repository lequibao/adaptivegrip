#!/usr/bin/env python3
"""
fetch_fsp.py - download the Renesas FSP packs and assemble the `ra/` source tree the RA6T3 port compiles against.

The packs are the same artefacts the RA Smart Configurator installs; this script only unzips them and copies the
subset of files a RASC-generated project would contain for the modules this project uses. Nothing is executed.

Usage:
    python tools/fetch_fsp.py                 # FSP v6.6.0 into .tools/fsp and firmware/port/ra6t3/ra
    python tools/fetch_fsp.py --version 6.6.0 --tools .tools/fsp --ra firmware/port/ra6t3/ra

Requires Python 3.9+. Uses only the standard library (urllib, zipfile).
"""
import argparse
import fnmatch
import glob
import os
import shutil
import sys
import urllib.request
import zipfile

MODULES = ["r_gpt", "r_gpt_three_phase", "r_adc", "r_poeg", "r_sci_uart", "r_agt", "r_elc", "r_dac", "r_ioport", "r_icu"]
API_HEADERS = [
    "bsp_api.h", "fsp_common_api.h", "fsp_features.h", "fsp_version.h",
    "r_timer_api.h", "r_three_phase_api.h", "r_adc_api.h", "r_poeg_api.h", "r_uart_api.h", "r_transfer_api.h",
    "r_elc_api.h", "r_dac_api.h", "r_ioport_api.h", "r_external_irq_api.h",
]


def download(url, dest):
    if os.path.exists(dest):
        print(f"exists: {dest}")
        return
    print(f"downloading {url}")
    with urllib.request.urlopen(url) as r, open(dest, "wb") as f:  # noqa: S310 - fixed GitHub release URL
        shutil.copyfileobj(r, f)


def unzip(path, dest):
    os.makedirs(dest, exist_ok=True)
    with zipfile.ZipFile(path) as z:
        z.extractall(dest)


def copy_tree(src, dst, patterns=None):
    for root, _dirs, files in os.walk(src):
        rel = os.path.relpath(root, src)
        for name in files:
            if patterns and not any(fnmatch.fnmatch(name, p) for p in patterns):
                continue
            out_dir = os.path.join(dst, rel) if rel != "." else dst
            os.makedirs(out_dir, exist_ok=True)
            shutil.copy2(os.path.join(root, name), os.path.join(out_dir, name))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--version", default="5.4.0", help="FSP version; 5.4.0 matches the static linker script in script/")
    ap.add_argument("--tools", default=".tools/fsp")
    ap.add_argument("--ra", default="firmware/port/ra6t3/ra")
    ap.add_argument("--mcu", default="ra6t3")
    ap.add_argument("--board", default="ra6t3_fpb")
    args = ap.parse_args()

    v = args.version
    os.makedirs(args.tools, exist_ok=True)
    zip_path = os.path.join(args.tools, f"FSP_Packs_v{v}.zip")
    download(f"https://github.com/renesas/fsp/releases/download/v{v}/FSP_Packs_v{v}.zip", zip_path)
    extracted = os.path.join(args.tools, f"packs_zip_v{v}")
    if not os.path.isdir(os.path.join(extracted, "internal")):
        unzip(zip_path, extracted)
    packs_dir = os.path.join(extracted, "internal", "projectgen", "ra", "packs")

    wanted = [f"Renesas.RA.{v}", f"Renesas.RA_mcu_{args.mcu}.{v}", f"Renesas.RA_board_{args.board}.{v}"]
    cmsis = [p for p in os.listdir(packs_dir) if p.startswith("Arm.CMSIS6.")]
    wanted += [c[:-5] for c in cmsis]
    unpacked = os.path.join(args.tools, "unpacked")
    for name in wanted:
        dest = os.path.join(unpacked, name)
        if not os.path.isdir(dest):
            print(f"unpacking {name}")
            unzip(os.path.join(packs_dir, name + ".pack"), dest)

    main_pack = os.path.join(unpacked, f"Renesas.RA.{v}")
    mcu_pack = os.path.join(unpacked, f"Renesas.RA_mcu_{args.mcu}.{v}")
    board_pack = os.path.join(unpacked, f"Renesas.RA_board_{args.board}.{v}")
    cmsis_pack = os.path.join(unpacked, wanted[-1])

    ra = args.ra
    if os.path.isdir(ra):
        shutil.rmtree(ra)
    # BSP (MCU pack): startup, system, bsp/mcu/all, bsp/mcu/<mcu>, device header
    copy_tree(os.path.join(mcu_pack, "ra", "fsp", "src", "bsp"), os.path.join(ra, "fsp", "src", "bsp"))
    copy_tree(os.path.join(mcu_pack, "ra", "fsp", "inc"), os.path.join(ra, "fsp", "inc"))
    # generic device wrapper headers (renesas.h, system.h) live in the main pack
    copy_tree(os.path.join(main_pack, "ra", "fsp", "src", "bsp"), os.path.join(ra, "fsp", "src", "bsp"))
    # board support
    copy_tree(os.path.join(board_pack, "ra", "board"), os.path.join(ra, "board"))
    # drivers
    for m in MODULES:
        copy_tree(os.path.join(main_pack, "ra", "fsp", "src", m), os.path.join(ra, "fsp", "src", m))
        inst = os.path.join(main_pack, "ra", "fsp", "inc", "instances", m + ".h")
        if os.path.exists(inst):
            os.makedirs(os.path.join(ra, "fsp", "inc", "instances"), exist_ok=True)
            shutil.copy2(inst, os.path.join(ra, "fsp", "inc", "instances", m + ".h"))
    for h in API_HEADERS:
        src = os.path.join(main_pack, "ra", "fsp", "inc", "api", h)
        if os.path.exists(src):
            os.makedirs(os.path.join(ra, "fsp", "inc", "api"), exist_ok=True)
            shutil.copy2(src, os.path.join(ra, "fsp", "inc", "api", h))
    for h in ["fsp_common_api.h", "fsp_version.h", "fsp_features.h"]:
        src = os.path.join(main_pack, "ra", "fsp", "inc", h)
        if os.path.exists(src):
            shutil.copy2(src, os.path.join(ra, "fsp", "inc", h))
    # CMSIS core headers
    copy_tree(os.path.join(cmsis_pack, "ra", "arm", "CMSIS_6", "CMSIS", "Core", "Include"),
              os.path.join(ra, "arm", "CMSIS_6", "CMSIS", "Core", "Include"))
    # The linker scripts (script/fsp.ld, memory_regions.ld) are committed with the project: FSP 6.x packs only
    # ship a two-line fsp.ld that includes a RASC-generated fsp_gen.ld, so the full FSP 5.4 static script is used.
    print(f"assembled {ra}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
