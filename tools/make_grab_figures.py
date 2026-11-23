#!/usr/bin/env python3
"""Build the results page for a set of labelled contact traces.

Reads the CSV files written by `tools/contact_dump.py --csv` and writes one self-contained HTML page with the
charts (no libraries, works from the file system and as a published page):

    python tools/make_grab_figures.py docs/data/2026-11-22-hand-grabs docs/figures/hand-grabs.html

What is derived here and not in the CSV:
- Speeds are the slope of the recorded positions over +-2 ms (the encoder gives 3.8 rad/s per count per sample,
  too coarse to plot sample by sample).
- The encoder load angle has no absolute zero (it is relative to the start of the window), so it is shifted to
  match the estimate's average over the first 10 ms of each window.
- The estimate is dropped after the latch: the firmware freezes it there.
"""
import csv
import json
import os
import sys

# What the firmware reported for each contact (the '#' event lines), from the README beside the traces.
GRABS = [
    {"file": "1-firm.csv", "n": 1, "kind": "firm", "travel": 0.0165, "compliance": 0.0,  "rise_ms": 10,  "cls": "rigid"},
    {"file": "2-firm.csv", "n": 2, "kind": "firm", "travel": 0.3038, "compliance": 1.83, "rise_ms": 23,  "cls": "rigid"},
    {"file": "3-soft.csv", "n": 3, "kind": "soft", "travel": 7.2714, "compliance": 61.0, "rise_ms": 364, "cls": "soft"},
    {"file": "4-soft.csv", "n": 4, "kind": "soft", "travel": 3.2424, "compliance": 23.5, "rise_ms": 162, "cls": "soft"},
]
HALF = 5          # samples each side for the speed slope (0.4 ms each)
ALIGN = 25        # samples (10 ms) used to align the encoder load angle to the estimate
F_LATCHED = 0x10


def load(path):
    rows = list(csv.DictReader(open(path, encoding="utf-8")))
    n = len(rows)
    t = [float(r["t_ms"]) for r in rows]
    est = [float(r["est_delta"]) for r in rows]
    true = [float(r["true_delta_rel"]) for r in rows]
    rotor = [float(r["rotor_rad"]) for r in rows]
    field = [float(r["field_rad"]) for r in rows]
    latched = [(int(r["flags"]) & F_LATCHED) != 0 for r in rows]

    shift = sum(est[:ALIGN]) / ALIGN - sum(true[:ALIGN]) / ALIGN
    enc = [round(v + shift, 3) for v in true]
    # Keep the sample at the latch itself, drop the frozen ones after it.
    est_out = [round(v, 3) if (not latched[i] or t[i] <= 0.0) else None for i, v in enumerate(est)]

    def slope(pos, i):
        a, b = max(0, i - HALF), min(n - 1, i + HALF)
        return round((pos[b] - pos[a]) / ((t[b] - t[a]) / 1000.0), 2)

    return {
        "t": [round(v, 1) for v in t],
        "est": est_out,
        "enc": enc,
        "rotor": [slope(rotor, i) for i in range(n)],
        "field": [slope(field, i) for i in range(n)],
    }


def main():
    if len(sys.argv) != 3:
        sys.exit(__doc__)
    src, out = sys.argv[1], sys.argv[2]
    grabs = []
    for g in GRABS:
        d = load(os.path.join(src, g["file"]))
        for key, lo, hi in (("est", -0.5, 1.75), ("enc", -0.5, 1.75), ("rotor", 0.0, 32.0), ("field", 0.0, 32.0)):
            vals = [v for v in d[key] if v is not None]
            assert lo <= min(vals) and max(vals) <= hi, (g["file"], key, min(vals), max(vals))
        entry = dict(g)
        del entry["file"]
        entry.update(d)
        grabs.append(entry)
    t = grabs[0]["t"]
    for g in grabs:
        assert g["t"] == t
        del g["t"]
    data = json.dumps({"t": t, "grabs": grabs}, separators=(",", ":"))
    here = os.path.dirname(os.path.abspath(__file__))
    page = open(os.path.join(here, "grab_figures_template.html"), encoding="utf-8").read()
    assert "__DATA__" in page
    os.makedirs(os.path.dirname(os.path.abspath(out)), exist_ok=True)
    open(out, "w", encoding="utf-8", newline="\n").write(page.replace("__DATA__", data))
    print("wrote %s (%d bytes, %d grabs, %d samples each)" % (out, os.path.getsize(out), len(grabs), len(t)))


if __name__ == "__main__":
    main()
