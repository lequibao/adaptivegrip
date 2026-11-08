#!/usr/bin/env python3
"""
plot_telemetry.py - plot AdaptiveGrip telemetry (the CSV the firmware or the host simulator prints).

    python tools/plot_telemetry.py capture.csv          # from a serial capture
    ./build/host/ag_sim 20 > sim.csv && python tools/plot_telemetry.py sim.csv

Non-CSV lines (command responses) are skipped. Requires matplotlib (pip install matplotlib).
"""
import csv
import sys

try:
    import matplotlib.pyplot as plt
except ImportError:  # pragma: no cover
    print("matplotlib is required: pip install matplotlib", file=sys.stderr)
    sys.exit(1)

HEADER = "t_ms"


def load(path):
    rows = []
    header = None
    with open(path, encoding="utf-8", errors="ignore") as f:
        for line in f:
            line = line.strip()
            if line.startswith(HEADER):
                header = line.split(",")
                continue
            if header is None or not line or line[0] not in "0123456789":
                continue
            parts = line.split(",")
            if len(parts) != len(header):
                continue
            rows.append(dict(zip(header, parts)))
    return header, rows


def col(rows, name, cast=float):
    out = []
    for r in rows:
        try:
            out.append(cast(r[name]))
        except (KeyError, ValueError):
            out.append(float("nan"))
    return out


def main():
    if len(sys.argv) < 2:
        print(__doc__)
        return 1
    header, rows = load(sys.argv[1])
    if not rows:
        print("no telemetry rows found", file=sys.stderr)
        return 1
    t = [x / 1000.0 for x in col(rows, "t_ms")]
    states = col(rows, "state", str)

    fig, axes = plt.subplots(4, 1, sharex=True, figsize=(11, 9))
    axes[0].plot(t, col(rows, "finger_cmd_rad"), label="finger cmd")
    axes[0].plot(t, col(rows, "finger_est_rad"), label="finger est", alpha=0.7)
    axes[0].set_ylabel("rad")
    axes[0].legend(loc="upper left")

    axes[1].plot(t, col(rows, "ia"), label="ia")
    axes[1].plot(t, col(rows, "ib"), label="ib")
    axes[1].plot(t, col(rows, "id"), label="id")
    axes[1].plot(t, col(rows, "i_target"), label="target", linestyle="--")
    axes[1].set_ylabel("A")
    axes[1].legend(loc="upper left")

    axes[2].plot(t, col(rows, "load_angle"), label="load angle (rad e)")
    axes[2].plot(t, col(rows, "bemf_ratio"), label="back-EMF ratio")
    axes[2].plot(t, col(rows, "contact_conf"), label="contact confidence")
    axes[2].set_ylabel("-")
    axes[2].legend(loc="upper left")

    axes[3].plot(t, col(rows, "rel_load"), label="relative load")
    axes[3].plot(t, col(rows, "torque_nm"), label="torque est (Nm)")
    axes[3].set_ylabel("-")
    axes[3].set_xlabel("s")
    axes[3].legend(loc="upper left")

    # shade state changes
    last = None
    for ti, st in zip(t, states):
        if st != last:
            for ax in axes:
                ax.axvline(ti, color="grey", alpha=0.3, linewidth=0.8)
            axes[0].text(ti, axes[0].get_ylim()[1], st, rotation=90, fontsize=7, va="top")
            last = st
    plt.tight_layout()
    plt.show()
    return 0


if __name__ == "__main__":
    sys.exit(main())
