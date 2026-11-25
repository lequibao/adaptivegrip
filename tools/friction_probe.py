#!/usr/bin/env python3
"""How much current does it take to turn the mechanism? Slow moves in both directions at rising current.

  python tools/friction_probe.py --currents 0.3,0.5,0.7 --speed 4 --seconds 3 --log build/friction.txt

The board must be enabled and OPEN. For each direction and current the field is turned slowly for a few seconds
(`close` with a low approach speed, then `hold` and `release`), and the reference encoder says how far the shaft
really went. A shaft that follows the field moves speed x time; one that does not, moves little or nothing.
Torque available is Kt x current (0.0368 Nm/A on the 2804). The settings it changes (closing_dir, approach_v,
approach_i) are put back at the end. Uses the board's own J-Link.
"""
import argparse
import sys
import time

import rtt_console as rtt
from soak_test import Board


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--currents", default="0.3,0.5,0.7")
    ap.add_argument("--speed", type=float, default=4.0, help="field speed at the motor, rad/s")
    ap.add_argument("--seconds", type=float, default=3.0)
    ap.add_argument("--directions", default="1,-1")
    ap.add_argument("--kt", type=float, default=0.0368)
    ap.add_argument("--max-current", type=float, default=0.8,
                    help="refuse currents above this (the firmware has its own limits on top)")
    ap.add_argument("--log", default="friction.txt")
    ap.add_argument("--serial", default=rtt.DEFAULT_SERIAL)
    ap.add_argument("--device", default=rtt.DEFAULT_DEVICE)
    ap.add_argument("--port", type=int, default=19021)
    ap.add_argument("--jlink")
    args = ap.parse_args()
    currents = [float(x) for x in args.currents.split(",")]
    if max(currents) > args.max_current:
        sys.exit("at most %.2f A (see --max-current)" % args.max_current)

    proc, jlog = rtt.start_jlink(args)
    sock = rtt.open_telnet(proc, args.port, 30.0)
    if sock is None:
        proc.kill()
        sys.exit("no RTT connection")
    log = open(args.log, "a", newline="")
    board = Board(sock, log)
    enc = {"v": None}
    original_line = board.line

    def line(text):                       # also keep the encoder angle of every telemetry row
        original_line(text)
        parts = text.split(",")
        if len(parts) == 29 and parts[0].isdigit():
            try:
                enc["v"] = float(parts[25])
            except ValueError:
                pass
    board.line = line

    def settle(seconds):
        board.wait(lambda: False, seconds)

    try:
        time.sleep(1.0)
        board.send("telemetry on")
        if not board.wait(lambda: board.t_ms is not None and enc["v"] is not None, 5.0):
            raise RuntimeError("no telemetry")
        if board.state != "OPEN":
            raise RuntimeError("board is in %s, need OPEN" % board.state)
        print("field speed %.1f rad/s for %.1f s = %.1f rad commanded per run" % (
            args.speed, args.seconds, args.speed * args.seconds))
        board.send("set allow_blind 1")           # these moves are below the estimator's minimum speed on purpose
        settle(0.2)
        board.send("set approach_v %.2f" % args.speed)
        settle(0.3)
        for direction in [int(x) for x in args.directions.split(",")]:
            for amps in currents:
                board.send("set closing_dir %d" % direction)
                settle(0.2)
                board.send("set approach_i %.2f" % amps)
                settle(0.3)
                start = enc["v"]
                board.events.clear()
                board.send("close")
                board.wait(lambda: board.state == "APPROACH", 2.0)
                t0 = time.time()
                board.wait(lambda: board.state != "APPROACH", args.seconds)
                ran = time.time() - t0
                stopped_itself = board.state != "APPROACH"
                if not stopped_itself:
                    board.send("hold")
                    board.wait(lambda: board.state == "HOLD", 2.0)
                settle(0.3)
                moved = enc["v"] - start
                board.send("release")
                board.wait(lambda: board.state == "OPEN", 15.0)
                settle(0.5)
                back = enc["v"] - start
                commanded = args.speed * ran
                print("dir %+d  %.2f A (%.1f mNm): shaft moved %+7.2f rad of %.1f commanded (%3.0f %%)%s; after the "
                      "release it is %+.2f rad from where it started" % (
                          direction, amps, 1000.0 * args.kt * amps, moved, commanded,
                          100.0 * abs(moved) / max(commanded, 1e-6),
                          ", firmware stopped it after %.1f s" % ran if stopped_itself else "", back), flush=True)
                if board.faults_seen:
                    raise RuntimeError("fault bits %s" % ", ".join(sorted(board.faults_seen)))
    except (RuntimeError, ConnectionError, OSError) as exc:
        print("stopped: %s" % exc)
    finally:
        try:
            for command in ("release", "set allow_blind 0", "set closing_dir 1", "set approach_v 20", "set approach_i 0.3",
                            "telemetry off"):
                board.send(command)
                time.sleep(0.3)
        except OSError:
            pass
        sock.close()
        log.close()
        try:
            proc.stdin.write("qc\n")
            proc.stdin.flush()
            proc.wait(timeout=5)
        except Exception:
            proc.kill()


if __name__ == "__main__":
    main()
