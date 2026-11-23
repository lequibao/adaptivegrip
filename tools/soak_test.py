#!/usr/bin/env python3
"""Unattended reliability run: close and release in free air, over and over, and check every cycle.

  python tools/soak_test.py --until-ms 4500000 --log build/soak.txt

The board must be enabled and OPEN with nothing near the rotor. One console session through the board's own
J-Link is kept open for the whole run (never a COM port). Each cycle: `close`, wait for the firmware to report
"closed: no object detected", dwell, `release`, wait for OPEN. Checked along the way:

- every cycle goes APPROACH -> HOLD (no object) -> RELEASE -> OPEN, in time; a CONTACT in free air is a false
  contact and is counted;
- no fault bits, ever (a fault ends the run and the board is left as it is, for inspection);
- telemetry keeps its rhythm and its time stamp never steps back (the microsecond clock wraps 71.6 minutes after
  reset: `--until-ms` beyond 4 294 967 runs through that moment);
- the load-angle estimate and, when the encoder is zeroed, the encoder's load angle during the free approach.

Ends when the board's own time passes --until-ms (and --min-cycles are done) or after --max-minutes.
"""
import argparse
import os
import socket
import statistics
import sys
import time

import rtt_console as rtt

HEADER = ("t_ms,motor,state,finger_cmd_rad,finger_est_rad,vel_rad_s,ia,ib,ic,id,iq,duty,torque_nm,rel_load,"
          "contact_conf,contact,object,faults,load_angle,bemf_ratio,bemf_v,obs_lock,vbus,i_target,trusted,"
          "enc_rad,enc_vel,delta_true,enc_ok").split(",")


class Board:
    def __init__(self, sock, log):
        self.sock = sock
        self.log = log
        self.buf = ""
        self.state = None
        self.t_ms = None
        self.rows = 0
        self.max_gap_ms = 0
        self.gaps_over_200 = 0
        self.backward = []            # (from, to) time-stamp steps backwards
        self.faults_seen = set()
        self.events = []              # (t_ms, state, message) since last clear
        self.approach = []            # (load_angle, delta_true or None) samples of the current approach
        self.vbus = []
        sock.settimeout(0.2)

    def send(self, command):
        self.sock.sendall((command + "\r\n").encode("ascii"))

    def poll(self):
        try:
            data = self.sock.recv(8192)
        except socket.timeout:
            return
        if not data:
            raise ConnectionError("RTT connection closed")
        text = data.decode("ascii", errors="replace")
        self.log.write(text)
        self.buf += text
        while "\n" in self.buf:
            line, self.buf = self.buf.split("\n", 1)
            self.line(line.strip())

    def line(self, line):
        if line.startswith("# "):
            parts = line.split(" ", 3)
            if len(parts) >= 3 and parts[1].isdigit():
                self.events.append((int(parts[1]), parts[2], parts[3] if len(parts) > 3 else ""))
                self.state = parts[2]
            return
        parts = line.split(",")
        if len(parts) != len(HEADER) or not parts[0].isdigit():
            return
        row = dict(zip(HEADER, parts))
        try:
            t = int(row["t_ms"])
            la = float(row["load_angle"])
            dt = float(row["delta_true"])
            vbus = float(row["vbus"])
        except ValueError:
            return
        if self.t_ms is not None:
            step = t - self.t_ms
            if step < 0:
                self.backward.append((self.t_ms, t))
            else:
                self.max_gap_ms = max(self.max_gap_ms, step)
                if step > 200:
                    self.gaps_over_200 += 1
        self.t_ms = t
        self.rows += 1
        self.state = row["state"]
        if row["faults"] not in ("0x0", "0x00000000"):
            self.faults_seen.add(row["faults"])
        self.vbus.append(vbus)
        if len(self.vbus) > 20000:
            del self.vbus[:10000]
        if row["state"] == "APPROACH":
            self.approach.append((la, dt if row["enc_ok"] == "2" else None))

    def wait(self, predicate, timeout_s):
        deadline = time.time() + timeout_s
        while time.time() < deadline:
            self.poll()
            if predicate():
                return True
        return False


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--until-ms", type=int, default=4500000, help="run until the board's time stamp passes this")
    ap.add_argument("--min-cycles", type=int, default=20)
    ap.add_argument("--max-minutes", type=float, default=85.0)
    ap.add_argument("--dwell", type=float, default=3.0, help="seconds in HOLD before the release")
    ap.add_argument("--log", default="soak.txt", help="everything received is appended here")
    ap.add_argument("--serial", default=rtt.DEFAULT_SERIAL)
    ap.add_argument("--device", default=rtt.DEFAULT_DEVICE)
    ap.add_argument("--port", type=int, default=19021)
    ap.add_argument("--jlink")
    args = ap.parse_args()

    proc, jlog = rtt.start_jlink(args)
    sock = rtt.open_telnet(proc, args.port, 30.0)
    if sock is None:
        proc.kill()
        sys.exit("no RTT connection:\n" + rtt.read_log(jlog))
    log = open(args.log, "a", newline="")
    board = Board(sock, log)
    cycles = []
    problems = []
    verdict = "completed"
    started = time.time()
    try:
        time.sleep(1.0)
        board.send("telemetry on")
        if not board.wait(lambda: board.t_ms is not None, 5.0):
            raise RuntimeError("no telemetry")
        if board.state != "OPEN":
            raise RuntimeError("board is in %s, need OPEN" % board.state)
        t_first = board.t_ms
        print("start: board time %.1f min, target %.1f min" % (t_first / 60000.0, args.until_ms / 60000.0), flush=True)
        strikes = 0
        while True:
            if board.faults_seen or board.state == "FAULT":
                verdict = "stopped on a fault"
                break
            if (board.t_ms >= args.until_ms and len(cycles) >= args.min_cycles) or \
               (time.time() - started > args.max_minutes * 60.0):
                break
            board.wait(lambda: False, 1.5)                       # settle in OPEN
            board.events.clear()
            board.approach = []
            board.send("close")
            entry = {"n": len(cycles) + 1, "t_ms": board.t_ms}
            ok = board.wait(lambda: board.state == "APPROACH", 3.0)
            ok = ok and board.wait(lambda: board.state in ("HOLD", "FAULT"), 20.0)
            names = [e[1] for e in board.events]
            hold = [e for e in board.events if e[1] == "HOLD"]
            entry["false_contact"] = "CONTACT" in names
            entry["no_object"] = bool(hold) and "no object" in hold[-1][2]
            starts = [e[0] for e in board.events if e[1] == "APPROACH"]
            if starts and hold:
                entry["approach_s"] = (hold[-1][0] - starts[0]) / 1000.0
            est = [a for a, _ in board.approach][20:-5]
            enc = [b for _, b in board.approach if b is not None][20:-5]
            if est:
                entry["est_mean"] = statistics.mean(est)
                entry["est_max_abs"] = max(abs(x) for x in est)
            if enc:
                entry["enc_mean"] = statistics.mean(enc)
                entry["enc_spread"] = statistics.pstdev(enc)
            if not ok or board.state != "HOLD":
                problems.append("cycle %d: close did not end in HOLD (state %s, events %s)" % (entry["n"], board.state, names))
            board.wait(lambda: False, args.dwell)
            board.events.clear()
            board.send("release")
            ok2 = board.wait(lambda: board.state == "RELEASE", 3.0)
            ok2 = ok2 and board.wait(lambda: board.state in ("OPEN", "FAULT"), 20.0)
            rel = [e[0] for e in board.events if e[1] == "RELEASE"]
            opened = [e[0] for e in board.events if e[1] == "OPEN"]
            if rel and opened:
                entry["release_s"] = (opened[-1] - rel[0]) / 1000.0
            if not ok2 or board.state != "OPEN":
                problems.append("cycle %d: release did not end in OPEN (state %s)" % (entry["n"], board.state))
            cycles.append(entry)
            good = ok and ok2 and entry["no_object"] and not entry["false_contact"]
            strikes = 0 if good else strikes + 1
            if entry["false_contact"]:
                problems.append("cycle %d: false contact in free air" % entry["n"])
            if strikes >= 3:
                verdict = "stopped after three bad cycles in a row"
                break
            if entry["n"] % 10 == 0:
                print("cycle %d, board time %.1f min, %d problems so far" % (
                    entry["n"], board.t_ms / 60000.0, len(problems)), flush=True)
    except (RuntimeError, ConnectionError, OSError) as exc:
        verdict = "aborted: %s" % exc
    finally:
        try:
            board.send("telemetry off")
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
        try:
            os.remove(jlog)
        except OSError:
            pass

    def col(key):
        return [c[key] for c in cycles if key in c]

    def span(values, fmt="%.2f"):
        if not values:
            return "no data"
        return (fmt + " .. " + fmt + " (mean " + fmt + ")") % (min(values), max(values), statistics.mean(values))

    print()
    print("verdict: %s" % verdict)
    print("ran %.1f min, %d cycles, board time reached %.1f min" % (
        (time.time() - started) / 60.0, len(cycles), (board.t_ms or 0) / 60000.0))
    print("good cycles (no object, no false contact, in time): %d of %d" % (
        sum(1 for c in cycles if c.get("no_object") and not c.get("false_contact")), len(cycles)))
    print("false contacts: %d" % sum(1 for c in cycles if c.get("false_contact")))
    print("fault bits seen: %s" % (", ".join(sorted(board.faults_seen)) or "none"))
    print("approach time, s: %s" % span(col("approach_s")))
    print("release time, s: %s" % span(col("release_s")))
    print("estimate during free approach, mean per cycle, rad: %s" % span(col("est_mean"), "%.3f"))
    print("estimate during free approach, largest magnitude, rad: %s" % span(col("est_max_abs"), "%.3f"))
    print("encoder load angle during free approach, mean per cycle, rad: %s" % span(col("enc_mean"), "%.3f"))
    print("encoder load angle, spread within a cycle, rad: %s" % span(col("enc_spread"), "%.3f"))
    print("telemetry rows: %d, longest gap %d ms, gaps over 200 ms: %d" % (board.rows, board.max_gap_ms, board.gaps_over_200))
    print("time stamp stepped backwards: %d time(s) %s" % (len(board.backward), board.backward[:5] if board.backward else ""))
    if board.vbus:
        print("supply seen in the last part of the run, V: %.2f .. %.2f" % (min(board.vbus), max(board.vbus)))
    for p in problems[:30]:
        print("problem: " + p)
    sys.exit(0 if (verdict == "completed" and not problems and not board.backward) else 1)


if __name__ == "__main__":
    main()
