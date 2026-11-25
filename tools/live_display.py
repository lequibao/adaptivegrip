#!/usr/bin/env python3
"""Live demo display for the AdaptiveGrip firmware: one web page, fed from the board's console stream.

The firmware prints CSV telemetry (20 Hz), one '#' line per gripper state change and command replies. This script
reads that stream, keeps the picture the audience needs (state, verdict of the last grab, load angle, a few
read-outs) and serves it as one self-contained page on 127.0.0.1 with Server-Sent Events. Standard library only,
no network resources.

  python tools/live_display.py                              live, through the board's J-Link (RTT)
  python tools/live_display.py --replay run.txt             replay a recorded console log in real time
  python tools/live_display.py --replay run.txt --speed 4 --loop
  python tools/live_display.py --log demo.txt               live, and append every received line to demo.txt
  python tools/live_display.py --check a.txt b.csv          parse recorded logs, print counts, serve nothing

Then open http://127.0.0.1:8765 (or pass --open). Add ?theme=dark or ?theme=light to the address to force a theme.
With --lan the page is also served to other devices on the local network (a tablet beside the bench); the script
prints the address to type there.

Live mode reaches the console exactly like tools/rtt_console.py (J-Link Commander attached to the running target,
RTT telnet port) and is read-only: the only thing it ever sends is `telemetry on`, once per connection. The board
is operated with its button. Nothing else may be attached to the same J-Link while this runs.
"""
import argparse
import collections
import json
import math
import os
import queue
import re
import socket
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import rtt_console as rtt  # noqa: E402  (start_jlink / open_telnet / read_log and the bench defaults)

DEFAULT_HEADER = (
    "t_ms,motor,state,finger_cmd_rad,finger_est_rad,vel_rad_s,ia,ib,ic,id,iq,duty,torque_nm,"
    "rel_load,contact_conf,contact,object,faults,load_angle,bemf_ratio,bemf_v,obs_lock,vbus,i_target,trusted,"
    "enc_rad,enc_vel,delta_true,enc_ok"
).split(",")

WINDOW_S = 12.0            # strip chart span
CONTACT_STATES = ("CONTACT", "GRIP", "HOLD")
REAL_CLASSES = ("rigid", "medium", "soft")
T_GAP_MS = 5000            # a forward step in t_ms larger than this is a jump, not elapsed time
EVENT_WAIT_S = 0.5         # telemetry in a contact state this long without a CONTACT line: judge from telemetry
HISTORY_KEEP = 8

STATE_RE = re.compile(r"^[A-Z_?]{1,12}$")
EVENT_RE = re.compile(r"^#\s*(\d{1,10})\s+([A-Z_?]{1,12})(?:\s+(.*))?$")
KV_RE = re.compile(r"(\w+)=(\S+)")
SN_RE = re.compile(r"\bSN=(\d+)")


def _num(text):
    try:
        value = float(text)
    except (TypeError, ValueError):
        return None
    return value if math.isfinite(value) else None


def _int(text, base=10):
    try:
        return int(text, base)
    except (TypeError, ValueError):
        return None


class Parser:
    """One console line in, (kind, payload) out. Never raises on a malformed line."""

    def __init__(self):
        self.header = list(DEFAULT_HEADER)

    def parse(self, line):
        try:
            return self._parse(line)
        except Exception:  # a display must survive anything the wire can deliver
            return "bad", None

    def _parse(self, line):
        line = line.strip().strip("\x00")
        if not line:
            return "blank", None
        if line.startswith("#"):
            return self._event(line)
        if line.startswith("t_ms,"):
            names = [n.strip() for n in line.split(",")]
            if "state" in names and len(set(names)) == len(names):
                self.header = names
                return "header", None
            return "bad", None
        if line[0].isdigit() and "," in line:
            return self._row(line)
        if line.startswith("ok") or line.startswith("err"):
            return "reply", None
        return "other", line

    def _row(self, line):
        fields = line.split(",")
        if len(fields) != len(self.header):
            return "bad", None
        raw = dict(zip(self.header, fields))
        t_ms = _int(raw.get("t_ms"))
        state = raw.get("state", "")
        if t_ms is None or t_ms < 0 or t_ms > 0xFFFFFFFF or not STATE_RE.match(state):
            return "bad", None
        enc_ok = _int(raw.get("enc_ok"))
        faults = _int(raw.get("faults"), 16)
        trusted = _int(raw.get("trusted"))
        obj = raw.get("object", "")
        return "row", {
            "t_ms": t_ms,
            "state": state,
            "load_angle": _num(raw.get("load_angle")),
            # The firmware prints enc_ok = 0 (no encoder), 1 (present, not zeroed: delta_true is forced to 0)
            # or 2 (present and zeroed). Only the last one carries a real load angle.
            "delta_true": _num(raw.get("delta_true")) if enc_ok == 2 else None,
            "enc_ok": enc_ok,
            "i_target": _num(raw.get("i_target")),
            "vbus": _num(raw.get("vbus")),
            "faults": faults,
            "finger_est": _num(raw.get("finger_est_rad")),
            "trusted": trusted,
            "object": obj if obj in REAL_CLASSES else "unknown",
        }

    def _event(self, line):
        m = EVENT_RE.match(line)
        if not m:
            return "bad", None
        rest = m.group(3) or ""
        kv = dict(KV_RE.findall(rest))
        cut = KV_RE.search(rest)
        message = (rest[:cut.start()] if cut else rest).strip()
        cls = kv.get("class", "")
        return "event", {
            "t_ms": int(m.group(1)),
            "state": m.group(2),
            "message": message[:120],
            "rise_valid": _int(kv.get("rise_valid")),
            "compliance": _num(kv.get("object_rad_per_a")),
            "class": cls if cls in REAL_CLASSES else "unknown",
        }


class Model:
    """Everything the page shows. Fed line by line from one source thread; read by the HTTP threads."""

    def __init__(self):
        self.lock = threading.Lock()
        self.parser = Parser()
        self.counts = collections.Counter()
        self.states_seen = collections.Counter()
        self.subs = []
        self.rows = collections.deque()       # [tl, load_angle, delta_true|None, break]
        self.cur = None                       # last telemetry message sent to the page
        self.link = {"mode": "", "label": "", "ok": False, "text": "starting"}
        self.state = None
        self.msg = ""
        self.verdict = None
        self.history = []
        self.marks = []
        self.grab = None
        self.seq = 0
        self.grabs_total = []                 # every verdict, for --check
        self.tl = 0.0                         # display timeline, s: board time made monotonic
        self.last_t = None
        self.last_wall = None
        self.last_data_wall = None
        self.dirty = False

    # ---- input -------------------------------------------------------------------------------------------------
    def feed(self, line):
        kind, payload = self.parser.parse(line)
        with self.lock:
            self.counts[kind] += 1
            if kind == "row":
                out = self._on_row(payload)
            elif kind == "event":
                self._on_event(payload)
                out = None
            else:
                return kind, payload
            self.last_data_wall = time.monotonic()
            msgs = []
            if self.dirty:
                self.dirty = False
                msgs.append({"k": "v", "view": self._view()})
            if out is not None:
                msgs.append(out)
            self._publish(msgs)
        return kind, payload

    def set_link(self, ok, text, mode=None, label=None):
        with self.lock:
            link = dict(self.link)
            link["ok"] = bool(ok)
            link["text"] = str(text)[:200]
            if mode is not None:
                link["mode"] = mode
            if label is not None:
                link["label"] = label
            if link != self.link:
                self.link = link
                self._publish([{"k": "s", "link": link}])

    # ---- time --------------------------------------------------------------------------------------------------
    def _advance(self, t_ms):
        """Board time restarts at a reset, wraps (the firmware divides a 32-bit microsecond counter) and jumps
        when telemetry was off. Inside a run it is the best clock there is; across a break, use the PC's."""
        now = time.monotonic()
        brk = 0
        if self.last_t is None:
            brk = 1
        else:
            step = t_ms - self.last_t
            if 0 <= step <= T_GAP_MS:
                self.tl += step / 1000.0
                if step > 500:
                    brk = 1
            else:
                waited = max(0.05, now - self.last_wall)
                self.tl += waited
                if waited > 0.5:
                    brk = 1
        self.last_t = t_ms
        self.last_wall = now
        return self.tl, brk

    def _event_tl(self, t_ms):
        if self.last_t is not None and abs(t_ms - self.last_t) <= 2000:
            return max(0.0, self.tl + (t_ms - self.last_t) / 1000.0)
        return self.tl

    # ---- gripper story -----------------------------------------------------------------------------------------
    def _enter(self, state, tl, from_event):
        prev = self.state
        self.state = state
        self.states_seen[state] += 1
        self.dirty = True
        if not from_event:
            self.msg = ""
        if state == "APPROACH":
            self.verdict = None        # the verdict of the last grab stays until the next approach starts
            self.grab = None
        elif state in CONTACT_STATES:
            if prev not in CONTACT_STATES:
                self._new_grab(tl, mark=(prev is not None))
        else:
            self.grab = None

    def _new_grab(self, tl, mark):
        self.seq += 1
        self.grab = {"seq": self.seq, "tl0": tl, "has_event": False}
        self.verdict = None
        if mark:
            self.marks.append({"tl": round(tl, 3), "seq": self.seq})
        self.marks = [m for m in self.marks if m["tl"] >= tl - 3 * WINDOW_S][-12:]
        self.dirty = True

    def _set_empty(self):
        """The jaw closed on nothing: no grab, no contact mark, nothing in the history."""
        grab = self.grab
        if grab is None:
            return
        seq = grab["seq"]
        self.marks = [m for m in self.marks if m["seq"] != seq]
        if self.history and self.history[-1]["seq"] == seq:
            self.history.pop()
            if self.grabs_total and self.grabs_total[-1]["seq"] == seq:
                self.grabs_total.pop()
        grab["empty"] = True
        self.verdict = {"seq": seq, "cls": "empty", "value": None, "src": "event", "time": time.strftime("%H:%M:%S")}
        self.dirty = True

    def _set_verdict(self, cls, value, src):
        grab = self.grab
        verdict = {"seq": grab["seq"], "cls": cls, "value": value, "src": src}
        if self.verdict is not None and self.verdict["seq"] == grab["seq"]:
            verdict["time"] = self.verdict["time"]
        else:
            verdict["time"] = time.strftime("%H:%M:%S")
        self.verdict = verdict
        entry = {k: verdict[k] for k in ("seq", "time", "cls", "value")}
        if self.history and self.history[-1]["seq"] == entry["seq"]:
            self.history[-1] = entry
            self.grabs_total[-1] = entry
        else:
            self.history.append(entry)
            self.grabs_total.append(entry)
            del self.history[:-HISTORY_KEEP]
        self.dirty = True

    def _on_row(self, row):
        tl, brk = self._advance(row["t_ms"])
        state = row["state"]
        if state != self.state:
            self._enter(state, tl, from_event=False)
        grab = self.grab
        if grab is not None and state in CONTACT_STATES and not grab.get("empty"):
            cls = row["object"]
            mine = self.verdict is not None and self.verdict["seq"] == grab["seq"]
            if not mine:
                # The CONTACT line can be lost (the firmware drops it when its transmit buffer is full) or the
                # display may have started in the middle of a hold: fall back on the class in the telemetry.
                if tl - grab["tl0"] >= EVENT_WAIT_S:
                    self._set_verdict(cls if cls in REAL_CLASSES else "none", None, "telemetry")
            elif cls in REAL_CLASSES and cls != self.verdict["cls"]:
                # The firmware changed its mind after the contact (the standstill probe during the hold).
                self._set_verdict(cls, None, "telemetry")
        la = row["load_angle"]
        enc = row["delta_true"]
        self.rows.append([round(tl, 3), la, enc, brk])
        while self.rows and self.rows[0][0] < tl - (WINDOW_S + 2.0):
            self.rows.popleft()
        self.cur = {"k": "r", "tl": round(tl, 3), "la": la, "enc": enc, "brk": brk,
                    "it": row["i_target"], "vb": row["vbus"], "f": row["faults"], "fe": row["finger_est"],
                    "tr": row["trusted"], "t": row["t_ms"]}
        return self.cur

    def _on_event(self, ev):
        tl = self._event_tl(ev["t_ms"])
        state = ev["state"]
        if state != self.state:
            self._enter(state, tl, from_event=True)
        if self.msg != ev["message"]:
            self.msg = ev["message"]
            self.dirty = True
        if state == "HOLD" and "no object" in ev["message"].lower():
            self._set_empty()
        if state == "CONTACT":
            if self.grab is None or self.grab["has_event"]:
                self._new_grab(tl, mark=True)      # a second contact without an approach in between
            self.grab["has_event"] = True
            valid = ev["rise_valid"] != 0 and ev["class"] in REAL_CLASSES and ev["compliance"] is not None
            if valid:
                self._set_verdict(ev["class"], ev["compliance"], "event")
            elif ev["class"] in REAL_CLASSES:
                # A stop too abrupt to measure: the firmware names the class without a figure.
                self._set_verdict(ev["class"], None, "abrupt")
            else:
                self._set_verdict("none", None, "event")

    # ---- output ------------------------------------------------------------------------------------------------
    def _view(self):
        return {"state": self.state, "msg": self.msg, "verdict": self.verdict,
                "history": list(self.history), "marks": list(self.marks)}

    def _publish(self, msgs):
        if not msgs or not self.subs:
            return
        for sub in list(self.subs):
            try:
                for msg in msgs:
                    sub.put_nowait(msg)
            except queue.Full:                 # a page that stopped reading: drop it, it will reconnect
                self.subs.remove(sub)
                sub.dead = True

    def snapshot(self):
        age = None if self.last_data_wall is None else round(time.monotonic() - self.last_data_wall, 2)
        return {"k": "init", "window": WINDOW_S, "rows": list(self.rows), "cur": self.cur, "view": self._view(),
                "link": dict(self.link), "age": age}

    def subscribe(self):
        sub = queue.Queue(maxsize=4000)
        sub.dead = False
        with self.lock:
            sub.put_nowait(self.snapshot())
            self.subs.append(sub)
        return sub

    def unsubscribe(self, sub):
        with self.lock:
            if sub in self.subs:
                self.subs.remove(sub)


# ---- sources -----------------------------------------------------------------------------------------------------
class Feeder:
    """What every source calls for each received line: optional log file, then the model."""

    def __init__(self, model, log_path):
        self.model = model
        self.sink = open(log_path, "a", newline="") if log_path else None

    def line(self, text):
        if self.sink:
            try:
                self.sink.write(text + "\n")
                self.sink.flush()
            except (OSError, ValueError):
                pass
        return self.model.feed(text)

    def close(self):
        if self.sink:
            self.sink.close()
            self.sink = None


def read_lines(path):
    with open(path, "rb") as handle:
        data = handle.read()
    if data[:2] in (b"\xff\xfe", b"\xfe\xff"):          # a log redirected by Windows PowerShell 5
        text = data.decode("utf-16", errors="replace")
    else:
        text = data.decode("utf-8-sig", errors="replace")
    return text.splitlines()


def replay_source(feeder, args, stop):
    model = feeder.model
    name = os.path.basename(args.replay)
    label = "replay %s" % name + ("" if args.speed == 1 else " at %gx" % args.speed)
    model.set_link(False, "opening", mode="replay", label=label)
    lap = 0
    while not stop.is_set():
        try:
            lines = read_lines(args.replay)
        except OSError as exc:
            model.set_link(False, "cannot read the file: %s" % exc)
            return
        lap += 1
        model.set_link(True, "playing" + (", lap %d" % lap if args.loop else ""))
        anchor_wall = time.monotonic()
        anchor_t = None
        last_t = None
        clock = Parser()                # timing follows only the lines the display itself would accept
        for line in lines:
            if stop.is_set():
                return
            kind, payload = clock.parse(line)
            if kind in ("row", "event"):
                t = payload["t_ms"]
                if anchor_t is None or t < last_t - 100 or t - last_t > 3000:
                    # start of the file, a board reset, or a hole in the recording: do not wait it out
                    pause = 0.0 if anchor_t is None else min(abs(t - last_t), 3000) / 1000.0 / args.speed
                    anchor_wall = time.monotonic() + (pause if t > (last_t or 0) else 0.0)
                    anchor_t = t
                last_t = t
                due = anchor_wall + (t - anchor_t) / 1000.0 / args.speed
                delay = due - time.monotonic()
                if delay > 0 and stop.wait(delay):
                    return
            feeder.line(line)
        if not args.loop:
            model.set_link(False, "finished")
            return


def rtt_port_free(port):
    """True when nothing on this PC listens on the RTT telnet port. If something does, it is another J-Link
    session (maybe another target's), and connecting to it would read, and write to, the wrong stream."""
    probe = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    try:
        if hasattr(socket, "SO_EXCLUSIVEADDRUSE"):
            probe.setsockopt(socket.SOL_SOCKET, socket.SO_EXCLUSIVEADDRUSE, 1)
        # The wildcard address with exclusive use is the one bind Windows refuses whether the other program
        # listens on 127.0.0.1 or on every interface. Nothing listens here: the socket is closed at once.
        probe.bind(("0.0.0.0", port))
        return True
    except OSError:
        return False
    finally:
        probe.close()


def close_jlink(proc, log_path):
    """Same shutdown as rtt_console.py: ask Commander to quit, kill it if it does not. Returns its log."""
    said = ""
    if proc is not None:
        try:
            proc.stdin.write("qc\n")
            proc.stdin.flush()
            proc.wait(timeout=5)
        except Exception:
            try:
                proc.kill()
                proc.wait(timeout=5)
            except Exception:
                pass
    if log_path:
        said = rtt.read_log(log_path)
        try:
            os.remove(log_path)
        except OSError:
            pass
    return said


def last_words(log_text):
    lines = [ln.strip() for ln in log_text.splitlines() if ln.strip() and not ln.strip().startswith("J-Link>")]
    return " / ".join(lines[-2:])[:160]


def live_source(feeder, args, stop):
    model = feeder.model
    label = "live, J-Link %s" % args.serial
    model.set_link(False, "starting", mode="live", label=label)
    ns = argparse.Namespace(jlink=args.jlink, serial=args.serial, device=args.device, port=args.rtt_port)
    attempt = 0
    while not stop.is_set():
        attempt += 1
        proc = None
        log_path = None
        sock = None
        reason = ""
        retry_s = 2.0
        was_connected = False
        try:
            if not rtt_port_free(args.rtt_port):
                reason = ("RTT port %d is in use: another J-Link session is open on this PC "
                          "(close it, or pass --rtt-port)" % args.rtt_port)
                retry_s = 3.0
                continue
            model.set_link(False, "starting J-Link (attempt %d)" % attempt)
            try:
                proc, log_path = rtt.start_jlink(ns)
            except SystemExit as exc:              # find_jlink() exits when JLink.exe is not installed
                reason = str(exc) or "JLink.exe not found"
                retry_s = 10.0
                continue
            except OSError as exc:
                reason = "cannot start JLink.exe: %s" % exc
                retry_s = 10.0
                continue
            deadline = time.monotonic() + 20.0
            while sock is None and not stop.is_set() and time.monotonic() < deadline and proc.poll() is None:
                sock = rtt.open_telnet(proc, args.rtt_port, 1.0)
            if stop.is_set():
                continue
            if sock is None:
                reason = "J-Link did not open its RTT port"
                continue
            sock.settimeout(0.2)
            model.set_link(True, "connected")
            was_connected = True
            connected = time.monotonic()
            last_rx = connected
            asked = False
            buf = b""
            while not stop.is_set():
                now = time.monotonic()
                if proc.poll() is not None:
                    reason = "J-Link Commander exited"
                    break
                if not asked and now - connected >= 1.0:   # the probe needs a moment to find the RTT block
                    sock.sendall(b"telemetry on\r\n")      # the one and only thing this tool ever sends
                    asked = True
                if now - last_rx > args.stall:
                    reason = "nothing received for %.0f s" % args.stall
                    break
                try:
                    data = sock.recv(4096)
                except socket.timeout:
                    continue
                except OSError as exc:
                    reason = "RTT connection lost: %s" % exc
                    break
                if not data:
                    reason = "RTT connection closed"
                    break
                last_rx = time.monotonic()
                buf += data
                *lines, buf = buf.split(b"\n")
                if len(buf) > 4096:
                    buf = b""
                foreign = None
                for raw in lines:
                    text = raw.decode("ascii", errors="replace").rstrip("\r")
                    kind, payload = feeder.line(text)
                    if kind == "other" and not asked:
                        sn = SN_RE.search(payload or "")
                        if sn and sn.group(1) != str(args.serial):
                            foreign = sn.group(1)
                if foreign:
                    reason = "RTT port answers for J-Link %s, not %s: nothing sent" % (foreign, args.serial)
                    retry_s = 10.0
                    break
        except Exception as exc:                   # never let the source thread die: report and try again
            reason = "%s: %s" % (type(exc).__name__, exc)
        finally:
            if sock is not None:
                try:
                    sock.close()
                except OSError:
                    pass
            said = close_jlink(proc, log_path)
            if not stop.is_set():
                detail = reason or "stopped"
                if proc is not None and said and not was_connected:
                    words = last_words(said)
                    if words:
                        detail += " (J-Link: %s)" % words
                model.set_link(False, detail + "; retrying")
                sys.stderr.write("[live] %s\n" % detail)
                stop.wait(retry_s)


# ---- HTTP --------------------------------------------------------------------------------------------------------
class Server(ThreadingHTTPServer):
    daemon_threads = True
    allow_reuse_address = False     # on Windows "reuse" would let a second copy bind the same port silently
    model = None
    stopping = None


class Handler(BaseHTTPRequestHandler):
    server_version = "AdaptiveGripDisplay/1"

    def log_message(self, fmt, *args):
        pass

    def _send(self, code, ctype, body):
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        path = self.path.split("?", 1)[0]
        try:
            if path in ("/", "/index.html"):
                self._send(200, "text/html; charset=utf-8", PAGE_BYTES)
            elif path == "/events":
                self._events()
            elif path == "/state":
                model = self.server.model
                with model.lock:
                    body = dict(model.snapshot(), counts=dict(model.counts))
                self._send(200, "application/json", json.dumps(body).encode("utf-8"))
            elif path == "/favicon.ico":
                self._send(204, "image/x-icon", b"")
            else:
                self._send(404, "text/plain; charset=utf-8", b"not found\n")
        except (OSError, ValueError):
            pass

    def _events(self):
        model = self.server.model
        self.connection.settimeout(10.0)
        self.send_response(200)
        self.send_header("Content-Type", "text/event-stream")
        self.send_header("Cache-Control", "no-store")
        self.send_header("X-Accel-Buffering", "no")
        self.end_headers()
        sub = model.subscribe()
        try:
            self.wfile.write(b"retry: 1000\n\n")
            while not self.server.stopping.is_set() and not sub.dead:
                try:
                    batch = [sub.get(timeout=1.0)]
                except queue.Empty:
                    self.wfile.write(b": alive\n\n")      # also how a closed page is noticed
                    continue
                while len(batch) < 400:
                    try:
                        batch.append(sub.get_nowait())
                    except queue.Empty:
                        break
                self.wfile.write(b"data: " + json.dumps(batch, separators=(",", ":")).encode("ascii") + b"\n\n")
        except (OSError, ValueError):
            pass
        finally:
            model.unsubscribe(sub)


# ---- command line ------------------------------------------------------------------------------------------------
def lan_addresses():
    """IPv4 addresses of this PC that another device on the local network could use, the one the default route
    goes out through first. Nothing is sent: connecting a UDP socket only asks the system which interface it
    would use."""
    found = []
    probe = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        probe.connect(("10.255.255.255", 1))
        found.append(probe.getsockname()[0])
    except OSError:
        pass
    finally:
        probe.close()
    try:
        for info in socket.getaddrinfo(socket.gethostname(), None, socket.AF_INET):
            if info[4][0] not in found:
                found.append(info[4][0])
    except OSError:
        pass
    return [a for a in found if not a.startswith("127.") and not a.startswith("169.254.")]


def check_files(paths):
    """Parse recorded logs as fast as possible and say what was found. Exit code 1 if a file held nothing."""
    worst = 0
    for path in paths:
        model = Model()
        try:
            lines = read_lines(path)
        except OSError as exc:
            print("%s: %s" % (path, exc))
            worst = 1
            continue
        for line in lines:
            model.feed(line)
        c = model.counts
        print("%s: %d lines" % (path, len(lines)))
        print("  telemetry rows %d, event lines %d, headers %d, replies %d, other text %d, blank %d, malformed %d"
              % (c["row"], c["event"], c["header"], c["reply"], c["other"], c["blank"], c["bad"]))
        print("  states entered: %s" % (", ".join("%s x%d" % kv for kv in model.states_seen.items()) or "none"))
        if model.grabs_total:
            for g in model.grabs_total:
                value = "no figure" if g["value"] is None else "%.3f rad/A" % g["value"]
                print("  grab %d: %s, %s" % (g["seq"], g["cls"], value))
        else:
            print("  grabs: none")
        if c["row"] == 0 and c["event"] == 0:
            worst = 1
    return worst


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--replay", metavar="FILE", help="replay a recorded console log instead of reading the board")
    ap.add_argument("--speed", type=float, default=1.0, help="replay speed factor (default 1 = real time)")
    ap.add_argument("--loop", action="store_true", help="start the replay again when it ends")
    ap.add_argument("--log", metavar="FILE", help="also append every received line to this file")
    ap.add_argument("--port", type=int, default=8765, help="HTTP port (default %(default)s)")
    ap.add_argument("--lan", action="store_true",
                    help="serve the page to other devices on the local network as well (a tablet or phone "
                         "beside the bench), not only to this PC. The page is read-only and has no password: "
                         "anyone on the same network can watch it. Windows may ask once whether Python may "
                         "accept connections; it has to be allowed for private networks.")
    ap.add_argument("--rigid-limit", type=float, default=3.0,
                    help="class limit drawn on the scale: rigid below this (the firmware's rigid_thr)")
    ap.add_argument("--soft-limit", type=float, default=10.0,
                    help="class limit drawn on the scale: soft above this (the firmware's soft_thr)")
    ap.add_argument("--open", action="store_true", help="open the page in the default browser")
    ap.add_argument("--check", metavar="FILE", nargs="+", help="parse these logs, print counts and exit")
    ap.add_argument("--serial", default=rtt.DEFAULT_SERIAL, help="J-Link serial number (default %(default)s)")
    ap.add_argument("--device", default=rtt.DEFAULT_DEVICE)
    ap.add_argument("--rtt-port", type=int, default=19021, help="local RTT telnet port (default %(default)s)")
    ap.add_argument("--jlink", help="path to JLink.exe")
    ap.add_argument("--stall", type=float, default=10.0,
                    help="live: re-attach the J-Link after this many seconds of silence (default %(default)s)")
    args = ap.parse_args()
    global PAGE_BYTES
    PAGE_BYTES = page_bytes(args.rigid_limit, args.soft_limit)

    if args.check:
        sys.exit(check_files(args.check))
    if args.speed <= 0:
        ap.error("--speed must be positive")
    if args.replay and not os.path.isfile(args.replay):
        ap.error("no such file: %s" % args.replay)

    model = Model()
    stop = threading.Event()
    try:
        server = Server(("0.0.0.0" if args.lan else "127.0.0.1", args.port), Handler)
    except OSError as exc:
        sys.exit("cannot listen on port %d (%s); is another copy running? Try --port." % (args.port, exc))
    server.model = model
    server.stopping = stop

    feeder = Feeder(model, args.log)
    source = replay_source if args.replay else live_source
    thread = threading.Thread(target=source, args=(feeder, args, stop), name="source", daemon=True)
    thread.start()

    url = "http://127.0.0.1:%d" % args.port
    sys.stderr.write("AdaptiveGrip live display: %s   (%s; Ctrl+C to stop)\n"
                     % (url, "replay of %s" % args.replay if args.replay else "live, J-Link %s" % args.serial))
    if args.lan:
        addresses = lan_addresses()
        if addresses:
            sys.stderr.write("  from another device on this network: http://%s:%d\n" % (addresses[0], args.port))
        if len(addresses) > 1:      # virtual adapters and the like; the first is where the default route goes
            sys.stderr.write("  (this PC's other addresses: %s)\n" % ", ".join(addresses[1:]))
        if not addresses:
            sys.stderr.write("  --lan: no network address found on this PC; is it connected?\n")
    if args.open:
        import webbrowser
        webbrowser.open(url)
    try:
        server.serve_forever(poll_interval=0.25)
    except KeyboardInterrupt:
        pass
    finally:
        stop.set()
        thread.join(timeout=12.0)       # live: gives J-Link Commander its "qc" before the process ends
        feeder.close()
        server.server_close()


# ---- the page ----------------------------------------------------------------------------------------------------
# Visual language of docs/figures/hand-grabs.html: same tokens, same type, same two series colours.
PAGE = r"""<!doctype html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>AdaptiveGrip Live</title>
<style>
:root {
  --plane: #f9f9f7;
  --surface: #fcfcfb;
  --ink: #0b0b0b;
  --ink-2: #52514e;
  --muted: #898781;
  --grid: #e1e0d9;
  --axis: #c3c2b7;
  --ring: rgba(11, 11, 11, 0.10);
  --s1: #2a78d6;            /* what the firmware knows */
  --s2: #eb6834;            /* what the reference encoder saw */
  --good: #0ca30c;
  --critical: #d03b3b;
  --sans: system-ui, -apple-system, "Segoe UI", sans-serif;
  --mono: ui-monospace, "Cascadia Mono", Consolas, "SF Mono", monospace;
}
@media (prefers-color-scheme: dark) {
  :root:not([data-theme="light"]) {
    --plane: #0d0d0d; --surface: #1a1a19; --ink: #f0efec; --ink-2: #c3c2b7; --muted: #898781;
    --grid: #2c2c2a; --axis: #383835; --ring: rgba(255, 255, 255, 0.10);
    --s1: #3987e5; --s2: #d95926; color-scheme: dark;
  }
}
:root[data-theme="dark"] {
  --plane: #0d0d0d; --surface: #1a1a19; --ink: #f0efec; --ink-2: #c3c2b7; --muted: #898781;
  --grid: #2c2c2a; --axis: #383835; --ring: rgba(255, 255, 255, 0.10);
  --s1: #3987e5; --s2: #d95926; color-scheme: dark;
}

/* One rem is 1/96 of a 1920 px wide, 1/54 of a 1080 px high screen: the page is laid out for a projector
   and scales as a whole. */
html { font-size: clamp(12px, min(1.0417vw, 1.852vh), 44px); }
body { margin: 0; background: var(--plane); color: var(--ink); font: 1rem/1.4 var(--sans); }
.page {
  box-sizing: border-box;
  min-height: 100vh;
  padding: 1.1rem 2rem 1.4rem;
  display: flex;
  flex-direction: column;
  gap: 1.1rem;
}
.top { display: flex; justify-content: space-between; align-items: center; gap: 0.4rem 2rem; flex-wrap: wrap; }
.eyebrow { font: 0.8rem/1.4 var(--mono); letter-spacing: 0.06em; text-transform: uppercase; color: var(--ink-2); }
.status { display: flex; align-items: center; gap: 0.5rem; font-size: 0.85rem; color: var(--ink-2);
          font-variant-numeric: tabular-nums; min-width: 0; }
.led { width: 0.6rem; height: 0.6rem; border-radius: 50%; background: var(--muted); flex: none; }
.led.ok { background: var(--good); }
.led.bad { background: var(--critical); }

.hero { display: grid; grid-template-columns: minmax(0, 1fr) minmax(0, 1fr); gap: 2rem; }
.state { display: flex; flex-direction: column; justify-content: center; gap: 0.3rem; min-width: 0; }
.state.fault { border-left: 0.6rem solid var(--critical); padding-left: 1.4rem; }
.state-word { font-size: 7.6rem; line-height: 1.02; font-weight: 650; letter-spacing: -0.02em; white-space: nowrap; }
.state-sub { font-size: 1.15rem; color: var(--ink-2); min-height: 1.4em; }
.stale .state-word { color: var(--muted); }

.fig {
  background: var(--surface);
  border: 1px solid var(--ring);
  border-radius: 6px;
  padding: 1rem 1.2rem 0.9rem;
  display: flex;
  flex-direction: column;
  gap: 0.5rem;
  min-width: 0;
}
.fig-t { font-weight: 600; font-size: 1.1rem; }
.fig-s { color: var(--ink-2); font-size: 0.9rem; }
.v-row { display: flex; align-items: baseline; justify-content: space-between; gap: 0.2rem 2rem; flex-wrap: wrap; }
.v-class { font-size: 5rem; line-height: 1.05; font-weight: 650; letter-spacing: -0.015em; white-space: nowrap; }
.v-class.idle { color: var(--muted); font-weight: 400; }
.v-num { font-size: 3.4rem; line-height: 1.05; font-weight: 650; white-space: nowrap; }
.v-unit { font-size: 1.5rem; font-weight: 500; color: var(--ink-2); margin-left: 0.4rem; }
.v-note { font-size: 1.05rem; color: var(--ink-2); min-height: 1.4em; }

.lower { display: grid; grid-template-columns: minmax(0, 1fr) 27rem; gap: 2rem; }
.chartcard .chart { flex: 1; min-height: 15rem; }
.fig-head { display: flex; justify-content: space-between; align-items: baseline; gap: 0.3rem 2rem; flex-wrap: wrap; }
.legend { display: flex; flex-wrap: wrap; gap: 0.3rem 1.6rem; font-size: 1rem; color: var(--ink-2); }
.legend span.item { display: inline-flex; align-items: center; gap: 0.5rem; }
.legend strong { color: var(--ink); font-weight: 650; font-variant-numeric: tabular-nums; min-width: 3.2em; }
.legend .off { visibility: hidden; }
.key { display: inline-block; width: 1.4rem; height: 2px; border-radius: 1px; flex: none; }
.key.s1 { background: var(--s1); }
.key.s2 { background: var(--s2); }

.chart { position: relative; min-width: 0; }
.chart svg { display: block; position: absolute; left: 0; top: 0; outline-offset: 2px; }
.chart svg:focus-visible { outline: 2px solid var(--s1); }
#scale { height: 5rem; }
.stale .chartcard .chart svg, .stale .tiles { opacity: 0.45; }
.tick { fill: var(--muted); font: 0.85rem var(--sans); font-variant-numeric: tabular-nums; }
.tick.lim { fill: var(--ink-2); font-weight: 600; }
.ann { fill: var(--ink-2); font: 0.85rem var(--sans);
       paint-order: stroke; stroke: var(--surface); stroke-width: 4px; stroke-linejoin: round; }
.zone { fill: var(--muted); font: 0.8rem var(--sans); letter-spacing: 0.06em; }
.zone.on { fill: var(--ink); font-weight: 650; }
.gridl { stroke: var(--grid); stroke-width: 1; }
.axisl { stroke: var(--axis); stroke-width: 1; }
.refl { stroke: var(--muted); stroke-width: 1.5; }
.markl { stroke: var(--muted); stroke-width: 1; }
.cross { stroke: var(--muted); stroke-width: 1; }
.line { fill: none; stroke-width: 2; stroke-linejoin: round; stroke-linecap: round; }
.line.s1 { stroke: var(--s1); }
.line.s2 { stroke: var(--s2); }
.dot { stroke: var(--surface); stroke-width: 2; }
.dot.s1 { fill: var(--s1); }
.dot.s2 { fill: var(--s2); }
.seg { fill: var(--grid); }
.seg.on { fill: var(--axis); }
.past { fill: var(--muted); stroke: var(--surface); stroke-width: 2; }
.now { fill: var(--s1); stroke: var(--surface); stroke-width: 3; }

.tip {
  position: absolute; z-index: 2; pointer-events: none;
  background: var(--surface); border: 1px solid var(--ring); border-radius: 6px;
  box-shadow: 0 4px 14px rgba(0, 0, 0, 0.14);
  padding: 0.4rem 0.6rem; font-size: 0.9rem; line-height: 1.45; white-space: nowrap;
}
.tip[hidden] { display: none; }
.tip-h { color: var(--ink-2); font-variant-numeric: tabular-nums; }
.tip-r { display: flex; align-items: center; gap: 0.5rem; }
.tip-r strong { font-weight: 650; font-variant-numeric: tabular-nums; }
.tip-l { color: var(--ink-2); }

.side { display: flex; flex-direction: column; gap: 1.4rem; min-width: 0; }
.tiles { display: grid; grid-template-columns: 1fr 1fr; gap: 1.1rem 1.4rem; }
.tile { border-top: 1px solid var(--axis); padding-top: 0.5rem; display: flex; flex-direction: column; gap: 0.1rem;
        min-width: 0; }
.tile-v { font-size: 2.3rem; line-height: 1.1; font-weight: 650; white-space: nowrap; }
.tile-u { font-size: 1.1rem; font-weight: 500; color: var(--ink-2); }
.tile-l { color: var(--ink-2); font-size: 0.95rem; }
.tile.alarm { background: var(--critical); border-top-color: transparent; border-radius: 6px; padding: 0.5rem 0.7rem;
              margin: 0 -0.7rem; }
.tile.alarm .tile-v, .tile.alarm .tile-l, .tile.alarm .tile-u { color: #ffffff; }

.hist { display: flex; flex-direction: column; gap: 0.4rem; min-width: 0; }
table { border-collapse: collapse; width: 100%; font-size: 1rem; font-variant-numeric: tabular-nums; }
th, td { text-align: right; padding: 0.32rem 0.6rem; border-bottom: 1px solid var(--grid); white-space: nowrap; }
th:first-child, td:first-child { text-align: left; padding-left: 0; }
th:last-child, td:last-child { padding-right: 0; }
th.l, td.l { text-align: left; }
thead th { font-weight: 600; color: var(--ink-2); font-size: 0.9rem; border-bottom-color: var(--axis); }
td.none { color: var(--ink-2); text-align: left; }

/* A screen wide and tall enough: everything on one screen, the chart takes what is left. */
@media (min-width: 1000px) and (min-height: 560px) {
  .page { height: 100vh; }
  .lower { flex: 1; min-height: 0; }
  .chartcard .chart { min-height: 0; }
}
/* Narrow: one column, ordinary scrolling. */
@media (max-width: 999px) {
  html { font-size: 15px; }
  .page { padding: 1rem; }
  .hero, .lower { grid-template-columns: minmax(0, 1fr); }
  .state-word { font-size: clamp(3rem, 16vw, 7rem); }
  .v-class { font-size: clamp(2.6rem, 11vw, 5rem); }
  .v-num { font-size: clamp(2rem, 8vw, 3.4rem); }
  .chartcard .chart { min-height: 17rem; }
}
</style>
</head>
<body>
<div class="page" id="page">

  <header class="top">
    <div class="eyebrow">AdaptiveGrip · live</div>
    <div class="status"><i class="led" id="led"></i><span id="statustext">connecting to the display server</span></div>
  </header>

  <section class="hero">
    <div class="state" id="statebox">
      <div class="eyebrow">Gripper</div>
      <div class="state-word" id="stateword" role="status">NO DATA</div>
      <div class="state-sub" id="statesub"></div>
    </div>
    <div class="fig" id="verdict">
      <div class="eyebrow" id="vhead">Last grab</div>
      <div class="v-row">
        <div class="v-class idle" id="vclass">–</div>
        <div class="v-num" id="vnumbox"><span id="vnum"></span><span class="v-unit">rad/A</span></div>
      </div>
      <div class="v-note" id="vnote"></div>
      <div class="chart" id="scale"></div>
      <div class="fig-s">Object compliance in rad/A, on a log(1 + x) scale so that 0 and 90 are both readable.
        Rigid below __RIGID__, soft above __SOFT__.</div>
    </div>
  </section>

  <section class="lower">
    <div class="fig chartcard">
      <div class="fig-head">
        <div>
          <div class="fig-t">Load angle, electrical rad</div>
          <div class="fig-s">How far the rotor lags the field. The firmware stops when its estimate stays above 1.0 rad.</div>
        </div>
        <div class="legend">
          <span class="item"><i class="key s1"></i>Firmware estimate <strong id="lv1">–</strong></span>
          <span class="item off" id="leg2"><i class="key s2"></i>Encoder, reference only <strong id="lv2">–</strong></span>
        </div>
      </div>
      <div class="chart" id="strip"></div>
    </div>
    <aside class="side">
      <div class="tiles">
        <div class="tile"><div class="tile-v"><span id="tcur">–</span> <span class="tile-u">A</span></div>
          <div class="tile-l">commanded current</div></div>
        <div class="tile"><div class="tile-v"><span id="tvbus">–</span> <span class="tile-u">V</span></div>
          <div class="tile-l">supply</div></div>
        <div class="tile"><div class="tile-v"><span id="tpos">–</span> <span class="tile-u">rad</span></div>
          <div class="tile-l" id="tposl">finger position</div></div>
        <div class="tile" id="tfaultbox"><div class="tile-v" id="tfault">–</div>
          <div class="tile-l" id="tfaultl">faults</div></div>
      </div>
      <div class="hist">
        <div class="fig-t">Last grabs</div>
        <table>
          <thead><tr><th>Time</th><th class="l">Class</th><th>Compliance, rad/A</th></tr></thead>
          <tbody id="histrows"></tbody>
        </table>
      </div>
    </aside>
  </section>
</div>

<script>
(function () {
  'use strict';
  var NS = 'http://www.w3.org/2000/svg';
  var STATE_WORDS = { DISABLED: 'OFF', HOMING: 'HOMING', OPEN: 'OPEN', APPROACH: 'CLOSING', CONTACT: 'CONTACT',
                      GRIP: 'GRIPPING', HOLD: 'HOLDING', RELEASE: 'RELEASING', FAULT: 'FAULT' };
  var CLASS_WORDS = { rigid: 'RIGID', medium: 'MEDIUM', soft: 'SOFT', none: 'NO READING', empty: 'NO OBJECT' };
  var FAULT_NAMES = ['overcurrent', 'overcurrent (hardware)', 'shunt power', 'current duration', 'overduty',
                     'overspeed', 'finger limit', 'grip timeout', 'driver', 'supply voltage', 'loss of sync',
                     'observer', 'offset calibration', 'configuration', 'watchdog', 'ADC timeout'];
  var STALE_MS = 2000, HIST_ROWS = 5;
  var Y0 = -0.75, Y1 = 1.75, YTICKS = [-0.5, 0, 0.5, 1, 1.5], LIMIT = 1.0;
  var RIGID_LIMIT = __RIGID__, SOFT_LIMIT = __SOFT__;
  var SCALE_MAX = 100, SCALE_TICKS = [0, 1, RIGID_LIMIT, SOFT_LIMIT, 30, 100].sort(function (a, b) { return a - b; }),
      ZONES = [['rigid', 0, RIGID_LIMIT], ['medium', RIGID_LIMIT, SOFT_LIMIT], ['soft', SOFT_LIMIT, 100]];

  var theme = /[?&]theme=(dark|light)\b/.exec(location.search);
  if (theme) { document.documentElement.setAttribute('data-theme', theme[1]); }

  var win = 12;
  var rows = [];                       /* [tl, estimate, encoder | null, line break] */
  var view = { state: null, msg: '', verdict: null, history: [], marks: [] };
  var cur = null;
  var link = { mode: '', label: '', ok: false, text: '' };
  var lastData = null, serverUp = false, stale = true, drawQueued = false;

  function $(id) { return document.getElementById(id); }
  function rem() { return parseFloat(getComputedStyle(document.documentElement).fontSize) || 16; }
  function fmt(v, d) { return (v == null || !isFinite(v)) ? '–' : v.toFixed(d).replace('-', '−'); }
  function fmtC(v) { return v == null ? '–' : v >= 100 ? v.toFixed(0) : v >= 10 ? v.toFixed(1) : v.toFixed(2); }
  function S(name, attrs, parent, text) {
    var e = document.createElementNS(NS, name);
    for (var k in attrs) { e.setAttribute(k, attrs[k]); }
    if (text != null) { e.textContent = text; }
    if (parent) { parent.appendChild(e); }
    return e;
  }
  function H(name, cls, parent, text) {
    var e = document.createElement(name);
    if (cls) { e.className = cls; }
    if (text != null) { e.textContent = text; }
    if (parent) { parent.appendChild(e); }
    return e;
  }
  function setText(el, text) { if (el.textContent !== text) { el.textContent = text; } }

  /* ---- state word ---------------------------------------------------------------------------------------- */
  function fitWord() {
    var el = $('stateword'), box = $('statebox');
    el.style.fontSize = '';
    var room = box.clientWidth - parseFloat(getComputedStyle(box).paddingLeft);
    if (el.scrollWidth > room && room > 0) {
      el.style.fontSize = (parseFloat(getComputedStyle(el).fontSize) * room / el.scrollWidth * 0.98) + 'px';
    }
  }
  function faultText(f) {
    var names = [];
    for (var b = 0; b < 16; b++) { if (f & (1 << b)) { names.push(FAULT_NAMES[b]); } }
    return names.join(', ');
  }
  function renderState() {
    var word, sub, st = view.state;
    var faults = cur && cur.f ? cur.f : 0;
    if (stale) {
      word = 'NO DATA';
      if (!serverUp) { sub = 'The display server is not answering.'; }
      else if (lastData == null) { sub = 'Nothing received yet.'; }
      else {
        sub = 'Nothing received for ' + Math.floor((performance.now() - lastData) / 1000) + ' s.' +
              (st ? ' Last state: ' + (STATE_WORDS[st] || st) + '.' : '');
      }
    } else {
      word = st ? (STATE_WORDS[st] || st) : '–';
      sub = view.msg ? 'Firmware: ' + view.msg : '';
      if (st === 'FAULT' && faults) { sub = 'Fault 0x' + faults.toString(16).toUpperCase() + ': ' + faultText(faults); }
    }
    $('statebox').className = 'state' + (!stale && st === 'FAULT' ? ' fault' : '');
    if ($('stateword').textContent !== word) { $('stateword').textContent = word; fitWord(); }
    setText($('statesub'), sub);
  }

  /* ---- verdict and its scale ----------------------------------------------------------------------------- */
  function sx(v) { return Math.log(1 + Math.max(0, Math.min(SCALE_MAX, v))) / Math.log(1 + SCALE_MAX); }
  function drawScale() {
    var host = $('scale'), W = host.clientWidth, R = rem();
    if (W < 40) { return; }
    var HT = 5 * R, padL = 0.9 * R, padR = 1.3 * R, pw = W - padL - padR;
    var ty = 2.25 * R, th = 0.5 * R;
    var v = view.verdict;
    function x(val) { return padL + sx(val) * pw; }
    host.textContent = '';
    var label = 'Compliance scale from 0 to 100 rad per ampere, logarithmic. ';
    label += (v && v.value != null) ? 'Last grab: ' + fmtC(v.value) + ', ' + v.cls + '.' : 'No reading.';
    var svg = S('svg', { width: W, height: HT, viewBox: '0 0 ' + W + ' ' + HT, role: 'img', 'aria-label': label }, host);
    ZONES.forEach(function (z) {
      var x0 = x(z[1]) + (z[1] > 0 ? 1 : 0), x1 = x(z[2]) - (z[2] < SCALE_MAX ? 1 : 0);
      var on = v && v.cls === z[0];
      S('rect', { x: x0, y: ty, width: x1 - x0, height: th, rx: 2, 'class': 'seg' + (on ? ' on' : '') }, svg);
      S('text', { x: (x0 + x1) / 2, y: ty - 0.75 * R, 'text-anchor': 'middle', 'class': 'zone' + (on ? ' on' : '') },
        svg, z[0].toUpperCase());
    });
    SCALE_TICKS.forEach(function (t) {
      var lim = (t === RIGID_LIMIT || t === SOFT_LIMIT);
      S('line', { x1: x(t), x2: x(t), y1: lim ? ty - 0.45 * R : ty + th, y2: ty + th + 0.4 * R,
                  'class': lim ? 'refl' : 'axisl' }, svg);
      S('text', { x: x(t), y: ty + th + 1.45 * R, 'text-anchor': 'middle', 'class': 'tick' + (lim ? ' lim' : '') },
        svg, String(t));
    });
    view.history.forEach(function (h) {
      if (h.value == null || (v && h.seq === v.seq)) { return; }
      var c = S('circle', { cx: x(h.value), cy: ty + th / 2, r: Math.max(4, 0.28 * R), 'class': 'past' }, svg);
      S('title', {}, c, h.time + '  ' + h.cls + '  ' + fmtC(h.value) + ' rad/A');
    });
    if (v && v.value != null) {
      S('circle', { cx: x(v.value), cy: ty + th / 2, r: 0.7 * R, 'class': 'now' }, svg);
    }
  }
  function renderVerdict() {
    var v = view.verdict, st = view.state;
    var cls = $('vclass'), note = '';
    if (!v) {
      setText(cls, '–');
      cls.className = 'v-class idle';
      setText($('vhead'), 'Last grab');
      setText($('vnum'), '');
      $('vnumbox').style.visibility = 'hidden';
      note = st === 'APPROACH' ? 'Closing. Waiting for contact.'
           : (st === 'CONTACT' || st === 'GRIP' || st === 'HOLD') ? 'Contact. Reading the measurement.'
           : 'No grab yet.';
    } else {
      setText(cls, CLASS_WORDS[v.cls] || String(v.cls).toUpperCase());
      cls.className = 'v-class' + ((v.cls === 'none' || v.cls === 'empty') ? ' idle' : '');
      setText($('vhead'), (v.cls === 'empty' ? 'Last close · ' : 'Last grab · ') + v.time);
      setText($('vnum'), v.value != null ? fmtC(v.value) : '');
      $('vnumbox').style.visibility = v.value != null ? 'visible' : 'hidden';
      if (v.value == null) {
        note = v.cls === 'empty' ? 'Closed to the end of the travel without touching anything.'
             : v.cls === 'none' ? 'Contact detected. No valid load-rise measurement for this grab.'
             : v.src === 'abrupt' ? 'Stopped faster than it can be measured: no figure, and that is what a rigid stop looks like.'
             : 'Class taken from the telemetry. No compliance figure was reported for this grab.';
      } else if (v.value > SCALE_MAX) {
        note = 'Beyond the end of the scale.';
      }
    }
    setText($('vnote'), note);
    drawScale();
  }
  function renderHistory() {
    var body = $('histrows');
    body.textContent = '';
    var list = view.history.slice(-HIST_ROWS).reverse();
    if (!list.length) {
      var tr0 = H('tr', null, body);
      var td0 = H('td', 'none', tr0, 'No grabs yet.');
      td0.colSpan = 3;
      return;
    }
    list.forEach(function (h) {
      var tr = H('tr', null, body);
      H('td', null, tr, h.time);
      H('td', 'l', tr, h.cls === 'none' ? 'no reading' : h.cls);
      H('td', null, tr, h.value == null ? '–' : fmtC(h.value));
    });
  }

  /* ---- read-outs ----------------------------------------------------------------------------------------- */
  function renderTiles() {
    var c = cur || {};
    setText($('tcur'), fmt(c.it, 2));
    setText($('tvbus'), fmt(c.vb, 1));
    setText($('tpos'), fmt(c.fe, 3));
    setText($('tposl'), 'finger position' + (c.tr === 0 ? ', not homed' : ''));
    var f = c.f;
    var alarm = !!f;
    $('tfaultbox').className = 'tile' + (alarm ? ' alarm' : '');
    setText($('tfault'), f == null ? '–' : f === 0 ? 'none' : '! 0x' + f.toString(16).toUpperCase());
    setText($('tfaultl'), alarm ? 'fault: ' + faultText(f) : 'faults');
    setText($('lv1'), fmt(c.la, 2));
    setText($('lv2'), fmt(c.enc, 2));
  }

  /* ---- strip chart: one y axis, crosshair that snaps to the nearest sample ---------------------------------- */
  var strip = { ready: false, hoverX: null, focus: false };
  var tip = H('div', 'tip');
  tip.hidden = true;
  function buildStrip() {
    var host = $('strip'), W = host.clientWidth, HT = host.clientHeight, R = rem();
    strip.ready = false;
    if (W < 80 || HT < 80) { return; }
    var m = { l: 3.3 * R, r: 1.0 * R, t: 1.8 * R, b: 2.1 * R };
    var pw = W - m.l - m.r, ph = HT - m.t - m.b;
    function y(v) { return m.t + (Y1 - v) / (Y1 - Y0) * ph; }
    host.textContent = '';
    var svg = S('svg', { width: W, height: HT, viewBox: '0 0 ' + W + ' ' + HT, role: 'img', tabindex: 0,
                         'aria-label': 'Load angle over the last ' + win + ' seconds: firmware estimate and, when ' +
                                       'present, the reference encoder. Current values are next to the legend.' }, host);
    host.appendChild(tip);
    var clip = S('clipPath', { id: 'plot' }, S('defs', {}, svg));
    S('rect', { x: m.l, y: m.t, width: pw, height: ph }, clip);
    YTICKS.forEach(function (v) {
      S('line', { x1: m.l, x2: W - m.r, y1: y(v), y2: y(v), 'class': v === 0 ? 'axisl' : 'gridl' }, svg);
      S('text', { x: m.l - 0.4 * R, y: y(v) + 0.3 * R, 'text-anchor': 'end', 'class': 'tick' }, svg, fmt(v, 1));
    });
    var stepS = pw / win < 3.2 * R ? 4 : 2;
    for (var s = 0; s <= win; s += stepS) {
      var tx = m.l + pw - s / win * pw;
      S('line', { x1: tx, x2: tx, y1: m.t + ph, y2: m.t + ph + 0.3 * R, 'class': 'axisl' }, svg);
      S('text', { x: tx, y: HT - 0.5 * R, 'text-anchor': s === 0 ? 'end' : 'middle', 'class': 'tick' }, svg,
        s === 0 ? 'now' : '−' + s + ' s');
    }
    S('text', { x: 0.1 * R, y: 1.0 * R, 'class': 'tick' }, svg, 'rad');
    S('line', { x1: m.l, x2: W - m.r, y1: y(LIMIT), y2: y(LIMIT), 'class': 'refl' }, svg);
    S('text', { x: m.l + 0.4 * R, y: y(LIMIT) - 0.4 * R, 'class': 'ann' }, svg, 'stop limit 1.0 rad');
    strip.marks = S('g', {}, svg);
    strip.p2 = S('path', { 'class': 'line s2', 'clip-path': 'url(#plot)' }, svg);
    strip.p1 = S('path', { 'class': 'line s1', 'clip-path': 'url(#plot)' }, svg);
    strip.hover = S('g', { visibility: 'hidden' }, svg);
    strip.cross = S('line', { y1: m.t, y2: m.t + ph, 'class': 'cross' }, strip.hover);
    strip.d2 = S('circle', { r: Math.max(5, 0.3 * R), 'class': 'dot s2' }, strip.hover);
    strip.d1 = S('circle', { r: Math.max(5, 0.3 * R), 'class': 'dot s1' }, strip.hover);
    strip.geo = { m: m, pw: pw, ph: ph, W: W, HT: HT, R: R };
    strip.y = y;

    svg.addEventListener('pointermove', function (e) {
      strip.hoverX = e.clientX - svg.getBoundingClientRect().left;
      drawStrip();
    });
    svg.addEventListener('pointerleave', function () { strip.hoverX = null; drawStrip(); });
    svg.addEventListener('focus', function () { strip.focus = true; if (strip.hoverX == null) { strip.hoverX = m.l + pw; } drawStrip(); });
    svg.addEventListener('blur', function () { strip.focus = false; strip.hoverX = null; drawStrip(); });
    svg.addEventListener('keydown', function (e) {
      var step = e.key === 'ArrowLeft' ? -1 : e.key === 'ArrowRight' ? 1 : 0;
      if (!step) { return; }
      e.preventDefault();
      var hx = (strip.hoverX == null ? m.l + pw : strip.hoverX) + step * pw / (e.shiftKey ? 12 : 120);
      strip.hoverX = Math.max(m.l, Math.min(m.l + pw, hx));
      drawStrip();
    });
    strip.ready = true;
    drawStrip();
  }
  function drawStrip() {
    if (!strip.ready) { return; }
    var g = strip.geo, m = g.m, y = strip.y;
    var right = rows.length ? rows[rows.length - 1][0] : 0, left = right - win;
    function x(t) { return m.l + (t - left) / win * g.pw; }
    function yc(v) { return y(Math.max(Y0 - 1, Math.min(Y1 + 1, v))).toFixed(1); }
    var d1 = '', d2 = '', pen1 = false, pen2 = false, anyEnc = false, i, r, px;
    for (i = 0; i < rows.length; i++) {
      r = rows[i];
      if (r[0] < left - 0.5) { continue; }
      px = x(r[0]).toFixed(1);
      if (r[3]) { pen1 = false; pen2 = false; }
      if (r[1] == null) { pen1 = false; } else { d1 += (pen1 ? 'L' : 'M') + px + ' ' + yc(r[1]); pen1 = true; }
      if (r[2] == null) { pen2 = false; } else { d2 += (pen2 ? 'L' : 'M') + px + ' ' + yc(r[2]); pen2 = true; anyEnc = true; }
    }
    strip.p1.setAttribute('d', d1);
    strip.p2.setAttribute('d', d2);
    $('leg2').className = 'item' + (anyEnc ? '' : ' off');

    strip.marks.textContent = '';
    var lastLabel = -1e9;
    view.marks.forEach(function (k) {
      if (!rows.length || k.tl < left || k.tl > right) { return; }
      var mx = x(k.tl);
      S('line', { x1: mx, x2: mx, y1: m.t - 0.3 * g.R, y2: m.t + g.ph, 'class': 'markl' }, strip.marks);
      if (mx - lastLabel > 5 * g.R) {
        var anchor = mx > g.W - m.r - 2.5 * g.R ? 'end' : mx < m.l + 2.5 * g.R ? 'start' : 'middle';
        S('text', { x: mx, y: m.t - 0.6 * g.R, 'text-anchor': anchor, 'class': 'ann' }, strip.marks, 'contact');
        lastLabel = mx;
      }
    });

    var best = -1;
    if (strip.hoverX != null && rows.length) {
      var bd = 1e9;
      for (i = rows.length - 1; i >= 0; i--) {
        if (rows[i][0] < left) { break; }
        var dd = Math.abs(x(rows[i][0]) - strip.hoverX);
        if (dd < bd) { bd = dd; best = i; }
      }
    }
    if (best < 0) { strip.hover.setAttribute('visibility', 'hidden'); tip.hidden = true; return; }
    r = rows[best];
    var hx = x(r[0]);
    strip.cross.setAttribute('x1', hx); strip.cross.setAttribute('x2', hx);
    [[strip.d1, r[1]], [strip.d2, r[2]]].forEach(function (p) {
      var inside = p[1] != null && p[1] >= Y0 && p[1] <= Y1;
      p[0].setAttribute('visibility', inside ? 'inherit' : 'hidden');
      if (inside) { p[0].setAttribute('cx', hx); p[0].setAttribute('cy', y(p[1])); }
    });
    strip.hover.setAttribute('visibility', 'visible');
    tip.textContent = '';
    H('div', 'tip-h', tip, right - r[0] < 0.005 ? 'now' : '−' + (right - r[0]).toFixed(2) + ' s');
    [['s1', r[1], 'estimate'], ['s2', r[2], 'encoder']].forEach(function (p) {
      if (p[0] === 's2' && !anyEnc) { return; }
      var row = H('div', 'tip-r', tip);
      H('span', 'key ' + p[0], row);
      H('strong', null, row, p[1] == null ? 'no value' : fmt(p[1], 3) + ' rad');
      H('span', 'tip-l', row, p[2]);
    });
    tip.hidden = false;
    var tw = tip.offsetWidth, tl = hx + 12;
    if (tl + tw > g.W) { tl = hx - 12 - tw; }
    tip.style.left = Math.max(0, tl) + 'px';
    tip.style.top = (m.t + 6) + 'px';
  }
  function queueDraw() {
    if (drawQueued) { return; }
    drawQueued = true;
    requestAnimationFrame(function () { drawQueued = false; drawStrip(); });
  }

  /* ---- status line and staleness ---------------------------------------------------------------------------- */
  function renderStatus() {
    var now = performance.now();
    var wasStale = stale;
    stale = !serverUp || lastData == null || now - lastData > STALE_MS;
    var parts = [];
    if (!serverUp) { parts.push('display server not answering'); }
    else {
      if (link.label) { parts.push(link.label); }
      if (link.text) { parts.push(link.text); }
      if (lastData == null) { parts.push('no data yet'); }
      else if (stale) { parts.push('no data for ' + Math.floor((now - lastData) / 1000) + ' s'); }
      else { parts.push('data ' + ((now - lastData) / 1000).toFixed(1) + ' s ago'); }
    }
    setText($('statustext'), parts.join(' · '));
    $('led').className = 'led ' + (stale ? 'bad' : 'ok');
    if (stale !== wasStale) { $('page').className = 'page' + (stale ? ' stale' : ''); }
    renderState();
  }

  /* ---- stream ----------------------------------------------------------------------------------------------- */
  function prune() {
    if (!rows.length) { return; }
    var cut = rows[rows.length - 1][0] - win - 2, n = 0;
    while (n < rows.length && rows[n][0] < cut) { n++; }
    if (n > 200) { rows.splice(0, n); }
  }
  function handle(msg) {
    if (!msg || typeof msg !== 'object') { return; }
    if (msg.k === 'r') {
      rows.push([msg.tl, msg.la, msg.enc, msg.brk]);
      cur = msg;
      lastData = performance.now();
      prune();
    } else if (msg.k === 'v') {
      view = msg.view;
      lastData = performance.now();
      renderVerdict(); renderHistory();
    } else if (msg.k === 's') {
      link = msg.link;
    } else if (msg.k === 'init') {
      win = msg.window || 12;
      rows = msg.rows || [];
      cur = msg.cur;
      view = msg.view;
      link = msg.link;
      lastData = msg.age == null ? null : performance.now() - msg.age * 1000;
      buildStrip(); renderVerdict(); renderHistory();
    }
  }
  function connect() {
    var es = new EventSource('events');
    es.onopen = function () { serverUp = true; renderStatus(); };
    es.onerror = function () { serverUp = false; renderStatus(); };     /* the browser retries by itself */
    es.onmessage = function (e) {
      var batch;
      try { batch = JSON.parse(e.data); } catch (err) { return; }
      if (!Array.isArray(batch)) { batch = [batch]; }
      serverUp = true;
      for (var i = 0; i < batch.length; i++) {
        try { handle(batch[i]); } catch (err2) { /* one bad message must not stop the display */ }
      }
      renderTiles(); renderStatus(); queueDraw();
    };
  }

  var resizeQueued = false;
  function onResize() {
    if (resizeQueued) { return; }
    resizeQueued = true;
    requestAnimationFrame(function () { resizeQueued = false; fitWord(); drawScale(); buildStrip(); });
  }
  window.addEventListener('resize', onResize);
  if (window.ResizeObserver) {
    var ro = new ResizeObserver(onResize);
    ro.observe($('strip')); ro.observe($('scale'));
  }
  renderVerdict(); renderHistory(); renderTiles(); renderStatus(); buildStrip();
  setInterval(renderStatus, 250);
  connect();
})();
</script>
</body>
</html>
"""
def page_bytes(rigid_limit, soft_limit):
    """The page with the class limits of the firmware it is watching (the firmware decides the class; the
    page only draws where the limits are)."""
    return PAGE.replace("__RIGID__", "%g" % rigid_limit).replace("__SOFT__", "%g" % soft_limit).encode("utf-8")


PAGE_BYTES = page_bytes(3.0, 10.0)


if __name__ == "__main__":
    main()
