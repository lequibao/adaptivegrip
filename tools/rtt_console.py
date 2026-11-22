#!/usr/bin/env python3
"""Console for the AdaptiveGrip firmware through the board's own J-Link (RTT), no USB-UART adapter needed.

The firmware mirrors its UART console (CSV telemetry + commands) on RTT channel 0. This script starts
J-Link Commander attached to the running target (no reset, no halt), connects to its RTT telnet port and
relays text both ways.

  python tools/rtt_console.py                        interactive: type commands, Ctrl+C to quit
  python tools/rtt_console.py -c status -c params    send commands, print the replies, exit
  python tools/rtt_console.py -c "telemetry on" -t 5 --log run.csv

Always pass the probe serial (default: the FPB-RA6T3 on this bench) so another J-Link on the same PC is never
touched.
"""
import argparse
import os
import shutil
import socket
import subprocess
import sys
import tempfile
import threading
import time

DEFAULT_SERIAL = "1088415565"
DEFAULT_DEVICE = "R7FA6T3BB"
JLINK_CANDIDATES = [
    r"C:\Program Files\SEGGER\JLink_V872\JLink.exe",
    r"C:\Program Files\SEGGER\JLink\JLink.exe",
    r"C:\Program Files\SEGGER\JLink_V844\JLink.exe",
]


def find_jlink(explicit):
    if explicit:
        return explicit
    for path in JLINK_CANDIDATES:
        if os.path.isfile(path):
            return path
    found = shutil.which("JLink.exe") or shutil.which("JLinkExe")
    if not found:
        sys.exit("JLink.exe not found; pass --jlink <path>")
    return found


def start_jlink(args):
    cmd = [
        find_jlink(args.jlink),
        "-USB", args.serial,
        "-device", args.device,
        "-if", "SWD",
        "-speed", "4000",
        "-autoconnect", "1",
        "-NoGui", "1",
        "-RTTTelnetPort", str(args.port),
    ]
    # stdin stays open so Commander sits at its prompt (target keeps running) until we send "qc".
    # Its output goes to a file: Commander buffers when writing to a pipe, so a pipe cannot be read live.
    log = tempfile.NamedTemporaryFile(mode="w+", suffix=".jlink.log", delete=False)
    proc = subprocess.Popen(cmd, stdin=subprocess.PIPE, stdout=log, stderr=subprocess.STDOUT, text=True)
    # Attach explicitly (no reset, no halt) and tell the probe where the RA6T3's RAM is so it finds the RTT block.
    proc.stdin.write("connect\nexec SetRTTSearchRanges 0x20000000 0xA000\n")
    proc.stdin.flush()
    return proc, log.name


def read_log(path):
    try:
        with open(path, "r", errors="replace") as handle:
            return handle.read()
    except OSError:
        return ""


def open_telnet(proc, port, timeout_s):
    """Commander only flushes its log when it exits, so the RTT port opening is the sign that it is up."""
    deadline = time.time() + timeout_s
    while time.time() < deadline and proc.poll() is None:
        try:
            return socket.create_connection(("127.0.0.1", port), timeout=1.0)
        except OSError:
            time.sleep(0.2)
    return None


def pump(sock, stop, sink, counter):
    sock.settimeout(0.2)
    while not stop.is_set():
        try:
            data = sock.recv(4096)
        except socket.timeout:
            continue
        except OSError:
            break
        if not data:
            break
        counter[0] += len(data)
        text = data.decode("ascii", errors="replace")
        sys.stdout.write(text)
        sys.stdout.flush()
        if sink:
            sink.write(text)
            sink.flush()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("-c", "--command", action="append", default=[], help="command to send (repeatable); omit for interactive")
    ap.add_argument("-t", "--time", type=float, default=1.0, help="seconds to listen after the last command (batch mode)")
    ap.add_argument("--gap", type=float, default=0.3, help="seconds between commands (batch mode)")
    ap.add_argument("--log", help="also append everything received to this file")
    ap.add_argument("--serial", default=DEFAULT_SERIAL, help="J-Link serial number (default %(default)s)")
    ap.add_argument("--device", default=DEFAULT_DEVICE)
    ap.add_argument("--port", type=int, default=19021, help="local RTT telnet port")
    ap.add_argument("--jlink", help="path to JLink.exe")
    args = ap.parse_args()

    proc, log_path = start_jlink(args)
    sock = None
    sink = open(args.log, "a", newline="") if args.log else None
    stop = threading.Event()
    counter = [0]
    failed = False
    try:
        sock = open_telnet(proc, args.port, 30.0)
        if sock is None:
            failed = True
            raise KeyboardInterrupt
        thread = threading.Thread(target=pump, args=(sock, stop, sink, counter), daemon=True)
        thread.start()
        time.sleep(1.0)   # let the probe locate the RTT control block

        if args.command:
            for command in args.command:
                sock.sendall((command + "\r\n").encode("ascii"))
                time.sleep(args.gap)
            time.sleep(args.time)
        else:
            sys.stderr.write("[rtt console: type commands, Ctrl+C to quit]\n")
            for line in sys.stdin:
                sock.sendall((line.rstrip("\r\n") + "\r\n").encode("ascii"))
    except KeyboardInterrupt:
        pass
    finally:
        stop.set()
        if sock:
            sock.close()
        if sink:
            sink.close()
        try:
            proc.stdin.write("qc\n")
            proc.stdin.flush()
            proc.wait(timeout=5)
        except Exception:
            proc.kill()
        if failed or counter[0] == 0:
            sys.stderr.write("\n[nothing received over RTT; J-Link Commander said:]\n" + read_log(log_path) + "\n")
        try:
            os.remove(log_path)
        except OSError:
            pass
    if failed or counter[0] == 0:
        sys.exit(1)


if __name__ == "__main__":
    main()
