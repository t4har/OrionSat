#!/usr/bin/env python3
"""
E-Cube control: arm the parachute, check status, download the black box.

    python ecube_ctl.py --port /dev/ttyACM0 status
    python ecube_ctl.py --port /dev/ttyACM0 arm          # also: disarm, deploy, lock, reboot
    python ecube_ctl.py --port /dev/ttyACM0 log list
    python ecube_ctl.py --port /dev/ttyACM0 log dump 3   # -> blackbox/bb_00003_samples.csv, _events.csv
    python ecube_ctl.py --port /dev/ttyACM0 log dump     # the current file
    python ecube_ctl.py --port /dev/ttyACM0 log dump-all
    python ecube_ctl.py --port /dev/ttyACM0 log erase

Close the viewer first: only one program can use the serial port.
`deploy` moves the servo immediately. Keep hands clear of the latch.
"""
import argparse
import csv
import os
import sys
import time

SAMPLE_FIELDS = "t_ms,ax,ay,az,gx,gy,gz,mx,my,mz,pres,temp,alt,hum,state".split(",")
EVENT_FIELDS = ["t_ms", "event", "state", "arg", "text"]
BOOT_FIELDS = ["t_ms", "boot", "reset", "safe_mode", "crash_streak", "build_id"]
SIMPLE = {"status": "STATUS", "arm": "ARM", "disarm": "DISARM", "deploy": "DEPLOY",
          "lock": "LOCK", "reboot": "REBOOT"}


# ------------------------------------------------------------------ parsing (pure, tested)
class Dump:
    """Collects the '!' lines of a LOG DUMP reply."""

    def __init__(self):
        self.samples, self.events, self.boots = [], [], []
        self.done = False
        self.error = None
        self.file = None
        self.records = self.skipped = 0

    def feed(self, line):
        line = line.strip()
        if not line.startswith("!"):
            return
        kind, _, rest = line[1:].partition(",")
        if kind == "S":
            vals = rest.split(",")
            if len(vals) == len(SAMPLE_FIELDS):
                self.samples.append(dict(zip(SAMPLE_FIELDS, vals)))
        elif kind == "E":
            vals = rest.split(",", len(EVENT_FIELDS) - 1)  # free text may contain commas
            if len(vals) == len(EVENT_FIELDS):
                self.events.append(dict(zip(EVENT_FIELDS, vals)))
        elif kind == "B":
            vals = rest.split(",")
            if len(vals) == len(BOOT_FIELDS):
                self.boots.append(dict(zip(BOOT_FIELDS, vals)))
        elif kind == "END":
            f, n, sk = (rest.split(",") + ["", "", ""])[:3]
            self.file, self.records, self.skipped = int(f), int(n), int(sk)
            self.done = True
        elif kind == "ERR":
            self.error = rest
            self.done = True

    def complete(self):
        """All records announced by !END arrived (nothing lost on the serial link)."""
        return self.done and self.error is None and \
            len(self.samples) + len(self.events) + len(self.boots) == self.records

    def write(self, folder, index):
        os.makedirs(folder, exist_ok=True)
        paths = []
        for name, rows, fields in (("samples", self.samples, SAMPLE_FIELDS),
                                   ("events", self.events, EVENT_FIELDS),
                                   ("boots", self.boots, BOOT_FIELDS)):
            if not rows:
                continue
            path = os.path.join(folder, f"bb_{index:05d}_{name}.csv")
            with open(path, "w", newline="") as f:
                w = csv.DictWriter(f, fieldnames=fields)
                w.writeheader()
                w.writerows(rows)
            paths.append(path)
        return paths


def summarize(dump):
    """Human summary of the flights in a dump: lift, deploy (reason, delay, height), landing."""
    lines = []
    for b in dump.boots:
        extra = f", crash streak {b['crash_streak']}" if b["crash_streak"] != "0" else ""
        lines.append(f"boot {b['boot']} at {b['t_ms']} ms (reset: {b['reset']}{extra})"
                     + ("  SAFE MODE" if b["safe_mode"] == "1" else ""))
    lifted = None
    for e in dump.events:
        t = int(e["t_ms"])
        if e["event"] == "LIFTED":
            lifted = t
        if e["event"] in ("ARMED", "DISARMED", "LIFTED", "LIFT-LOST", "DEPLOY", "LANDED", "LOCKED"):
            msg = f"{t / 1000:9.2f} s  {e['event']:<9} {e['text']}"
            if e["event"] == "DEPLOY" and lifted is not None:
                msg += f"  ({(t - lifted) / 1000:.1f} s after lift)"
            lines.append(msg)
        elif e["event"] in ("i2c-recovery", "safe-mode"):
            lines.append(f"{t / 1000:9.2f} s  {e['event']} {e['text']}")
    if dump.skipped:
        lines.append(f"{dump.skipped} corrupt bytes skipped (power loss while writing?)")
    return lines


# ------------------------------------------------------------------ serial
def open_port(port):
    import serial
    ser = serial.Serial()
    ser.port, ser.baudrate, ser.timeout = port, 460800, 0.2
    ser.dtr = ser.rts = False  # do not reset the board when the port opens
    ser.open()
    time.sleep(0.2)
    ser.reset_input_buffer()
    return ser


def send(ser, cmd):
    ser.write((cmd + "\n").encode("ascii"))
    ser.flush()


def read_lines(ser, until, timeout):
    """Yields decoded lines until until(line) is true or nothing useful arrives for `timeout` s."""
    deadline = time.time() + timeout
    while time.time() < deadline:
        raw = ser.readline()
        if not raw:
            continue
        line = raw.decode("ascii", errors="ignore").strip()
        if line.startswith(("#", "!")):
            deadline = time.time() + timeout  # the board is answering: keep waiting
            yield line
            if until(line):
                return


def simple(ser, cmd):
    send(ser, cmd)
    want = cmd.split()[0]
    ok = False
    for line in read_lines(ser, lambda l: False, 1.0):
        if line.startswith(("# status", f"# {want}", "# event", "# found", "# WARNING", "# rebooting",
                            "# unknown")):
            print(line)
            ok = True
    return ok


def dump_file(ser, index, folder):
    d = Dump()
    send(ser, f"LOG DUMP {index}" if index is not None else "LOG DUMP")
    for line in read_lines(ser, lambda l: l.startswith(("!END", "!ERR")), 3.0):
        d.feed(line)
    if d.error:
        print(f"error: {d.error}")
        return None
    if not d.done:
        print("error: no complete reply (board busy, armed, or port in use?)")
        return None
    paths = d.write(folder, d.file)
    status = "complete" if d.complete() else "INCOMPLETE (serial link dropped lines: try again)"
    print(f"file {d.file}: {d.records} records, {status}")
    for p in paths:
        print(f"  wrote {p}")
    for s in summarize(d):
        print("  " + s)
    return d


def list_files(ser):
    send(ser, "LOG LIST")
    files = []
    for line in read_lines(ser, lambda l: l.startswith(("!LIST", "!ERR")), 2.0):
        if line.startswith("!F,"):
            parts = line[3:].split(",")
            files.append(int(parts[0]))
            print(f"file {parts[0]:>5}  {int(parts[1]):>7} bytes  {parts[2] if len(parts) > 2 else ''}")
        elif line.startswith("!LIST,"):
            n, used, total = line[6:].split(",")
            print(f"{n} files, {int(used) // 1024} KB used of {int(total) // 1024} KB")
        elif line.startswith("!ERR"):
            print("error:", line[5:])
    return files


def main(argv=None):
    ap = argparse.ArgumentParser(description="E-Cube control and black-box download")
    ap.add_argument("--port", required=True, help="serial port, e.g. /dev/ttyACM0 or COM5")
    ap.add_argument("--out", default="blackbox", help="folder for downloaded CSV files")
    ap.add_argument("--yes", action="store_true", help="do not ask before LOG ERASE")
    ap.add_argument("command", nargs="+", help="status | arm | disarm | deploy | lock | reboot | log ...")
    a = ap.parse_args(argv)

    cmd = [c.lower() for c in a.command]
    ser = open_port(a.port)
    try:
        if cmd[0] in SIMPLE and len(cmd) == 1:
            return 0 if simple(ser, SIMPLE[cmd[0]]) else 1
        if cmd[0] == "log" and len(cmd) >= 2:
            if cmd[1] == "list":
                list_files(ser)
                return 0
            if cmd[1] == "dump":
                return 0 if dump_file(ser, int(cmd[2]) if len(cmd) > 2 else None, a.out) else 1
            if cmd[1] == "dump-all":
                ok = all(dump_file(ser, i, a.out) for i in list_files(ser))
                return 0 if ok else 1
            if cmd[1] == "erase":
                if not a.yes and input("Erase ALL black-box files on the board? [y/N] ").lower() != "y":
                    return 1
                send(ser, "LOG ERASE")
                for line in read_lines(ser, lambda l: l.startswith(("!ERASED", "!ERR")), 5.0):
                    if line.startswith("!"):
                        print(line[1:])
                return 0
        ap.error(f"unknown command: {' '.join(a.command)}")
    finally:
        ser.close()


if __name__ == "__main__":
    sys.exit(main())
