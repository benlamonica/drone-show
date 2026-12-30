#!/usr/bin/env python3
"""Set up a u-blox NEO-M8P-2 as an RTK base station, then exit.

With a saved position (see `save-position`) the receiver goes straight into
fixed mode. Without one it surveys itself in. A survey that is already running
or finished is left alone, so restarting the caster doesn't move the base.

Nothing is written to the receiver's flash: every power-up starts clean and this
script runs before each caster start.
"""
import argparse
import os
import struct
import sys
import time

POSITION_FILE = "/etc/drone-show/base-position"
RTCM = {0x05: "1005", 0x4D: "1077", 0x57: "1087", 0xE6: "1230"}
NMEA = range(0x00, 0x06)  # GGA GLL GSA GSV RMC VTG

DISABLED, SURVEY, FIXED = 0, 1, 2


class BaseError(Exception):
    pass


def frame(cls, mid, payload=b""):
    body = struct.pack("<BBH", cls, mid, len(payload)) + payload
    a = b = 0
    for c in body:
        a = (a + c) & 0xFF
        b = (b + a) & 0xFF
    return b"\xb5\x62" + body + bytes((a, b))


class Receiver:
    def __init__(self, port):
        self.port = port
        self.buf = b""

    def _next(self, deadline):
        """Next valid UBX frame as (class, id, payload), or None at the deadline."""
        while True:
            start = self.buf.find(b"\xb5\x62")
            if start < 0:
                self.buf = self.buf[-1:]
            else:
                self.buf = self.buf[start:]
                if len(self.buf) >= 8:
                    size = struct.unpack_from("<H", self.buf, 4)[0]
                    if size > 1024:
                        self.buf = self.buf[2:]
                        continue
                    if len(self.buf) >= size + 8:
                        raw = self.buf[: size + 8]
                        if frame(raw[2], raw[3], raw[6:-2]) == raw:
                            self.buf = self.buf[size + 8:]
                            return raw[2], raw[3], raw[6:-2]
                        self.buf = self.buf[2:]
                        continue
            if time.monotonic() >= deadline:
                return None
            self.buf += self.port.read(max(1, self.port.in_waiting))

    def poll(self, cls, mid, payload=b"", tries=3):
        for _ in range(tries):
            self.port.write(frame(cls, mid, payload))
            deadline = time.monotonic() + 1.5
            while (msg := self._next(deadline)) is not None:
                if msg[:2] == (cls, mid):
                    return msg[2]
        raise BaseError(f"no answer to UBX {cls:02X}-{mid:02X}")

    def set(self, cls, mid, payload, what, tries=3):
        for _ in range(tries):
            self.port.write(frame(cls, mid, payload))
            deadline = time.monotonic() + 1.5
            while (msg := self._next(deadline)) is not None:
                if msg[0] == 0x05 and msg[2][:2] == bytes((cls, mid)):
                    if msg[1] == 0x01:
                        return
                    raise BaseError(f"the receiver refused: {what}")
        raise BaseError(f"no reply to: {what}")

    def version(self):
        raw = self.poll(0x0A, 0x04)
        fields = [raw[:30], raw[30:40]] + [raw[i:i + 30] for i in range(40, len(raw), 30)]
        return [f.split(b"\0")[0].decode("ascii", "replace") for f in fields]

    def tmode(self):
        p = self.poll(0x06, 0x71)
        flags, x, y, z = struct.unpack_from("<Hiii", p, 2)
        hp = struct.unpack_from("<bbb", p, 16)
        ecef = tuple(c / 100 + h / 10000 for c, h in zip((x, y, z), hp))
        return flags & 0xFF, bool(flags & 0x100), ecef

    def survey(self):
        p = self.poll(0x01, 0x3B)
        dur, x, y, z = struct.unpack_from("<Iiii", p, 8)
        hp = struct.unpack_from("<bbb", p, 24)
        acc = struct.unpack_from("<I", p, 28)[0] / 10000
        ecef = tuple(c / 100 + h / 10000 for c, h in zip((x, y, z), hp))
        return {"seconds": dur, "ecef": ecef, "accuracy": acc,
                "valid": bool(p[36]), "active": bool(p[37])}


def tmode_payload(mode, ecef=(0, 0, 0), accuracy=0.0, min_s=0, limit_m=0.0):
    tenth_mm = [round(v * 10000) for v in ecef]
    cm = [int(v / 100) for v in tenth_mm]
    hp = [v - c * 100 for v, c in zip(tenth_mm, cm)]
    return struct.pack("<BBHiiibbbBIII8x", 0, 0, mode, *cm, *hp, 0,
                       round(accuracy * 10000), min_s, round(limit_m * 10000))


def load_position(path):
    if not os.path.exists(path):
        return None
    with open(path) as f:
        words = [w for line in f for w in line.split("#")[0].split()]
    try:
        x, y, z, acc = map(float, words)
    except ValueError:
        raise BaseError(f"{path} should hold four numbers: ECEF X, Y, Z and accuracy, in metres")
    if not 6.3e6 < (x * x + y * y + z * z) ** 0.5 < 6.4e6:
        raise BaseError(f"the position in {path} isn't on the Earth's surface")
    return (x, y, z), acc


def setup(rx, args):
    print("Receiver:", ", ".join(v for v in rx.version() if v))
    saved = load_position(args.position_file)
    mode, lla, ecef = rx.tmode()
    if saved:
        want, acc = saved
        if mode == FIXED and not lla and max(abs(a - b) for a, b in zip(want, ecef)) < 0.001:
            print("Already using the saved base position")
        else:
            rx.set(0x06, 0x71, tmode_payload(FIXED, want, acc), "fixed base position")
            print(f"Using the saved base position from {args.position_file}")
    else:
        now = rx.survey()
        if mode == SURVEY and (now["active"] or now["valid"]):
            print("Survey-in already", "finished" if now["valid"] else "running", "- left alone")
        else:
            rx.set(0x06, 0x71, tmode_payload(SURVEY, min_s=args.survey_seconds,
                                             limit_m=args.survey_accuracy), "survey-in")
            print(f"Survey-in started: at least {args.survey_seconds} s, "
                  f"to {args.survey_accuracy} m. Keep the antenna still.")
    for mid, name in RTCM.items():
        rx.set(0x06, 0x01, bytes((0xF5, mid, 1)), f"RTCM {name} on")
    for mid in NMEA:
        rx.set(0x06, 0x01, bytes((0xF0, mid, 0)), "NMEA off")
    print("Sending RTCM", " ".join(RTCM.values()))


def status(rx, args):
    print("Receiver:", ", ".join(v for v in rx.version() if v))
    mode = rx.tmode()[0]
    print("Mode:", {DISABLED: "not a base", SURVEY: "survey-in", FIXED: "fixed position"}.get(mode, mode))
    if mode == SURVEY:
        s = rx.survey()
        state = "finished" if s["valid"] else "running" if s["active"] else "not running"
        print(f"Survey: {state}, {s['seconds']} s so far, accuracy {s['accuracy']:.2f} m")


def save_position(rx, args):
    s = rx.survey()
    if not s["valid"]:
        raise BaseError(f"the survey isn't finished ({s['seconds']} s, {s['accuracy']:.2f} m so far)")
    x, y, z = s["ecef"]
    with open(args.position_file, "w") as f:
        f.write("# Base antenna position: ECEF X Y Z and accuracy, in metres\n"
                f"{x:.4f} {y:.4f} {z:.4f} {s['accuracy']:.4f}\n")
    print(f"Saved to {args.position_file} (accuracy {s['accuracy']:.2f} m)")


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("command", nargs="?", default="setup", choices=("setup", "status", "save-position"))
    ap.add_argument("--port", default="/dev/gnssbase")
    ap.add_argument("--position-file", default=POSITION_FILE)
    ap.add_argument("--survey-seconds", type=int, default=int(os.environ.get("SURVEY_SECONDS") or 600))
    ap.add_argument("--survey-accuracy", type=float, default=float(os.environ.get("SURVEY_ACCURACY_M") or 1.5))
    args = ap.parse_args()
    import serial
    try:
        with serial.Serial(args.port, 38400, timeout=0.1) as port:
            {"setup": setup, "status": status, "save-position": save_position}[args.command](Receiver(port), args)
    except (BaseError, OSError) as e:  # SerialException is an OSError
        sys.exit(f"ERROR: {e}")


if __name__ == "__main__":
    main()
