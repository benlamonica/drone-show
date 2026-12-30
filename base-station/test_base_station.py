#!/usr/bin/env python3
"""Bench test with a pretend NEO-M8P on a pseudo-terminal; needs pyserial.

If STR2STR points at a str2str binary, the caster is tested end to end too.
    STR2STR=/usr/local/bin/str2str python3 -m unittest -v
"""
import base64
import os
import pty
import socket
import struct
import subprocess
import sys
import tempfile
import threading
import time
import tty
import unittest

import configure_base as cb

HERE = os.path.dirname(os.path.abspath(__file__))
ECEF = (1130000.1234, -4830000.5678, 3994000.0042)  # made up


class FakeM8P(threading.Thread):
    """Answers the handful of UBX messages configure_base.py uses."""

    def __init__(self, refuse=()):
        super().__init__(daemon=True)
        self.fd, slave = pty.openpty()
        tty.setraw(slave)
        self.slave, self.path = slave, os.ttyname(slave)
        self.tmode = cb.tmode_payload(cb.DISABLED)
        self.valid = self.active = False
        self.rates, self.surveys, self.refuse = {}, 0, refuse
        self.start()

    def run(self):
        buf = b""
        while True:
            try:
                buf += os.read(self.fd, 4096)
            except OSError:
                return
            while len(buf) >= 8 and len(buf) >= (n := struct.unpack_from("<H", buf, 4)[0] + 8):
                raw, buf = buf[:n], buf[n:]
                assert cb.frame(raw[2], raw[3], raw[6:-2]) == raw
                self.handle(raw[2], raw[3], raw[6:-2])

    def send(self, *a):
        # Real receivers mix other traffic in with the answers.
        os.write(self.fd, b"$GNGGA,,*00\r\n\xb5" + cb.frame(*a))

    def handle(self, cls, mid, p):
        if (cls, mid) == (0x0A, 0x04):
            self.send(cls, mid, b"EXT CORE 3.01".ljust(30, b"\0") + b"00080000".ljust(10, b"\0")
                      + b"FWVER=HPG 1.40REF".ljust(30, b"\0") + b"MOD=NEO-M8P-2".ljust(30, b"\0"))
        elif (cls, mid) == (0x06, 0x71) and not p:
            self.send(cls, mid, self.tmode)
        elif (cls, mid) == (0x01, 0x3B):
            cm = [int(v * 100) for v in ECEF]
            hp = [round(v * 10000) - c * 100 for v, c in zip(ECEF, cm)]
            self.send(cls, mid, struct.pack("<B3xIIiiibbbBIIBB2x", 0, 0, 601, *cm, *hp, 0,
                                            14321, 600, self.valid, self.active))
        elif (cls, mid) in self.refuse:
            self.send(0x05, 0x00, bytes((cls, mid)))
        else:
            if (cls, mid) == (0x06, 0x71):
                self.tmode = p
                if struct.unpack_from("<H", p, 2)[0] == cb.SURVEY:
                    self.surveys, self.active = self.surveys + 1, True
            elif (cls, mid) == (0x06, 0x01):
                self.rates[p[0], p[1]] = p[2]
            self.send(0x05, 0x01, bytes((cls, mid)))


class Setup(unittest.TestCase):
    def setUp(self):
        self.dir = tempfile.TemporaryDirectory()
        self.addCleanup(self.dir.cleanup)
        self.pos = os.path.join(self.dir.name, "base-position")

    def run_tool(self, gps, *args, ok=True):
        r = subprocess.run([sys.executable, os.path.join(HERE, "configure_base.py"), *args,
                            "--port", gps.path, "--position-file", self.pos],
                           capture_output=True, text=True, timeout=60)
        self.assertEqual(r.returncode == 0, ok, r.stdout + r.stderr)
        return r.stdout + r.stderr

    def test_first_start_surveys_and_sets_messages(self):
        gps = FakeM8P()
        self.run_tool(gps)
        self.assertEqual(struct.unpack_from("<II", gps.tmode, 24), (600, 15000))
        self.assertEqual({k[1] for k, v in gps.rates.items() if k[0] == 0xF5 and v == 1}, {0x05, 0x4D, 0x57, 0xE6})
        self.assertEqual([v for k, v in gps.rates.items() if k[0] == 0xF0], [0] * 6)

    def test_restart_keeps_the_survey(self):
        gps = FakeM8P()
        self.run_tool(gps)
        self.assertIn("running", self.run_tool(gps))
        gps.active, gps.valid = False, True
        self.assertIn("finished", self.run_tool(gps))
        self.assertEqual(gps.surveys, 1)

    def test_saved_position_round_trip(self):
        gps = FakeM8P()
        self.assertIn("isn't finished", self.run_tool(gps, "save-position", ok=False))
        gps.valid = True
        self.run_tool(gps, "save-position")
        other = FakeM8P()
        self.run_tool(other)
        flags = struct.unpack_from("<H", other.tmode, 2)[0]
        self.assertEqual((flags, other.surveys), (cb.FIXED, 0))
        cm, hp = struct.unpack_from("<iii", other.tmode, 4), struct.unpack_from("<bbb", other.tmode, 16)
        for want, c, h in zip(ECEF, cm, hp):
            self.assertAlmostEqual(want, c / 100 + h / 10000, places=4)
        self.assertEqual(struct.unpack_from("<I", other.tmode, 20)[0], 14321)
        self.assertIn("Already", self.run_tool(other))

    def test_bad_position_file_stops(self):
        for text in ("51.5 -0.1 20 1", "1 2 3", "x y z 1"):
            with open(self.pos, "w") as f:
                f.write(text)
            self.assertIn("ERROR", self.run_tool(FakeM8P(), ok=False))

    def test_refusal_is_an_error(self):
        self.assertIn("refused", self.run_tool(FakeM8P(refuse={(0x06, 0x71)}), ok=False))


@unittest.skipUnless(os.environ.get("STR2STR"), "set STR2STR to a str2str binary")
class Caster(unittest.TestCase):
    def start(self, gps, password="secret-1"):
        with socket.socket() as s:
            s.bind(("127.0.0.1", 0))
            self.port = s.getsockname()[1]
        env = dict(os.environ, CASTER_USER="rover", CASTER_PASSWORD=password, CASTER_PORT=str(self.port),
                   GNSS_DEVICE=gps.path.removeprefix("/dev/"),
                   PATH=os.path.dirname(os.path.abspath(os.environ["STR2STR"])) + ":" + os.environ["PATH"])
        p = subprocess.Popen([os.path.join(HERE, "run-caster.sh")], env=env, text=True,
                             stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
        self.addCleanup(p.stdout.close)
        self.addCleanup(p.wait)
        self.addCleanup(p.kill)
        return p

    def connect(self, login):
        for _ in range(50):
            try:
                s = socket.create_connection(("127.0.0.1", self.port), 5)
                break
            except OSError:
                time.sleep(0.1)
        self.addCleanup(s.close)
        s.sendall(b"GET /BASE1 HTTP/1.0\r\nUser-Agent: NTRIP test\r\nAuthorization: Basic "
                  + base64.b64encode(login) + b"\r\n\r\n")
        return s

    def test_bytes_pass_through_unchanged(self):
        gps = FakeM8P()
        p = self.start(gps)
        s = self.connect(b"rover:secret-1")
        self.assertEqual(s.recv(12), b"ICY 200 OK\r\n")
        data = bytes(range(256)) * 8
        os.write(gps.fd, data)
        got = b""
        while len(got) < len(data):
            got += s.recv(4096)
        self.assertEqual(got.removeprefix(b"\r\n")[:len(data)], data[:len(got.removeprefix(b"\r\n"))])
        self.assertIn(b"401", self.connect(b"rover:wrong").recv(100))
        t = time.monotonic()
        p.terminate()
        p.wait(10)
        self.assertLess(time.monotonic() - t, 5)
        self.assertNotIn("secret-1", p.stdout.read())

    def test_unsafe_password_is_rejected(self):
        self.assertNotEqual(self.start(FakeM8P(), "a:b@c").wait(10), 0)


if __name__ == "__main__":
    unittest.main()
