#!/usr/bin/env python3
"""Check the RTK board's serial link against ArduPilot itself, in SITL.

    pico/tools/sitl_fclink.py --sitl ~/ardupilot/build/sitl/bin/arducopter \
                              --board build/host/fclink_sitl

Starts the board's software (test/fclink_sitl.c) and ArduPilot, with the board
on ArduPilot's GPS port. Plays the ground station: takes the simulated base's
RTCM3, sends it as GPS_RTCM_DATA, and reads GPS_RAW_INT back. Passes if
ArduPilot reports an RTK fix at the simulated position. Needs pymavlink.

--gps-type 14 shows why the board does not use MAVLink GPS_INPUT: ArduPilot
then has no port to pass corrections to.
"""
import argparse
import math
import os
import socket
import subprocess
import sys
import tempfile
import time

os.environ["MAVLINK20"] = "1"
from pymavlink import mavutil  # noqa: E402


def frames(buf):
    """Split complete RTCM3 messages off the front of a bytearray."""
    while len(buf) >= 3:
        if buf[0] != 0xD3:
            del buf[0]
            continue
        n = ((buf[1] & 3) << 8 | buf[2]) + 6
        if len(buf) < n:
            return
        yield bytes(buf[:n])
        del buf[:n]


def connect(port, deadline=10):
    end = time.time() + deadline
    while True:
        try:
            return socket.create_connection(("127.0.0.1", port), 1)
        except OSError:
            if time.time() > end:
                raise
            time.sleep(0.1)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--sitl", required=True)
    ap.add_argument("--board", required=True)
    ap.add_argument("--seconds", type=int, default=40)
    ap.add_argument("--gps-type", type=int, default=5)
    a = ap.parse_args()
    sitl, board = os.path.abspath(a.sitl), os.path.abspath(a.board)
    gps_port, base_port = 17610, 17611

    with tempfile.TemporaryDirectory() as d:
        with open(f"{d}/p.parm", "w") as f:
            f.write(f"GPS1_TYPE {a.gps_type}\nGPS_AUTO_CONFIG 0\nSERIAL3_PROTOCOL 5\nSERIAL3_BAUD 115\n")
        out = open(f"{d}/board.txt", "w+")
        procs = [subprocess.Popen([board, str(gps_port), str(base_port), str(a.seconds)], stdout=out)]
        try:
            base = connect(base_port)
            base.setblocking(False)
            procs.append(subprocess.Popen(
                [sitl, "--model", "quad", "--defaults", f"{d}/p.parm", "--wipe",
                 f"--serial3=tcpclient:127.0.0.1:{gps_port}"],
                cwd=d, stdout=subprocess.DEVNULL, stderr=subprocess.STDOUT))
            for _ in range(50):
                try:
                    mav = mavutil.mavlink_connection("tcp:127.0.0.1:5760", source_system=255)
                    break
                except OSError:
                    time.sleep(0.2)
            mav.wait_heartbeat(timeout=20)
            mav.mav.command_long_send(mav.target_system, 1, mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL, 0,
                                      mavutil.mavlink.MAVLINK_MSG_ID_GPS_RAW_INT, 200000, 0, 0, 0, 0, 0)
            buf, seq, sent, seen, last = bytearray(), 0, 0, [], None
            end = time.time() + a.seconds + 3
            while time.time() < end and procs[0].poll() is None:
                try:
                    buf += base.recv(4096)
                except BlockingIOError:
                    pass
                for m in frames(buf):
                    parts = [m[i:i + 180] for i in range(0, len(m), 180)]
                    for i, p in enumerate(parts):
                        flags = seq << 3 | (i << 1 | 1 if len(parts) > 1 else 0)
                        mav.mav.gps_rtcm_data_send(flags, len(p), p.ljust(180, b"\0"))
                    seq = (seq + 1) % 32
                    sent += 1
                g = mav.recv_match(type="GPS_RAW_INT", blocking=True, timeout=0.05)
                if g:
                    last = g
                    if not seen or seen[-1] != g.fix_type:
                        seen.append(g.fix_type)
        finally:
            for p in procs:
                p.terminate()
                p.wait()
        out.seek(0)
        text = out.read()

    print(text, end="")
    names = {0: "no GPS", 1: "no fix", 2: "2D", 3: "3D", 4: "DGPS", 5: "RTK float", 6: "RTK fixed"}
    print(f"ArduPilot saw: {' -> '.join(names[x] for x in seen)}; {sent} corrections sent to it")
    if not last or last.fix_type != 6:
        sys.exit("FAIL: ArduPilot never ended on an RTK fix")
    lat, lon, alt = map(float, text.split("TRUTH ")[1].split("\n")[0].split())
    north = (last.lat / 1e7 - lat) * 111132.0
    east = (last.lon / 1e7 - lon) * 111320.0 * math.cos(math.radians(lat))
    up = last.alt / 1000 - alt
    print(f"error N {north:+.3f} E {east:+.3f} U {up:+.3f} m; sats {last.satellites_visible}, "
          f"HDOP {last.eph / 100}, h_acc {last.h_acc} mm, v_acc {last.v_acc} mm")
    if max(abs(north), abs(east), abs(up)) > 0.05:
        sys.exit("FAIL: position is off by more than 5 cm")
    print("PASS")


if __name__ == "__main__":
    main()
