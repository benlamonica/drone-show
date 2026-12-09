#!/usr/bin/env python3
"""
Make a light controller flash like an ambulance: quick red and white strobes.

Sends MAVLink 2 LED_CONTROL (custom pattern: R, G, B, W) over UDP straight to
the light controller, one message per change. Standard library only, so it
runs with the Mac's own python3.

    python3 pico/tools/ambulance.py                       # light37.local, double strobe
    python3 pico/tools/ambulance.py --pattern wigwag --brightness 0.6
    python3 pico/tools/ambulance.py --host 192.168.50.211 --duration 30

Ctrl-C stops it and turns the light off.

Notes
- White uses the W channel, so it's a crisp white rather than R+G+B mixed.
- The board still applies its own power budget and thermal limits, whatever
  brightness you ask for.
- Close QGroundControl first. The light controller sends the drone's telemetry
  to whichever computer last sent it a packet, so with QGC open the two would
  keep taking the telemetry stream from each other. The lights still work
  either way.
- If the colour-cycle or direction mode is on, it hides any colour that is
  sent, so this script turns both off when it starts.
"""
import argparse, socket, struct, sys, time

LED_CONTROL_ID, LED_CONTROL_CRC = 186, 72
PATTERN_OFF, PATTERN_DEMO, PATTERN_DIRECTION, PATTERN_CUSTOM = 0, 250, 251, 255
PORT = 14550


def x25(data, crc=0xFFFF):
    for b in data:
        t = b ^ (crc & 0xFF)
        t = (t ^ (t << 4)) & 0xFF
        crc = ((crc >> 8) ^ (t << 8) ^ (t << 3) ^ (t >> 4)) & 0xFFFF
    return crc


class Link:
    def __init__(self, host, sysid):
        addr = socket.getaddrinfo(host, PORT, socket.AF_INET, socket.SOCK_DGRAM)[0][4]
        self.addr, self.sysid, self.seq = addr, sysid, 0
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setblocking(False)

    def led(self, pattern, data=b""):
        payload = struct.pack("<5B", self.sysid, 0, 0, pattern, len(data)) + data.ljust(24, b"\0")
        hdr = struct.pack("<BBBBBB", len(payload), 0, 0, self.seq & 0xFF, 255, 190) + \
            struct.pack("<I", LED_CONTROL_ID)[:3]
        crc = x25(bytes([LED_CONTROL_CRC]), x25(hdr + payload))
        self.sock.sendto(b"\xfd" + hdr + payload + struct.pack("<H", crc), self.addr)
        self.seq += 1
        self.drain()

    def colour(self, r, g, b, w):
        self.led(PATTERN_CUSTOM, bytes([r, g, b, w, 0]))   # last byte: fade 0 = instant

    def drain(self):
        # the board sends us the drone's telemetry; throw it away
        try:
            while True:
                self.sock.recv(2048)
        except (BlockingIOError, OSError):
            pass


RED, WHITE, OFF = "red", "white", "off"

# (colour, milliseconds)
PATTERNS = {
    # red-red, white-white: the classic modern ambulance strobe
    "double": [(RED, 60), (OFF, 60), (RED, 60), (OFF, 180),
               (WHITE, 60), (OFF, 60), (WHITE, 60), (OFF, 180)],
    "triple": [(RED, 50), (OFF, 50), (RED, 50), (OFF, 50), (RED, 50), (OFF, 150),
               (WHITE, 50), (OFF, 50), (WHITE, 50), (OFF, 50), (WHITE, 50), (OFF, 150)],
    # slow alternating, like an older light bar
    "wigwag": [(RED, 300), (WHITE, 300)],
}


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--host", default="light37.local", help="light controller name or IP")
    ap.add_argument("--sysid", type=int, default=37, help="drone ID set on the light controller")
    ap.add_argument("--pattern", choices=sorted(PATTERNS), default="double")
    ap.add_argument("--brightness", type=float, default=0.4, help="0.05 to 1.0 (default 0.4)")
    ap.add_argument("--duration", type=float, default=0, help="seconds; 0 = until Ctrl-C")
    a = ap.parse_args()

    level = max(1, min(255, round(255 * max(0.05, min(1.0, a.brightness)))))
    colours = {RED: (level, 0, 0, 0), WHITE: (0, 0, 0, level), OFF: (0, 0, 0, 0)}
    try:
        link = Link(a.host, a.sysid)
    except socket.gaierror:
        sys.exit(f"can't find {a.host}; try its IP address (shown on its web page)")

    link.led(PATTERN_DEMO, bytes([0, 0, 0]))       # colour-cycle mode off
    link.led(PATTERN_DIRECTION, bytes([0]))        # direction mode off
    print(f"{a.pattern} strobe on {a.host} ({link.addr[0]}) at {a.brightness:.0%}; Ctrl-C to stop")

    steps = PATTERNS[a.pattern]
    t_end = time.monotonic() + a.duration if a.duration > 0 else None
    next_t = time.monotonic()
    try:
        while t_end is None or time.monotonic() < t_end:
            for name, ms in steps:
                link.colour(*colours[name])
                next_t += ms / 1000.0
                # sleep most of the wait, then spin for an even beat
                while True:
                    left = next_t - time.monotonic()
                    if left <= 0:
                        break
                    time.sleep(left - 0.002 if left > 0.003 else 0)
            if next_t < time.monotonic() - 0.5:      # fell behind (laptop slept): resync
                next_t = time.monotonic()
    except KeyboardInterrupt:
        pass
    finally:
        for _ in range(3):                           # UDP can drop one; make sure it's off
            link.colour(0, 0, 0, 0)
            time.sleep(0.05)
        print("\nlight off")


if __name__ == "__main__":
    main()
