#!/usr/bin/env python3
"""Check the light controller's partition table (pico/config/light_pt.json).

Builds it with picotool and decodes the PARTITION_TABLE block, then checks the
layout the firmware and scripts rely on: slot A at 0x2000 and slot B at
0xF2000 (scripts/flash_light.sh writes those), 960 KB each, B linked to A,
nothing overlapping the partition table or the settings sector at 0x1FF000,
and everything inside the light controller's 2 MB flash.
"""
import os, struct, subprocess, sys, tempfile

picotool, json_path = sys.argv[1], sys.argv[2]
with tempfile.TemporaryDirectory() as d:
    out = os.path.join(d, "pt.bin")
    subprocess.run([picotool, "partition", "create", json_path, out], check=True, capture_output=True)
    b = open(out, "rb").read()

w = struct.unpack("<%dI" % (len(b) // 4), b[: len(b) // 4 * 4])
assert w[0] == 0xFFFFDED3, "no block marker"
# PARTITION_TABLE item: header (type 0x0a), unpartitioned permissions, then per
# partition: permissions_and_location, permissions_and_flags, [ids], [name]...
i = 1
while (w[i] & 0x7F) != 0x0A:
    i += ((w[i] >> 8) & 0xFF) if not (w[i] & 0x80) else ((w[i] >> 8) & 0xFFFF)
count = (w[i] >> 24) & 0xFF
j = i + 2
parts = []
for _ in range(count):
    loc, flags = w[j], w[j + 1]
    j += 2
    first, last = loc & 0x1FFF, (loc >> 13) & 0x1FFF
    if flags & (1 << 0):  # HAS_ID: two id words
        j += 2
    j += (flags >> 7) & 0x3  # extra family ids
    if flags & (1 << 12):  # HAS_NAME: length-prefixed, word padded
        name_len = w[j] & 0x7F
        j += (1 + name_len + 3) // 4
    parts.append((first * 4096, (last + 1) * 4096, flags))

fails = []
def check(cond, msg):
    print(("ok   " if cond else "FAIL ") + msg)
    if not cond:
        fails.append(msg)

check(count == 2, "two partitions (%d)" % count)
(a0, a1, af), (b0, b1, bf) = parts[0], parts[1]
check((a0, a1) == (0x2000, 0xF2000), "slot A 0x%x-0x%x" % (a0, a1))
check((b0, b1) == (0xF2000, 0x1E2000), "slot B 0x%x-0x%x" % (b0, b1))
check(a1 - a0 == b1 - b0 == 960 * 1024, "both slots 960 KB")
check(((bf >> 1) & 0x3) == 1 and ((bf >> 3) & 0xF) == 0, "B is linked to A as its A/B partner")
check(a0 >= 0x1000, "partition table sector free")
cfg = 0x1FF000
check(not (a0 <= cfg < a1) and not (b0 <= cfg < b1), "settings sector 0x1FF000 outside both slots")
check(b1 <= 2 * 1024 * 1024 and cfg + 4096 <= 2 * 1024 * 1024, "fits the RP2354A's 2 MB flash")
sys.exit(1 if fails else 0)
