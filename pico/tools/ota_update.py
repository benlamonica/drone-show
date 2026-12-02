#!/usr/bin/env python3
"""Update light controllers' firmware over Wi-Fi.

    python3 pico/tools/ota_update.py build/pico/light_bridge_ota.bin --all
    python3 pico/tools/ota_update.py build/pico/light_bridge_ota.bin light12.local 192.168.50.211

--all finds every light controller on the network from the announcements
they broadcast on UDP 14560 (listens for --listen seconds). Boards whose FC
is armed are skipped. Each board writes the image to its spare slot, reboots
into it, and keeps it only if it starts up and joins Wi-Fi; otherwise it rolls
back on its own. This script waits for each board to come back and reports
which version it ended up running. Standard library only.
"""
import argparse, concurrent.futures, hashlib, http.client, json, socket, struct, sys, time

def discover(seconds):
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    if hasattr(socket, "SO_REUSEPORT"):
        s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEPORT, 1)
    s.bind(("", 14560))
    s.settimeout(0.3)
    found, end = {}, time.time() + seconds
    while time.time() < end:
        try:
            d, a = s.recvfrom(64)
        except socket.timeout:
            continue
        if len(d) == 30 and d[:4] == b"LBH1":
            mac = ":".join("%02x" % b for b in d[4:10])
            found[mac] = a[0]
    return sorted(found.values(), key=lambda ip: tuple(int(x) for x in ip.split(".")))

def conn(host, timeout):
    h, _, p = host.partition(":")
    return http.client.HTTPConnection(h, int(p or 80), timeout=timeout)

def get_state(host, timeout=4):
    c = conn(host, timeout)
    c.request("GET", "/api/state")
    r = c.getresponse()
    return json.loads(r.read())

def update(host, image, digest, downgrade, wait_s):
    row = {"host": host, "result": "", "before": "", "after": ""}
    try:
        st = get_state(host)
    except Exception as e:
        row["result"] = "unreachable (%s)" % e.__class__.__name__
        return row
    row["name"] = st.get("hostname", "")
    row["before"] = "%s %s" % (st["ota"]["slot"], st["ota"]["version"])
    if st["fc"]["seen"] and st["fc"]["armed"]:
        row["result"] = "skipped: FC armed"
        return row
    if st["ota"]["slot"] == "none":
        row["result"] = "not partitioned: install over SWD once (scripts/flash_light.sh)"
        return row
    try:
        c = conn(host, 60)
        c.request("POST", "/api/ota" + ("?downgrade=1" if downgrade else ""), body=image,
                  headers={"X-Image-SHA256": digest, "Content-Type": "application/octet-stream"})
        r = c.getresponse()
        j = json.loads(r.read() or b"{}")
    except Exception as e:
        row["result"] = "upload failed (%s): nothing changed" % e.__class__.__name__
        return row
    if not j.get("ok"):
        row["result"] = "refused: %s" % j.get("error")
        return row
    new = j.get("version") or None      # None: accept any version change
    old_version = st["ota"]["version"]
    end = time.time() + wait_s
    time.sleep(3)
    while time.time() < end:
        try:
            st = get_state(host, timeout=2)
        except Exception:
            time.sleep(1)
            continue
        o = st["ota"]
        row["after"] = "%s %s" % (o["slot"], o["version"])
        if not o["trial"] and (o["version"] == new or (new is None and o["version"] != old_version)):
            row["result"] = "updated"
            return row
        if o["version"] == old_version and "rolled back" in o.get("last", ""):
            row["result"] = "ROLLED BACK: new image did not confirm"
            return row
        time.sleep(1)
    row["result"] = "no confirmation within %d s" % wait_s
    return row

def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("image", help="light_bridge_ota.bin")
    ap.add_argument("hosts", nargs="*", help="IP addresses or lightNN.local names")
    ap.add_argument("--all", action="store_true", help="discover light controllers on the network")
    ap.add_argument("--listen", type=float, default=5.0, help="seconds to listen for announcements")
    ap.add_argument("--parallel", type=int, default=4, help="boards updated at once")
    ap.add_argument("--downgrade", action="store_true", help="allow installing an older version")
    ap.add_argument("--wait", type=int, default=60, help="seconds to wait for each board to confirm")
    a = ap.parse_args()

    image = open(a.image, "rb").read()
    if a.image.endswith(".uf2") or image[:4] == b"UF2\n":
        sys.exit("give the .bin (light_bridge_ota.bin), not a .uf2")
    digest = hashlib.sha256(image).hexdigest()
    hosts = list(a.hosts)
    if a.all:
        hosts += [h for h in discover(a.listen) if h not in hosts]
    if not hosts:
        sys.exit("no hosts: list them, or use --all")
    print("updating %d board(s) with %s (%d bytes, sha256 %s...)" % (len(hosts), a.image, len(image), digest[:12]))
    with concurrent.futures.ThreadPoolExecutor(max_workers=max(1, a.parallel)) as ex:
        rows = list(ex.map(lambda h: update(h, image, digest, a.downgrade, a.wait), hosts))
    w = max(len(r["host"]) for r in rows)
    print("\n%-*s  %-14s %-12s %-12s %s" % (w, "host", "name", "before", "after", "result"))
    for r in rows:
        print("%-*s  %-14s %-12s %-12s %s" % (w, r["host"], r.get("name", ""), r["before"], r["after"], r["result"]))
    sys.exit(0 if all(r["result"] in ("updated",) or r["result"].startswith("skipped") for r in rows) else 1)

if __name__ == "__main__":
    main()
