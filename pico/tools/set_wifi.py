#!/usr/bin/env python3
"""Manage the light controllers' Wi-Fi networks.

    python3 pico/tools/set_wifi.py list   --all
    python3 pico/tools/set_wifi.py add    --all venue-ap 'venue password'
    python3 pico/tools/set_wifi.py switch --host light12.local new-ap 'new password'
    python3 pico/tools/set_wifi.py remove --all old-ap

add     stores a network without switching to it ("save for later"): each
        board tries it whenever its current network is gone. Use it to prepare
        the fleet for a venue before its access point is up.
switch  each board tries the network for up to 30 s and keeps it only if it
        joins; otherwise it comes back. Boards that switch move to the other
        network, so this script can't see the result unless this computer is
        on it too: check with `list` from there.
remove  forgets a stored network (the built-in one always stays).

--all finds the boards from their UDP 14560 announcements. Boards whose FC is
armed are skipped. Passwords are never read back from the boards.
Standard library only.
"""
import argparse, concurrent.futures, json, os, sys, urllib.parse
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from ota_update import conn, discover, get_state

def post(host, body):
    c = conn(host, 10)
    c.request("POST", "/api/wifi", body=body, headers={"Content-Type": "application/x-www-form-urlencoded"})
    r = c.getresponse()
    return json.loads(r.read() or b"{}")

def one(host, action, ssid, password):
    try:
        st = get_state(host)
    except Exception as e:
        return host, "", "unreachable (%s)" % e.__class__.__name__
    name = st.get("hostname", "")
    wf = st.get("wifi")
    if wf is None:
        return host, name, "firmware too old for Wi-Fi settings: update it first"
    if action == "list":
        nets = ", ".join(n["ssid"] for n in wf["networks"]) or "-"
        return host, name, "on %s (%s); stored: %s; built-in: %s" % (wf["ssid"] or "-", wf["mode"], nets, wf["builtin"])
    if st["fc"]["seen"] and st["fc"]["armed"]:
        return host, name, "skipped: FC armed"
    body = urllib.parse.urlencode({"action": {"switch": "test"}.get(action, action), "ssid": ssid, "pass": password or ""})
    try:
        j = post(host, body)
    except Exception as e:
        return host, name, "failed (%s)" % e.__class__.__name__
    if not j.get("ok"):
        return host, name, "refused: %s" % j.get("error")
    return host, name, {"add": "saved for later", "switch": "trying it now", "remove": "removed"}[action]

def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("action", choices=["list", "add", "switch", "remove"])
    ap.add_argument("ssid", nargs="?", default="")
    ap.add_argument("password", nargs="?", default="")
    ap.add_argument("--all", action="store_true", help="every light controller on the network")
    ap.add_argument("--host", action="append", default=[], help="a board (IP or lightNN.local); repeatable")
    ap.add_argument("--listen", type=float, default=5.0, help="seconds to listen for announcements")
    a = ap.parse_intermixed_args()

    hosts, ssid, password = list(a.host), a.ssid, a.password
    if a.action in ("add", "switch", "remove") and not ssid:
        sys.exit("need the network name")
    if password and not 8 <= len(password) <= 63:
        sys.exit("WPA2 passwords are 8-63 characters")
    if a.all:
        hosts += [h for h in discover(a.listen) if h not in hosts]
    if not hosts:
        sys.exit("no boards: list them, or use --all")
    with concurrent.futures.ThreadPoolExecutor(max_workers=8) as ex:
        rows = list(ex.map(lambda h: one(h, a.action, ssid, password), hosts))
    w = max(len(r[0]) for r in rows)
    for h, n, r in rows:
        print("%-*s  %-14s %s" % (w, h, n, r))

if __name__ == "__main__":
    main()
