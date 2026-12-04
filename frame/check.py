"""Design checks for the frame. Run after frame.py:  python check.py

* no downward faces steeper than 45 deg in print orientation (web regions
  that print with 0 bottom layers are left out)
* no overlaps between assembled parts
* the worst-case battery slides out; the light board stops with J1/J4 under the
  chamber floor slots, is held by the diffuser, and slides out the chamber end
* every diffuser vent slot goes through its wall
* hub: bay nut pockets inside the ring, one solid, USB windows open, arm
  clamp slits run the full length of the ears
* motor screws reachable up each leg with a 3 mm driver shank
* GPS board space clears the hub, arms, pods, bay and top shell
* the cross brace fits inside the top shell
* arms and legs: one loop per layer; ground clearance
"""
import itertools
import math

import numpy as np
from build123d import Align, Box, Cylinder, Pos, Rot, Vector

import frame as f

ok = True


def fail(msg):
    global ok
    ok = False
    print("FAIL", msg)


# ---- overhangs (print orientation)
pp = f.print_parts()
for name, (p, n, how) in pp.items():
    if "web_region" in how:      # web-printed region: 0 bottom/top, no surfaces of its own
        p = p - how["web_region"]
    verts, faces = p.tessellate(0.02, 0.2)
    v = np.array([(q.X, q.Y, q.Z) for q in verts])
    t = v[np.array(faces)]
    nrm = np.cross(t[:, 1] - t[:, 0], t[:, 2] - t[:, 0])
    area = np.linalg.norm(nrm, axis=1) / 2
    nz = nrm[:, 2] / np.maximum(np.linalg.norm(nrm, axis=1), 1e-12)
    bad = (nz < -0.75) & (t[:, :, 2].min(axis=1) > 0.01)
    a = area[bad].sum()
    print(f"overhang {name:16s} {a:8.3f} mm^2  solids={len(p.solids())}")
    if a > 0 and name != "top_shell_vase":    # known: the mast hole in its 0.8 mm top
        fail(f"overhang in {name}")
        for tri in t[bad][:5]:
            print("   ", np.round(tri.mean(axis=0), 2))

# ---- overlaps in the assembly (top shell is modelled solid: only check parts outside it)
asm = f.assembly()
items = [(f"{k}{i}", p) for k, ps in asm.items() for i, p in enumerate(ps)]
items.append(("light_pcb", f.light_pcb()))
for (na, a), (nb, b) in itertools.combinations(items, 2):
    if na.startswith("top_shell") or nb.startswith("top_shell"):
        other = nb if na.startswith("top_shell") else na
        if not other.startswith(("arm", "motor_pod", "battery_bay", "gps_cap")):
            continue
    ba, bb = a.bounding_box(), b.bounding_box()
    if (ba.max.X < bb.min.X or bb.max.X < ba.min.X or ba.max.Y < bb.min.Y or bb.max.Y < ba.min.Y
            or ba.max.Z < bb.min.Z or bb.max.Z < ba.min.Z):
        continue
    vol = (a & b).volume
    if vol > 1e-3:
        fail(f"overlap {na} / {nb}: {vol:.3f} mm^3")
print("overlap check done")

# ---- worst-case battery slides out
L, W, H = 78.0, 36.0, 28.0
zc = -f.HUB_Z - f.BAY_TOP_T - H / 2 - 0.25
obst = [p for k in ("arm", "motor_pod", "hub", "gps_cap", "light_diffuser") for p in asm[k]]
hits = []
for slide in range(0, 96, 5):
    u = f.BAY_LIP_U + f.BAY_LIP_T + 0.05 + L / 2 + slide
    pk = Rot(0, 0, f.BAY_ANGLE) * Pos(u, 0, zc) * Box(L, W, H)
    if any((pk & o).volume > 1e-3 for o in obst):
        hits.append(slide)
print("battery sweep hits:", hits)
if hits:
    fail("battery sweep")

# ---- light board: loads from the bolt-chamber end (connector end last), stops
# on the groove ramps near the open end, slides back out the chamber end with
# the diffuser off; J1 / J4 sit under the chamber floor slots
def board_at(u0):
    return Rot(0, 0, f.BAY_ANGLE) * Pos(u0 + f.PCB_L / 2, 0, f.PCB_Z_BOT) * Box(
        f.PCB_L, f.PCB_W, f.PCB_T, align=(Align.CENTER, Align.CENTER, Align.MIN))


hits = []
for slide in range(0, 81, 4):
    b = board_at(f.PCB_U0 - slide)
    for k in ("battery_bay", "hub", "arm", "motor_pod"):
        if any((b & o).volume > 1e-4 for o in asm[k]):
            hits.append((slide, k))
print("board slide-out (chamber end) hits:", hits)
if hits:
    fail("board slide-out")
if (board_at(f.PCB_U0 + 0.5) & asm["battery_bay"][0]).volume < 0.05:
    fail("board doesn't stop: pushed 0.5 mm past its place it touches nothing")
gap = f.PCB_U0 - (f.BAY_UC - (f.DIFFUSER_L / 2 - f.DIFFUSER_WALL))
print(f"board end to diffuser chamber-end wall: {gap:.2f} mm")
if not 0 < gap < 1.5:
    fail("diffuser end wall doesn't hold the board")
bay_l = Rot(0, 0, -f.BAY_ANGLE) * asm["battery_bay"][0]
zf = -f.HUB_Z - f.BAY_OUT_H + f.BAY_WALL / 2
for name, du, vv in (("J1", f.PCB_J1_IN, 12.8), ("J4", f.PCB_J4_IN, 12.0)):
    for sv in (-1, 1):
        if bay_l.is_inside(Vector(f.PCB_U0 + du, sv * vv, zf)):
            fail(f"{name} not under an open chamber floor slot (v {sv * vv})")
print("J1/J4 under the chamber floor slots checked")

# ---- diffuser slots go through
d = Rot(0, 0, -f.BAY_ANGLE) * asm["light_diffuser"][0]
blocked = 0
for wall, c0, z0, z1 in f.diffuser_slots():
    zm = (z0 + z1 - f.DIFFUSER_SLOT_W / 2) / 2
    if wall[1] == "v":
        pt = Vector(f.BAY_UC + c0, (1 if wall[0] == "+" else -1) * (f.DIFFUSER_W - f.DIFFUSER_WALL) / 2, zm)
    else:
        pt = Vector(f.BAY_UC + (1 if wall[0] == "+" else -1) * (f.DIFFUSER_L - f.DIFFUSER_WALL) / 2, c0, zm)
    blocked += d.is_inside(pt)
print(f"diffuser slots {len(f.diffuser_slots())}, blocked {blocked}")
if blocked:
    fail("diffuser slot blocked")

# ---- hub: nut pockets inside the ring, one solid, USB windows and pinch slits open
hub = asm["hub"][0]
lim = f.RING_O / 2 - f.RING_T
for (bx, by) in f.bay_bolt_points():
    if max(abs(bx), abs(by)) + f.NUT_AF / math.sqrt(3) >= lim:
        fail("nut pocket outside ring")
print("hub solids", len(hub.solids()))
if len(hub.solids()) != 1:
    fail("hub not one solid")
for a in (0, 90, 180, 270):
    c, s = math.cos(math.radians(a)), math.sin(math.radians(a))
    for side in (-1, 1):
        if f.usb_window(a, side):
            x, y = f.HALF_RING - f.RING_T / 2, side * (f.USB_WIN_X0 + f.usb_win_x1()) / 2
            if hub.is_inside(Vector(x * c - y * s, x * s + y * c, -4)):
                fail("USB window closed")
        # pinch slit runs right through the inner end of the ear block
        sx0 = f.ARM_X0 - f.WALL
        for xs in (sx0 + 0.3, f.ARM_X0 + 0.5, f.HALF_RING - 0.6):
            for zs in (f.HUB_Z - 0.3, f.SOCK_Z + 1.0):
                if hub.is_inside(Vector(xs * c, xs * s, zs)):
                    fail(f"pinch slit closed at arm {a}, x {xs:.1f}, z {zs:.1f}")
        # clamp bolt hole: its teardrop point stays inside the ears (no notch through the top)
        # and the hole clears the arm pocket
        xb = f.ARM_X0 + f.HUB_SOCKET_DEPTH / 2
        for ys in (side * (f.PINCH_SLIT / 2 + 1.0),):
            p_top = Vector(xb * c - ys * s, xb * s + ys * c, f.HUB_Z - 0.3)
            if not hub.is_inside(p_top):
                fail(f"clamp bolt hole breaks through the ear top at arm {a} side {side}")
        if f.HUB_CLAMP_BOLT_Z - f.BOLT_D / 2 < f.POCKET_H / 2 + 0.5:
            fail("hub clamp bolt hole too close to the arm")
print("hub USB windows, pinch slits and clamp bolt holes checked")

# ---- motor screws reachable up the leg (3 mm driver shank, straight).
# Block/plate: true geometry. Leg (1-wall web region): as printed, i.e. a
# 0.45 mm skin and double-line webs (+/-(SLIT/2 + 0.45)) along the axes.
pod = f.motor_pod() - f.leg_region()
LW = 0.45
for (x, y) in f.motor_screw_points(f.MOTOR_RADIUS_POS):
    z0, z1 = f.LEG_FOOT_Z - 5, f.MOTOR_PLATE_Z0 - 0.01
    key = Pos(x, y, (z0 + z1) / 2) * Cylinder(1.5, z1 - z0)
    head = Pos(x, y, f.MOTOR_PLATE_Z0 - 1.0) * Cylinder(2.75, 1.98)
    kv, hv = (key & pod).volume, (head & pod).volume
    lx, ly = x - f.MOTOR_RADIUS_POS, y
    skin_ok = max(abs(lx), abs(ly)) + 1.5 < f.LEG_W / 2 - LW
    web_ok = min(abs(lx), abs(ly)) - 1.5 > f.SLIT / 2 + LW
    if kv > 1e-4 or hv > 1e-4 or not skin_ok or not web_ok:
        fail(f"motor screw blocked at {lx:.1f},{ly:.1f}: key {kv:.4f} head {hv:.4f} skin {skin_ok} web {web_ok}")
print("motor screws checked")

# ---- GPS: board on the plate clears the hub, arms, pods, bay and the shell
for k in ("hub", "arm", "motor_pod", "battery_bay", "top_shell"):
    for o in asm[k]:
        v = (f.gps_board() & o).volume
        if v > 1e-3:
            fail(f"GPS board space hits {k}: {v:.3f}")
print("GPS board clearance checked")

# ---- cross brace: inside the top shell, clear of the GPS mast and cap (overlap check covers the rest)
bb = asm["brace"][0].bounding_box()
reach = max(abs(bb.min.X), abs(bb.max.X), abs(bb.min.Y), abs(bb.max.Y))
inner = f.RING_O / 2 - f.RING_T
print(f"brace reaches {reach:.1f} mm from the centre (ring inside {inner:.1f}), top at z {bb.max.Z:.1f} "
      f"(shell underside {f.SHELL_TOP_Z - f.SHELL_TOP_T:.1f})")
if reach >= inner or bb.max.Z >= f.SHELL_TOP_Z - f.SHELL_TOP_T:
    fail("brace doesn't fit inside the hub ring and top shell")

# ---- one loop per layer: arms, and the web-printed legs
pod_p, _, how = pp["motor_pod"]
leg = pod_p & how["web_region"]
lb = leg.bounding_box()
loops = [f.layer_loops(leg, z) for z in np.linspace(lb.min.Z + 0.2, lb.max.Z - 0.2, 25)]
print("leg loops (25 heights):", loops)
if any(n != 1 for n in loops):
    fail("leg not one loop per layer")
arm_loops = [f.layer_loops(pp["arm"][0], z) for z in (0.4, 2.0, 40.0, 80.0)]
print("arm loops", arm_loops)
if any(n != 1 for n in arm_loops):
    fail("arm not one loop per layer")

bb = f.motor_pod().bounding_box()
print(f"ground clearance (diffuser bottom - leg foot) {f.LOWEST_Z - bb.min.Z:.2f} mm")
if f.LOWEST_Z - bb.min.Z < 38 - 1e-6:
    fail("ground clearance")
print("ALL OK" if ok else "SOME CHECKS FAILED")
