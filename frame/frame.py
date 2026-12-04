"""
Parametric 3D-printable 6" drone-show quad frame (build123d), v4.

Two kinds of parts, as in the Eclipson / 3DLabPrint planes:

* WEB parts (arms, legs): modelled as solid prisms with 0.05 mm slits that
  start at the outer skin and run inward. Printed with 1 wall, 0 % infill and
  no top layers, every layer is ONE closed loop: the nozzle runs along the
  skin, into each slit, around its tip and back out. So there is no travel or
  retraction inside a layer, and each slit becomes a double-line internal web
  fused to the skin.
* FITTING parts (hub, motor pods): normal prints that take the bolts. Every
  surface is vertical or a 45 deg slope (hex pockets, teardrop holes, diamond
  windows), so nothing needs support.
* Shells: the top shell is vase mode. The light diffuser is a normal 2-wall
  print, because its vent slots would break a vase loop.

Layout: arms on +X/+Y/-X/-Y, shell faces perpendicular to the arms so props
never overlap the shells in plan view. FC stack holes rotated 45 deg so the
flight controller still flies as an X quad. Each leg is part of its motor
pod, a hollow square tube straight down from under its
motor, in the motor's own shadow. The drones don't stack.

Coordinates: z = 0 is the arm centre line, +z up, mm.

Run:  python frame.py   -> STL + STEP in ./out, prints clearances, masses
                           and a per-layer loop check of the web parts
"""

from __future__ import annotations

import math
from collections import defaultdict
from pathlib import Path

import numpy as np
from build123d import (
    Axis,
    Box,
    Circle,
    Compound,
    Cylinder,
    Part,
    Plane,
    Polygon,
    RegularPolygon,
    Pos,
    Rectangle,
    RectangleRounded,
    Rot,
    Sketch,
    chamfer,
    export_step,
    export_stl,
    extrude,
    revolve,
)

# ---------------------------------------------------------------- printing
SLIT = 0.05                # Eclipson slit width
SLIT_OVERSHOOT = 0.5       # slits start outside the skin so they open onto it
SLIT_TIP_GAP = 0.3         # slits stop this far from each other at the centre
LINE_W = 0.45              # single wall width (for mass estimates)
VASE_WALL = 0.5            # shell wall thickness (for the shell fit)
PINCH_SLIT = 1.5           # clamp slits in the fitting parts; closing 1.5 mm takes up the
                           # clamp clearance with ~0.4 mm (round) of squeeze to spare

# ---------------------------------------------------------------- props / motors
PROP_DIAMETER = 152.4      # 6"
MOTOR_RADIUS_POS = 135.0   # 270 mm motor-to-motor across
MOTOR_HOLE_SPACING_A = 16.0
MOTOR_HOLE_SPACING_B = 19.0
MOTOR_SCREW_D = 3.2
MOTOR_CENTER_HOLE_D = 9.0
MOTOR_BELL_D = 27.6
MOTOR_BELL_H = 17.6        # motor height above the motor plate (renders)
MOTOR_PLATE_R = 14.0
MOTOR_PLATE_T = 3.6        # 3.0 + 0.6 so M3 x 6 screws stay clear of the windings
MOTOR_SHAFT_CLR = 5.0      # room under the plate for the shaft end, its clip and the screw heads

# ---------------------------------------------------------------- FC stack
STACK_SPACING = 30.5
STACK_ROTATION = 45.0      # 45 => FC flies as an X quad on this + frame
STACK_HOLE_D = 3.2         # M3 up from underneath into the stack standoffs
STACK_BOSS_D = 8.0

# ---------------------------------------------------------------- arm (web part)
ARM_W = 12.0               # horizontal
ARM_H = 20.0               # vertical, apex to apex. 45 deg faces top and bottom
FIT = 0.15                 # clearance per side in the loose sockets (GPS cap)
CLAMP_FIT = 0.05           # clearance per side in the pinch-clamped arm sockets:
                           # a light press fit before the clamp is tightened
WALL = 1.6                 # socket walls in the fitting parts
BOLT_D = 3.3               # M3 clamp bolts

# ---------------------------------------------------------------- leg (part of the motor pod)
# Straight down from under the motor, printed with the pod. The leg itself is
# an Eclipson web part: modelled as a solid square prism with four SLIT cuts
# from the skin to just short of the centre (the webs join there into a +), printed with
# 1 wall, 0 % infill and no top layers through a modifier (see
# motor_pod_leg_modifier.stl), so every layer of the leg is one loop. The
# four motor screws sit on the diagonals, in the four hollow cells, and a
# long 2 mm ball-end driver reaches them up the open foot. The block under
# the motor plate (head chamber) stays a normal thick print.
LEG_W = 19.4               # outside, square
LEG_WALL = 1.2             # rim of the block's opening into the leg
LEG_HEAD_HALF = 9.6        # head chamber under the plate: clears the M3 heads on the 19 mm diagonal
LEG_WEB_R = SLIT_TIP_GAP   # slit tips stop this far from the leg centre, so the four webs
                           # join in the middle (as in the arms) into a full + brace
GROUND_CLR = 38.0          # ground to the bottom of the light diffuser

# ---------------------------------------------------------------- hub / shells
BODY = 90.0                # shell outer size
BODY_R = 12.0
SHELL_FIT_CLEARANCE = 0.2
RING_T = 1.2               # hub ring wall
HUB_Z = 16.0               # hub is z -16 .. +16; the top shell overlaps its top 4 mm
SHELL_OVERLAP = 4.0
TOP_SHELL_H = 28.0
HUB_FLOOR_T = 2.0          # floor across the bottom of the hub; the bay hangs from it
HUB_SPOKE_W = 4.0          # spokes from the stack bosses out to the arm sockets
# Cross brace: a small separate + that screws onto the top of the FC stack
# (the stack's four top screws, on the arm axes). It ties opposite corners of
# the stack together, so when the hub box flexes along an arm, it has to pull
# against the brace. It floats on the stack, so the stack height doesn't matter.
BRACE_Z0 = 16.2            # where it's drawn (renders/checks only); it sits on your stack top
BRACE_T = 3.0
BRACE_BAR_W = 4.0          # the two bars of the +
BRACE_BOSS_D = 8.0         # ring round each screw: a few lines of wall around the M3
STACK_BOSS_H = 5.0         # floor + boss under each FC stack hole (like a 5 mm frame plate)
NUT_AF = 5.8               # M3 nut pocket across flats (5.5 nut + clearance)
NUT_T = 2.6                # nut pocket depth

# ---------------------------------------------------------------- battery bay
# Ovonic 3S 2200 mAh: 75 x 33 x 25 mm (+/-3 mm). The bay hangs under the hub,
# directly below the FC stack, and runs along a diagonal so the pack slides out
# toward a corner between two legs without hitting an arm or a pod.
BATTERY_L, BATTERY_W, BATTERY_H = 75.0, 33.0, 25.0
BATTERY_TOL = 3.0
BAY_ANGLE = 45.0           # direction the pack slides (deg from +X)
BAY_IN_W = BATTERY_W + BATTERY_TOL + 1.0
BAY_IN_H = BATTERY_H + BATTERY_TOL + 0.5
BAY_IN_L = BATTERY_L - 1.0  # pack sticks out ~1-4 mm at the open end, to grab it
BAY_TOP_T = 2.0            # roof
BAY_WALL = 1.2             # sides and bottom
BAY_LIP = 4.0              # stop lip at the lead end; leads pass through its opening
BAY_LIP_T = 2.0
BAY_EAR = 6.0              # side-wall tabs past the open end, notched for a strap
# Mounting: four M3 x 8 bolts go up into nuts in the hub floor. Two go through
# a roof tab past the open end; two go through the roof in a short chamber
# past the stop lip, reached with a driver through openings in the chamber
# floor. No bolt shares the FC stack.
BAY_CHAMBER = 7.0          # bolt chamber at the lead end, beyond the stop lip
BAY_CHAMBER_BOLT_V = 11.0
BAY_TAB_L = 12.0           # roof tab past the open end
BAY_TAB_W = 26.0
BAY_BOLT_U = 8.0           # bolt distance past the open end
BAY_BOLT_V = 8.0
BAY_ACCESS_D = 7.0         # driver holes in the bay floor under the FC stack bolts
# Wire path from the light board to the hub: the board goes in connector end
# first, so its battery leads (J1) and FC UART (J4) come off its end under the
# bolt chamber, go up through the chamber's floor slots, across the chamber and
# up through the roof notch and hub-floor slot, alongside the ESC power lead.
WIRE_SLOT_W = 12.0         # roof notch and hub-floor slot width (ESC lead + light board wires)
BAY_BOSS_D = 8.5
BAY_BOSS_H = 5.0           # floor + boss, nut pocket at the top
STACK_HEAD_D = 6.5         # FC stack bolt heads sit in holes in the bay roof

# ---------------------------------------------------------------- GPS
# A hollow mast rises from the hub floor in the corner away from the bay's
# bolts, through a hole in the top shell. The GPS cap slips over its top and
# is held with one M3 bolt; its skirt also clamps the top shell down onto the
# mast's shoulder.
GPS_ANGLE = 135.0          # mast direction from the hub centre
GPS_MAST_R = 38.0          # mast centre distance from the hub centre
GPS_MAST_W = 16.0          # mast below the shell
GPS_NECK_W = 13.0          # mast above the shoulder, through the shell
GPS_MAST_WALL = 1.2
GPS_MAST_EXTRA = 25.0      # raises the receiver this much above the v3 height
GPS_SKIRT_H = 10.0 + GPS_MAST_EXTRA   # cap socket over the neck, down to the shell top
GPS_PLATE = 45.0           # same size as the RTK GPS board (45 x 45 mm)
GPS_PLATE_T = 2.0
GPS_PLATE_R = 47.0         # plate centre distance from the hub centre
GPS_BOARD_H = 12.7         # board on the plate: 5 mm standoffs + board + tallest parts
GPS_BOARD_HOLES = 30.5     # board's M3 holes, on the same 30.5 mm pattern as the FC stack
GPS_BOARD_HOLE_D = 3.2     # M3 clearance; the board sits on M3 standoffs

# ---------------------------------------------------------------- light PCB
# The LED board slides into two rails under the bay, LEDs facing down, and a
# translucent diffuser cup slips over the rails from below.
PCB_W = 35.0               # across the rails
PCB_L = 73.0               # along the bay
PCB_T = 1.6
PCB_TOP_GAP = 4.0          # room for parts on the top side of the board
PCB_CLR = 0.15             # board-to-groove clearance
RAIL_T = 1.6               # rail wall
RAIL_LEDGE = 2.0           # how far the ledges reach over the board edge (LED keep-out)
RAIL_LIP_T = 1.2           # ledges above and below the board
PCB_U0 = -44.5             # board's connector end (J1 / J4), along the bay from the hub centre:
                           # just inside the bolt chamber, so J1 and J4 sit under its floor slots
PCB_J1_IN = 3.5            # J1 battery leads, from the connector end (KiCad x = +33)
PCB_J4_IN = 5.2            # J4 FC UART, from the connector end (KiCad x = +31.3)
DIFFUSER_GAP = 6.0         # LED to diffuser distance; more = softer light
DIFFUSER_WALL = 0.9        # 2 lines; normal print (vents rule out vase mode)
DIFFUSER_FLOOR = 0.8       # 4 bottom layers
DIFFUSER_CLR = 0.2
# Vent slots so prop wash moves air past the enclosed light board: side slots
# in the LED gap, end slots in the LED gap and above the board. Each has a
# 45 deg pointed top so it prints without support.
DIFFUSER_SLOT_W = 3.0
# One M3 x 5 self-tapping screw at each end (diagonal corners) holds the
# diffuser: sideways through its side wall into a boss under the rail ledge,
# below the board's path, so the board still slides out with the diffuser off.
DIFFUSER_SCREW_PILOT = 2.5  # self-tapping pilot in the boss
DIFFUSER_SCREW_CLR = 3.4    # hole in the diffuser wall
DIFFUSER_BOSS_L = 7.0       # boss length along the bay at its bottom
DIFFUSER_BOSS_V0 = PCB_W / 2 - RAIL_LEDGE  # inner face, in line with the ledge edge (LED keep-out)
DIFFUSER_SLOT_PITCH = 8.0
SHELL_CHAMFER = 6.0
USB_CORNER = 225.0         # hub corner the FC's USB port faces (90 deg CCW from the GPS mast)
USB_WIN_X0 = 9.0           # USB windows start this far from the arm axis (clear of the socket)
USB_WIN_Z0 = -8.0          # flat bottom; vertical sides to z = 0, then a 45 deg roof
HUB_SOCKET_DEPTH = 15.0
# hub clamp bolt height: its teardrop's 45 deg point stays 1 mm under the top of
# the ears (it used to poke through the top), and the hole still clears the arm
HUB_CLAMP_BOLT_Z = 16.0 - 1.0 - 3.3 / 2 * math.sqrt(2)
POD_SOCKET_DEPTH = 15.0

OUT_DIR = Path(__file__).parent / "out"

# ---------------------------------------------------------------- derived
SQ2 = math.sqrt(2)
RING_O = BODY - 2 * (VASE_WALL + SHELL_FIT_CLEARANCE)   # shells slip over the ring
HALF_RING = RING_O / 2
SOCK_Y = ARM_W / 2 + CLAMP_FIT + WALL
POCKET_W, POCKET_H = ARM_W + 2 * CLAMP_FIT, ARM_H + 2 * CLAMP_FIT * SQ2
SOCK_W, SOCK_H = POCKET_W + 2 * WALL, POCKET_H + 2 * WALL * SQ2   # hex socket tube
SOCK_Z = SOCK_H / 2                                     # ridge of the socket = pod top / motor seat
EAR_Y = PINCH_SLIT / 2 + 3.0
ARM_X0 = HALF_RING - HUB_SOCKET_DEPTH
POD_X0 = MOTOR_RADIUS_POS - 35.0                        # arm end of the pod socket
ARM_X1 = POD_X0 + POD_SOCKET_DEPTH
ARM_LEN = ARM_X1 - ARM_X0
LEG_CX = MOTOR_RADIUS_POS                               # leg directly under the motor
MOTOR_PLATE_Z0 = SOCK_Z - MOTOR_PLATE_T
LEG_CHAMBER_Z0 = MOTOR_PLATE_Z0 - MOTOR_SHAFT_CLR     # bottom of the head chamber under the plate
LEG_IN_HALF = LEG_W / 2 - LEG_WALL
LEG_BLOCK_HALF = LEG_HEAD_HALF + WALL
LEG_TUBE_Z1 = LEG_CHAMBER_Z0 - (LEG_HEAD_HALF - LEG_IN_HALF) - 1.0   # top of the plain tube
TOP_SHELL_Z0 = HUB_Z - SHELL_OVERLAP
BAY_OUT_W = BAY_IN_W + 2 * BAY_WALL
BAY_OUT_H = BAY_IN_H + BAY_TOP_T + BAY_WALL
BAY_U1 = (BAY_IN_L + BAY_LIP_T) / 2       # open end of the bay (bay axis u, from the hub centre)
BAY_U0 = -BAY_U1 - BAY_CHAMBER            # lead end, past the bolt chamber
BAY_LEN = BAY_U1 - BAY_U0
BAY_UC = (BAY_U0 + BAY_U1) / 2
BAY_LIP_U = BAY_U0 + BAY_CHAMBER          # stop lip; the pack stops at BAY_LIP_U + BAY_LIP_T
BAY_CHAMBER_BOLT_U = BAY_U0 + 4.0
BAY_Z0 = -HUB_Z - BAY_OUT_H              # bottom of the bay
PCB_Z_TOP = BAY_Z0 - PCB_TOP_GAP
PCB_Z_BOT = PCB_Z_TOP - PCB_T
RAIL_Z0 = PCB_Z_BOT - PCB_CLR - RAIL_LIP_T   # bottom of the rails
DIFFUSER_W = BAY_OUT_W + 2 * (DIFFUSER_WALL + DIFFUSER_CLR)
DIFFUSER_L = BAY_LEN + 2 * (DIFFUSER_WALL + DIFFUSER_CLR)
DIFFUSER_H = BAY_Z0 - RAIL_Z0 + DIFFUSER_GAP
LOWEST_Z = BAY_Z0 - DIFFUSER_H
DIFFUSER_BOSS_H = RAIL_Z0 - (LOWEST_Z + DIFFUSER_FLOOR + 0.2)   # boss stops just above the diffuser floor
DIFFUSER_SCREW_Z = RAIL_Z0 - DIFFUSER_BOSS_H / 2
LEG_FOOT_Z = LOWEST_Z - GROUND_CLR        # ground
SHELL_TOP_Z = TOP_SHELL_Z0 + TOP_SHELL_H
SHELL_TOP_T = 0.8                         # 4 solid layers on the vase shell's top
GPS_SHOULDER_Z = SHELL_TOP_Z - SHELL_TOP_T  # shell top rests on the mast shoulder here
GPS_CAP_Z0 = SHELL_TOP_Z + 0.1            # cap skirt bottom, clamping the shell top
GPS_BOLT_Z = GPS_CAP_Z0 + GPS_SKIRT_H - 5.0   # near the top of the skirt
GPS_PLATE_Z = GPS_CAP_Z0 + GPS_SKIRT_H    # underside of the receiver plate


# ---------------------------------------------------------------- 2D helpers
def hex_section(w: float, h: float) -> Sketch:
    """Arm section: w wide, h tall, 45 deg faces meeting at a ridge top and
    bottom, so its pockets print without support."""
    s = h / 2 - w / 2
    return Polygon((0, h / 2), (w / 2, s), (w / 2, -s), (0, -h / 2), (-w / 2, -s),
                   (-w / 2, s), align=None)


def slit(x0: float, y0: float, x1: float, y1: float) -> Sketch:
    """SLIT-wide cut from (x0, y0) to (x1, y1)."""
    length = math.hypot(x1 - x0, y1 - y0)
    ang = math.degrees(math.atan2(y1 - y0, x1 - x0))
    return Pos((x0 + x1) / 2, (y0 + y1) / 2) * Rot(0, 0, ang) * Rectangle(length, SLIT)


def plus_slits(w: float, h: float) -> Sketch:
    """Four slits from the skin toward the centre (top, bottom, left, right).
    They never meet, so the section stays one region with one outline."""
    o, g = SLIT_OVERSHOOT, SLIT_TIP_GAP
    return (slit(0, h / 2 + o, 0, g) + slit(0, -h / 2 - o, 0, -g)
            + slit(-w / 2 - o, 0, -g, 0) + slit(w / 2 + o, 0, g, 0))


def x_slits(w: float, h: float) -> Sketch:
    """Four slits from the corners toward the centre."""
    d = math.hypot(w, h) / 2 + SLIT_OVERSHOOT
    a = math.atan2(h, w)
    s = Sketch()
    for sx, sy in ((1, 1), (-1, 1), (-1, -1), (1, -1)):
        ux, uy = sx * math.cos(a), sy * math.sin(a)
        s += slit(ux * d, uy * d, ux * SLIT_TIP_GAP, uy * SLIT_TIP_GAP)
    return s


def teardrop(d: float, up: int = 1) -> Sketch:
    """Horizontal-hole profile with a 45 deg point toward print-up (up=+1) or
    print-down (up=-1) in the sketch's v direction."""
    r = d / 2
    c = r * math.cos(math.radians(45))
    return Circle(r) + Polygon((-c, up * c), (0, up * r * SQ2), (c, up * c), (0, 0), align=None)


def diamond(size: float) -> Sketch:
    return Rot(0, 0, 45) * Rectangle(size / SQ2, size / SQ2)


def hex_tube(x0: float, length: float) -> Part:
    """Socket tube around the arm pocket, along +X from x0 (pocket not cut)."""
    return extrude(Plane.YZ.offset(x0) * hex_section(SOCK_W, SOCK_H), length, dir=(1, 0, 0))


def y_hole(x: float, z: float, length: float, up: int) -> Part:
    """Teardrop hole along Y through (x, z)."""
    return extrude(Plane.XZ * Pos(x, z) * teardrop(BOLT_D, up), length / 2, both=True)


def motor_holes(xm: float) -> list[Part]:
    """Shaft relief (down MOTOR_SHAFT_CLR, into the open head chamber) and screw holes
    through the motor plate. The screws open into the leg's head chamber; a
    long driver reaches them up the hollow leg."""
    r = MOTOR_CENTER_HOLE_D / 2
    z_f = MOTOR_PLATE_Z0 - MOTOR_SHAFT_CLR
    relief = Plane.XZ * Polygon((0, z_f), (r, z_f), (r, SOCK_Z + 1), (0, SOCK_Z + 1), align=None)
    out = [Pos(xm, 0, 0) * revolve(relief, Axis.Z)]
    # 19 mm pair on the +45 deg diagonal, 16 mm on the other: this puts the
    # motor wires along the pod instead of hanging off its side
    for x, y in motor_screw_points(xm):
        out.append(Pos(x, y, SOCK_Z) * Cylinder(MOTOR_SCREW_D / 2, 2 * MOTOR_PLATE_T + 2))
    return out


def motor_screw_points(xm: float) -> list[tuple[float, float]]:
    pts = []
    for spacing, ang in ((MOTOR_HOLE_SPACING_A, 135), (MOTOR_HOLE_SPACING_B, 45)):
        for s in (-1, 1):
            pts.append((xm + s * spacing / 2 * math.cos(math.radians(ang)),
                        s * spacing / 2 * math.sin(math.radians(ang))))
    return pts


def stack_points() -> list[tuple[float, float]]:
    h = STACK_SPACING / 2
    c, s = math.cos(math.radians(STACK_ROTATION)), math.sin(math.radians(STACK_ROTATION))
    return [(h * sx * c - h * sy * s, h * sx * s + h * sy * c) for sx in (-1, 1) for sy in (-1, 1)]


def bay_xy(u: float, v: float) -> tuple[float, float]:
    """Bay (u along the slide direction, v across) to hub x, y."""
    c, s = math.cos(math.radians(BAY_ANGLE)), math.sin(math.radians(BAY_ANGLE))
    return u * c - v * s, u * s + v * c


def xy_bay(x: float, y: float) -> tuple[float, float]:
    """Hub x, y to bay (u, v)."""
    c, s = math.cos(math.radians(BAY_ANGLE)), math.sin(math.radians(BAY_ANGLE))
    return x * c + y * s, -x * s + y * c


def bay_bolt_points() -> list[tuple[float, float]]:
    """Open-end tab pair, then the lead-end chamber pair."""
    return ([bay_xy(BAY_U1 + BAY_BOLT_U, side * BAY_BOLT_V) for side in (-1, 1)]
            + [bay_xy(BAY_CHAMBER_BOLT_U, side * BAY_CHAMBER_BOLT_V) for side in (-1, 1)])


def gps_local(p):
    """Place a part built around the mast axis (x along GPS_ANGLE) on the hub."""
    return Rot(0, 0, GPS_ANGLE) * Pos(GPS_MAST_R, 0, 0) * p


# ---------------------------------------------------------------- web parts
def arm() -> Part:
    """Flight position, along +X. Print standing on end:
    1 wall, 0 % infill, 0 top, 0 bottom layers."""
    sec = Plane.YZ.offset(ARM_X0)
    return extrude(sec * (hex_section(ARM_W, ARM_H) - plus_slits(ARM_W, ARM_H)), ARM_LEN, dir=(1, 0, 0))


# ---------------------------------------------------------------- fitting parts
def hub() -> Part:
    """Printed as flown (bed at z = -HUB_Z). 4 walls, 0 % infill, 8 bottom layers, no support."""
    zb, zt = -HUB_Z, HUB_Z
    h = zt - zb
    # outer ring the shells slip over
    ring_plan = RectangleRounded(RING_O, RING_O, BODY_R - VASE_WALL) - RectangleRounded(
        RING_O - 2 * RING_T, RING_O - 2 * RING_T, BODY_R - VASE_WALL - RING_T
    )
    hub_ = Pos(0, 0, zb) * extrude(ring_plan, h)
    hub_ += Pos(0, 0, zb) * extrude(hub_floor_plan(), HUB_FLOOR_T)

    # FC stack bosses, joined by a low ring and spokes to the arm sockets
    pts = stack_points()
    boss_h = STACK_BOSS_H
    r_stack = math.hypot(*pts[0])
    low = Circle(r_stack + 0.8) - Circle(r_stack - 0.8)
    for (px, py) in pts:
        low += Pos(px, py) * Circle(STACK_BOSS_D / 2)
    hub_ += Pos(0, 0, zb) * extrude(low, boss_h)

    sx0 = ARM_X0 - WALL
    for a in (0, 90, 180, 270):
        r = Rot(0, 0, a)
        # spoke from the boss ring out to the socket, along the arm axis
        hub_ += r * Pos((r_stack + sx0) / 2, 0, zb + boss_h / 2) * Box(sx0 - r_stack, HUB_SPOKE_W, boss_h)
        # hex socket tube, a fin under its lower ridge down to the bed, and
        # clamp ears on its upper ridge
        hub_ += r * hex_tube(sx0, HALF_RING - sx0)
        hub_ += r * Pos((sx0 + HALF_RING) / 2, 0, (zb - SOCK_Z) / 2 + 0.5) * Box(
            HALF_RING - sx0, WALL, -SOCK_Z - zb + 1)
        ear_z0 = SOCK_Z - EAR_Y - 0.5        # ears start inside the 45 deg ridge faces
        hub_ += r * Pos((sx0 + HALF_RING) / 2, 0, (ear_z0 + zt) / 2) * Box(
            HALF_RING - sx0, 2 * EAR_Y, zt - ear_z0)
    for a in (0, 90, 180, 270):
        r = Rot(0, 0, a)
        pocket = extrude(Plane.YZ.offset(ARM_X0) * hex_section(POCKET_W, POCKET_H),
                         HUB_SOCKET_DEPTH + 2, dir=(1, 0, 0))
        hub_ -= r * pocket
        # clamp slit from the pocket ridge up through the ears, the full length
        # of the ear block: it starts 1 mm inside the socket's inner end, so
        # the two ears are separate bars, not a U joined at that end
        apex = ARM_H / 2 + CLAMP_FIT * SQ2 - 3
        s0, s1 = sx0 - 1.0, HALF_RING + 2.0
        hub_ -= r * Pos((s0 + s1) / 2, 0, (apex + zt) / 2 + 0.5) * Box(s1 - s0, PINCH_SLIT, zt - apex + 1)
        hub_ -= r * y_hole(ARM_X0 + HUB_SOCKET_DEPTH / 2, HUB_CLAMP_BOLT_Z, 2 * EAR_Y + 2, +1)
        # diamond windows in the ring either side of the socket (wires, weight);
        # the two beside the USB corner are wide "house" windows for the plug
        for side in (-1, 1):
            if usb_window(a, side):
                prof = Pos(side * (USB_WIN_X0 + usb_win_x1()) / 2, 0) * usb_house()
            else:
                prof = Pos(side * 20.5, 0) * diamond(20.0)
            hub_ -= r * extrude(Plane.YZ.offset(HALF_RING - RING_T - 1) * prof, RING_T + 2, dir=(1, 0, 0))
    for (px, py) in pts:
        hub_ -= Pos(px, py, 0) * Cylinder(STACK_HOLE_D / 2, 2 * HUB_Z + 2)

    # battery bay: nut bosses for its four bolts, and the ESC power lead
    # pass-through above its bolt chamber
    for (bx, by) in bay_bolt_points():
        hub_ += Pos(bx, by, zb) * extrude(Circle(BAY_BOSS_D / 2), BAY_BOSS_H)
    for (bx, by) in bay_bolt_points():
        hub_ -= Pos(bx, by, 0) * Cylinder(BOLT_D / 2, 2 * HUB_Z + 2)
        hub_ -= Pos(bx, by, zb + BAY_BOSS_H - NUT_T) * extrude(
            Rot(0, 0, BAY_ANGLE) * RegularPolygon(NUT_AF / math.sqrt(3), 6), NUT_T + 1)
    hub_ -= Rot(0, 0, BAY_ANGLE) * Pos(BAY_U0 + 1.0, 0, zb) * Box(16.0, WIRE_SLOT_W, 2 * HUB_FLOOR_T + 1)

    # GPS mast: square tube from the floor up through the top shell, with a
    # 45 deg shoulder the shell top rests on and a narrower neck for the cap
    zs = GPS_SHOULDER_Z - (GPS_MAST_W - GPS_NECK_W) / 2
    z_top = GPS_PLATE_Z - 0.5
    t = GPS_MAST_WALL

    def tube(w: float, z0: float) -> Part:
        body = Pos(0, 0, z0) * extrude(Rectangle(w, w), zs - z0)
        body += Pos(0, 0, zs) * extrude(Rectangle(w, w), (GPS_MAST_W - GPS_NECK_W) / 2, taper=45)
        body += Pos(0, 0, GPS_SHOULDER_Z) * extrude(Rectangle(w - (GPS_MAST_W - GPS_NECK_W),
                                                              w - (GPS_MAST_W - GPS_NECK_W)),
                                                    z_top - GPS_SHOULDER_Z)
        return body

    hub_ += gps_local(tube(GPS_MAST_W, zb))
    hub_ -= gps_local(Pos(0, 0, 0.01) * tube(GPS_MAST_W - 2 * t, zb + HUB_FLOOR_T))
    hub_ -= gps_local(Pos(0, 0, z_top) * extrude(Rectangle(GPS_NECK_W - 2 * t, GPS_NECK_W - 2 * t), 2))
    # cable exit into the hub, facing the centre, and the cap bolt
    hub_ -= gps_local(Pos(-GPS_MAST_W / 2, 0, zb + HUB_FLOOR_T + 7) * Rot(0, 90, 0) * extrude(
        diamond(9.0), 3, both=True))
    hub_ -= gps_local(y_hole(0, GPS_BOLT_Z, GPS_MAST_W + 2, +1))
    return hub_


def usb_win_x1() -> float:
    """Outer end of the USB windows: where the ring's corner radius starts."""
    return HALF_RING - (BODY_R - VASE_WALL)


def usb_house() -> Sketch:
    """USB window profile in the ring wall (x along the wall, y = z): flat
    bottom, vertical sides to z = 0, 45 deg roof to a peak."""
    hw = (usb_win_x1() - USB_WIN_X0) / 2
    return Polygon((-hw, USB_WIN_Z0), (hw, USB_WIN_Z0), (hw, 0), (0, hw), (-hw, 0), align=None)


def usb_window(a: float, side: int) -> bool:
    """Is the ring window on arm face a, side +/-1, one of the two beside USB_CORNER?"""
    x, y = HALF_RING, side * 20.5
    c, s = math.cos(math.radians(a)), math.sin(math.radians(a))
    ang = math.degrees(math.atan2(x * s + y * c, x * c - y * s)) % 360
    return abs((ang - USB_CORNER + 180) % 360 - 180) < 30


def hub_floor_plan() -> Sketch:
    """Floor across the hub, with windows where nothing is mounted."""
    plan = RectangleRounded(RING_O, RING_O, BODY_R - VASE_WALL)
    plan -= diamond(30.0)                                 # under the FC stack
    plan -= Pos(*bay_xy(30.0, 0)) * diamond(16.0)         # between the bay bolts
    plan -= Rot(0, 0, -45) * Pos(40.0, 0) * diamond(34.0)  # the free corner
    return plan


def motor_pod() -> Part:
    """Printed upside down (motor seat on the bed), leg up. 4 walls, 0 % infill, 18 bottom layers,
    no support."""
    xm = MOTOR_RADIUS_POS
    zt = SOCK_Z
    ear_z = 5.0
    # hex arm socket with clamp ears on its lower ridge (upper, as printed)
    sx1 = POD_X0 + POD_SOCKET_DEPTH + WALL
    pod = hex_tube(POD_X0, sx1 - POD_X0)
    ear_top = -SOCK_Z + EAR_Y + 0.5          # ears start inside the 45 deg ridge faces
    pod += Pos(POD_X0 + POD_SOCKET_DEPTH / 2, 0, (ear_top - SOCK_Z - ear_z) / 2) * Box(
        POD_SOCKET_DEPTH, 2 * EAR_Y, ear_top + SOCK_Z + ear_z)
    pod -= extrude(Plane.YZ.offset(POD_X0 - 1) * hex_section(POCKET_W, POCKET_H), POD_SOCKET_DEPTH + 1,
                   dir=(1, 0, 0))
    apex = POCKET_H / 2
    pod -= Pos(POD_X0 + POD_SOCKET_DEPTH / 2 - 0.5, 0, -(apex + SOCK_Z + ear_z) / 2 - 0.5) * Box(
        POD_SOCKET_DEPTH + 1, PINCH_SLIT, SOCK_Z + ear_z - apex + 3
    )
    pod -= y_hole(POD_X0 + POD_SOCKET_DEPTH / 2, -SOCK_Z - ear_z / 2 + 0.5, 2 * EAR_Y + 2, -1)

    # leg: a block under the plate holding a head chamber for the motor
    # screws, then the leg: a solid prism with + slits (a web part, see
    # LEG_*). As printed (upside down) the leg rises from the block; the
    # chamber narrows into the leg opening with a 45 deg step.
    zp0 = MOTOR_PLATE_Z0
    lx0 = LEG_CX - LEG_BLOCK_HALF
    pod += Pos(LEG_CX, 0, LEG_TUBE_Z1) * extrude(
        Rectangle(2 * LEG_BLOCK_HALF, 2 * LEG_BLOCK_HALF), zt - LEG_TUBE_Z1)
    pod += Pos(LEG_CX, 0, LEG_FOOT_Z) * extrude(Rectangle(LEG_W, LEG_W), LEG_TUBE_Z1 - LEG_FOOT_Z + 0.01)
    pod -= Pos(LEG_CX, 0, LEG_TUBE_Z1) * extrude(
        Rectangle(2 * LEG_IN_HALF, 2 * LEG_IN_HALF), LEG_CHAMBER_Z0 - LEG_TUBE_Z1 + 0.01)
    step = LEG_HEAD_HALF - LEG_IN_HALF
    pod -= Pos(LEG_CX, 0, LEG_CHAMBER_Z0 - step) * extrude(
        Rectangle(2 * LEG_IN_HALF, 2 * LEG_IN_HALF), step, taper=-45)
    pod -= Pos(LEG_CX, 0, LEG_CHAMBER_Z0) * extrude(
        Rectangle(2 * LEG_HEAD_HALF, 2 * LEG_HEAD_HALF), zp0 - LEG_CHAMBER_Z0)
    # + slits in the leg, from the skin toward the centre. At the top of the
    # leg they start at the block's opening and run inward at 45 deg going
    # down (up as printed), so each web grows from the block without overhang.
    ro, g, zt1 = LEG_W / 2 + SLIT_OVERSHOOT, LEG_WEB_R, LEG_TUBE_Z1
    cut = Polygon((ro, zt1 + 0.01), (LEG_IN_HALF, zt1 + 0.01), (g, zt1 - (LEG_IN_HALF - g)),
                  (g, LEG_FOOT_Z - 1), (ro, LEG_FOOT_Z - 1), align=None)
    cut = extrude(Plane.XZ * cut, SLIT / 2, both=True)
    for a in (0, 90, 180, 270):
        pod -= Pos(LEG_CX, 0, 0) * Rot(0, 0, a) * cut

    # motor plate (top, on the bed as printed) and a central web below it
    plate = Pos(xm, 0, zp0) * extrude(Circle(MOTOR_PLATE_R), MOTOR_PLATE_T)
    # The plate runs back over the whole arm socket: the bare hex ridge only
    # touched the bed along a line and lifted, the plate gives it a flat face.
    plate += Pos((POD_X0 + xm) / 2, 0, zp0) * extrude(Rectangle(xm - POD_X0, 2 * SOCK_Y), MOTOR_PLATE_T)
    pod += plate
    web_h = zp0 + SOCK_Z
    pod += Pos((sx1 - 1 + lx0) / 2, 0, -SOCK_Z + web_h / 2) * Box(lx0 - sx1 + 1, WALL, web_h)   # ends at the leg block
    for hole in motor_holes(xm):
        pod -= hole
    # re-cut the arm pocket so the plate can't intrude into it
    pod -= extrude(Plane.YZ.offset(POD_X0 - 1) * hex_section(POCKET_W, POCKET_H), POD_SOCKET_DEPTH + 1,
                   dir=(1, 0, 0))
    return pod


def battery_bay() -> Part:
    """Sleeve under the hub. Open at one end (pack slides out), stop lip at the
    other, and past the lip a short bolt chamber, open at its end and floor.
    Four M3 x 8 bolts hold it to the hub floor: two through a roof tab past the
    open end, two through the roof in the chamber. Print standing on the
    chamber end: 4 walls, 0 % infill, no support."""
    u0, u1, ul = BAY_U0, BAY_U1, BAY_LIP_U
    zc = -HUB_Z - BAY_OUT_H / 2
    zin_top = -HUB_Z - BAY_TOP_T
    zin_c = zin_top - BAY_IN_H / 2
    zin_bot = zin_top - BAY_IN_H
    sec = Pos(0, zc) * RectangleRounded(BAY_OUT_W, BAY_OUT_H, 3)
    cav = Pos(0, zin_c) * RectangleRounded(BAY_IN_W, BAY_IN_H, 1.5)
    bay = extrude(Plane.YZ.offset(u0) * sec, BAY_LEN, dir=(1, 0, 0))
    bay -= extrude(Plane.YZ.offset(u0 - 1) * cav, BAY_LEN + 2, dir=(1, 0, 0))
    # stop lip: bands along the sides and bottom (none under the roof, so the
    # chamber bolt heads have room). Its chamber side is a 45 deg funnel, so
    # it prints without support standing on the chamber end.
    lip = extrude(Plane.YZ.offset(ul - BAY_LIP) * cav, BAY_LIP + BAY_LIP_T, dir=(1, 0, 0))
    ow = BAY_IN_W - 2 * BAY_LIP
    oz0, oz1 = zin_bot + BAY_LIP, zin_top + BAY_LIP + 1
    opening = Pos(0, (oz0 + oz1) / 2) * Rectangle(ow, oz1 - oz0)
    lip -= extrude(Plane.YZ.offset(ul) * opening, BAY_LIP_T + 1, dir=(1, 0, 0))
    back = Plane(origin=(ul + 0.01, 0, 0), x_dir=(0, 1, 0), z_dir=(-1, 0, 0))   # faces the chamber; local y = -z
    lip -= extrude(back * Pos(0, -(oz0 + oz1) / 2) * Rectangle(ow, oz1 - oz0), BAY_LIP + 0.02, taper=-45)
    bay += lip
    # side-wall tabs past the open end with a notch for a strap / rubber band;
    # the notch opens upward as printed, so no overhang
    for side in (-1, 1):
        yc = side * (BAY_OUT_W - BAY_WALL) / 2
        # kept inside the straight part of the wall so it never overhangs the
        # rounded corners below it
        tab = Pos(u1 + BAY_EAR / 2, yc, zc) * Box(BAY_EAR, BAY_WALL, BAY_OUT_H - 6.0)
        tab -= Pos(u1 + BAY_EAR / 2 + 1.5, yc, zin_c) * Box(BAY_EAR, BAY_WALL + 1, 12)
        bay += tab
    # diamond windows in the side walls and the bottom (weight, airflow);
    # diamonds are 45 deg on every edge as printed
    for uc in (-18.0, 18.0):
        for side in (-1, 1):
            win = Pos(uc, side * BAY_OUT_W / 2, zin_c) * Rot(90, 0, 0) * extrude(
                Rot(0, 0, 45) * Rectangle(14, 14), BAY_WALL * 3, both=True)
            bay -= win
        bay -= Pos(uc, 0, BAY_Z0) * extrude(Rot(0, 0, 45) * Rectangle(16, 16), BAY_WALL * 3, both=True)
    # rails for the light PCB: C-channels along the bay bottom, one per side.
    # Constant profile along the bay axis, so they print as plain walls.
    yo = BAY_OUT_W / 2
    yi = PCB_W / 2 + PCB_CLR                  # groove bottom (board edge)
    yl = PCB_W / 2 - RAIL_LEDGE               # inner edge of the ledges
    assert yo - RAIL_T >= yi, "PCB_W too wide for the rails"
    g_top, g_bot = PCB_Z_TOP + PCB_CLR, PCB_Z_BOT - PCB_CLR
    for side in (-1, 1):
        prof = (Pos(side * (yo - RAIL_T / 2), (BAY_Z0 + 3.5 + RAIL_Z0) / 2)
                * Rectangle(RAIL_T, BAY_Z0 + 3.5 - RAIL_Z0))
        prof += Pos(side * (yo + yl) / 2, g_top + RAIL_LIP_T / 2) * Rectangle(yo - yl, RAIL_LIP_T)
        prof += Pos(side * (yo + yl) / 2, g_bot - RAIL_LIP_T / 2) * Rectangle(yo - yl, RAIL_LIP_T)
        bay += extrude(Plane.YZ.offset(u0) * prof, BAY_LEN, dir=(1, 0, 0))
        # board stop in the groove, toward the open end: the board slides in
        # from the bolt-chamber end, connector end last, and its far end runs
        # up a 45 deg ramp on each side (also down as printed, so no support)
        # until its corners stop. That leaves J1 and J4 under the chamber's
        # floor slots; the diffuser's chamber-end wall keeps it there.
        vw, vi = yo - RAIL_T + 0.05, yl + 0.5   # wall to inside the ledge (LED keep-out) zone
        us = PCB_U0 + PCB_L + (PCB_W / 2 - vi)  # ramp end: the board's corners stop on the ramp
        stop = Polygon((us - (vw - vi), vw), (us, vw), (us, vi), align=None)
        sk = stop if side > 0 else stop.mirror(Plane.XZ)
        bay += Pos(0, 0, g_bot) * extrude(sk, g_top - g_bot, dir=(0, 0, 1))
    # diffuser screw bosses under the rail ledges (below the board's path).
    # The chamber side is a 45 deg slope (down as printed); the pilot is a
    # teardrop pointing toward the open end (up as printed).
    zb = RAIL_Z0 - DIFFUSER_BOSS_H
    for (ub, sv) in diffuser_screw_points():
        hb = DIFFUSER_BOSS_H
        prof = Polygon((ub - DIFFUSER_BOSS_L / 2, zb), (ub + DIFFUSER_BOSS_L / 2, zb),
                       (ub + DIFFUSER_BOSS_L / 2, RAIL_Z0 + 0.01), (ub - DIFFUSER_BOSS_L / 2 - hb, RAIL_Z0 + 0.01),
                       align=None)
        v0, v1 = DIFFUSER_BOSS_V0, yo
        boss = Pos(0, sv * (v0 + v1) / 2, 0) * extrude(Plane.XZ * prof, (v1 - v0) / 2, both=True)
        boss -= Pos(ub, sv * (v0 + v1) / 2, DIFFUSER_SCREW_Z) * Rot(90, 0, 0) * extrude(
            Rot(0, 0, -90) * teardrop(DIFFUSER_SCREW_PILOT, +1), v1 - v0 + 2, both=True)
        bay += boss
    # roof tab past the open end for the two bolts (up as printed)
    z0 = -HUB_Z
    bay += Pos(u1 + BAY_TAB_L / 2 - 0.5, 0, z0 - BAY_TOP_T / 2) * Box(BAY_TAB_L + 1, BAY_TAB_W, BAY_TOP_T)

    # Driver access, straight up from below with the battery, light board and
    # diffuser out. Every opening points toward the open end (up as printed).
    # 1) the four FC stack bolt heads in the roof: holes through the floor and
    #    the rail ledges, kept inside the rail walls
    keep = Box(BAY_LEN, 2 * (yo - RAIL_T), 60)
    z_lo, z_floor = RAIL_Z0 - 1.0, zin_bot + 0.01
    for (px, py) in stack_points():
        u, v = xy_bay(px, py)
        r = BAY_ACCESS_D / 2
        prof = Polygon((-r, -r), (r - 2.0, -r), (2 * r - 2.0, 0), (r - 2.0, r), (-r, r), align=None)
        cut = Pos(u, v, z_lo) * extrude(prof, z_floor - z_lo)
        bay -= cut & Pos(BAY_UC, 0, (z_lo + z_floor) / 2) * keep
    # 2) the two chamber bolts: slots from the open chamber end through the floor
    hw = BAY_ACCESS_D / 2
    ur = BAY_CHAMBER_BOLT_U + hw
    for side in (-1, 1):
        v = side * BAY_CHAMBER_BOLT_V
        slot = Polygon((u0 - 1, v - hw), (ur, v - hw), (ur + hw, v), (ur, v + hw), (u0 - 1, v + hw), align=None)
        bay -= Pos(0, 0, z_lo) * extrude(slot, zin_top - 2.5 - z_lo)

    # move into flight position, then cut the holes through the roof: bolts,
    # clearance for the FC stack bolt heads (teardrops pointing toward the open
    # end, which is up as printed), and the ESC lead notch over the chamber
    bay = Rot(0, 0, BAY_ANGLE) * bay

    def roof_hole(x: float, y: float, d: float) -> Part:
        return Pos(x, y, z0 - BAY_TOP_T / 2) * Rot(0, 0, BAY_ANGLE) * extrude(
            Rot(0, 0, -90) * teardrop(d, +1), BAY_TOP_T / 2 + 0.5, both=True)

    for (px, py) in stack_points():
        bay -= roof_hole(px, py, STACK_HEAD_D)
    for (bx, by) in bay_bolt_points():
        bay -= roof_hole(bx, by, BOLT_D)
    hw = WIRE_SLOT_W / 2
    lead = Polygon((u0 - 1, -hw), (u0 + 5, -hw), (u0 + 5 + hw, 0), (u0 + 5, hw), (u0 - 1, hw), align=None)
    bay -= Rot(0, 0, BAY_ANGLE) * Pos(0, 0, z0 - BAY_TOP_T - 0.5) * extrude(lead, BAY_TOP_T + 1)
    return bay


def light_pcb() -> Part:
    """Placeholder light board, in flight position (for renders and checks)."""
    u = PCB_U0 + PCB_L / 2
    return Rot(0, 0, BAY_ANGLE) * Pos(u, 0, PCB_Z_BOT) * extrude(Rectangle(PCB_L, PCB_W), PCB_T)


def vent_slot(w: float, z0: float, z1: float) -> Sketch:
    """Slot from z0 to z1 (sketch y), w wide, with a 45 deg point at the top."""
    return Polygon((-w / 2, z0), (w / 2, z0), (w / 2, z1 - w / 2), (0, z1), (-w / 2, z1 - w / 2),
                   align=None)


def slot_centres(span: float) -> list[float]:
    """Slot centres at DIFFUSER_SLOT_PITCH, centred, within +/- span/2."""
    n = int((span - DIFFUSER_SLOT_W) // DIFFUSER_SLOT_PITCH) + 1
    return [(i - (n - 1) / 2) * DIFFUSER_SLOT_PITCH for i in range(n)]


def diffuser_screw_points() -> list[tuple[float, int]]:
    """(u, side) of the two diffuser screws, bay axes: one at each end, on
    opposite sides. Lead-end boss clears the chamber end; open-end boss is
    inside the bay."""
    return [(BAY_U0 + DIFFUSER_BOSS_L / 2 + DIFFUSER_BOSS_H + 1.0, 1),
            (BAY_U1 - DIFFUSER_BOSS_L / 2 - 0.5, -1)]


def diffuser_screws() -> list[Part]:
    """M3 x 5 screws in flight position, modelled at the 2.5 mm pilot size
    (shank) plus a 5.5 x 1.7 mm head outside the diffuser wall (for checks)."""
    out = []
    yw = DIFFUSER_W / 2
    for (ub, sv) in diffuser_screw_points():
        shank = Pos(ub, sv * (yw - 2.5), DIFFUSER_SCREW_Z) * Rot(90, 0, 0) * Cylinder(DIFFUSER_SCREW_PILOT / 2, 5.0)
        head = Pos(ub, sv * (yw + 0.85 + 0.01), DIFFUSER_SCREW_Z) * Rot(90, 0, 0) * Cylinder(2.75, 1.7)
        out.append(Rot(0, 0, BAY_ANGLE) * (shank + head))
    return out


def diffuser_slots() -> list[tuple[str, float, float, float]]:
    """(wall, centre along the wall, z0, z1) of every vent slot, bay axes
    (u along the bay, v across), flight z."""
    led = (LOWEST_Z + DIFFUSER_FLOOR + 1.0, RAIL_Z0 - 0.5)       # LED-side gap
    top = (PCB_Z_TOP + 0.5, BAY_Z0 - 0.5)                         # board top-side gap
    assert led[1] - led[0] > DIFFUSER_SLOT_W and top[1] - top[0] > DIFFUSER_SLOT_W / 2 + 0.5
    assert led[1] < PCB_Z_BOT - 1 and top[0] >= PCB_Z_TOP + 0.5   # solid band stops the board
    slots = []
    for wall in ("+v", "-v"):                                     # long sides, LED gap only
        for c in slot_centres(DIFFUSER_L - 2 * 6.0):
            u = BAY_UC + c
            if any(wall[0] == ("+" if sv > 0 else "-")
                   and ub - DIFFUSER_BOSS_L / 2 - DIFFUSER_BOSS_H - 2.5 < u < ub + DIFFUSER_BOSS_L / 2 + 2.5
                   for ub, sv in diffuser_screw_points()):
                continue                                          # boss behind the wall here
            slots.append((wall, c, *led))
    for wall in ("+u", "-u"):                                     # ends, between the rail walls
        for c in slot_centres(2 * (PCB_W / 2 - RAIL_LEDGE) - 2.0):
            slots.append((wall, c, *led))
            slots.append((wall, c, *top))
    return slots


def light_diffuser() -> Part:
    """Translucent cup that slips up over the PCB rails, with vent slots.
    Flight orientation is also the print orientation (closed face on the bed):
    2 walls, 4 bottom layers, 0 % infill, no support."""
    r_in = DIFFUSER_CLR + 0.3
    c = extrude(RectangleRounded(DIFFUSER_L, DIFFUSER_W, r_in + DIFFUSER_WALL), DIFFUSER_H)
    c = chamfer(c.edges().group_by(Axis.Z)[0], 0.8)
    c -= Pos(0, 0, DIFFUSER_FLOOR) * extrude(
        RectangleRounded(DIFFUSER_L - 2 * DIFFUSER_WALL, DIFFUSER_W - 2 * DIFFUSER_WALL, r_in), DIFFUSER_H)
    t = DIFFUSER_WALL + 1.0
    for wall, c0, z0, z1 in diffuser_slots():
        prof = vent_slot(DIFFUSER_SLOT_W, z0 - LOWEST_Z, z1 - LOWEST_Z)
        if wall[1] == "v":
            v = (1 if wall[0] == "+" else -1) * (DIFFUSER_W - DIFFUSER_WALL) / 2
            c -= Pos(c0, v, 0) * extrude(Plane.XZ * prof, t / 2, both=True)
        else:
            u = (1 if wall[0] == "+" else -1) * (DIFFUSER_L - DIFFUSER_WALL) / 2
            c -= Pos(u, c0, 0) * extrude(Plane.YZ * prof, t / 2, both=True)
    for (ub, sv) in diffuser_screw_points():                   # screw holes, teardrops pointing up
        c -= Pos(ub - BAY_UC, sv * (DIFFUSER_W - DIFFUSER_WALL) / 2, DIFFUSER_SCREW_Z - LOWEST_Z) * extrude(
            Plane.XZ * teardrop(DIFFUSER_SCREW_CLR, +1), t / 2, both=True)
    return Rot(0, 0, BAY_ANGLE) * Pos(BAY_UC, 0, LOWEST_Z) * c


def shell(height: float) -> Part:
    """Vase-mode cup; print with the chamfered face on the bed."""
    s = extrude(RectangleRounded(BODY, BODY, BODY_R), height)
    return chamfer(s.edges().group_by(Axis.Z)[-1], SHELL_CHAMFER)


def top_shell() -> Part:
    """Top shell in flight position, with the hole the GPS mast comes up through.
    The hole is in the solid top layers (on the bed as printed), so the shell
    still prints in vase mode."""
    hole = GPS_NECK_W + 0.6
    return Pos(0, 0, TOP_SHELL_Z0) * shell(TOP_SHELL_H) - gps_local(
        Pos(0, 0, SHELL_TOP_Z - SHELL_TOP_T / 2) * Box(hole, hole, SHELL_TOP_T + 0.02))


def gps_board() -> Part:
    """Space taken by the receiver board on the cap plate (for checks/renders)."""
    pc = GPS_PLATE_R - GPS_MAST_R
    return gps_local(Pos(pc, 0, GPS_PLATE_Z + GPS_PLATE_T) * extrude(
        RectangleRounded(GPS_PLATE, GPS_PLATE, 1.5), GPS_BOARD_H))


def brace() -> Part:
    """Cross brace on top of the FC stack (see BRACE_*), flight position.
    Print flat: 4 walls, 0 % infill, 8 bottom and 8 top layers (solid), no support."""
    pts = stack_points()
    rs = math.hypot(*pts[0])
    plan = Rectangle(2 * rs, BRACE_BAR_W) + Rectangle(BRACE_BAR_W, 2 * rs)
    for (px, py) in pts:
        plan += Pos(px, py) * Circle(BRACE_BOSS_D / 2)
    for (px, py) in pts:
        plan -= Pos(px, py) * Circle(STACK_HOLE_D / 2)
    return Pos(0, 0, BRACE_Z0) * extrude(plan, BRACE_T)


def gps_cap() -> Part:
    """RTK GPS board plate on a socket that slips over the mast neck, held with one
    M3 x 20 bolt. Its skirt clamps the top shell down onto the mast shoulder.
    Flight position; print upside down (plate on the bed): 4 walls, 0 % infill,
    10 bottom layers, no support."""
    inner = GPS_NECK_W + 2 * FIT
    outer = inner + 2 * WALL
    cap = Pos(0, 0, GPS_CAP_Z0) * extrude(Rectangle(outer, outer) - Rectangle(inner, inner), GPS_SKIRT_H)
    pc = GPS_PLATE_R - GPS_MAST_R
    sq = Pos(pc, 0)
    plate = sq * RectangleRounded(GPS_PLATE, GPS_PLATE, 1.5)
    plate -= Rectangle(GPS_NECK_W - 2 * GPS_MAST_WALL - 1, GPS_NECK_W - 2 * GPS_MAST_WALL - 1)  # cable
    h = GPS_BOARD_HOLES / 2
    for sx in (-1, 1):                                     # board standoff holes
        for sy in (-1, 1):
            plate -= sq * Pos(sx * h, sy * h) * Circle(GPS_BOARD_HOLE_D / 2)
    cap += Pos(0, 0, GPS_PLATE_Z) * extrude(plate, GPS_PLATE_T)
    cap -= y_hole(0, GPS_BOLT_Z, outer + 2, -1)
    return gps_local(cap)


# ---------------------------------------------------------------- assembly / export
def assembly() -> dict[str, list[Part]]:
    parts: dict[str, list[Part]] = {"hub": [hub()], "arm": [], "motor_pod": []}
    a_, p_ = arm(), motor_pod()
    for a in (0, 90, 180, 270):
        r = Rot(0, 0, a)
        parts["arm"].append(r * a_)
        parts["motor_pod"].append(r * p_)
    parts["top_shell"] = [top_shell()]
    parts["gps_cap"] = [gps_cap()]
    parts["brace"] = [brace()]
    parts["battery_bay"] = [battery_bay()]
    parts["light_diffuser"] = [light_diffuser()]
    parts["diffuser_screw"] = diffuser_screws()
    return parts


def leg_region() -> Part:
    """The web-printed part of each leg, flight position (pod along +X)."""
    return Pos(LEG_CX, 0, LEG_FOOT_Z - 0.5) * extrude(Rectangle(LEG_W + 1.2, LEG_W + 1.2),
                                                       LEG_TUBE_Z1 - LEG_FOOT_Z + 0.5)


def pod_print(p: Part) -> Part:
    """Motor pod (or anything in its frame) moved the way print_parts places the pod."""
    q = Rot(180, 0, 0) * motor_pod()
    bb = q.bounding_box()
    return Pos(-bb.center().X, -bb.center().Y, -bb.min.Z) * Rot(180, 0, 0) * p


def on_bed(p: Part) -> Part:
    bb = p.bounding_box()
    return Pos(-bb.center().X, -bb.center().Y, -bb.min.Z) * p


def print_parts() -> dict[str, tuple[Part, int, dict]]:
    """name: (part in print orientation, quantity, how it is printed)."""
    return {
        "arm": (on_bed(Rot(0, -90, 0) * arm()), 4, {"mode": "web", "bottom": 0.0}),
        "hub": (on_bed(hub()), 1, {"mode": "fitting"}),
        "motor_pod": (on_bed(Rot(180, 0, 0) * motor_pod()), 4,
                      {"mode": "fitting", "web_region": pod_print(leg_region())}),
        "top_shell_vase": (on_bed(Rot(180, 0, 0) * top_shell()), 1, {"mode": "vase"}),
        "gps_cap": (on_bed(Rot(180, 0, 0) * gps_cap()), 1, {"mode": "fitting"}),
        "brace": (on_bed(brace()), 1, {"mode": "shell"}),
        # closed face on the bed
        "light_diffuser": (on_bed(Rot(0, 0, -BAY_ANGLE) * light_diffuser()), 1, {"mode": "shell"}),
        # standing on the chamber end: un-rotate to the bay's own axis, then that end down
        "battery_bay": (on_bed(Rot(0, -90, 0) * Rot(0, 0, -BAY_ANGLE) * battery_bay()), 1,
                        {"mode": "fitting"}),
    }


def printed_volume(p: Part, how: dict) -> float:
    """Rough printed volume in mm^3. Web/vase: wall area x line width plus bottom
    layers. Fittings: 70 % of the solid (thin walls are nearly all perimeter).
    Shell: modelled at its real wall and floor thickness, 0 % infill, so all of it."""
    if how["mode"] == "fitting":
        if "web_region" in how:                 # leg printed as a 1-wall web part
            web = p & how["web_region"]
            return (p.volume - web.volume) * 0.7 + printed_volume(web, {"mode": "web", "bottom": 0.0})
        return p.volume * 0.7
    if how["mode"] == "shell":
        return p.volume
    lw = VASE_WALL if how["mode"] == "vase" else LINE_W
    bottom = 0.8 if how["mode"] == "vase" else how["bottom"]
    vol = 0.0
    for f in p.faces():
        if abs(f.normal_at(f.center()).Z) < 0.7:
            vol += f.area * lw
        elif f.center().Z < 0.01:
            vol += f.area * bottom
    return vol


def layer_loops(p: Part, z: float) -> int:
    """Number of closed outlines the slicer sees on layer z (1 = no travel)."""
    verts, faces = p.tessellate(0.005, 0.1)
    v = np.array([(q.X, q.Y, q.Z) for q in verts])
    tris = v[np.array(faces)]
    d = tris[:, :, 2] - z
    segs = []
    for t, dd in zip(tris, d):
        pts = []
        for i in range(3):
            j = (i + 1) % 3
            if (dd[i] < 0) != (dd[j] < 0):
                s = dd[i] / (dd[i] - dd[j])
                pts.append(t[i] + s * (t[j] - t[i]))
        if len(pts) == 2:
            segs.append(pts)
    key = lambda q: (round(q[0] * 1e4), round(q[1] * 1e4))
    adj = defaultdict(list)
    for i, (a, b) in enumerate(segs):
        adj[key(a)].append(i)
        adj[key(b)].append(i)
    seen, n = set(), 0
    for i in range(len(segs)):
        if i in seen:
            continue
        n += 1
        stack = [i]
        while stack:
            j = stack.pop()
            if j in seen:
                continue
            seen.add(j)
            for q in segs[j]:
                stack.extend(adj[key(q)])
    return n


def report(parts) -> None:
    pla = 1.24e-3
    print(f"motor to motor {2 * MOTOR_RADIUS_POS:.0f} mm, arm {ARM_LEN:.0f} mm, "
          f"leg {-SOCK_Z - LEG_FOOT_Z:.0f} mm below the pod")
    adj = MOTOR_RADIUS_POS * SQ2
    print(f"prop tip gap {adj - PROP_DIAMETER:.1f} mm, prop tip to shell "
          f"{MOTOR_RADIUS_POS - PROP_DIAMETER / 2 - BODY / 2:.1f} mm")
    print(f"ground clearance under the diffuser {LOWEST_Z - LEG_FOOT_Z:.0f} mm, legs part of the pods: "
          f"{LEG_W:g} mm square web leg (1 wall, + slits)")
    print(f"GPS plate {GPS_PLATE_Z:.1f} mm above the hub mid-plane, through the top shell")
    print(f"clamp clearance {CLAMP_FIT} mm per side, pinch slit {PINCH_SLIT} mm")
    print(f"light PCB {PCB_L:.0f} x {PCB_W:.0f} x {PCB_T} mm, {RAIL_LEDGE:.0f} mm edge keep-out on the "
          f"long sides, {PCB_TOP_GAP:.0f} mm for top-side parts, LEDs {DIFFUSER_GAP:.0f} mm above the diffuser")
    print(f"diffuser vent slots: {len(diffuser_slots())} ({DIFFUSER_SLOT_W:g} mm wide at {DIFFUSER_SLOT_PITCH:g} mm)")
    print(f"battery bay inside {BAY_IN_L:.0f} x {BAY_IN_W:.0f} x {BAY_IN_H:.0f} mm, "
          f"outside {BAY_LEN + BAY_EAR:.0f} x {BAY_OUT_W:.1f} x {BAY_OUT_H:.1f} mm, 4 bolts")
    total = 0.0
    for name, (p, n, how) in parts.items():
        g = printed_volume(p, how) * pla
        total += g * n
        print(f"{name:18s} x{n}  ~{g:5.1f} g each  ({how['mode']})")
    print(f"frame total ~{total:.0f} g PLA")
    for name in ("arm",):
        p = parts[name][0]
        top = p.bounding_box().max.Z
        zs = [0.4, 2.0, top / 2, top - 0.5]
        print(f"{name}: loops per layer at z={zs}: {[layer_loops(p, z) for z in zs]}")
    pod, how = parts["motor_pod"][0], parts["motor_pod"][2]
    leg = pod & how["web_region"]
    lb = leg.bounding_box()
    zs = [round(z, 1) for z in np.linspace(lb.min.Z + 0.3, lb.max.Z - 0.3, 6)]
    print(f"leg (pod web region): loops per layer at z={zs}: {[layer_loops(leg, z) for z in zs]}")


def main() -> None:
    OUT_DIR.mkdir(exist_ok=True)
    parts = print_parts()
    for name, (p, _, _) in parts.items():
        export_stl(p, str(OUT_DIR / f"{name}.stl"), tolerance=0.005, angular_tolerance=0.1)
        export_step(p, str(OUT_DIR / f"{name}.step"))
    # slicer modifier for the pod: inside this box, 1 wall, 0 % infill, 0 top/bottom
    export_stl(pod_print(leg_region()), str(OUT_DIR / "motor_pod_leg_modifier.stl"))
    asm = assembly()
    export_step(Compound([p for ps in asm.values() for p in ps]), str(OUT_DIR / "assembly.step"))
    export_pcb_outline(OUT_DIR / "light_pcb_outline.dxf")
    report(parts)


def export_pcb_outline(path: Path) -> None:
    """Board outline plus the strips the rail ledges cover (keep LEDs out),
    origin at the board centre, for the PCB layout tool."""
    from build123d import ExportDXF, Unit

    dxf = ExportDXF(unit=Unit.MM)
    dxf.add_layer("Edge.Cuts")
    dxf.add_layer("KeepOut")
    dxf.add_shape(Rectangle(PCB_L, PCB_W).wire(), layer="Edge.Cuts")
    for side in (-1, 1):
        y = side * (PCB_W / 2 - RAIL_LEDGE / 2)
        dxf.add_shape((Pos(0, y) * Rectangle(PCB_L, RAIL_LEDGE)).wire(), layer="KeepOut")
    dxf.add_shape((Pos(-PCB_L / 2 + 1, 0) * Rectangle(2, PCB_W)).wire(), layer="KeepOut")
    dxf.write(str(path))


if __name__ == "__main__":
    main()
