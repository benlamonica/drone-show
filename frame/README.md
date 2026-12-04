# 3D-printed 6" drone-show frame

A parametric [build123d](https://github.com/gumyr/build123d) model of a
6" show quad, based on the tall-legged, shell-covered show drones in the
reference photos. Iterate in PLA+, then reprint the same files in PA6-CF.

![assembly](out/assembly.png)
![side](out/side.png)

## Design rules (v4)

The parts follow the Eclipson / 3DLabPrint method:

1. **Web parts (arms, and the legs on the motor pods)** are solid prisms cut with **0.05 mm slits that
   start at the outer skin** and run toward the centre without ever meeting.
   With 1 wall and 0% infill, each layer is **one closed loop**: the nozzle
   follows the skin, goes into a slit, around its tip and back out. There is no
   travel or retraction inside a layer, and every slit becomes a double-line
   web fused to the skin. `frame.py` slices each web part and checks that every
   layer is a single loop.
2. **Nothing needs support.** Every surface is vertical or slopes at 45 deg or
   less. Arm pockets are hexagons with 45 deg ridges, horizontal bolt holes are
   teardrops, and the hub windows are diamonds or have 45 deg roofs. The hub no longer has lips:
   the top shell slips over the outside of its ring. `frame.py` was checked for
   downward faces steeper than 45 deg in print orientation and found none.
3. **Fittings (hub, motor pods)** take the bolts, so they are normal prints.
   They are thin-walled, and the arms are held in them by pinch clamps.
   In the hub, the pinch slit used to stop 1.6 mm short of the inner end of
   the clamp ears, so seen from above the ears were a U joined at that end
   and couldn't close, and the arms pulled out. The slit now runs the full
   length of the ear block, so the two ears are separate bars like the
   pod's. The socket's end wall below the slit is still there as the arm
   stop. No bolt passes through a web part, because a hole would break its
   single loop. The motor plate runs back over the whole arm socket, so the
   pod sits on a flat face instead of the bare hex ridge, which lifted.
   The shaft hole only goes 5 mm below the motor plate (`MOTOR_SHAFT_CLR`)
   and ends in a 45 deg point.
4. **Legs are part of the motor pods**, straight down from under each motor,
   so they sit in the motor's own shadow and block less of the prop's air.
   Each leg is printed in one piece with its pod (no clamp, nothing to
   slip) but as a web part: a 19.4 mm square (`LEG_W`) modelled solid, with
   four 0.05 mm slits from the middle of each side running in to 0.3 mm
   from the centre (`LEG_WEB_R`), so the four webs join in the middle into a
   full + brace, the same as the arms. Printed with 1 wall, 0% infill and no top or bottom layers
   (through a modifier, see the parts table), every layer of the leg is
   one loop: a single-line skin with a double-line + web across the inside
   that braces all four sides against buckling. It's built for vertical load, not
   side load. The four motor screws sit on the diagonals, in the hollow
   cells, and a long 2 mm ball-end driver reaches them up the open foot. At
   the top of the leg the webs start at the block's rim and grow inward at
   45 deg, so nothing overhangs. The drones no longer stack.
5. **The top shell** is printed in vase mode.
6. **Battery bay**: a sleeve under the hub, directly beneath the FC. It bolts
   to the hub floor with four bolts of its own, two at each end. See below.
7. **GPS**: a hollow mast in one corner of the hub comes up through the top
   shell, and a cap with a receiver plate bolts onto it. See below.
8. **Clamp fit**: the arm sockets have 0.05 mm clearance per side
   (`CLAMP_FIT`), a light press fit before the clamp is tightened, and the
   pinch slits are 1.5 mm (`PINCH_SLIT`). With 0.15 mm and a 1 mm slit the
   clamp could close fully before it gripped, which is why the parts slipped.
9. **Cross brace**: a small separate + that screws onto the top of the FC
   stack with the stack's four top screws. The stack screws sit on the arm
   axes, so the + ties each pair of opposite stack corners together: when
   the hub box flexes along an arm, it has to pull against the brace. It
   just floats on the stack, so the stack height doesn't matter. Each screw
   has an 8 mm ring (a few lines of wall round the M3), joined by two 4 mm
   bars that cross at the centre. The hub floor is now 2 mm and the spokes
   4 mm wide as well.

![brace](out/brace.png)

![sections](out/sections.png)

## Layout

| Item | Value |
|---|---|
| Props / motor to motor | 6" / 270 mm |
| Prop tip gap / prop tip to shell face | 38.5 mm / 13.8 mm |
| Motors | RS2205: M3 on 16 mm and 19 mm diagonals (19 mm on the +45 deg one), 9 mm shaft hole; 3.6 mm motor plate, so use M3 x 6 |
| FC/ESC stack | 30.5 x 30.5 mm M3, rotated 45 deg, on 5 mm bosses on the hub floor (the same thickness as a 5 mm frame plate) |
| Body | 90 x 90 mm top shell, 28 mm tall, overlapping the hub ring by 4 mm; battery bay underneath; GPS cap on top |
| Arm | 12 x 20 mm hexagon (deep for vertical bending) with a + web, 86 mm long |
| Leg | part of the motor pod: 19.4 mm square, 1-wall web part with a full + web, open foot, 86 mm below the pod, directly under the motor |
| Ground clearance under the light diffuser | 38 mm |

The FC is mounted rotated 45 deg, so it still sees a normal **X quad**
(ArduPilot `FRAME_CLASS=1`, `FRAME_TYPE=1`).

## Parts and print settings (`out/`)

| File | Qty | Orientation (as exported) | Settings | Est. g (PLA) |
|---|---|---|---|---|
| `arm.stl` | 4 | standing on end | 1 wall, 0% infill, 0 top, 0 bottom | ~5.3 |
| `hub.stl` | 1 | as flown (floor on the bed) | 4 walls, 0% infill, 8 bottom layers (solid 1.6 mm floor), 5 top, no support | ~31 |
| `motor_pod.stl` | 4 | upside down, motor seat on the bed, leg pointing up (111 mm tall) | 4 walls, 0% infill, 18 bottom layers (solid 3.6 mm motor plate), 5 top, no support. **Plus the leg modifier** (below) | ~14 |
| `top_shell_vase.stl` | 1 | chamfer on the bed | spiral vase, 4 bottom layers | ~11 |
| `gps_cap.stl` | 1 | upside down, plate on the bed | 4 walls, 0% infill, 10 bottom layers (solid 2 mm plate), 5 top, no support | ~6 |
| `brace.stl` | 1 | flat | 4 walls, 0% infill, 8 bottom and 8 top layers (solid, 3 mm), no support | ~1.6 |
| `battery_bay.stl` | 1 | standing on the bolt-chamber end | 4 walls, 0% infill, 4 bottom, 4 top, no support | ~16.3 |
| `light_diffuser.stl` | 1 | as exported (closed face on the bed) | 2 walls, 4 bottom layers, 0% infill, translucent PETG, no support | ~6.5 |

**No generated infill.** Every part is modelled so that, with the walls
above (0.45 mm lines, 0.2 mm layers), each layer is all perimeter or solid
bottom layers. I checked this layer by layer: shrink each layer's outline by
4 line widths and see what's left. The only leftovers are:

* the plates printed on the bed (pod motor plate, hub floor, GPS cap
  plate), which the bottom-layer counts above make solid;
* the battery bay's stop lip, where the 4 mm lip meets the 1.2 mm wall and
  leaves a 1.6 mm hollow inside it at 0% infill (fine for a stop);
* slivers under 2 mm² around the bay's diffuser bosses and one hub layer,
  which the slicer's gap fill covers.

**Leg modifier.** Load `out/motor_pod_leg_modifier.stl` onto each pod as
a modifier (Bambu Studio: right-click the pod > Add modifier > Load...; it
is exported in the same position as `motor_pod.stl`, so it lands on the
leg). Inside it set: wall loops 1, sparse infill 0%, **top shell layers 0
and bottom shell layers 0**. Both must be 0: the leg is modelled as a solid
prism, so any bottom layers make the slicer lay a solid floor where the leg
meets the pod, right over the four motor screw holes, and any top layers
cap the open foot. The rest of the pod keeps the 4-wall settings (and
spiral/vase mode off, in case the project default is on for the top
shell). Check the slice
preview: the leg should be one thin skin with a + web joined in the
middle, hollow in the four corners. If your slicer drops the modifier somewhere else, place it by hand:
it's a 20.6 x 20.6 mm box from 10.7 mm above the bed to past the top of the
leg, centred on the leg (the pod's footprint is 49 x 28 mm; the leg is the
square column at one end).

The frame totals about **151 g in PLA**, including the battery bay, the light
diffuser and the GPS mast and cap. `.step` files of every part and
`assembly.step` are included as well. Use your Eclipson Bambu profile for the
arms, since it already handles the 0.05 mm slits.

## Assembly

1. Slide the arms into the hub sockets (15 mm) and the pod sockets (15 mm).
   Clamp each with an M3 x 16 bolt and nut through the teardrop hole in the
   clamp ears.
2. Motors: four M3 x 6 screws up through the plate into each motor. Reach
   them with a 2 mm ball-end hex driver at least 110 mm long, up through the
   open foot of the leg. The 3.6 mm plate leaves 2.4 mm of thread in the
   motor.
3. FC stack: M3 bolts from underneath the hub, up through the floor and the
   four 5 mm bosses into the stack standoffs. These are the same bolts you'd
   use on a 5 mm carbon plate. Button heads, because they sit in clearance
   holes in the bay roof. With the bay on, you can still reach them from
   below through the four 7 mm holes in the bay floor (battery, diffuser and
   light board out).
4. Cross brace: lay it on top of the FC stack and screw it down with the
   stack's four top screws (use screws about 3 mm longer than without it).
5. Motor wires run along the arms and into the hub through the diamond windows
   beside each socket. The USB cable to the FC goes in through one of the two
   wide windows next to the corner above the bay's lead end.
6. Battery bay (see the picture below):
   1. Drop four M3 nuts into the hex pockets on the four bosses inside the
      hub floor: two near the bay's open end, two near its lead end.
   2. Route the ESC power lead down through the 12 mm slot in the hub floor
      above the bay's bolt chamber. The light board's power and UART wires
      come up the same slot (step 7).
   3. Hold the bay up against the hub floor. Put two M3 x 8 bolts up
      through the roof tab past the open end. They're outside the bay, so a
      driver goes straight up beside it.
   4. Put the other two M3 x 8 bolts up through the roof of the bolt chamber
      at the lead end. A driver reaches them from below through the two
      slots in the chamber floor.
7. Light board and diffuser: solder the battery leads to J1 and plug the FC
   UART cable into J4 first. Slide the board into the rails **from the bolt
   chamber end** (the end with the wire slot), **connector end last**, until
   its far end stops on the ramps in the grooves near the open end. J1 and
   J4 then sit right under the chamber's floor slots: feed the wires
   straight up through them, across the chamber, and up through the roof
   notch and the hub-floor slot to the FC, beside the ESC power lead. Then
   push the diffuser up over the rails, and put in its two
   M3 x 5 self-tapping screws (pan or button head), one through each end of
   the diffuser's side wall into the boss behind it.
8. The top shell slips over the hub ring, and the GPS mast comes up through
   the square hole in its top.
9. The GPS cap slides over the mast neck, and one M3 x 20 bolt (and nut)
   goes across through the cap and the neck, near the top of the cap's
   skirt. The cap clamps the top shell down onto the mast shoulder, so the
   shell can't come off in flight.

## Battery bay

![battery bay](out/battery_bay.png)

![bay mount](out/bay_mount.png)

The bay is sized for the Ovonic 3S 2200 mAh pack (75 x 33 x 25 mm, +/-3 mm).
Its inside is 74 x 37 x 28 mm. It hangs directly under the FC stack and runs
along a diagonal, so the pack slides out toward a corner between two legs.
The checks sweep the worst-case 78 x 36 x 28 mm pack 95 mm out of the bay and
confirm it doesn't touch an arm, pod (or its leg), the hub or the diffuser.

* Leads first: a lip stops the pack, and the XT60 lead exits through the lip
  opening into the bolt chamber and out of its open end, where it meets the
  ESC lead coming down from the hub.
* The lip has no band along the roof, so the chamber bolt heads have room.
  Its chamber side is a 45 deg funnel, so it prints without support.
* The pack sticks out 1 to 4 mm at the open end so you can grab it.
* Retention: run a velcro strap or rubber band across the open end, through
  the notches in the two side tabs.
* Four M3 x 8 bolts hold it to the hub floor, two at each end, with nuts in
  the hub. The hooks are gone. The walls are 1.2 mm and the roof 2 mm; print
  with 4 walls and 0% infill.
* Driver access from below: two slots in the chamber floor reach the
  chamber bolts with the diffuser and light board off (the board's connector
  end sits under the chamber). Four 7 mm holes in the bay floor, through the rail ledges
  too, reach the FC stack bolt heads with the battery, diffuser and light
  board out.
* Changing the pack (`BATTERY_*` parameters) resizes the bay. The ground
  clearance is printed when you run `frame.py`.

The bottom shell has been removed, because a pack can't slide out of a closed
cup. Its job is now done by the light diffuser below.

## Light PCB (under the battery)

The LEDs are on the bottom of the drone, where the audience sees them. The
light board slides into two C-channel rails under the battery bay, with its
LEDs facing down. A translucent **diffuser** cup slips up over the
rails and covers the board. You can still slide the battery out above it
without touching the board.

* **Board:** 73 x 35 x 1.6 mm (`PCB_L`, `PCB_W`, `PCB_T`). `out/light_pcb_outline.dxf`
  has the board edge (layer `Edge.Cuts`) and the strips to keep LEDs out of
  (layer `KeepOut`), with the origin at the board centre, ready to import into
  KiCad.
* **Keep-outs:** 2 mm along both long edges, because the rail ledges cover the
  board edge above and below. Also 2 mm at the end that goes in first (the
  end away from J1 and J4), which rides up the rail stops. The stops are
  45 deg ramps in the grooves near the bay's open end; the board's corners
  stop on them.
* **Clearances:** 4 mm for top-side parts (connectors, driver) between the
  board and the bay floor, and 6 mm from the LEDs to the diffuser. Raise
  `DIFFUSER_GAP` for softer, more even light.
* **Loading:** slide the board in from the bay's bolt-chamber end, with the
  connector end (J1 battery leads, J4 FC UART, at the board's +x end in the
  KiCad layout) last, until its far end stops on the groove ramps near the
  open end. It then runs from just inside the chamber (`PCB_U0`) to 9.5 mm
  short of the open end, with J1 and J4 right under the chamber's floor
  slots. Push the diffuser on and put in its two M3 x 5 self-tapping
  screws; the diffuser's chamber-end wall sits 0.7 mm behind the board and
  keeps it from sliding back out.
* **Wires to the FC:** J1 and J4 sit under the bolt chamber, so the leads go
  straight up through the chamber's two floor slots (about 7 to 14.5 mm
  either side of the centre line), across the chamber, and up
  through the 12 mm roof notch and hub-floor slot (`WIRE_SLOT_W`) beside the
  ESC power lead. That slot comes up in the hub's corner above the bay's lead
  end, the same corner the FC's USB port faces. Nothing crosses the battery's
  path. To change the board, take out the two diffuser screws, pull the
  diffuser down, unplug J4 at the FC (or the board) and slide the board out
  of the bolt-chamber end.
* **Diffuser screws:** one at each end, on opposite sides. Each goes sideways
  through the diffuser's side wall into a boss under the rail ledge with a
  2.5 mm pilot hole. The bosses sit below the board and outside its LED
  area, so the board still slides out with the diffuser off. There are no
  side vent slots in front of the bosses.
* The rails have a constant profile along the bay, and the bay prints standing,
  so they print as plain walls with no support.
* **Vent slots:** the board is enclosed, so the diffuser has 32 slots, 3 mm
  wide at 8 mm (`DIFFUSER_SLOT_W`, `DIFFUSER_SLOT_PITCH`). The side slots are
  in the gap below the LEDs. Each end has one row below the board and one
  above it, so prop wash and forward flight move air along both faces of the
  board. A solid band of end wall is left level with the board, so the
  diffuser still stops it sliding out. Every slot has a 45 deg pointed top
  and prints without support.
* The slots break a vase loop, so the diffuser is a normal print: 2 walls
  (0.9 mm), 4 bottom layers, 0% infill. Print it in translucent **PETG, not
  PLA**, because the board runs warm. Its heat limit is set in the light
  controller README: plan on about 5 W continuous until the board has been
  bench-tested in the diffuser.

## GPS

The GPS mast is part of the hub: a hollow square tube in the corner away
from the bay's bolts. Its cable runs down inside it and comes out
through a window near the floor, facing the FC. The cap's plate is the same
45 x 45 mm as the RTK GPS board (`rtk-gps`), with its four M3 holes on the
30.5 mm stack pattern and a cable hole over the mast.

* Mount the board on four M3 standoffs, about 5 mm or longer (the FC stack's 6 mm rubber ones work). Its bottom is flat, and
  the standoffs leave room to run the JST-GH cables back under the board into
  the cable hole.
* Turn the board so its bottom-right corner (the compass) is the corner
  farthest from the hub, away from the ESC and the battery leads.

* The mast and the cap's skirt are 25 mm taller than in v3
  (`GPS_MAST_EXTRA`), so the plate sits 35 mm above the top shell and well
  above the props. The cap reaches down and clamps the top shell.
* For ArduPilot's GPS position offsets: the plate centre is 47 mm from the
  hub centre along the diagonal between two arms (the corner beside the
  bay, not over it), and its underside is 75 mm above the hub's mid-plane
  (top 77 mm). Measure from the FC to get the X, Y and Z for your build.
* The top shell hole is cut only through its 0.8 mm top (the 4 solid
  bottom layers as printed), so it still prints in vase mode. Check the
  slicer preview shows the hole.

## USB access

The FC's USB port faces the hub corner 90 deg counter-clockwise from the GPS
mast (seen from above), which is the corner above the bay's lead end. The two
ring windows beside that corner are wide "house" windows instead of diamonds:
from 9 mm beside the arm socket out to where the ring's corner starts, a flat
bottom at 8 mm below the hub mid-plane, vertical sides, and a 45 deg roof. A
USB plug fits through either one. The top shell still overlaps the ring
above them.

## Regenerating

```sh
pip install -r requirements.txt
python frame.py    # STL + STEP into out/, clearances, masses, loop check
python render.py   # PNG previews and layer sections into out/
python check.py    # overhangs, overlaps, slide-outs, screw access, one loop per layer
```

All dimensions are parameters at the top of `frame.py`. Keep `SLIT` equal to
the slit width your slicer profile is tuned for.

## Known limits / next iterations

* The masses are estimates (wall area times line width for the web parts,
  70% of the solid for the fittings), so weigh the first prints.
* Arms print with their layers running across the bending load, the same
  compromise as the Eclipson wings. This is fine for show flying, but they
  will break in a crash, and they are the cheap parts to replace. The legs
  print upright with the pod, so their layers also run across the bending
  load; a broken leg means reprinting the pod (about 1 hour more than a leg
  alone).
* The cross brace only stiffens the hub through the FC stack's standoffs.
  If the hub still flexes, the next step is tying the brace to the arm
  sockets as well.
* There's no mount yet for the GNSS antenna on the board's U.FL jack.
* `CLAMP_FIT` depends on your printer and material. If the arms won't go in, raise it to 0.1; if they still slip with the clamp tight,
  lower it to 0. PA6-CF shrinks a little more than PLA, so check it again
  on the final material.
* The hub went from about 18 g to 31 g with the floor, the GPS mast and the
  four bay nut bosses.
* The legs are single-wall: strong in compression, but a sideways knock
  (landing while drifting) can crack the skin. They're part of the pod, so
  a broken leg means reprinting the pod.
* The feet are open square tube ends. Dirt can get in; a press-on foot cap
  would keep it out if that's a problem.
* The drones don't stack any more.
* The diffuser screws are self-tapping into about 1.25 mm of plastic around a
  2.5 mm pilot.
  Don't over-tighten them. If the bosses strip, the next step is a
  heat-set insert.
