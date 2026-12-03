# OpenTether assembly guide (v0.2)

This is the build order for the pod, the corner posts and the winding of the
tether lines. It assumes the printed parts from `cad/parts.md` and the hardware
from `cad/build/hardware_<variant>.json` (summarised in `bom/BOM.md`).

Read `docs/mechanical-spec.md` first for the layout, and the review notes in
`docs/review/review-v0.1.md` for the safety items (E-stop, NVR). Mains wiring is
out of scope here; see the electronics/wiring documentation.

## Tools required

- Soldering iron with a heat-set-insert tip (M3 4.2 mm, M4 5.6 mm, M5 6.4 mm).
- Hex drivers 1.5-5 mm, small adjustable spanner, M3/M4 nut drivers.
- Calipers, a small torque driver (0.5-3 N·m) for the pulley set screws and collars.
- Thread-lock (medium) for the 16T pulley and 96T pulley set screws.
- A luggage scale or a 0.5 kg weight + ruler, or a phone spectrum app, for the
  belt tension check.
- Hacksaw or chop saw + file for the 2020 extrusion and the 25 mm mast tube.
- A flat reference surface for squaring the decks.

## 0. Preparation

1. Press all heat-set inserts before assembly: M3 (96T pulley hub, panels,
   Z top plate), M4 (deck frames, base plate, collars, covers), M5 (sensor
   bracket). Seat them square and flush; let them cool before loading.
2. Deburr the drum hex bore and the REX shaft tips; test that each drum slides
   freely along its shaft by hand with no rock.

## 1. Winch module (build 8 for Pro, 4 for Lite, on the bench)

Each module is one line. Left-hand and right-hand modules are mirror images.

1. Fit the two **608** bearings into the frame bosses: one in the motor-mount
   inner boss, one in the deck-frame outer wall boss (the outer boss bulges to
   |y| = 166 so the drum can traverse past the nominal wall).
2. Push the **8 mm REX hex shaft** through the motor-mount 608 from the motor
   side. Hang the **GT2 9 mm belt (214 mm closed loop)** on the printed **96T
   pulley** and slide the pulley onto the shaft, flange towards the drum. The
   closed belt has to go on now: once the shaft sits in both 608 it cannot be
   threaded past the bearings.
3. Slide the **drum** onto the hex shaft (7 mm hex bore) and push the shaft
   into the outer 608. It must spin freely and float axially a little. The
   drum drives through the hex and slides along it.
4. Set the 96T 0.5 mm clear of the drum's inner flange (drum at mid-travel)
   and 1 mm clear of the motor-mount boss, and lock it with the M3 set screw
   (thread-lock) on a hex flat.
5. Mount the **follower tooth** (PTFE or printed) to the sensor bracket so its
   tip sits in the empty groove next to the departure point. It forces the drum
   to advance one groove pitch per turn, keeping the departure fixed.
6. Push the stock **GT2 16T pulley** (9 mm belt, 5 mm bore) onto the NEMA17
   shaft, hub towards the motor, flush with the shaft end (hub 0.5 mm off the
   mount plate). Tighten one set screw on the shaft flat (thread-lock). Bolt the
   motor to the slotted mount with 4x M3x8 + washers, finger tight, slid fully
   towards the drum (−2.5 mm end of the slot).
7. **Belt and tension.** Lift the belt from the 96T over the 16T. Check that the
   belt runs centred between the 16T flanges and square across the 96T face.
   Slide the motor outward along the slot (away from the drum) until the belt
   is tensioned, then tighten the 4 M3. Target installation tension 38 N per
   span (`winch_calc.py`). Check either way:
   * deflection: press the outer (upper) span at mid-span with 4.3 N (440 g)
     and the belt should deflect about 1.0 mm (span 35.3 mm);
   * frequency: pluck the span. It should ring at about 740 Hz (±10 %; phone
     spectrum or belt-tension app, 9 mm GT2 at 14 g/m).
   The upper span is always the tight side (line tension never reverses). If
   the 16T jumps a tooth at t_max during the first calibration, add tension
   towards the +1.5 mm end of the slot. Re-check after the first hour of
   running.
8. Build the three-roller tension sensor: two fixed rollers (2x 625 each on an
   M5x70 shoulder bolt) and the centre roller (2x 625 on an M5x65 bolt) on the
   **5 kg bar load cell**. Mount the cell fixed end to the outer wall, free end
   to the yoke. The centre roller offsets the line 10° each side. Keep the
   narrowed, chamfered end of the yoke on the drum side: the tight belt span
   passes 2.3 mm below it.
9. Assemble the exit block: the fairlead (inner 625 pair on M5, outer MR63 pair
   on M3, 2 mm slot) and the exit pulley (625 pair on a 5 mm pin). Bolt it to
   the deck-frame end wall.

## 2. Base plate and decks

1. Lay the four base-plate quadrants face down, fit the butterfly keys from the
   top, bolt them, and screw the keys into the plate inserts. (The DXF
   aluminium/ply plate is the recommended alternative; see `cad/README.md`.)
2. Fit the **feet**: default **25 mm ball-transfer units** (M8 stud + nut) into
   the foot sockets via the BTU adapters. The UHMW skid pucks are the option.
3. Mount the lower deck frames on the base plate with the M4 tie rods from
   below (nuts in the hex pockets). Add the winch modules, exit blocks, sensor
   assemblies.
4. Route each line: under fixed roller 1, over the centre roller, under fixed
   roller 3, through the fairlead slot, around the exit pulley, through the
   zero-seat slot. Leave the terminal loose for now.
5. Stack the upper deck frames on the same tie rods (Pro). On the Lite the
   upper frames are plain structural spacers.

## 3. Z axis and tool

1. Fit the Z rod holders and the 8 mm rods, the T8 screw lower 608, the T8
   screw and anti-backlash nut.
2. Slide the carriage (4x LM8UU) onto the rods, engage the T8 nut.
3. Fit the Z top plate halves, the Z NEMA17 + coupler, and the end-stop micro-
   switch at the top. Check 50 mm of free travel.
4. Clamp the **Makita RT0701C** router in the 65 mm carriage clamp. Leave the
   power-cord exit clear at the top and route it to the drag chain / umbilical.
   The router has a lock-on slide switch (keep it on for SSR/contactor control)
   and a manual speed dial (set per material; the controller cannot change it).

## 4. Electronics bay and covers

1. Mount the controller, drivers and the 24 V distribution in the side bays.
2. Fit the left **connector panel**: the 22 mm latching mushroom **E-stop**,
   24 V input, USB-C and CAN (GX12). Mains (IEC inlet, fuse) and the **no-volt-
   release (NVR) router switch / contactor** live in a separate external box;
   only the E-stop low-voltage contacts and the 24 V/data enter the pod.
3. Wire the E-stop: one NC contact drops the contactor coil (router off and
   stays off until a deliberate restart), the second contact goes to an MCU
   input for M112 (see review S-1).
4. Fit the bay covers (left: 40 mm fan grille; right: 38 mm dust port), the
   dust shoe and elbow (its notches clear the right-hand drum motors), the
   drum-bay top covers, and the carry handle.

## 5. Corner posts (braced truss, build 4)

1. Cut four 25 mm steel tube masts to 175 mm and twenty-four 2020 struts to the
   lengths in `cad/build/hardware_<variant>.json` (apex ≈ 244 mm, mid ≈ 232 mm).
2. Clamp the base bracket to each table/spoilboard corner with the two M6
   screws. Socket the mast foot.
3. Bolt the three struts between the apex gusset (mast top) and the three strut
   feet at 120°, feet at 170 mm radius, with M5 T-nuts. Check the mast is
   plumb.
4. Set the split collars with the printed height gauge for the stock thickness
   (collars at stock + 60 and stock + 140). Put a swivel ring between the
   collars at each line height; on the Pro use the deck-spacer gauge to set the
   upper ring exactly 80 mm above the lower one.

## 6. Line winding (self-traversing drum)

Per line, with the drum on its shaft and the follower engaged:

1. Tie the line to the drum anchor (cross-hole + knot pocket, M3 set screw) at
   the inner (pulley-side) dead-turn end.
2. Wind **2 dead turns**, keeping tension, so the line seats in the groove. The
   left-hand and right-hand drums are opposite helices; wind in the direction
   that pulls the line toward the departure side.
3. Continue winding the 26 usable turns. The follower advances the drum one
   pitch per turn, so the line always lays into the next empty groove and the
   departure point stays fixed, square to the fairlead.
4. Feed the free end through the sensor, fairlead and exit pulley; crimp/knot
   the printed terminal; hook it to the post swivel ring.
5. Retract fully and confirm the terminal seats on the exit-block zero lips
   (θ = 0). Pre-stretch the line (hang ~t_max) before calibration.

## 7. Table / spoilboard size and post placement

- Posts stand **400 mm out in x and y** from the stock corner (TOML anchors).
  For a 2440 × 1220 mm sheet the posts sit at (0,0), (3240,0), (3240,2020),
  (0,2020) in the anchor frame; the sheet origin is at (400, 400).
- Each post is a **table-standing braced tripod**: its three feet splay to a
  170 mm radius on the table. The table (or spoilboard) must extend at least
  ~170 mm beyond each post, i.e. a working surface of about **2980 × 1760 mm**
  for the full sheet. The feet are screwed down (M5) for the truss to reach its
  rated stiffness.
- The pod needs the sheet clear of obstructions over its whole travel; keep the
  umbilical overhead or in a drag chain so it does not foul the lines.
