# OpenTether mechanical specification (v0.2)

Target: a single portable "pod" (280 x 328 mm footprint, about 340 mm tall
plus the router) that rides on the stock and positions itself with lines to
four corner posts, in the spirit of the GORDIX form factor, built the MPCNC
way: printed parts plus common hardware (608 bearings, 8 mm rod, M3/M4/M5
screws, NEMA17 motors). All geometry values that matter to the kinematics come
from `config/machines/pro.toml`; the CAD must read them, not copy them.

## What changed from v0.1

* **Self-traversing drum** (fixes the 17° fleet angle, review M-1). The drum
  slides on a rotating 8 mm REX (rounded-hex) shaft and a fixed follower tooth
  forces it to advance one groove pitch per turn, so the departure point stays
  fixed in space and the line arrives square to the fairlead at every payout.
  `fleet_distance_mm = 0` (kinematic). Shaft on two 608; driven at the inner
  end by the 96T belt pulley.
* **Reduction 6:1 as a GT2 belt stage** (review M-2): stock GT2 16T pulley
  (steel/aluminium, 9 mm belt) on the motor, printed GT2 96T on the drum shaft,
  closed-loop 9 mm belt 214 mm (107T), centre distance 43.56 mm, motor on a
  slotted mount for tensioning. Replaces the M1 72T spur gear, which did not
  fit the drum bay.
* **Braced-truss corner posts** >= 500 N/mm in every horizontal direction
  (review P-1): a 25 mm steel tube mast with three 2020 struts to feet on the
  table; posts 400 mm out in x and y from the stock corner.
* **Feet**: 25 mm ball-transfer units (M8 stud) are the default; the skid puck
  is the option.
* **Router**: Makita RT0701C, 65 mm clamp, 1.8 kg in the mass estimate.
* **Connector panel**: 22 mm latching mushroom E-stop, 24 V input, USB-C/CAN;
  mains (IEC inlet, fuse) and the no-volt-release router contactor in an
  external box.

## Global constraints

* Every printed part fits a 220 x 220 x 250 mm bed (Ender-3 class). Parts
  larger than that are split with alignment features and bolted.
* Wall/rib minimum 2.4 mm, holes for heat-set inserts (M3: 4.2 mm, M4: 5.6 mm)
  or captive nuts. Print orientation noted per part, no support where avoidable.
* Material: PETG or ASA for structure; PLA acceptable for jigs/spacers.
  Belt drive: stock metal 16T pulley; printed 96T in PETG or PA.
* Tolerances: holes +0.2 mm, sliding fits +0.3 mm, bearing seats -0.05 mm
  (press) for 608 (22 x 8 x 7) and 625 (16 x 5 x 5).

## Pod layout

Pod frame: origin on the spindle axis at the foot contact plane, z up.

| item | position / size |
|---|---|
| footprint | 280 (x) x 328 (y); corners relieved so the exit pulleys sit at the corners. The drum bays bulge locally to |y| ≈ 166 for the traversing-drum shaft bearing |
| exit pulley centres | (+-132, +-132) for both decks, vertical axis, line radius 8 mm; rims at y = +-140, inside the y faces |
| exit heights (line centre above foot plane) | lower deck 60, upper deck 140 |
| feet | 4 sockets at (+-118, +-118): default 25 mm ball transfer unit (M8 stud), or a 40 mm skid puck (UHMW tape); contact plane z = 0 |
| base plate | z 8..20, central opening 110 mm for bit/dust shoe |
| router | Makita RT0701C, 65 mm clamp (parametric: 65, 69 DeWalt DWP611, 52 spindle adapters), 1.8 kg, spindle axis at the origin; leave the top cord exit clear |
| Z axis | 50 mm travel, two 8 mm rods + LM8UU, T8 lead-8 screw + anti-backlash nut, NEMA17 on the Z top plate, top end-stop microswitch |
| dust shoe | attaches under the base plate, 38 mm (1.5") hose port, brush strip slot, magnet retention |
| electronics bay | side bays (left/right edges are free of line runs), fan grille, connector panel (below) |
| handle | top, carry handle that also protects the router |

## Line routing (contract with the kinematics)

Mirror-symmetric. Every line reaches its corner exit pulley travelling
parallel to the pod x axis, just inside the bottom edge (BL, BR) or top edge
(TL, TR):

| line | pulley centre | incoming run | wrap | arrival angle |
|---|---|---|---|---|
| BL | (-132, -132) | along y = -124, travelling -x | CCW (+1) | 90 deg (top of pulley) |
| BR | (+132, -132) | along y = -124, travelling +x | CW (-1) | 90 deg |
| TR | (+132, +132) | along y = +124, travelling +x | CCW (+1) | -90 deg (bottom) |
| TL | (-132, +132) | along y = +124, travelling -x | CW (-1) | -90 deg |

The line then leaves the pulley toward its post anywhere in the outward
quadrant (wrap 3..92 deg). The pod body must not touch a line anywhere in
that range: relieve the corners and keep the outer faces behind the pulley
rims.

Upper and lower deck lines of the same corner run in the same vertical plane
80 mm apart and go to the same post.

## Winch module (8 on the Pro, 4 on the Lite)

One design, mirrored for left/right. Each module serves one line.

* **Self-traversing drum**: printed, helical groove, root diameter 40.0 mm
  (line-centre radius 20.75 mm), groove pitch 2.0 mm, 26 usable turns + 2 dead
  turns, flanges at both ends, line anchor (cross-hole + set screw / knot
  pocket) at the inner end. The bore is a 7 mm hex: the drum slides axially on
  a rotating **8 mm REX** (rounded-hex, tips ground to 8 mm) shaft carried by
  two 608 bearings in the frame. A fixed **follower tooth** (PTFE or printed,
  replaceable) rides in the empty groove next to the departure point and forces
  the drum to advance one groove pitch per turn, so the departure point is
  fixed in space and the line arrives square to the fairlead at every payout
  (`fleet_distance_mm = 0`).
  * Follower load (axial friction of the drum on the shaft under the line's
    radial load, μ = 0.2): 16 N at t_max (80 N), 6 N at t_ref (30 N); allow
    ×1.4 (~22 N) for the wrap resultant. Low; the PTFE tooth is a wear part.
  * Drum travel = groove length = 56 mm. Axial budget: drum body 62 + travel
    56 + pulley zone 20 + 2×608 14 ≈ 149 mm within the 160 mm half-depth, but
    the departure is pinned at y = 124, so the drum body sweeps y 66..180
    (`winch_calc.drum_envelope`). **Open item:** at full wind the inner flange
    would run 25.5 mm into the 96T pulley hub (ends at y 91.5), and at full
    payout the outer flange would run 23 mm past the outer 608 (y 157). The CAD
    and the checks model the drum at mid-travel only. Needs fewer usable turns,
    a shorter drum, or a different departure position before the drum can
    traverse its full stroke.
* **Drive, 6:1, GT2 belt** (2 mm pitch, 9 mm wide):
  * Motor: stock **GT2 16T** pulley (steel/aluminium, 5 mm bore, two set screws,
    double flanged), pitch dia 10.19 mm, hub towards the motor, 0.5 mm off the
    mount plate (pulley y 68..86, belt plane y 75.75..84.75).
  * Drum: printed **GT2 96T** (`winch_pulley96`, PETG/PA), pitch dia 61.12,
    OD 60.61, 11 mm toothed face, one 1.2 mm guide flange (r 31.3) on the drum
    side; hub with a 7 mm hex bore on the REX shaft and an M3 set screw in a
    heat-set insert, where the 72T gear was (y 70.5..91.5). The double-flanged
    16T sets the belt tracking (Gates practice for short centre distances).
  * Belt: closed loop **214 mm (107T)**, 9 mm, glass-fibre reinforced. Centre
    distance 43.56 mm. Motor axis at 219.4° in the module xz plane (BL
    convention; 39.4° below horizontal, outward): (66.66, z0 − 6.9) at TR. The
    mount slots allow −2.5 mm (fit the belt) / +1.5 mm (tension) along the line
    of centres.
  * Why 214 mm and not 232+: the load-cell bar and yoke sit 2-3 mm outboard of
    the drum pulley rim in the belt plane, so the tight span must leave the
    96T below about 20° (it leaves at 14.8°, 16.2° at full slot). That puts the
    motor outward-down; its body is bounded by the base plate and the Z rod
    holder below and by the dust elbow bore on the right (motor right edge
    ≤ 89 mm). A longer standard loop (232 mm needs 54 mm centres) puts the
    motor through the rod holder or the dust duct.
  * Clearances (CAD, measured): tight span to the yoke ≥ 2.3 mm and to the load
    cell ≥ 2.3 mm over the whole slot; 96T to yoke 1.7 mm, to the upper deck
    frame 0.7 mm, to the drum 0.5 mm (mid-travel).
  * Load at t_max (80 N line): drum torque 1.66 N·m → effective pull
    Te = 54.3 N on the 96T. Installation tension 38 N per span (slack span
    keeps 0.2 Te) → tight span 65 N, slack 11 N; motor torque 0.28 N·m
    (motor 0.59 N·m holding); drum-shaft belt load ~69 N. At t_ref (30 N):
    48 / 28 N. Quoted 9 mm GT2 working tensions: 39 N (generic "111 N per
    inch" spec, scaled), ~101 N (glass-fibre, 285 N per inch), ~120 N
    (calculator reference) → tight-span utilisation 1.66 / 0.65 / 0.54.
    Use a glass-fibre (Gates LL-2GT class) belt, not a generic rubber loop.
    Teeth in mesh on the 16T: 4.8 (wrap 108°), below the 6 that Gates asks
    for full rating (factor ~0.76), so check for tooth jumping at t_max on the
    first build. `cad/opentether_cad/winch_calc.py` prints these numbers.
  * The motor sits low, so the mount plate reaches down to z0 − 28 under the
    motor. In that zone the deck-frame bottom rail is cut away, the Z rod-holder
    wings are lowered to z 30 (M4 heads sunk), the T8 screw holder boss has
    flats, and the dust elbow has a notch that leaves the 34 mm bore closed
    (≥ 1.1 mm wall). The yoke beam end is narrowed to xc − 4.5 with a 1.5 mm
    chamfer where the tight span passes.
* **Motor**: NEMA17 42 x 42 x 48, 0.59 N·m class, axis parallel to the drum.
* **Tension sensing**: three-roller sensor in the straight run between drum and
  fairlead. Two fixed rollers and one centre roller on a 5 kg bar load cell
  (80 x 12.7 x 12.7 mm), centre roller offset so the line deflects 10° each side
  (force on the cell = 2 T sin10° = 0.35 T). Rollers are 625 bearings on M5
  shoulder bolts with printed sleeves. Position unchanged from v0.1 (departure
  fixed), so the sensor sees the line square at all payouts.
* **Fairlead**: two vertical rollers (inner 625 pair, outer MR63 pair) forming
  a 2 mm slot, aligned with the arrival run.
* **Exit pulley**: printed/turned pulley, deep groove, 625 pair, vertical axis,
  line-centre radius 8 mm.
* **Terminal / zero seat**: the line end carries a printed terminal with a
  swivel ring for the post; when fully retracted it seats on the exit-block
  zero lips (θ = 0).

Internal line length (drum departure → sensor → fairlead → exit arrival, as
modelled) ≈ 99.5 mm, now constant (the fleet term is gone).

## Corner posts (4) — braced truss

* **Target**: >= 500 N/mm in every horizontal direction at both line heights
  (review P-1). The v0.2 truss reaches ~1900 N/mm (worst direction/height) in
  the frame model with a 1/2000 mm/N lumped joint-compliance allowance (bare
  frame ~43000 N/mm). Direction-independent because the feet splay at 120°.
  See `cad/opentether_cad/post_fea.py`.
* **Structure**: a vertical 25 mm steel tube mast (2 mm wall, ~175 mm) at the
  post anchor, braced by three 2020 aluminium struts to feet on the table at a
  170 mm radius. Printed base bracket (clamps the table/spoilboard corner,
  sockets the mast foot and lower strut ends), printed apex gusset (mast top +
  upper strut ends), printed strut feet. M5 T-nuts/bolts, M6 table clamp screws.
* **Collars / rings**: printed split collars (clamp the 25 mm mast) set the line
  heights (stock + 60 and + 140), a swivel ring between the collars at each
  height; a printed height-gauge set (6-25 mm stock) sets them without
  measuring. Mass ≈ 1.4 kg per post; ~1.26 m of 2020 and one mast tube each.
* **Placement**: posts 400 mm out in x and y from the stock corner (TOML
  anchors). Table-standing: the feet need the table to extend ~170 mm beyond
  each post. For a full 2440 × 1220 sheet that is a working surface of about
  2980 × 1760 mm.

## Tool modules (share the router clamp)

* Router clamp Ø65 (parametric), with dust-shoe interface.
* Pen plotter: Ø65 plug with spring-loaded pen holder up to 13 mm pen.
* Laser: Ø65 plug carrying a 10 W class diode module (40 x 40 heatsink
  pattern) with air-assist nozzle, focus at the stock surface when Z = 0.
* Cross-line laser pointer (5 mW, 12 mm) next to the spindle for jogging to
  the stock origin.

## Interference and assembly checks the CAD must run

* No solid intersects any line path for wrap 3..92 deg on all corners, both
  decks (sweep the departure direction, check the line segment from the
  departure point 400 mm outward).
* Router, Z carriage, rods and winches do not intersect over the full Z
  travel.
* No static interference anywhere in the assembly (v0.2: zero pairs). Only
  bearing press fits and the intended contacts in `checks.INTENDED` (shafts in
  bores, belt on its pulleys) are exempt; there is no list of known overlaps.
* Each printed part fits the 220 x 220 x 250 bed.
* Report mass estimate (printed parts at 30 % infill-equivalent density +
  hardware list masses).
