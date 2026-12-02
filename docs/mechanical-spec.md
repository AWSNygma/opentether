# OpenTether mechanical specification (v0.1)

Target: a single portable "pod" (280 x 280 mm footprint, about 220 mm tall
plus the router) that rides on the stock and positions itself with lines to
four corner posts, in the spirit of the GORDIX form factor, built the MPCNC
way: printed parts plus common hardware (608 bearings, 8 mm rod, M3/M4/M5
screws, NEMA17 motors). All geometry values that matter to the kinematics come
from `config/machines/pro.toml`; the CAD must read them, not copy them.

## Global constraints

* Every printed part fits a 220 x 220 x 250 mm bed (Ender-3 class). Parts
  larger than that are split with alignment features and bolted.
* Wall/rib minimum 2.4 mm, holes for heat-set inserts (M3: 4.2 mm, M4: 5.6 mm)
  or captive nuts. Print orientation noted per part, no support where avoidable.
* Material: PETG or ASA for structure; PLA acceptable for jigs/spacers.
  Gears in PETG/PA.
* Tolerances: holes +0.2 mm, sliding fits +0.3 mm, bearing seats -0.05 mm
  (press) for 608 (22 x 8 x 7) and 625 (16 x 5 x 5).

## Pod layout

Pod frame: origin on the spindle axis at the foot contact plane, z up.

| item | position / size |
|---|---|
| footprint | 280 x 280, corners relieved so the exit pulleys sit at the corners |
| exit pulley centres | (+-132, +-132) for both decks, vertical axis, line radius 8 mm (16 mm line-centre diameter), pulley rim flush with the outer faces |
| exit heights (line centre above foot plane) | lower deck 60, upper deck 140 |
| feet | 4 sockets at (+-118, +-118): accept a 40 mm skid puck (UHMW tape) or a 25 mm ball transfer unit (M8 stud); contact plane z = 0 |
| base plate | z 8..20, central opening 110 mm for bit/dust shoe |
| router | Makita RT0701C class, 65 mm clamp (parametric diameter: 65, 69 DeWalt DWP611, 52 spindle adapters), spindle axis at the origin |
| Z axis | 50 mm travel, two 8 mm rods + LM8UU, T8 lead-8 screw + anti-backlash nut, NEMA17 on the Z top plate, top end-stop microswitch |
| dust shoe | attaches under the base plate, 38 mm (1.5") hose port, brush strip slot, magnet retention |
| electronics bay | side bays (left/right edges are free of line runs), fan grille, connector panel with E-stop jack, DC input |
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

* Drum: printed, helical groove, root diameter 40.0 mm (line-centre radius
  20.75 mm), groove pitch 2.0 mm, 26 usable turns + 2 dead turns, flanges at
  both ends, line anchor (cross-hole + set screw or knot pocket) at the inner
  end. Axis parallel to the pod **y** axis, so the line leaves the drum
  travelling along x. Two 608 bearings on a fixed 8 mm axle.
* Drive: spur gears module 1.0, 12T pinion on the motor (5 mm D shaft, set
  screw nut trap; a steel M1 12T pinion is the upgrade) and 60T printed gear
  on the drum, face width 20 mm (5:1). Centre distance 36 mm, slotted motor
  mount for backlash. Lines are always in tension so the gear load never
  reverses; backlash does not reach the cut.
* Motor: NEMA17 42 x 42 x 48, 0.59 N*m class, axis parallel to the drum.
* Drum position: in the same half of the pod as its corner (BL drum in the
  left half of the bottom side, BR drum in the right half, etc.), so lines of
  the same edge do not cross. Fleet: the departure point moves +-26 mm along
  the drum axis (y). The fairlead sits about `fleet_distance_mm` (85 mm,
  from the TOML) from the drum, just before the exit pulley, and fixes the
  run at y = +-124.
* Tension sensing: three-roller sensor in the straight run between drum and
  fairlead. Two fixed rollers and one centre roller on a 5 kg bar load cell
  (80 x 12.7 x 12.7 mm, M4/M5 mounting), centre roller offset so the line
  deflects 10 deg on each side (force on the cell = 2 T sin 10 deg = 0.35 T).
  Rollers are 625 bearings on M5 shoulder bolts with printed sleeves, at
  least 56 mm long so the line can traverse with the fleet.
* Fairlead: two vertical 625-bearing rollers forming a 2 mm slot (or a
  printed eyelet with a PTFE insert), aligned with the arrival run.
* Exit pulley: printed or turned pulley with a deep groove on a 625 pair,
  vertical axis, line-centre radius 8 mm.
* Terminal / zero seat: the line end carries a printed terminal (swivel ring
  for the post). When fully retracted the terminal seats against a stop on
  the exit pulley housing; this is the absolute zero (theta = 0).

## Corner posts (4)

* Bracket clamps to a spoilboard/table corner (12-40 mm thick) with two
  thumbscrews or screws down into the spoilboard, and cantilevers a post
  250 mm out in x and y from the stock corner (anchor frame layout in the
  TOML). Split into printed segments + a 20 x 20 aluminium extrusion or a
  pair of 12 mm steel tubes as the arm (printed-only arm is not stiff enough).
* Post: 12 mm steel rod, vertical, 220 mm long.
* Collars: printed split collars with M4 thumbscrews set the line heights
  (stock thickness + 60 and + 140). A printed height gauge block set
  (6, 9, 12, 15, 18, 25 mm stock) sets them without measuring.
* Swivel ring: each line terminal hooks to a ring that rotates freely on the
  post between collars, so the line's extension passes through the post axis.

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
* Each printed part fits the 220 x 220 x 250 bed.
* Report mass estimate (printed parts at 30 % infill-equivalent density +
  hardware list masses).
