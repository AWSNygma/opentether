# OpenTether CAD v0.2 design notes (layout record)

Pod frame: origin on the spindle axis at the foot plane, z up. Numbers are
for the TR module of the lower deck (z0 = levels.lo = 60); the code derives
them from the TOML in `opentether_cad/params.py` and `winch.layout()`.
BL = TR rotated 180 deg (left-hand parts), BR = mirror in y and TL = mirror
in x (right-hand parts). Upper deck = +80 (levels.hi - levels.lo).

## v0.2 changes
* Self-traversing drum (fixes M-1). Kinematic `fleet_distance = 0`; the
  departure point is fixed in space by a follower tooth, so the physical
  drum-axis -> fairlead setback (85 mm) is decoupled from the kinematic fleet.
  `params.drum_setback = 85`, `drum_x = fair_x - drum_setback = 33`.
* Drum bore is a 7 mm hex; it slides on an 8 mm REX shaft carried by two 608 in
  the frame (inner 608 in the motor-mount boss at y~60; outer 608 in the wall
  boss at y~157, which bulges to |y| = 166). The 96T pulley is fixed to the
  shaft at the inner end; the drum slides relative to it. The drum and pulley
  hex bores are 7.25 / 7.2 mm across flats (the earlier v0.2 drum/gear bores
  were sized across corners, i.e. too small for the shaft).
* 6:1 GT2 belt (replaces the M1 72T spur, which did not fit): stock 16T
  (9 mm belt) on the NEMA17, printed 96T on the shaft, closed loop 214 mm
  (107T), centre distance 43.56, motor at 219.4 deg (BL convention), slotted
  mount -2.5 / +1.5 mm along the line of centres.
* Feet: 25 mm ball-transfer units default (`foot_type = "ball"`).

## Line run (TR, travelling +x along y = +124)
* Departure from the drum bottom at z0 (drum centre z0 + 20.75), fixed at
  y = run_y = 124 for all payouts (traversing drum + follower).
* Drum x = fair_x - drum_setback = 118 - 85 = 33. The 96T guide flanges
  (r 31.3) of the mirrored drums leave 3.4 mm at x = 0.
* Fairlead x = 118: inner roller 2x 625 at y = 115, outer roller 2x MR63 at
  y = 128 (2 mm slot centred on y = 124).
* Exit pulley centre (132, 132), line radius 8, arrival (132, 124).
* Sensor: fixed rollers under the line at x = 54, 90; centre roller over it at
  x = 72 on the 5 kg bar cell, 10 deg each side. Position unchanged from v0.1.
* Internal length drum -> arrival (as modelled) = 99.5 mm, now constant.

## Follower tooth
* Fixed (mounted to the sensor bracket), rides in the empty groove next to the
  departure, advances the drum one pitch per turn.
* Axial load = friction of the drum on the shaft under the line's radial load,
  mu 0.2: 16 N at t_max (80 N), 6 N at t_ref (30 N); x1.4 (~22 N) for the wrap
  resultant. Low; PTFE or printed, replaceable.

## Drum axial envelope (self-traversing)
* body 62 + travel 56 + pulley zone 20 + 2x608 14 = 149 mm within the 160 mm
  half-depth, but the departure is pinned at y = 124, so the body sweeps
  y 66..180 (`winch_calc.drum_envelope`). **Open item:** full wind puts the
  inner flange 25.5 mm into the 96T hub (ends y 91.5); full payout puts the
  outer flange 23 mm past the outer 608 (y 157). The static CAD and the
  interference check model the drum at mid-travel only (groove y 95..151, =
  the v0.1 pose). Needs fewer turns / a shorter drum or another departure y.

## GT2 belt stage (v0.2; replaces the 72T packaging conflict)
The printed M1 72T at cd 42 overlapped its mirror image at x = 0, the load
cell, the yoke and the upper deck frame. The belt keeps 6:1 with a drum pulley
about the size of the v0.1 60T gear:
* 96T pitch r 30.56 (OD 60.61), 16T pitch r 5.09. Belt plane y 75.75..84.75
  (16T pushed onto the motor shaft, hub towards the motor, 0.5 mm off the plate).
* Binding constraint: the load-cell bar (x 65.65.., z 87.5..) and the yoke beam
  (x 66.., z 79.5..) sit 2-3 mm outboard of the 96T rim in the belt plane, so
  the tight (upper) span must leave the 96T below ~20 deg from horizontal. With
  the motor outward-down the yoke/cell stay outside the belt loop. The motor
  body is then bounded by the base plate (z 20), the Z rod-holder wings (z 34,
  lowered to 30) and the dust-elbow bore (motor right edge <= 89 at full slot).
  That leaves centre distances of ~41-46 mm; 214 mm (107T) gives 43.56.
* Motor (TR, lower deck): (66.66, z0 - 6.90) = (66.66, 53.10); tight span leaves
  the 96T at 14.8 deg (16.2 deg at +1.5 mm slot). Measured clearances: span to
  yoke 2.5 / 2.3 mm (nominal / full slot), to load cell 2.4 / 2.3 mm; 96T to
  yoke 1.7, to load cell 2.0, to upper deck frame bottom tie 0.7, to the drum
  flange 0.5 mm.
* Wrap on the 16T 108.4 deg = 4.8 teeth in mesh (Gates full rating needs 6).
* Reliefs for the low motor (all derived from `winch.motor_zone_x/z`, i.e. the
  NEMA17 body over the slot travel + 1 mm): bottom rail cut (lower deck keeps
  z 20..30 under the motor, the upper deck rail is cut through); top rail cut
  for the motor of the deck above; mount plate extended down to z0 - 28;
  Z rod-holder wings lowered to z 30 with the M4 heads sunk to z 25.5; T8
  screw-holder boss flats at |y| 14; dust-elbow notch at |y| >= 14.2 with
  0.5 mm margin (bore stays closed, >= 1.1 mm wall; test). Yoke beam end
  narrowed to xc - 4.5 with a 1.5 mm chamfer over y 69..87.
* Belt and pulleys are in the static interference check (belt as a convex loop
  from pitch - 1.0 to pitch + 0.38); belt/pulley and shaft/bore contacts are
  in `checks.INTENDED`. There is no known-interference list any more.

## Belt load (cad/opentether_cad/winch_calc.py)
* t_max 80 N: drum torque 1.66 N*m, Te = 54.3 N on the 96T. Installation
  tension 38 N per span (slack keeps 0.2 Te): tight 65.2 N, slack 10.9 N.
  Motor torque 0.28 N*m. Drum-shaft belt load 69 N.
* t_ref 30 N: Te 20.4 N, spans 48.2 / 27.8 N.
* Tight span vs quoted 9 mm GT2 working tension: generic 39 N (111 N/inch
  scaled) 1.66x over; glass-fibre ~101 N (285 N/inch) 0.65; calculator
  reference 120 N 0.54. Use a glass-fibre belt. Line tension never reverses,
  so the upper span is always the tight one.
* Tension check: 4.3 N at mid-span -> ~1.0 mm deflection (span 35.3 mm), or
  pluck frequency ~740 Hz.

## Corner posts (braced truss; cad/opentether_cad/post_fea.py)
* 25 mm steel tube mast + 3x 2020 struts to feet at r170 (120 deg) -> isotropic.
* Stiffness (1/2000 mm/N joint allowance): lo 1968, hi 1910 N/mm in x/y/45 deg;
  bare frame ~43000 N/mm. Target >= 500 met. ~1.4 kg/post, ~1.26 m 2020/post.
* Posts 400 mm out in x and y from the stock corner (TOML anchors); table-
  standing, feet need ~170 mm of table beyond each post.

## y stack (TR, mid-travel drum)
outer wall 155..160 (+ 608 boss to 166) | outer flange 151..154 | groove
95..151 | inner flange 92..95 | 96T hub 70.5..91.5 (toothed face 74.75..85.75,
guide flange 85.75..86.95) | belt 75.75..84.75 | 16T pulley 68..86 | inner 608
~58..65 | motor mount 62.5..67.5 | motor body 14.5..62.5.
Motor axis 43.56 mm from the drum axis at 219.4 deg: (66.66, z0 - 6.9).

## Structure / Z
* Deck frame quadrant as v0.1; the bottom rail is relieved under the NEMA17 and
  the mount-plate extension (belt drive, see above).
* Z: rods (+-60, 0) z 22..190, T8 at (-92, 0), top plate z 192..200, carriage
  52 tall at z 76 (stroke 0) .. 178 (stroke 50).
