# OpenTether CAD v0.1 design notes (layout record)

Pod frame: origin on the spindle axis at the foot plane, z up. Numbers are
for the TR module of the lower deck (z0 = levels.lo = 60); the code derives
them from the TOML in `opentether_cad/params.py` and `winch.layout()`.
BL = TR rotated 180 deg (left-hand parts), BR = mirror in y and TL = mirror
in x (right-hand parts). Upper deck = +80 (levels.hi - levels.lo).

## Line run (TR, travelling +x along y = +124)
* Departure from the drum **bottom** at z0 (drum centre z0 + 20.75). A top
  departure would put the lower drum centre at 39.25 and the 60T gear
  (r 31) down to z 8, through the base plate (top z 20).
* Drum x = fair_x - fleet = 118 - 85 = 33. Gears of mirrored drums clear by
  4.5 mm at x = 0.
* Fairlead x = 118: inner roller 2 x 625 at y = 115, outer roller 2 x MR63
  at y = 128 (2 mm slot centred on y = 124). A 625 on the outer side would
  overlap the exit-pulley flange (centre distance 14 < 8 + 10).
* Exit pulley centre (132, 132), line radius 8, arrival (132, 124).
* Sensor: fixed rollers under the line at x = 54, 90 (centres z0 - 10.75,
  sleeve OD 20 -> line radius 10.75); centre roller over the line at x = 72,
  centre z0 + 2r/cos10 - r - L tan10 = z0 + 7.91 (L = 18): 10 deg each side.
  Rollers 58 / 56 mm long, y 95.5..153.5.
* Load cell along y at x = 72, z0+27.5..40.2, y 70..150; fixed end (M5) hung
  from a shelf on the outer wall, free end (M4) carries the yoke beam
  (z0+19.5..26.5) whose arms hold the centre roller.
* Internal length drum -> arrival (as modelled) = 99.5 mm.

## y stack (TR)
outer wall 155..160 | outer flange 151..154 | groove 95..151 (departure 150
fully wound, 124 at 13 turns, 98 at 26 turns) | inner flange 92..95 | 60T gear
72..92 | pinion hub 68..72 | motor mount 62.5..67.5 | motor body 14.5..62.5.

Motor axis 36 mm from the drum axis, 30 deg below horizontal, outward:
(64.18, z0 + 2.75).

## Consequence (spec conflict)
A 56 mm groove centred on y = +-124 puts the outer walls at |y| = 160: the
pod is 280 x 328 (plus 2 mm pulley flange at the corners).

## Structure
* Deck frame quadrant: outer wall + end wall (x 102..108) + bay wall
  (to x = 138) + top/bottom rails (motor mount) + bottom tie + 4 M4 tie rods.
  Layer z0 - 28 .. z0 + 52; the lower frame extends down to the base plate.
* Z: rods (+-60, 0) z 22..190, T8 at (-92, 0), top plate z 192..200,
  carriage 52 tall at z 76 (stroke 0) .. 178 (stroke 50).
