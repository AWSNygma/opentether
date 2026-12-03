# OpenTether simulation: models, robustness, faults, feeds

This file describes the deeper simulation layer added in v0.2 and the
numbers it produced. Everything here is simulation of a machine that has
not been built; section 9 lists what has to be measured to make the numbers
real.

Reproduce:

```
.venv/bin/python sim/run_robustness.py            # full, ~10 min on 16 cores
.venv/bin/python sim/run_robustness.py --quick    # smoke run, ~3 min
.venv/bin/python sim/run_robustness.py --only mc  # one study (model,loaded,modal,faults,envelope,mc)
.venv/bin/python sim/run_robustness.py --resummarize   # stats from results/robustness_mc_raw.json
```

Outputs: `results/robustness_summary.json` (all numbers below),
`results/robustness_mc_raw.json` (every Monte Carlo run),
`results/robust_*.png`. Code: `src/opentether/dynamics.py` (plant),
`modal.py`, `robust.py`, `faults.py`, `cutting.py`; tests in
`tests/test_dynamics_physics.py` and `tests/test_robust_models.py`.

Router: **Makita RT0701C** (710 W input, 10,000-30,000 rpm electronic speed
control, 1/4" collet, 65 mm body, turns clockwise seen from above; 1.4 kg
motor in the pod mass). The 18,000 rpm used below sits between dial 3 and 4;
set it with a tachometer.

## 1. Plant model (dynamics.py)

Planar rigid body (x, y, psi), integrated with semi-implicit Euler at
dt = 0.5 ms. The integrator is batched: `simulate_batch()` runs many plants
in lock-step (numpy over runs and lines), about 0.7 s per square+circle run
at 32 runs per batch; `simulate()` keeps the old signature.

| element | model | numbers |
|---|---|---|
| lines | exact pulley geometry (docs/kinematics.md), T = EA (L - L0)/L0 + small damper, no compression | EA 45 kN, line k ~ 32 N/mm at 1.4 m |
| stepper compliance (new) | each line in series with the motor's torque-angle spring T = F_s sin(delta/d0), F_s = T_hold * 5 / r_drum, slope k_s = T_hold (pi/2)/step_angle reflected through 5:1 and r = 20.75 mm; massless rotor (reflected rotor mass ~0.5 kg/line puts that mode near 300 Hz); tension capped at F_s = slip | T_hold 0.59 N*m: F_s = 142 N, k_s = 1713 N/mm, one full step = 0.130 mm of line |
| microsteps | commands rounded to one microstep of payout; optional periodic microstep error | 0.0081 mm |
| feet (new) | table reaction (total + centre of pressure, incl. line z forces and moments, cog, cutting force at z = -3 mm) split over the 4 feet by the least-norm rigid-plate rule (= 4 equal springs; lifted feet clipped). Each foot has a 2D elasto-plastic bristle: stiffness sigma0 = mu_s N_i / z_break, return-mapping update (implicit), sticks up to mu_s N_i, slides with N_i (mu_k + (mu_s - mu_k) exp(-(v_i/v_s)^2)) against its own sliding velocity v + omega x r_i; stuck bristles get an implicit damper | mu_s = 1.2 mu_k, z_break 0.02 mm, v_s 1 mm/s, zeta 0.7 |
| cutting | force of size cut_force rotated cut_angle from -v (bit velocity), faded in with abs(v)/sqrt(v^2 + (2 mm/s)^2); router torque while cutting | |
| controller | flex-compensated L0 from the model machine (batched closed form, identical to statics.commanded_unstretched), optional feed-forward / stepper compensation, plant mapping (true drum scale, offsets, anchors) | |

The old model (one Coulomb force at the origin, yaw friction mu N x 100 mm)
is still available as `SimConfig(friction_model="legacy")`.

Limit-case tests (`tests/test_dynamics_physics.py`): no load stays on the
commanded pose to 1e-6 mm (stepper off, or on with compensation); energy is
conserved within 3 % without damping or friction; a push at 85 % of
breakaway gives presliding only (< 0.05 mm) and zero creep; a push above
breakaway slides and sticks inside the friction band; a pure torque below
mu_s N r_foot does not turn the pod; foot loads reproduce
statics.support_reaction; a broken line carries zero tension.

What the new physics changes:

* **Yaw is almost free while the pod slides.** With per-foot friction a small
  yaw rate only tilts each foot's sliding direction, so yaw friction acts
  like a viscous term mu W r^2 / v (about 1e4 N*mm*s/rad at 33 mm/s). With
  the yaw stiffness of the lines that is a settling time of a few ms, not the
  1.5 s the post-processor's `yaw_model="lag"` assumes. The old model's yaw
  friction (mu N x 100 mm regardless of sliding) locked the yaw and hid this.
  With the post-processor's `yaw_model="free"` the edge errors drop 5-10x
  (nominal machine, perfect calibration, contour p95):

  | | centre | left | right | bl | br |
  |---|---|---|---|---|---|
  | Lite, lag (shipped) | 0.014 | 0.352 | 0.429 | 0.242 | 0.393 |
  | Lite, free | 0.014 | 0.037 | 0.044 | 0.039 | 0.250 |
  | Pro, lag (shipped) | 0.011 | 0.217 | 0.267 | 0.148 | 0.213 |
  | Pro, free | 0.011 | 0.031 | 0.032 | 0.036 | 0.038 |

* **Stiction freezes the friction lag at every stop**: after a move the pod
  sticks with the line force it had while sliding (0.04-0.16 mm end error on
  a 120 mm move with skids, `modal.shaper_check`).
* **Stepper compliance** lowers the natural frequencies by 0.8 % and, because
  the firmware does not pay out the rotor lag T/k_s, shifts the static pose
  by 0.0075 mm (median), 0.044 mm (p95), 0.46 mm (worst, high-tension
  corners). `SimConfig(stepper_comp=True)` models the fix.
* design.md 2.8 table, old vs new plant (contour p95, mm, skids): centre
  results are unchanged (Pro 0.19 / 0.19 raw, 0.076 / 0.078 wrench-FF); near
  BL the new plant is worse: Pro raw 0.60 -> 0.73, wrench-FF 0.12 -> 0.26;
  Lite raw 0.95 -> 1.25, wrench-FF 0.17 -> 0.47 (yaw coupling, above).

## 2. Loaded workspace

design.md quotes 97 % coverage at zero load. Under cutting load the lines
must hold the friction and cutting force with every tension in
[t_min, t_max] (`statics.force_capacity`, planar rows, worst direction):

| share of the sheet | Lite | Pro |
|---|---|---|
| skids + 8 N cut (21 / 26 N) | 53 % | 66 % |
| skids + 8 N, only "no slack" (T >= 1 N) | 63 % | 78 % |
| ball feet + 8 N (10 / 11 N) | 71 % | 81 % |
| skids + 20 N cut | 35 % | 55 % |

Median capacity: Lite 24 N, Pro 47 N. The missing area is a 250-450 mm band
along the edges and the corners (`results/robust_loaded_workspace.png`). The
Monte Carlo locations below sit just inside the Lite's band (square edge
250 mm from the sheet edge, 350-550 mm from the corners).

## 3. Modal analysis and input shaping (modal.py)

K from the plant (lines + stepper springs, central differences), M = diag(m,
m, I_z). Checked in the time domain (frictionless step + force pulse,
spectral peaks of the velocities) at three poses per variant: the lowest
mode matches within 0.5 % everywhere, and 7 of the 9 higher modes have a
peak within 0.5 %. The two exceptions are near-degenerate pairs 0.8 Hz
apart, which the record does not separate.

| | Lite | Pro |
|---|---|---|
| centre (Hz) | 7.5 / 9.4 / 17.0 | 9.2 / 11.3 / 20.5 |
| lowest mode over the sheet, min / median / max | 3.3 / 5.2 / 7.5 | 4.0 / 6.4 / 9.2 |
| lowest mode in the cutting area, p5-p95 | 4.6-7.3 | 5.1-8.9 |
| yaw share of the lowest mode (median) | 66 % | 65 % |
| max_accel for 0.05 mm inertial lag: median / cutting-area p5 / worst | 130 / 100 / 35 mm/s^2 | 187 / 110 / 51 mm/s^2 |

Input shaper (Klipper definitions, design for the cutting-area p5-p95 range,
residual vibration <= 5 %): only `3hump_ei` gets there, Lite at 5.2 Hz
(0.39 s long), Pro at 6.8 Hz (0.30 s). `2hump_ei` gives 5.4-5.5 % (Lite
5.5 Hz, Pro 7.0 Hz). The shapers are long because the modes are low and
spread 2x over the sheet; with square_corner_velocity 2 mm/s Klipper's
smoothing estimate is 0.25-0.6 mm at 100 mm/s^2, so the shaper only fits if
corners are taken at (near) zero speed.

Time-domain check (120 mm move at the centre, skids): the along-path mode is
not damped by friction. Lateral modes are: the estimate mu W / v as a
viscous term gives zeta ~0.4 at 33 mm/s with skids. Cruise ripple after the ramp, Lite: 0.009 mm at 100 mm/s^2,
0.147 mm at 400 (0.071 shaped), 0.33 mm at 1000 (0.17 shaped); Pro: 0.008 /
0.043 (0.036) / 0.124 (0.099).

Recommendation: **max_accel 100 mm/s^2** (Lite and Pro; the config's 400
gives 0.15 mm ripple on the Lite), square_corner_velocity <= 0.5. With that,
input shaping is optional; if used, `2hump_ei` at 5.5 Hz (Lite) / 7 Hz (Pro),
then measure with the ADXL345 at the centre and near a corner and re-centre.

## 4. Monte Carlo cutting accuracy (robust.py)

One sample = one machine. True posts +-15 mm from nominal (re-gauged),
drum scales +-0.4 % and offsets from `simcal.perturbed_truth`; the
calibration (28 poses + tape 1 mm) runs on that machine with the NOMINAL
model, and the calibrated model drives the true plant through the
post-processor (`post_process_ex`, re-parse, `jobs.plan_program`, as in
`jobs.simulate_job`), the controller (microsteps) and the true payout. 200 mm
square + 120 mm circle at 2000 mm/min, 3 mm deep, at 9 places (centre, 4 edge
midpoints, 4 near-corner spots).

| parameter (uniform) | range | the model assumes |
|---|---|---|
| EA | +-30 % | 45 kN |
| mu_k (skids) | 0.10-0.30 | 0.18 |
| mass and inertia | +-15 % | CAD |
| cut force | 0-20 N | 8 N |
| cut angle | assumed 25 deg +-40 | 25 deg |
| router torque | 0-0.3 N*m | 0.06 N*m |
| post positions before calibration | sigma 0-15 mm | nominal |
| drum scale drift after calibration | +-0-0.1 % per line | 0 |
| collar heights (per post, deck) | +-0-2 mm | exact |
| stock thickness | +-0.5 mm | entered |
| load cell noise / bias during calibration | 0.2-1.0 N / +-0-2 N | 0.4 / 0 |
| internal line length | +-20 mm | 100 mm |

64 machines per variant x 9 places = 576 runs per variant and configuration,
1728 runs per variant in total (three configurations, same machines):
**shipped** = post as shipped (`yaw_model="lag"`); **yaw free** =
`yaw_model="free"`; **yaw free + trim** = also a load-cell tension trim
at rest before each job (lengthen each line by (T_measured - T_planned) L0/EA,
two passes; not in firmware v0.1). Runtime about 8 min on 16 processes.

Per run (one place, one machine), mm. Contour = bit path vs the programmed
path in the anchor frame; shape = the same after removing the part's own
offset; placement = part centre vs the work zero (the user zeroes 150 mm in
from the stock's BL corner). "abs" = absolute value.

| | shipped Lite | shipped Pro | yaw free + trim Lite | yaw free + trim Pro |
|---|---|---|---|---|
| contour p95: median / p95 / worst | 1.77 / 4.41 / 7.20 | 1.49 / 4.64 / 7.58 | 1.59 / 4.44 / 10.3 | 1.27 / 3.87 / 9.08 |
| shape p95: median / p95 | 0.42 / 1.06 | 0.29 / 0.76 | 0.35 / 1.25 | 0.21 / 0.75 |
| square size error abs: median / p95 / worst | 0.20 / 0.79 / 1.65 | 0.13 / 0.58 / 0.86 | 0.19 / 0.80 / 9.6 | 0.12 / 0.57 / 0.96 |
| squareness over 200 mm abs: median / p95 | 0.25 / 1.50 | 0.18 / 0.87 | 0.21 / 1.56 | 0.12 / 0.95 |
| circle diameter error abs: median / p95 / worst | 0.21 / 0.65 / 1.19 | 0.12 / 0.54 / 0.82 | 0.16 / 0.60 / 1.40 | 0.10 / 0.42 / 0.86 |
| placement abs: median / p95 | 2.7 / 7.9 | 1.5 / 5.7 | 2.7 / 8.5 | 1.6 / 6.0 |
| runs with a line < 1 N during the cut | 294 / 576 | 289 / 576 | 273 / 576 | 104 / 576 |
| runs with a line < 1 N at rest (before cutting) | 134 | 143 | 47 | 24 |
| runs with a line > 90 N at rest | 119 | 50 | 23 | 11 |
| runs where a stepper slips (142 N) | 81 | 24 | 17 | 6 |

The `yaw free` configuration alone (no trim) lies in between: shape p95
median 0.36 (Lite) / 0.24 (Pro), circle diameter abs p95 0.53 / 0.41 mm.

Runs in which every line stayed above 1 N (yaw free + trim: Lite 262, Pro
433): square size abs p95 0.43 / 0.49 mm, circle diameter abs p95 0.33 /
0.35 mm, shape p95 median 0.24 / 0.19 mm.

Calibration with these errors: anchor error rms median 1.6 mm (Lite) /
1.4 mm (Pro), p95 2.9 / 3.4 mm, much worse than the 0.2-0.3 mm of design.md
2.9, which had no EA, load-cell or collar errors. The static error at the
work zero is 3.2 mm (Lite) / 1.8 mm (Pro) median.

Nominal machine (everything at the assumed value, calibration with default
noise, yaw free + trim), mean over the 9 places: contour p95 0.36 / 0.19 mm,
shape p95 0.059 / 0.033 mm, square size error 0.057 / 0.028 mm, circle
diameter error 0.049 / 0.027 mm (Lite / Pro). Perfect calibration on top
removes 0.31 / 0.16 mm of contour p95.

The main mechanism behind the bad tail: the machine is position controlled
and overconstrained, so any line-length inconsistency becomes a tension
error at the line stiffness (~32 N/mm). A 0.5 mm inconsistency (0.04 % drum
scale on 1.3 m, or EA 30 % off in the calibration model) is +-16 N, enough to
slacken a line or reach the 142 N slip force at rest. The one-pose trim
fixes the rest tensions at the job start (rest slack 143 -> 24 runs on the
Pro) but not the loaded cases.

## 5. Sensitivity

Two methods on the yaw free + trim configuration: one-at-a-time from the
nominal machine (each parameter to the ends of its range), and a rank
regression / binned first-order variance index on the 64 random machines
(inputs as |x - assumed value|, since most effects are symmetric).

OAT change of the mean contour p95 over 9 places (mm), Lite / Pro:

| parameter | Lite | Pro |
|---|---|---|
| EA +-30 % (calibration uses 45 kN) | +4.73 | +2.74 (machine loses control at several places) |
| drum scale drift 0.1 % | +0.59 | +1.08 |
| cut force 0 or 20 N (post assumes 8) | +0.42 | +0.07 |
| calibration error (vs perfect) | 0.31 | 0.16 |
| cut angle +-40 deg | +0.17 | +0.08 |
| mu_k 0.10 / 0.30 | +0.17 | +0.05 |
| load-cell noise 1 N | +0.11 | +0.11 |
| load-cell bias 2 N | +0.10 | +0.04 |
| internal length +-20 mm, mass +-15 %, router torque, collars +-2 mm, stock +-0.5 mm | <= 0.08 each | |

For part dimensions (square size, circle diameter) the order is: cut angle
(0.33 / 0.17 mm), cut force (0.33 / 0.10 mm), EA, drum scale drift (0.10 /
0.06 mm), mu_k. Rank regression on the random samples agrees: |EA error| is
first for contour and shape error (coefficient 0.71 Lite, 0.79 Pro; it acts
through the calibration: the derived anchor error has 0.6-0.8), cut force
error is first for the dimensions, followed by EA, cut angle and stock
thickness.

**Top 5 drivers**: line EA (as used in calibration and flex compensation),
drum scale stability, cutting force size, cutting force direction, skid
friction. Collar heights, stock thickness, internal length and pod mass hardly
matter.

## 6. Faults (faults.py)

### (a) A line breaks / unhooks mid-cut
Straight cut +x at 33 mm/s, the line's tension drops to zero at t = 0; the
controller keeps commanding (Klipper keeps executing queued moves after a
PAUSE). Window 0.5 s.

| | Lite centre | Lite near BL | Pro centre | Pro near BL |
|---|---|---|---|---|
| peak displacement | 2.1-11.5 mm (TR line worst, still drifting at 0.5 s) | 2.0-4.9 mm | 0.47-0.71 mm | 0.37-0.63 mm |
| peak speed | 32-41 mm/s | 29-53 mm/s | 21-24 mm/s | 17-25 mm/s |
| yaw change | 1.1-4.4 deg | 0.4-3.6 deg | 0.2-0.4 deg | 0.07-0.5 deg |
| other lines, max / min | 42 N / 0.2 N; 1-2 go slack | 37 N / 0 N; 1-2 slack | 59 N / 15 N | 56 N / 12 N |
| over t_max / stepper slip | no / no | no / no | no / no | no / no |

Watchdog (HX711 at 80 SPS, reading = mean over its 12.5 ms conversion; trip
at < 0.5 t_min = 4 N for 100 ms): the condition is met 112.5 ms after the
break, and the host sees it at the next 100 ms load-cell batch (~200 ms).
For the Lite the cut is ruined before the trip (2 mm in 0.1 s); for the Pro
the remaining 7 lines hold it within 0.7 mm. Neither variant has a line over
t_max, so the overload branch never triggers. PAUSE then lets the queued
moves finish; `safety_action: shutdown` stops sooner.

### (b) Knot: 60 N for 50 ms at the bit
| | peak deviation | recovery to 0.05 mm | min / max tension | watchdog |
|---|---|---|---|---|
| Lite centre, against feed / sideways | 1.0 / 3.2 mm | 0.38 / 0.34 s | 0.0-0.24 / 61-79 N | no trip (50 ms < 100 ms) |
| Lite near BL | 1.3 / 2.1 mm | 0.39 / 0.29 s | 0 / 66-75 N | no |
| Pro centre | 0.59 / 1.48 mm | 0.15 / 0.16 s | 7.4-11 / 48-56 N | no |
| Pro near BL | 0.70 / 0.92 mm | 0.18 / 0.17 s | 7.8-10 / 41-50 N | no |

No lasting offset (< 0.001 mm after 1 s); lines go slack for a moment on
the Lite.

### (c) A foot crosses a 6.35 mm slot
Rigid plate on four feet (300 N/mm each), unilateral contacts.

* 40 mm skid pucks bridge the slot: no change.
* 25 mm ball transfer units dip 0.41 mm into it. One ball over the slot: the
  pod rocks onto the other diagonal, bit Z -0.06 (Lite) / -0.08 mm (Pro),
  tilt 0.7-1.0 mrad. Two balls (slot parallel to a pod side): bit Z
  -0.205 mm, tilt 1.7 mrad.
* While a ball rolls over the slot edges it pushes the pod with N_i * slope
  (up to 0.58 N_i). Slot across the feed (two balls at once): 0.28 mm (Lite)
  / 0.19 mm (Pro) xy excursion at the bit; slot at 45 deg: 0.06 mm.

### (d) Overhang past the sheet edge
Support = foot contacts still on the sheet (balls: points; skids: 40 mm
discs); require the centre of pressure >= 10 mm inside.

| max overhang of the pod body | x edge | y edge |
|---|---|---|
| Lite, ball feet | 22 mm | 46 mm |
| Lite, skids | 42 mm | 66 mm |
| Pro, ball feet, with leveling | 22 mm | 46 mm |
| Pro, skids, with leveling | 42 mm | 66 mm |

The limit is the outer feet leaving the sheet. The feet sit 22 mm (x) /
46 mm (y) inside the body. After that only the inner pair of feet is left,
and staying up would need the centre of pressure on that line. That is a
shift of 118 mm, but the Pro's leveling can move it only 31 mm (x) / 21 mm
(y) near the edges (116 / 64 mm at the centre). So **the Pro does not
hang further over a sheet edge than the Lite.** Leveling helps when one
foot is over a cut-out: Lite margin 0 mm (rocks on the diagonal), Pro
62 mm at the centre and near BL.

## 7. Feeds and depth of cut (cutting.py)

Chip-load force model for slotting with a 6.35 mm 2-flute upcut at
18,000 rpm in birch ply (mechanistic linear-edge model, mean over a
revolution; tooth-pass frequency 600 Hz is far above the pod modes):

```
f_z = feed / (rpm * 2)
F_feed   = (z a / 2 pi) (K_rc f_z pi/2 + 2 K_re)    against the feed
F_normal = (z a / 2 pi) (K_tc f_z pi/2 + 2 K_te)    to the LEFT of the feed (clockwise router)
torque   = (z a R / 2 pi) (2 K_tc f_z + pi K_te)
K_tc 20 N/mm^2, K_rc 10 N/mm^2, K_te 1.5 N/mm, K_re 2.0 N/mm   (assumed)
```

At 2000 mm/min and 3 mm: f_z 0.056 mm, 6.5 N at -44 deg (left of the feed),
21 N*mm, 40 W, about 60 J/cm^3. Force scales with depth: 2.2 N at 1 mm,
13 N at 6 mm. The rubbing terms dominate, so feed matters less (1000 -> 3000
mm/min at 3 mm: 5.6 -> 7.4 N).

Simulated: square + circle at the centre, the quarter point (corner band) and
the left edge spot, skids and balls, with the post-processor's cut force,
angle and torque **set from this model** (`yaw_model="free"`). Pass =
contour p95 < 0.2 mm and every line in [0.5 t_min + 2, t_max - 2] =
[6, 88] N (2 N clear of the watchdog). Strict pass ([10, 88] N) holds at the
centre for every feed and depth, but in the corner band the zero-load plan
is already below 10 N.

Largest DOC (mm) that passes at the centre and the quarter point:

| feed (mm/min) | 1000 | 1500 | 2000 | 2500 | 3000 |
|---|---|---|---|---|---|
| Lite, skids | 1 | 1 | 1 | 1 | 1 |
| Lite, ball feet | 5 | 4 | 4 | 4 | 3 |
| Pro, skids | 6 | 6 | 5 | 5 | 5 |
| Pro, ball feet | 6 | 6 | 6 | 6 | 6 |

At the centre alone every combination passes up to 6 mm on both variants.
Contour p95 stays at 0.01-0.07 mm wherever the lines hold. The Lite on skids
fails in the corner band because friction alone (13 N) uses up its
capacity there.

With the post-processor at its defaults (8 N at +25 deg, i.e. to the right
of the feed) the Lite never passes (contour p95 0.28-1.6 mm), and the Pro
passes up to 2-4 mm at the centre and quarter point (p95 0.15-0.33 mm). The
direction of the cutting force matters more than its size.

**Recommended (with the post's cut force/angle set from the table in
`results/robustness_summary.json` -> envelope.loads):**

| | skids | ball feet |
|---|---|---|
| Lite, sheet centre region | 2000 mm/min x 3 mm (up to 6 mm) | 2000 x 4 mm |
| Lite, within 600 mm of a corner | 1000-2000 x 1 mm, or switch to balls | 1000 x 5 mm, 2000 x 4 mm |
| Pro, anywhere in the cutting area | 2000 x 5 mm (1000-1500 x 6 mm) | 3000 x 6 mm |

At 18k rpm the chip load is only 0.028-0.083 mm/tooth (typical for 1/4" in
ply is 0.1-0.15 mm). To avoid burning, slow the RT0701C to 10-13k rpm (dial
1-2) at 2000-3000 mm/min instead of raising the feed. That keeps the force
about the same (edge terms) and the inertial lag unchanged.

## 8. Findings outside this layer (not changed here)

* `src/opentether/post.py:287` `yaw_model="lag"` (tau 1.5 s, line 288)
  does not match the per-foot friction physics (yaw settles in ms while
  sliding). `"free"` is 5-10x better at the edges (section 1). Suggest
  making it the default.
* `src/opentether/post.py:269` `cut_angle_deg = 25` puts the cutting force
  to the right of the feed. The chip-load model of a clockwise router
  (RT0701C) puts it about 44 deg to the left. This needs to be checked on
  hardware (section 9, item 4), but the sign alone decides whether the
  feed-forward helps or hurts (section 7).
* `firmware/klipper/config/opentether-pro.cfg:71` (and `-lite.cfg:51`,
  every motor) `run_current: 1.2` with a 2.0 A, 0.59 N*m motor gives
  about 0.35 N*m holding torque, so the line slips at ~85 N. That is below
  `t_max` 90 N and the watchdog's 108 N overload threshold. Either raise the
  current or lower t_max.
* `firmware/klipper/config/opentether-pro.cfg:48` `max_accel: 400`: 0.15 mm
  ripple (Lite) and 0.06-0.2 mm inertial lag; 100 mm/s^2 is recommended
  (section 3).
* `firmware/klipper/klippy/extras/opentether.py:562-568` the watchdog
  issues PAUSE, which lets queued moves finish; after a line break the Lite
  is 2-11 mm off within 0.5 s. Detection takes 112 ms of persistence plus up
  to 100 ms of load-cell batching. Consider `safety_action: shutdown` for
  slack trips.
* The kinematics/firmware do not pay out the stepper rotor lag T/k_s
  (0.044 mm p95 pose error, 0.46 mm worst); a correction term in the
  unstretched length would remove it.
* `src/opentether/jobs.py:55` (`FeasibilityGrid`) and the workspace
  coverage in design.md 2.3/2.4 use zero external load. Under cutting load
  only 53 % (Lite) / 66 % (Pro) of the sheet keeps every line >= t_min
  (section 2); `workspace.tension_margin` already takes a `w_target` that
  could carry the expected friction + cut load.
* `src/opentether/statics.py:200` `force_capacity` defaults to the leveling
  rows for the Pro (Mx = My = 0 imposed). That understates the planar force
  the lines can hold, because the table takes the moment; pass
  `rows=PLANAR` for force questions (section 2 does).
* `docs/design.md:89-92` says the Pro can stay level with part of its base
  hanging over the sheet edge. At a straight edge it cannot (section 6d); it
  can over a cut-out under one foot.
* `sim/run_studies.py` dynamic table (design.md 2.8) will change near BL
  with the new plant when re-run (section 1).

## 9. What the builder must measure (in order)

1. **Line EA**, to +-5 %, at 10-90 N on 3 m of the actual line, plus creep.
   It drives the calibration and the tension balance more than anything else.
2. **Drum scale stability**: payout per turn at 10 and 90 N, cold and warm,
   after 26 turns of winding. 0.05 % drift already costs +-10 N of tension.
3. **Load cells**: bias and linearity (< 1 N), and check that a rest tension
   trim reproduces the planned tensions within 2 N.
4. **Cutting force size and direction**: push the router through birch ply
   with the pod on a force gauge or two load cells, at 1/3/6 mm and
   1000/2000/3000 mm/min. Confirm the left-of-feed direction.
5. **Skid friction mu_k and mu_s** (static / kinetic ratio, presliding
   distance) and ball-foot friction.
6. **Natural frequencies** with the ADXL345 at the centre and 450 mm from
   a corner (expect 7.5 / 5 Hz Lite, 9 / 6 Hz Pro).
7. Line-break test: unhook one line while cutting air at low tension and
   check the 112-200 ms trip time.
8. Not important at the simulated levels: collar heights (+-2 mm), stock
   thickness (+-0.5 mm), internal length (+-20 mm), pod mass (+-15 %).

## 10. Assumptions and limits

Planar pod (no pitch/roll dynamics; Z effects from slots handled
quasi-statically), rigid pod and posts, massless rotor, no gear backlash or
printed-gear compliance, no line creep or sag, no load-cell feedback in the
loop (except the optional trim), friction coefficients and cutting
coefficients assumed, not measured. The calibration in the Monte Carlo uses
the same 28-pose plan and tape as the firmware procedure.
