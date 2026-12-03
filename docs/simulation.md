# OpenTether simulation: models, robustness, faults, feeds

This file describes the simulation layer (plant, modal analysis, Monte
Carlo, faults, cutting loads) and the numbers it produced. Part A is the
v0.2 model and campaign; Part B keeps the v0.1 results for comparison.
Everything here is simulation of a machine that has not been built; A9
lists what has to be measured to make the numbers real.

Reproduce:

```
.venv/bin/python sim/run_robustness.py            # full v0.2 campaign, ~48 min on 16 cores
.venv/bin/python sim/run_robustness.py --quick    # smoke run, ~12 min
.venv/bin/python sim/run_robustness.py --only mc  # one study (model,yaw,loaded,modal,faults,envelope,mc)
.venv/bin/python sim/run_robustness.py --only mc --mc-configs v02_ea_only   # one MC configuration, merged
.venv/bin/python sim/run_robustness.py --resummarize   # stats from results/robustness_mc_raw.json
.venv/bin/python sim/report_robustness.py         # prints the tables below from the summary
```

Outputs: `results/robustness_summary.json` (all numbers below),
`results/robustness_mc_raw.json` (every Monte Carlo run),
`results/robust_*.png`, logs `results/robustness_run*.log`. The v0.1 files
are in `results/v0.1/`. Code: `src/opentether/dynamics.py` (plant),
`modal.py`, `robust.py`, `faults.py`, `cutting.py`; tests in
`tests/test_dynamics_physics.py` and `tests/test_robust_models.py`.

Router: **Makita RT0701C** (710 W input, 10,000-30,000 rpm on a 1-6 speed
dial: 1 = 10k, 2 = 12k, 3 = 17k, 4 = 22k, 5 = 27k, 6 = 30k rpm per the
instruction manual table, 1/4" collet, 1.8 kg with the standard base,
turns clockwise seen from above). M3 S does not set the speed: the dial is
set by hand (`cutting.dial_for_rpm`).

# Part A: v0.2

## A0. What changed (model, toolchain)

Machine (config/machines/*.toml, lead): 6:1 gear, self-traversing drum
(fleet_distance 0), t_min 6 N, t_max 80 N, posts 400 mm out (anchors
3240 x 2020 mm, sheet origin (400, 400)), ball transfer units as the
default feet (mu 0.03; skids 0.18 as the variant), mass 10.5 kg (Pro) /
7.7 kg (Lite) with the RT0701C, posts 500 N/mm.

Plant (dynamics.py):

| element | v0.2 model | numbers |
|---|---|---|
| post compliance (new) | every post moves in xy by (sum of the pulls -T u of its lines) / anchor_stiffness, same model as statics.deflected_anchors; massless posts, deflection kept as a state and updated by fixed-point passes each step (2 per step, 8-40 in static solves), path change linearised about the evaluated geometry, so it is exact once converged | 500 N/mm: about 0.1-0.15 mm per post at 30 N per line |
| controller | `command_lengths` (batched) includes the post-compliance iteration, identical to statics.commanded_unstretched (test to 1e-9 mm) | |
| stepper spring | effective holding torque 0.59 N*m x 1.5 A / 2.0 A x 0.9 (gear) = 0.398 N*m through 6:1 and r = 20.75 mm | slip force F_s = 115 N, k_s = 1665 N/mm, one full step = 0.109 mm of line |
| planner | `dynamics.plan(corner_model="klipper")`: Klipper junction deviation | max_accel 100, square_corner_velocity 0.5 (v0.2 cfg) |

Everything else (per-foot elasto-plastic friction with stiction, cutting
force at the bit, router torque, microsteps) is unchanged from v0.1 (section v0.1-1).

Post-processor defaults (post.py, cli.py): `yaw_model="free"` (A1),
cutting force 45 deg to the LEFT of the feed for the clockwise RT0701C
(`spindle_rotation="cw"` -> cut_angle -45 deg; v0.1 used +25 deg, to the
right; `--spindle-rotation ccw` / `--cut-angle` override it; the sign
comes from the chip-load model and must be checked on the machine),
planner accel 100 mm/s^2, Klipper corner model with scv 0.5, G0 at
50 mm/s.

Calibration in the Monte Carlo (robust.make_instance): 28 poses (7 x 4),
each recorded at two pretension levels (15 and 45 N), tape with sigma
1 mm; the recorded payouts include the stepper rotor lag (the firmware does
not pay it out); controller model from `simcal.estimated_machine`.
Configurations: `v02` = EA factor and post compliance fitted (what the lead
specified); `v02_ea_only` = EA factor only, posts rigid in the fit (the
solve-cal default after this campaign, A4); `v01cal` = one level, nothing
fitted (the v0.1 pipeline); `v02_notrim` = `v02` without the rest tension
trim. Every configuration uses the pre-job tension trim
(`robust.tension_trim`: at rest at the job start, lengthen each line by
(T_measured - T_planned) x (L0 / EA + 1 / k_post) of the model, two passes)
unless noted.

## A1. Yaw model of the post-processor

Nominal machine, model = plant (perfect calibration), no trim, the A4 test
job (200 mm square + 120 mm circle, 3 mm deep, 2000 mm/min), contour error
p95 in mm (sim `yaw` study):

| | centre | left | right | bl | br | mean of 9 |
|---|---|---|---|---|---|---|
| Lite ball, lag (v0.1 default) | 0.027 | 0.150 | 0.128 | 0.125 | 0.113 | 0.093 |
| Lite ball, free | 0.028 | 0.032 | 0.035 | 0.030 | 0.027 | 0.029 |
| Pro ball, lag | 0.029 | 0.078 | 0.069 | 0.075 | 0.069 | 0.056 |
| Pro ball, free | 0.029 | 0.022 | 0.023 | 0.023 | 0.021 | 0.024 |
| Lite skid, lag | 0.025 | 0.299 | 0.316 | 0.261 | 0.262 | 0.202 |
| Lite skid, free | 0.024 | 0.086 | 0.065 | 0.059 | 0.075 | 0.054 |
| Pro skid, lag | 0.023 | 0.201 | 0.224 | 0.176 | 0.185 | 0.141 |
| Pro skid, free | 0.023 | 0.045 | 0.048 | 0.042 | 0.044 | 0.037 |

`free` is 2-4x better on average and 3-5x better off-centre, for both foot
types, so it is the default now. Reason (section v0.1-1): with per-foot friction the
yaw settles in milliseconds while the pod slides.

Old vs new friction model (same table as v0.1-1, contour p95, mm, `model`
study, accel 300, plan corner model): unchanged at the centre (Pro skid
0.20 / 0.21, Lite 0.33 / 0.34); near BL the per-foot model is worse (Pro
skid 0.56 -> 0.78, wrench-FF 0.11 -> 0.28; Lite 0.88 -> 1.25, 0.14 ->
0.49). With ball feet the two models agree within 0.01 mm everywhere.

## A2. Loaded workspace

Planar force capacity: the largest force in the worst direction that the
lines hold with every tension in [6, 80] N (`statics.force_capacity`,
60 mm grid, 16 directions). Planar rows let the table take the tilting
moment; "leveling rows" also hold Mx = My = 0 as the Pro firmware's
tension distribution does (this is what the lead's 94 % / 51 % used).

| share of the sheet | Lite | Pro, planar rows | Pro, leveling rows |
|---|---|---|---|
| ball feet + 8 N cut (10.3 / 11.1 N) | 89 % | 97 % | 97 % |
| skids + 8 N cut (21.6 / 26.5 N) | 61 % | 81 % | 53 % |
| ball + 20 N cut | 60 % | 86 % | 64 % |
| skids + 20 N cut | 37 % | 66 % | 2 % |
| skids, no cut | 80 % | 91 % | 78 % |
| zero load | 100 % | 100 % | |
| median capacity | 27 N | 54 N | |

With "no slack" (T >= 1 N) instead of t_min: ball + 8 N 95 % (Lite) /
99.8 % (Pro), skids + 8 N 71 % / 90 %. v0.1 (posts 250 mm out, t_min 8,
t_max 90, planar rows): skids + 8 N 53 % / 66 %, ball + 8 N 71 % / 81 %.
The missing area is a band along the sheet edges, widest at the corners
(`results/robust_loaded_workspace.png`, ball and skid maps). `opentether
check` now runs this test with the actual motion direction of every move
(docs/toolchain.md).

## A3. Modal analysis and input shaping

K from the plant (lines, stepper springs and compliant posts), yaw 0,
80 mm grid.

| | Lite | Pro | v0.1 Lite / Pro |
|---|---|---|---|
| centre (Hz) | 6.1 / 8.9 / 15.0 | 7.4 / 10.6 / 17.7 | 7.5 / 9.4 / 17.0, 9.2 / 11.3 / 20.5 |
| centre with rigid motors | 6.2 / 9.0 / 15.1 | 7.4 / 10.7 / 17.9 | |
| lowest mode over the sheet, min / median / max | 3.0 / 4.5 / 6.1 | 3.6 / 5.4 / 7.4 | 3.3 / 5.2 / 7.5, 4.0 / 6.4 / 9.2 |
| lowest mode in the cutting area (ball + 8 N), p5-p95 | 3.5-5.9 | 3.9-7.1 | 4.6-7.3, 5.1-8.9 |
| yaw share of the lowest mode (median) | 70 % | 69 % | 66 %, 65 % |
| max_accel for 0.05 mm inertial lag: median / cutting-area p5 / worst | 106 / 49 / 29 mm/s^2 | 150 / 57 / 41 mm/s^2 | 130 / 100 / 35, 187 / 110 / 51 |

The modes are about 20 % lower than in v0.1: the posts are 150 mm further
out (longer, softer lines) and now compliant. The stepper spring still costs under
1 % (6:1 at 1.5 A gives about the same spring as 5:1 at 2 A: 1665 vs 1713
N/mm). Time-domain check
(frictionless step + pulse, three poses per variant): the lowest mode
appears as a spectral peak within 0.02 Hz at all six poses (for example
Pro centre 7.36 / 10.58 / 17.73 Hz modal, 7.35 / 10.56 / 17.67 Hz peaks);
7 of the 12 higher modes have a peak within 0.15 Hz among the five
strongest, the others are close pairs (13.2 / 13.9 Hz, 15.6 / 16.4 Hz) or
weak in the record.

Input shaper (cutting-area p5-p95, residual vibration <= 5 %): only
`3hump_ei` reaches it, Lite at 4.6 Hz (0.44 s long), Pro at 5.2 Hz
(0.39 s); `2hump_ei` gives 5.5 % (Lite 4.4 Hz, Pro 5.6 Hz).

Cruise ripple on a 120 mm move with skids (peak-to-peak lag while
cruising): Lite 0.020 mm at 100 mm/s^2, 0.149 mm at 400 (0.110 shaped),
0.41 mm at 1000 (0.25 shaped); Pro 0.012 / 0.088 (0.049) / 0.227 (0.114).
After the stop the pod sticks with its friction lag: 0.21 mm (Lite) /
0.15 mm (Pro) end error with skids and no feed-forward. **max_accel 100
mm/s^2 stays the recommendation** (v0.2 cfg); the shaper is optional.

## A4. Monte Carlo cutting accuracy

One sample = one machine; the same 64 machines per variant in every
configuration (same seeds), and ball feet and skids share every parameter
except the friction (same quantile of its range). Each machine is
calibrated (A0) and cuts the test job (200 mm square + 120 mm circle at
2000 mm/min, 3 mm deep) at the same 9 places as v0.1 (centre, 4 edge
midpoints 350 mm in from the sheet edge, 4 spots 450 mm in from the
corners): 576 runs per (configuration, variant, feet). The job goes through
the post-processor (v0.2 defaults, calibrated model), the planner
(accel 100, scv 0.5), the controller (microsteps) and the true payout into
the true plant.

| parameter (uniform) | range | the model assumes |
|---|---|---|
| EA | +-30 % | 45 kN |
| post stiffness (new) | 300-1000 N/mm | 500 N/mm (config), fitted with `v02` |
| mu_k, ball feet | 0.015-0.06 | 0.03 |
| mu_k, skids | 0.10-0.30 | 0.18 |
| mass and inertia | +-15 % | config |
| cut force | 0-20 N | 8 N |
| cut angle | assumed -45 deg +-40 | -45 deg |
| router torque | 0-0.3 N*m | 0.06 N*m |
| post positions before calibration | sigma 0-15 mm | nominal |
| drum scale drift after calibration | +-0-0.1 % per line | 0 |
| collar heights (per post, deck) | +-0-2 mm | exact |
| stock thickness | +-0.5 mm | entered |
| load cell noise / bias during calibration (per record) | 0.2-1.0 N / +-0-2 N | 0.4 / 0 |
| internal line length | +-20 mm | 100 mm |

Metrics per run (mm): contour = bit path vs the programmed path in the
anchor frame; shape = the same after removing the part's own offset;
square size / circle diameter = least-squares fits to the cut; placement =
part centre vs the work zero (zeroed 150 mm in from the stock's BL
corner). "abs" = absolute value. Slack counts are per run (any line, any
time of the cut).

### Recommended configuration (`v02_ea_only`: two levels, EA fitted, trim)

| per run, median / p95 / worst | Lite ball | Pro ball | Lite skid | Pro skid |
|---|---|---|---|---|
| contour p95 | 0.79 / 1.91 / 3.62 | 0.47 / 1.16 / 1.80 | 0.82 / 2.02 / 3.66 | 0.48 / 1.18 / 1.87 |
| shape p95 | 0.26 / 0.79 / 2.88 | 0.14 / 0.34 / 0.51 | 0.28 / 0.87 / 3.10 | 0.15 / 0.35 / 0.51 |
| square size error abs | 0.25 / 0.93 / 1.73 | 0.14 / 0.39 / 0.56 | 0.26 / 1.01 / 2.08 | 0.13 / 0.39 / 0.56 |
| squareness over 200 mm abs | 0.09 / 0.41 / 2.27 | 0.05 / 0.21 / 0.41 | 0.11 / 0.58 / 4.47 | 0.06 / 0.21 / 0.43 |
| circle diameter error abs | 0.23 / 0.86 / 1.72 | 0.13 / 0.39 / 0.54 | 0.23 / 0.93 / 1.84 | 0.13 / 0.39 / 0.53 |
| placement abs | 0.83 / 4.46 / 6.11 | 0.51 / 1.87 / 3.29 | 0.84 / 4.47 / 6.09 | 0.52 / 1.87 / 3.30 |
| runs with a line < 1 N during the cut | 77 / 576 | 1 / 576 | 208 / 576 | 1 / 576 |
| runs with a line < 3 N (watchdog, 0.5 t_min) | 112 | 5 | 297 | 11 |
| runs with a line < t_min (6 N) | 185 | 19 | 394 | 105 |
| runs with a line > t_max (80 N) | 19 | 1 | 19 | 1 |
| runs with a line < 1 N at rest (after the trim) | 29 | 1 | 29 | 1 |
| runs where a stepper slips (115 N) | 15 | 1 | 15 | 1 |
| runs more than 3 mm off the path (no dimensions) | 2 | 0 | 3 | 0 |
| calibration: anchor error rms median / p95 | 0.54 / 0.90 | 0.43 / 0.91 | same | same |
| calibration: EA error abs median / p95 | 6.3 % / 9.8 % | 9.5 % / 17 % | same | same |

Runs in which every line stayed above 1 N (Lite ball 499, Pro ball 575,
Lite skid 368, Pro skid 575 of 576): shape p95 median 0.24 / 0.14 / 0.23 /
0.15 mm, square size abs p95 0.65 / 0.39 / 0.70 / 0.39 mm, circle
diameter abs p95 0.61 / 0.39 / 0.67 / 0.39 mm.

### As specified (`v02`: EA and post compliance both fitted)

| per run, median / p95 / worst | Lite ball | Pro ball | Lite skid | Pro skid |
|---|---|---|---|---|
| contour p95 | 0.84 / 2.26 / 4.01 | 0.56 / 1.63 / 2.90 | 0.87 / 2.50 / 4.63 | 0.58 / 1.66 / 2.64 |
| shape p95 | 0.27 / 0.85 / 2.84 | 0.15 / 1.05 / 2.08 | 0.29 / 0.97 / 3.07 | 0.17 / 1.35 / 2.01 |
| square size error abs | 0.26 / 0.95 / 2.54 | 0.14 / 0.76 / 1.94 | 0.26 / 1.02 / 2.83 | 0.14 / 0.65 / 1.68 |
| circle diameter error abs | 0.24 / 0.87 / 2.51 | 0.14 / 0.54 / 1.35 | 0.24 / 0.93 / 2.31 | 0.14 / 0.47 / 0.65 |
| placement abs | 0.84 / 3.76 / 5.54 | 0.65 / 1.96 / 5.02 | 0.84 / 3.90 / 5.53 | 0.65 / 2.00 / 5.02 |
| runs with a line < 1 N during the cut | 82 / 576 | 1 / 540 | 217 / 576 | 2 / 540 |
| runs with a line > t_max / stepper slips | 20 / 17 | 1 / 1 | 20 / 17 | 1 / 1 |
| calibration: anchor error rms median / p95 | 0.54 / 1.12 | 0.44 / 1.24 | same | same |
| calibration: EA error abs median / p95 | 3.8 % / 12.7 % | 23 % / 60 % | same | same |
| fitted / true post stiffness, median | 0.57 | 0.32 | | |

4 of the 64 Pro machines (seeds 1011, 1023, 1032, 1051, all with load-cell
noise 0.8-1.0 N per record) got a model the post-processor rejects (`stiffness
undefined everywhere on the job area`: for seed 1011 the fit put the posts at
121 N/mm and the line EA at 2.1x, so the model's yaw-condensed stiffness falls below
1 N/mm at the job). Those runs are missing from the Pro columns (540 runs).

**Why the EA-only fit is the default now.** The joint fit splits the
series compliance (line L/EA + post + stepper) into an L-proportional and a
constant part, and that split is biased by load-cell noise in the recorded
tensions. Calibration-only test (Pro, true EA -15 %, posts 600 N/mm, 5
seeds): noise 0.2 N per record -> EA +2 %, posts 472 N/mm; 0.5 N -> EA
+15 %, 217 N/mm; 1.0 N -> EA +75 %, 91 N/mm. The Lite (one line per post)
stays within 5-8 %. The EA-only fit stays at -7 % (Pro) / -4 % (Lite) at
every noise level, because the EA then carries the post and stepper
compliance as one series stiffness. Anchors come out the same either way
(0.3-0.7 mm). In the Monte Carlo the EA-only fit halves the Pro's p95
size error (0.76 -> 0.39 mm), lowers its diameter p95 (0.54 -> 0.39 mm)
and its contour tail, and no machine fails. `solve-cal` therefore fits EA by default with two
levels and fits the posts only with `--fit-post` (docs/toolchain.md).

### Comparison with v0.1 and the other configurations

| | v0.1 shipped, skids | v0.1 yaw free + trim, skids | v0.2 `v01cal`, ball | v0.2 `v02_notrim`, ball | v0.2 `v02_ea_only`, skids | v0.2 `v02_ea_only`, ball |
|---|---|---|---|---|---|---|
| Lite contour p95 median / p95 | 1.77 / 4.41 | 1.59 / 4.44 | 1.08 / 3.31 | 0.87 / 1.97 | 0.82 / 2.02 | 0.79 / 1.91 |
| Pro contour p95 median / p95 | 1.49 / 4.64 | 1.27 / 3.87 | 0.99 / 4.65 | 0.57 / 1.68 | 0.48 / 1.18 | 0.47 / 1.16 |
| Lite shape p95 median / p95 | 0.42 / 1.06 | 0.35 / 1.25 | 0.29 / 0.95 | 0.28 / 0.67 | 0.28 / 0.87 | 0.26 / 0.79 |
| Pro shape p95 median / p95 | 0.29 / 0.76 | 0.21 / 0.75 | 0.19 / 0.57 | 0.17 / 1.05 | 0.15 / 0.35 | 0.14 / 0.34 |
| Lite square size abs median / p95 / worst | 0.20 / 0.79 / 1.65 | 0.19 / 0.80 / 9.6 | 0.26 / 1.03 / 3.27 | 0.25 / 0.86 / 1.24 | 0.26 / 1.01 / 2.08 | 0.25 / 0.93 / 1.73 |
| Pro square size abs median / p95 / worst | 0.13 / 0.58 / 0.86 | 0.12 / 0.57 / 0.96 | 0.13 / 0.37 / 0.50 | 0.14 / 0.68 / 1.93 | 0.13 / 0.39 / 0.56 | 0.14 / 0.39 / 0.56 |
| Lite circle dD abs median / p95 / worst | 0.21 / 0.65 / 1.19 | 0.16 / 0.60 / 1.40 | 0.24 / 0.97 / 2.73 | 0.23 / 0.79 / 1.13 | 0.23 / 0.93 / 1.84 | 0.23 / 0.86 / 1.72 |
| Pro circle dD abs median / p95 / worst | 0.12 / 0.54 / 0.82 | 0.10 / 0.42 / 0.86 | 0.12 / 0.37 / 0.48 | 0.14 / 0.53 / 1.35 | 0.13 / 0.39 / 0.53 | 0.13 / 0.39 / 0.54 |
| Lite / Pro runs with a line < 1 N during the cut | 294 / 289 | 273 / 104 | 134 / 39 | 86 / 141 | 208 / 1 | 77 / 1 |
| Lite / Pro runs with a line < 1 N at rest | 134 / 143 | 47 / 24 | 62 / 29 | 48 / 82 | 29 / 1 | 29 / 1 |
| Lite / Pro runs over t_max at rest | 119 / 50 | 23 / 11 | 43 / 23 | 41 / 1 | 19 / 1 | 19 / 1 |
| Lite / Pro stepper slip runs | 81 / 24 | 17 / 6 | 37 / 14 | 37 / 1 | 15 / 1 | 15 / 1 |
| Lite / Pro runs > 3 mm off | | | 19 / 55 | 4 / 0 | 3 / 0 | 2 / 0 |
| Lite / Pro anchor error rms median | 1.6 / 1.4 | 1.6 / 1.4 | 1.13 / 1.01 | 0.54 / 0.44 | 0.54 / 0.43 | 0.54 / 0.43 |

(v0.1: t_min 8 / t_max 90 N and slip at 142 N; v0.2: 6 / 80 / 115 N.)

What the numbers say:

* **Pro**: contour and placement errors fell by 2-3x against v0.1, the
  part-shape tail by 2x (shape p95 p95 0.75 -> 0.34 mm), and the machine
  keeps control in 575 of 576 runs (v0.1: 104-289 runs with a slack line).
  Part dimensions are about the same as v0.1 at the median (0.13 mm) and
  better in the tail (size p95 0.57 -> 0.39 mm). The two-level calibration
  is what fixes the EA problem of v0.1 (`v01cal` on the same machines:
  55 runs off the path, contour p95 p95 4.65 mm), and the rest trim is
  what keeps the lines tight (`v02_notrim`: 141 slack runs, 82 at rest).
* **Lite**: contour p95 halves against v0.1 (1.59 -> 0.79 mm median), and
  slack runs drop from 273 to 77 (ball) / 208 (skids) of 576, but part
  dimensions do not improve (size p95 0.80 -> 0.93 mm, diameter p95 0.60 ->
  0.86 mm). The four-line Lite has no redundancy: a wrong cut force is a
  wrong pose, and line slack is set by the cutting load (cut force 20 N
  alone drops the nominal Lite's lowest tension to 0 N, OAT below). The
  trim barely helps the Lite (82 vs 86 slack runs with the joint fit).
* **Ball feet vs skids**: the same on the Pro. On the Lite the skids'
  friction costs slack (208 vs 77 runs) but the dimensions are close.
* **Contour vs shape**: the contour error is dominated by a constant
  offset (placement); the parts themselves are 3x better (shape). Absolute
  position is limited by the calibration (anchor error 0.4-0.5 mm rms) and
  the drum-scale drift (OAT).

Nominal machine (every parameter at the assumed value, ball feet, `v02`,
trim), mean over 9 places: contour p95 0.38 / 0.55 mm, shape p95 0.031 /
0.027 mm, square size 0.028 / 0.008 mm, circle diameter 0.025 / 0.009 mm
(Lite / Pro). Perfect calibration removes 0.35 / 0.52 mm of the contour
p95 (all placement) and nothing of the shape.

### A4b. Re-run after the calibration fix (tied poses, 1 s averaging)

After this campaign the lead changed `calibration.calibrate`: samples
recorded at one commanded pose (the two pretension levels) are now tied
(0.1 mm, 0.002 rad), and the firmware averages each sample over 1 s. The
`v02` and `v02_ea_only` Monte Carlo configurations were re-run with that
solver (same machines and seeds; `results/robustness_summary.json`).
Median / p95 / worst over 576 runs, mm:

| config | | contour p95 | shape p95 | square size | circle dia. | line < 1 N while cutting |
|---|---|---|---|---|---|---|
| v02 (EA + post fit) | Pro ball | 0.52 / 1.18 / 2.07 | 0.15 / 0.33 / 1.45 | 0.14 / 0.38 / 0.94 | 0.12 / 0.38 / 1.10 | 6 |
| | Pro skid | 0.54 / 1.21 / 2.04 | 0.16 / 0.35 / 1.71 | 0.14 / 0.40 / 1.04 | 0.13 / 0.39 / 1.15 | 5 |
| | Lite ball | 0.75 / 1.77 / 3.82 | 0.27 / 0.72 / 2.81 | 0.24 / 0.93 / 2.62 | 0.23 / 0.85 / 2.24 | 76 |
| | Lite skid | 0.76 / 1.89 / 3.81 | 0.29 / 0.80 / 3.04 | 0.25 / 1.00 / 1.92 | 0.23 / 0.89 / 1.79 | 215 |
| v02_ea_only | Pro ball | 0.53 / 1.16 / 2.79 | 0.14 / 0.34 / 1.05 | 0.14 / 0.38 / 0.97 | 0.13 / 0.38 / 0.83 | 6 |
| | Lite ball | 0.74 / 1.83 / 3.74 | 0.27 / 0.70 / 2.51 | 0.24 / 0.92 / 2.64 | 0.23 / 0.85 / 2.25 | 78 |

With the tie, fitting EA and post compliance together no longer degrades
the Pro tail (square size p95 0.76 -> 0.38 mm vs the untied solver); the two
fits are now equivalent within noise. solve-cal keeps EA-only as the
default; `--fit-post` is safe to use.

## A5. Sensitivity

OAT from the nominal machine (`v02`, ball feet, each parameter to the ends
of its range), largest change of the 9-place mean, mm, Lite / Pro:

| parameter | contour p95 | part size / diameter |
|---|---|---|
| cut force 0 / 20 N (post assumes 8) | 0.32 / 0.11 | 0.59 / 0.30 |
| cut angle +-40 deg | 0.10 / 0.05 | 0.29 / 0.18 |
| drum scale drift 0.1 % | 1.08 / 0.31 | 0.12 / 0.07 |
| load-cell noise 1 N (joint EA + post fit) | 0.09 / 0.93 | 0.00 / 0.79 |
| load-cell bias 2 N | 0.10 / 0.02 | 0.00 / 0.00 |
| EA +-30 % | 0.03 / 0.09 | 0.00 |
| post stiffness 300-1000 N/mm | < 0.02 | 0.00 |
| mu, mass, torque, collars, stock, internal length | < 0.02 | < 0.01 |

At 20 N of cutting force the nominal Lite's lowest line tension goes to
0 N (Pro 6.3 N); at 0.1 % drum drift the Lite also goes slack.

Rank regression on the 64 random machines (`v02_ea_only`, inputs as
distance from the assumed value): for shape and part dimensions the first
input is the cut-force error on every variant (coefficient 0.51-0.72),
followed by collar height errors and load-cell bias (Lite) and the EA
error (Pro); for the contour error drum-scale drift is first (0.38-0.48),
then cut force and angle. EA error and post stiffness, the largest v0.1
driver and the new uncertainty, are now minor (0.1-0.25) because the
calibration measures them.

**Top drivers, v0.2**: cutting force size, cutting force direction, drum
scale stability, load-cell noise during calibration (with the joint fit),
and on the Lite the line slack under load.

## A6. Faults

### (a) A line breaks / unhooks mid-cut
Straight cut +x at 33 mm/s, ball feet, the line's tension drops to zero
at t = 0, the controller keeps commanding. Window 0.5 s.

| | Lite centre | Lite near BL | Pro centre | Pro near BL |
|---|---|---|---|---|
| peak displacement | 4.6-14.8 mm (TR line worst, still drifting at 0.5 s) | 4.7-7.6 mm | 0.68-0.74 mm | 0.47-0.88 mm |
| peak speed | 44-55 mm/s | 34-71 mm/s | 23-26 mm/s | 18-30 mm/s |
| yaw change | 3.7-9.9 deg | 1.4-9.7 deg | 0.5-0.6 deg | 0.2-0.6 deg |
| other lines, min / max | 0 / 37 N; 2-3 go slack | 0-0.3 / 33 N; 1-3 slack | 17.5 / 57 N | 9.9 / 61 N |
| over t_max / stepper slip | no / no | no / no | no / no | no / no |

v0.1 (ball and skid mix, posts 250 mm out): Lite 2.1-11.5 mm, Pro
0.37-0.71 mm. The Lite is worse now (longer lines, lower friction with
ball feet: nothing holds the pod once the opposite line is gone); the Pro's
seven remaining lines still hold it within 0.9 mm. Watchdog (HX711 80 SPS,
trip below 0.5 t_min = 3 N for 100 ms): the condition is met 113 ms after
the break and reaches the host with the next 100 ms batch at 200 ms. No
remaining line reaches 1.2 t_max (96 N), so the overload branch stays
silent.

### (b) Knot: 60 N for 50 ms at the bit
| | peak deviation (against feed / sideways) | recovery to 0.05 mm | min / max tension (against; sideways) | watchdog |
|---|---|---|---|---|
| Lite centre | 1.18 / 4.07 mm | 0.39 / 0.37 s | 2.9 / 56 N; 0 / 81 N | no trip (50 ms < 100 ms) |
| Lite near BL | 1.48 / 2.96 mm | 0.46 / 0.58 s | 0.4 / 63 N; 0 / 83 N | no |
| Pro centre | 0.72 / 1.99 mm | 0.24 / 0.30 s | 13.7 / 45 N; 4.6 / 54 N | no |
| Pro near BL | 0.83 / 1.50 mm | 0.30 / 0.47 s | 14.8 / 47 N; 0 / 56 N | no |

No lasting offset (< 0.002 mm after 1 s).

### (c) A foot crosses a 6.35 mm slot
Unchanged geometry: 25 mm balls dip 0.41 mm; one ball over the slot
-0.063 (Lite) / -0.086 mm (Pro) at the bit, two balls -0.205 mm and
1.7 mrad; crossing the slot at 90 deg to the feed pushes the bit 0.34 mm
(Lite) / 0.24 mm (Pro), at 45 deg 0.07 mm. 40 mm skids bridge it.

### (d) Overhang past the sheet edge
Unchanged: the outer feet set the limit, 22 mm (x) / 46 mm (y) of body
overhang with ball feet, 42 / 66 mm with skids, for the Lite and the Pro.
The Pro's leveling shifts the centre of pressure by 99 / 59 mm (x / y) at
the centre and 40 / 59 mm near the right edge; it keeps 55-59 mm of margin
with one foot over a hole (Lite 0). `opentether check` now fails the job
when a foot leaves the sheet (support margin < 20 mm,
docs/toolchain.md), unless `--support-extend` declares a surrounding
surface.

## A7. Feeds and depth of cut (RT0701C)

Chip-load model as in v0.1-7 (6.35 mm 2-flute upcut, birch ply, coefficients
assumed), slotting, at dial 1 (10,000 rpm) and dial 3 (17,000 rpm):

| | 1000 mm/min | 2000 mm/min | 3000 mm/min |
|---|---|---|---|
| dial 1: chip load, force at 3 mm, angle | 0.050 mm, 6.3 N, -44 deg | 0.100 mm, 7.9 N, -48 deg | 0.150 mm, 9.5 N, -51 deg |
| dial 3: chip load, force at 3 mm, angle | 0.029 mm, 5.7 N, -41 deg | 0.059 mm, 6.6 N, -45 deg | 0.088 mm, 7.5 N, -47 deg |

Force scales with depth (6 mm: 2x). Simulated: square + circle at the
centre, the quarter point (corner band) and the left edge spot, nominal
machine, with the post's cut force, angle and torque set from the table
for the job ("tuned"). Pass ("practical") = contour p95 < 0.2 mm and every
line in [0.5 t_min + 2, t_max - 2] = [5, 78] N. Largest DOC (mm) that
passes at the centre and the quarter point (the left edge spot gives the
same except where noted):

| feed (mm/min) | 1000 | 1500 | 2000 | 2500 | 3000 |
|---|---|---|---|---|---|
| Lite ball, dial 1 | 6 | 6 | 5 | 4 | 4 |
| Lite ball, dial 3 | 6 | 6 | 6 | 6 | 5 |
| Lite skid, dial 1 | 3 | 3 | 2 | 2 | 2 |
| Lite skid, dial 3 | 4 | 3 | 2 | 2 | 2 |
| Pro ball, dial 1 or 3 | 6 | 6 | 6 | 6 | 6 |
| Pro skid, dial 1 or 3 | 6 | 6 | 6 | 6 | 6 |

Strict pass ([t_min + 2, t_max - 2] = [8, 78] N) at the centre: 6 mm for
every case. Contour p95 stays at 0.02-0.11 mm wherever the lines hold. The
Lite fails by slack in the corner band; the force rather than the contour
sets the limit. With the post at its constant default (8 N at -45 deg)
the Lite passes only near 3 mm DOC (at 1 mm the post over-compensates by
5 N: contour p95 0.17-0.30 mm; at 6 mm it under-compensates); the Pro
passes up to 4-6 mm. **Set `--cut-force` / `--cut-angle` per job from the
table** (`results/robustness_summary.json` -> envelope.loads has every
feed, depth and dial).

Recommended (post tuned to the job):

| | ball feet | skids |
|---|---|---|
| Lite | dial 1, 2000 mm/min x 5 mm (0.10 mm/tooth), or 3000 x 4 mm | dial 1, 1000-1500 mm/min x 3 mm |
| Pro | dial 1, 3000 mm/min x 6 mm (0.15 mm/tooth) | dial 1, 3000 mm/min x 6 mm |

Dial 1 puts the chip load at 0.10-0.15 mm/tooth at 2000-3000 mm/min (the
usual range for 1/4" 2-flute in ply), so it is preferred over dial 3
(0.03-0.09 mm/tooth, burning risk) even where dial 3 passes the same DOC.
The 6 mm x 3000 mm/min cut takes about 68 W at the cutter (710 W input
router). Bit deflection and chip evacuation are not modelled.

## A8. Findings for other owners (not changed here)

Lead (kinematics / statics / calibration / config / export):

* `calibration.calibrate` with `fit_post`: the EA / post split is biased by
  load-cell noise (A4). Suggested fixes: share the pose unknowns between
  the levels of one pose (the firmware does not move between them; today
  each record has its own free pose, and `simcal.measure` draws an
  independent 8 mm jitter per record), and treat the measured tensions as
  uncertain (errors-in-variables: T as unknowns with a sigma_T prior).
  Until then the EA-only fit is the safer default (solve-cal does that).
* `CalOptions` has no fixed or prior-centred post compliance: a
  bench-measured post stiffness cannot be used without fitting it
  (`sigma_post` prior is centred on 0 = rigid).
* `simcal.run_experiment` (`calibrate-sim`) still records one level and
  fits neither EA nor posts while the truth has 500 N/mm posts: shape p95
  median 0.55 mm, worst 1.09 mm, 7/10 converged (10 trials, Pro). It needs
  `t_refs` and `opt.fit_EA` to represent v0.2.
* `statics.line_forces` stops after 6 fixed-point passes; the post
  deflection then has 1e-4 N / 1e-5 mm left (contraction 0.12 per pass).
  Harmless, but a tolerance-based loop would make statics and the plant
  agree to 1e-9.
* `config.py` imports `tomllib` at module level: Python 3.9 (CB1 image)
  fails on `import opentether.config`, and so on every solve-cal import
  path. The CLI installs a stub (`opentether._compat`), but a `try: import
  tomllib / except: import tomli` in config.py is the real fix.
  `pyproject.toml` says `requires-python >= 3.10`; with that fix and the
  gcode change below the host code runs on 3.9.
* `export.machine_json` does not store the foot type, and
  `machine_from_json` always sets `foot_type="skid"` (and inertia 0.1,
  damping 0.03). `post.resolve_machine` now infers the foot type from the
  stored friction (<= 0.08 -> ball) or reads `pod.foot_type` if present;
  writing `pod.foot_type` in export would make it explicit.

Firmware:

* Run current 1.5 A is assumed (pro.toml t_max note); the cfg in the tree
  still says 1.2 A and 5:1 at the time of writing.
* Calibration records average the tensions over 0.1 s (`_measured(...,
  avg=0.1)`); the EA fit wants per-record noise <= 0.2-0.4 N, so average
  0.5-1 s per record.
* Line break on the Lite: 4.6-14.8 mm within 0.5 s, the watchdog reacts at
  about 200 ms; `safety_action: shutdown` for slack trips while cutting.

## A9. What the builder must measure (in order)

1. **Cutting force size and direction** with the RT0701C in birch ply at
   1/3/6 mm and 1000/2000/3000 mm/min, dial 1 and 3: confirm the
   left-of-feed direction (-45 deg) and the chip-load model. It is now the
   first driver of part dimensions (A5).
2. **Load-cell noise per calibration record** (after averaging) and bias:
   below 0.4 N for the EA fit.
3. **Drum scale stability**: 0.1 % drift costs 1 mm of absolute position
   and slackens Lite lines.
4. **Line EA** at 10-80 N and creep (calibration now fits a global factor,
   but it assumes one EA for all lines).
5. **Post stiffness** at line height in the line direction (target
   >= 500 N/mm); with the EA-only fit it is folded into EA, which is exact
   only if all posts are alike.
6. **Natural frequencies** with the ADXL345 at the centre and 450 mm from
   a corner (expect 6.1 / 4.5 Hz Lite, 7.4 / 5.4 Hz Pro).
7. Ball-foot and skid friction (mu_k, mu_s).
8. Line-break test: unhook one line while cutting air at low tension and
   check the 113-200 ms trip time.

## A10. Assumptions and limits

Same as v0.1-10 (planar pod, rigid pod, massless rotor and posts, no backlash,
creep or sag, assumed friction and cutting coefficients), plus: one
lumped stiffness per post (all directions, both decks), the same EA for
every line, load-cell errors only during calibration (the trim uses the
same noise and bias), and the pre-job trim at the job start only.

# Part B: v0.1 results (kept for comparison)

These are the v0.1 campaign numbers (posts 250 mm out, 5:1 gear, t_min 8 /
t_max 90 N, skids, stepper at 2 A, post-processor yaw `lag` / +25 deg /
accel 300). Files: `results/v0.1/`.

### v0.1-1. Plant model (dynamics.py)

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

### v0.1-2. Loaded workspace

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

### v0.1-3. Modal analysis and input shaping (modal.py)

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

### v0.1-4. Monte Carlo cutting accuracy (robust.py)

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

### v0.1-5. Sensitivity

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

### v0.1-6. Faults (faults.py)

#### (a) A line breaks / unhooks mid-cut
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

#### (b) Knot: 60 N for 50 ms at the bit
| | peak deviation | recovery to 0.05 mm | min / max tension | watchdog |
|---|---|---|---|---|
| Lite centre, against feed / sideways | 1.0 / 3.2 mm | 0.38 / 0.34 s | 0.0-0.24 / 61-79 N | no trip (50 ms < 100 ms) |
| Lite near BL | 1.3 / 2.1 mm | 0.39 / 0.29 s | 0 / 66-75 N | no |
| Pro centre | 0.59 / 1.48 mm | 0.15 / 0.16 s | 7.4-11 / 48-56 N | no |
| Pro near BL | 0.70 / 0.92 mm | 0.18 / 0.17 s | 7.8-10 / 41-50 N | no |

No lasting offset (< 0.001 mm after 1 s); lines go slack for a moment on
the Lite.

#### (c) A foot crosses a 6.35 mm slot
Rigid plate on four feet (300 N/mm each), unilateral contacts.

* 40 mm skid pucks bridge the slot: no change.
* 25 mm ball transfer units dip 0.41 mm into it. One ball over the slot: the
  pod rocks onto the other diagonal, bit Z -0.06 (Lite) / -0.08 mm (Pro),
  tilt 0.7-1.0 mrad. Two balls (slot parallel to a pod side): bit Z
  -0.205 mm, tilt 1.7 mrad.
* While a ball rolls over the slot edges it pushes the pod with N_i * slope
  (up to 0.58 N_i). Slot across the feed (two balls at once): 0.28 mm (Lite)
  / 0.19 mm (Pro) xy excursion at the bit; slot at 45 deg: 0.06 mm.

#### (d) Overhang past the sheet edge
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

### v0.1-7. Feeds and depth of cut (cutting.py)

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

### v0.1-8. Findings outside this layer (not changed here)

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

### v0.1-9. What the builder must measure (in order)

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

### v0.1-10. Assumptions and limits

Planar pod (no pitch/roll dynamics; Z effects from slots handled
quasi-statically), rigid pod and posts, massless rotor, no gear backlash or
printed-gear compliance, no line creep or sag, no load-cell feedback in the
loop (except the optional trim), friction coefficients and cutting
coefficients assumed, not measured. The calibration in the Monte Carlo uses
the same 28-pose plan and tape as the firmware procedure.
