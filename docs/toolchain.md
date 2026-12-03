# OpenTether host toolchain: from CAM to cutting

```
CAM (.nc) --> opentether check --> opentether post --> Klipper (virtual_sdcard)
                    |                    |
                    +--> opentether simulate (optional: raw vs post-processed)
```

Modules: `opentether.gcode` (parser), `opentether.post` (post-processor),
`opentether.jobs` (checks, reports, job simulation), `opentether.cli`
(`opentether ...` or `python -m opentether ...`).

`--machine` takes `pro`, `lite`, a machine TOML or a machine JSON. Use the
machine JSON that the firmware uses (after calibration it holds the anchors,
offsets, scales and the yaw map). `opentether export --machine pro -o
pro.machine.json --yaw-map` makes one from the TOML.

## Frames and the work origin

The G-code is in the **work frame** (X0 Y0 = the origin you chose in CAM,
Z0 = stock top). The firmware works in the **anchor frame** (BL post =
(0, 0), see `docs/kinematics.md`). Every command takes `--origin X Y`: the
anchor-frame position of work X0 Y0. Default: the sheet origin from the
machine file (the sheet's bottom-left corner, (400, 400) for the v0.2
reference layout with the posts 400 mm out). `--rotation DEG` rotates the work frame. Klipper's G92 offset is a
pure translation, so with a rotation use `post --frame anchor`: the output
is then in anchor coordinates and needs no G92 offset.

At the machine: jog the bit to the work origin (or use a macro that moves
to the anchor position given in the G-code header), touch off Z on the
stock top, `G92 X0 Y0 Z0`, then run the post-processed file.

With the v0.2 layout (posts 400 mm out) the whole sheet is inside the
zero-load workspace. Under load it is not: `check` evaluates every motion
sample with the expected friction and cutting load (section "Check and
simulate"). The pod also needs support: its ball feet sit 118 mm from the
spindle, so the bit cannot come closer than about 140 mm to a sheet edge
(118 mm + the 20 mm support margin) unless boards of the same thickness
surround the sheet (`check --support-extend`).

## Recommended CAM settings

Common to all: metric or inch both work (G20 is converted), Z0 at the stock
top, arcs in XY only (G17), feeds in units/min (no inverse time), no cutter
compensation in the controller (G41/G42), drilling cycles expanded to G0/G1
(G81-G89 are rejected), one work offset (G54). Retract/clearance height
above the stock; do not rely on G28 (dropped) or G53 (Z-only moves go to
`safe_z` = 15 mm, XY dropped). Ramp or helix entries are better than straight
plunges for a light machine.

| CAM | post / setting |
|---|---|
| Fusion 360 | post "Grbl" (or "Generic Grbl"); units mm; G28 safe retracts are dropped with a warning, so set the clearance height above the stock; smoothing off; tool changes produce `T1`/`M6`. |
| VCarve / Aspire | "GRBL (mm)" or "GRBL (inch)" (arc output); Z zero on material surface; home/start at safe Z. |
| Estlcam | CNC program settings: controller "grbl" style output (G00/G01/G02/G03, `M03 S..`); Z0 on top of the workpiece. |
| FreeCAD Path | `grbl_post` with drill translation enabled (the "translate drill" option, so no G81-G83); K words in G17 arcs are ignored. |
| Carbide Create | default GRBL output; its `M0` tool-change stops become `PAUSE`. |
| Kiri:Moto | CNC mode with a grbl device; `;` comments are fine. Pen plots: put the pen-down Z below 0 (e.g. Z-0.5) so the moves count as "drawing" in check/simulate, and run the post with `--cut-force 0 --torque 0`. |

Parser details (`gcode.parse`): comments `( )` (nested too) and `;`, `N`
words, `*` checksums, `%` lines, block delete `/` (executed, warning).
Modal G0/G1/G2/G3 with IJK (G91.1 incremental default, G90.1 absolute) or R
(negative R = arc > 180 deg), `P` turns, helical Z. Arcs are linearised at
`--chord-tol` (default 0.01 mm). G4 P/S in seconds (grbl/LinuxCNC; `--dwell-ms`
for Marlin-style milliseconds). G92 shifts the program frame (warning).
M4 is treated as M3. Unknown codes are reported once per message with the
line numbers. Axes the program has not set yet are not emitted (the first
`G0 X Y` does not drag Z to the assumed start Z0).

## Post-processor (`opentether post`)

Output for Klipper: `G90`, then `G0/G1 X Y Z F` (mm, absolute, F in mm/min
on every change and on every G0/G1 switch, since Klipper's G0 uses the modal
F), `G4 P<ms>`, `M3 S..` (+ `G4 P2000` spin-up after the spindle starts,
`--spinup`), `M5`, `M6 T..`, `M8`/`M9` (M7 -> M8), M0/M1 -> `PAUSE`, end ->
`M5`. Dropped: G17/G20/G21/G54-G59/G28/G30/G53 XY/G43/G40/G49/G80/G94.
A header lists source, machine, origin, feed-forward settings, shift
statistics, bounds, tools and all parser warnings.

| option | default | meaning |
|---|---|---|
| `--no-ff` | on | disable the load feed-forward |
| `--mu` | machine (skid 0.18 / ball 0.03) | foot friction coefficient |
| `--cut-force` | 8 N | cutting force while z < surface |
| `--spindle-rotation` | cw | `cw` (Makita RT0701C seen from above): the cutting force points back and 45 deg to the LEFT of the feed (`--cut-angle -45`); `ccw`: +45 deg. Not yet measured on hardware: verify (see below) |
| `--cut-angle` | from `--spindle-rotation` | rotation of the cutting force from -feed (deg, counter-clockwise positive); overrides the rotation default |
| `--torque` | 60 N*mm | router reaction torque while cutting |
| `--surface-z` | 0 | stock top in work z |
| `--window` | 1.5 mm | half-width of the direction blend |
| `--v0` | 3 mm/s | speed ramp tanh(v / v0) |
| `--resample` | 1 mm | max segment length while shifting (<= 2 mm); unneeded points are removed again (Douglas-Peucker, 0.002 mm) |
| `--max-dev` | 2 mm | cap of the shift (warning with count if hit) |
| `--accel` | 100 mm/s^2 | planner model acceleration = Klipper `max_accel` of the v0.2 cfg |
| `--corner-model` | klipper | junction speeds: `klipper` = junction deviation from `--scv` (square_corner_velocity 0.5 mm/s, v0.2 cfg); `plan` = dynamics.plan (stop above 8 deg) |
| `--rapid-feed` | 3000 mm/min | G0 feed (= max_velocity 50 mm/s) |
| `--yaw-model`, `--yaw-tau` | free | pod yaw response (see below); `lag` uses `--yaw-tau` (1.5 s) |
| `--grid-step` | 100 mm | compliance grid |
| `--frame` | work | `anchor` writes anchor coordinates |

Python: `post.post_process(lines, machine, work_origin_anchor_xy, PostOptions(...))`
returns the text; `post_process_ex` also returns stats, the per-vertex shift
and planned speed.

## What the feed-forward does

The pod slides on its feet and is held by elastic lines. Under a planar load
F (Fx, Fy, Mz) it settles away from the commanded pose by K^-1 F, where K is
the planar stiffness of the line set at that pose. Klipper's kinematics only
know positions, so the post-processor moves each output point by

    delta = -K(x, y)^-1 F_expected

with

* friction `-mu m g d`, cutting force `-cut_force R(cut_angle) d` and router
  torque while the bit is below the surface, where `d` is the path direction
  averaged over +-`window` mm of arc length (the chord of the path across the
  window). The cutting share is blended over the same window.
* everything scaled by `tanh(v / v0)`, with `v` the planned speed (look-ahead
  trapezoid with `--accel`, the same model as dynamics.plan). Next to every
  stop, 8 extra points are placed where the speed ramps (within
  (3 v0)^2 / 2a, 0.14 mm), so the shift fades out exactly where the machine
  slows down. Because the lead (up to about 0.5 mm at the sheet centre, 2 mm
  near the edges) is longer than that ramp, the commanded path runs slightly
  past a corner and comes back: the same thing a time-domain feed-forward
  does.
* K from the commanded pose (yaw from the machine's yaw map) precomputed on
  a 100 mm grid over the job and interpolated bilinearly (within 3 % of the
  exact K^-1 F).
* yaw: a position-only shift cannot set the yaw moment, and K couples x, y
  and yaw (strongly near the edges). `free` (default since v0.2) uses the
  settled yaw (yaw condensed out, like workspace.evaluate_grid); `held`
  assumes the yaw never slips; `lag` lets the yaw follow the settled value
  with a time constant `--yaw-tau` along the planned motion (the v0.1
  default, fitted to the old single-Coulomb plant). With per-foot friction
  the yaw settles in milliseconds while the pod slides, and `free` cuts
  3-5x closer at the edges (docs/simulation.md, v0.2 section 1). In `lag`
  the yaw state is kept through stops and Z moves, so plunges stay
  vertical.
* cutting-force direction: for slotting with a clockwise router (Makita
  RT0701C, seen from above) the chip-load model (`opentether.cutting`)
  puts the mean force on the pod about 45 deg to the left of the feed
  (-44.6 deg at 17k rpm / 2000 mm/min, -48 deg at 10k rpm). v0.1 used +25
  deg (to the right), which made the feed-forward add error instead of
  removing it. The sign is a model result, not a measurement: before
  relying on it, cut a straight slot at constant feed with the pod on two
  load cells (or watch which way the pod is pushed with the feed-forward
  off, `--no-ff`) and set `--cut-angle` if it differs. Partial-width
  profiling (climb vs conventional) changes the angle; the slot value is
  the default because roughing and profiling passes in sheet goods are
  mostly full width.

Measured with `opentether simulate` (dynamics.simulate on the re-parsed
output, without wrench feed-forward, error against the original path):
95-97 % lower mean and p95 contour error at the sheet centre, 64-89 % near
the sheet edges (numbers in `examples/README.md`).

Limits:

* It is a quasi-static compensation of the expected load. Wrong mu or cut
  force leave the difference (`simulate --plant-mu/--plant-cut-force`
  checks the sensitivity). Cut force direction depends on the spindle
  rotation and on climb vs conventional milling (above).
* Inertia (m a, about 1 N at 100 mm/s^2) and line oscillation are not
  compensated.
* The yaw coupling near the edges limits position-only compensation (see
  above). The ideal wrench-level feed-forward in the firmware would remove
  it; that needs a load/feed-forward input in the Klipper kinematics.
* The speed model must match the firmware planner. The defaults match the
  v0.2 Klipper cfg (`max_accel 100`, `square_corner_velocity 0.5`,
  `max_velocity 50`); change `--accel` / `--scv` together with the cfg.
  With scv 0.5 Klipper slows small-segment arcs (a 60 mm radius circle in
  2.5 deg segments to about 21 mm/s); the post and the simulator
  (`dynamics.plan(corner_model="klipper")`) model this.
* Static friction at stops is not modelled: at rest the command equals the
  target and the pod stops within the friction band (mu m g / k, up to about
  0.3 mm in the soft direction at the centre).
* The first move starts from an unknown position: it gets no feed-forward
  and is checked/simulated from its end point.

## Check and simulate

```
opentether check job.nc --machine pro.machine.json --origin 600 400 [--json report.json]
opentether simulate job.nc --machine pro.machine.json --origin 600 400 --post [--ideal] \
    [--plot sim.png] [--max-seconds 60] [--lines FROM TO]
```

`check` reports bounding boxes (work, cut, anchor), cut / air-feed / rapid
length, estimated time (trapezoid model in 3D with `--accel` and Klipper's
junction deviation, `--corner-model klipper --scv 0.5`, plus dwells; tool
changes not included), tools, spindle speeds, deepest z and cut levels, max
feed, and:

* **workspace, at rest and loaded**: the tension margin (largest tau with
  every line in [t_min + tau, t_max - tau]) at zero load with the yaw map
  (LP on a 50 mm grid, exact near the boundary), and under the load the
  lines must hold in the actual motion direction of each move: foot
  friction mu m g against the motion (any XY move, rapids too) plus, below
  the surface, the cutting force (`--cut-force`, direction from
  `--spindle-rotation` / `--cut-angle`) and the router torque (`--torque`).
  The loaded margin uses the planar rows (Fx, Fy, Mz; the table takes the
  tilting moments) on a 100 mm x 16-direction grid, exact LP near the
  boundary. A sample is **out of bounds** if either margin is negative;
  ranges are listed with line numbers. `--mu` defaults to the machine's
  feet (ball 0.03, skid 0.18); `--no-load` restores the v0.1 zero-load
  check. The LP says a distribution exists; the actual tensions under load
  follow from the line stiffness, which is what `simulate` shows.
* **support**: the centre of gravity must stay at least `--support-margin`
  (20 mm) inside the convex hull of the foot contacts still on the sheet
  (ball feet: points; skids: 40 mm discs). One ball over the edge already
  puts the centre on the diagonal of the other three (margin 0), so the
  check fails as soon as a foot leaves the sheet. **SUPPORT LOST** ranges
  make the job NOT OK. `--support-extend MM` counts a surface of the same
  height around the sheet (offcuts of the stock thickness).
* pod **overhang** beyond the sheet (body footprint from the machine,
  280 x 328 mm, rotated by the yaw map; warning above `--overhang-allow`,
  20 mm), where a foot leaves the sheet, cutting outside the sheet (wrong
  origin?) and rapids below the surface.

Exit code 1 if anything is out of bounds (at rest or loaded), support is
lost or the program has errors.

`simulate` plans the job (Z moves and actions are holds), runs
dynamics.simulate for `raw`, `post` (post-processed and re-parsed) and
optionally `ideal`, and prints mean / p95 / max contour error of the cutting
samples against the original path. `--plot` draws the actual paths with the
error magnified (`--magnify`, 100x) and the error over time. The simulation
costs about 0.3 s per second of motion and case; use `--max-seconds` or
`--lines` for big jobs.

## Firmware interface: `opentether solve-cal`

The Klipper extras record a calibration and call

```
opentether solve-cal DATA.json [--machine M.machine.json] -o OUT.machine.json [--json]
```

Input (schema 1):

```json
{
  "schema": 1,
  "machine_file": "opentether_machine.json",
  "poses_guess": [[x, y, psi], ...],
  "q": [[q_0, ..., q_{n-1}], ...],
  "T": [[T_0, ..., T_{n-1}], ...],
  "tape": {"bl-br": 2940.0, "br-tr": 1720.0, "tr-tl": 2940.0, "tl-bl": 1720.0,
           "bl-tr": 3406.2, "br-tl": 3406.2}
}
```

* `machine_file`: the machine JSON in use while recording (relative paths are
  relative to the data file); `--machine` overrides it.
* `poses_guess`: K poses the machine believes it visited (anchor frame, mm,
  rad), e.g. from `calibration.plan_poses`.
* `q`: K x n winch payouts (mm, from the step count through the drum model),
  line order as in the machine JSON `lines`.
* `T`: K x n load-cell tensions (N), same order.
* `tape` (optional, strongly recommended: sets the scale): post-to-post
  distances in mm, keys `"a-b"` with corners `bl br tr tl`.

Optional: `"t_ref": [..]` (one pretension level per record). v0.2 records
every pose at two pretension levels (e.g. 15 and 45 N; the records of one
pose share its `poses_guess` row). Without `t_ref` the levels are detected
from the tensions (records of the same pose whose tension vectors differ by
more than 3 N on some line).

The solver is `calibration.calibrate` (Levenberg-Marquardt, offsets and drum
scales fitted; `--no-scales`, `--sigma-q 0.05`, `--sigma-tape 1.0`,
`--max-iter 200`). Line EA and the post compliance are only observable with
data at two or more pretension levels:

* `--fit-ea` / `--no-fit-ea`: global EA factor (EA_true / EA_config).
  Default: on when at least half of the poses (and at least 3) have two or
  more levels, else off. The fitted EA then carries the whole series
  compliance of line, post and stepper (it comes out a few % below the
  line's own EA).
* `--fit-post` / `--no-fit-post`: also fit one compliance for all posts.
  **Default off** (opt in with `--fit-post`). The Monte Carlo
  (docs/simulation.md, v0.2 section 4) shows that load-cell noise of
  0.5-1 N per record biases the EA / post split (Pro: EA +15 % at 0.5 N,
  +75 % at 1 N, post stiffness a third of the true value; 4 of 64 sampled
  Pro machines got a model the post-processor rejects), while the EA-only
  fit stays within 10 % (median) and gives the Pro half the p95 part-size
  error. `cli.FIT_POST_AUTO = True` restores auto-on.
* The output machine JSON gets `EA` = config EA x factor and
  `anchor_stiffness` = 1 / compliance in N/mm, or `null` (rigid) when the
  posts were not fitted, the fit is above 5000 N/mm or negative. Writing
  `null` when not fitted is deliberate: without `--fit-post` the solver
  assumes rigid posts, and the anchors and EA it returns are only
  consistent with that.
* With `--fit-post` the fitted compliance also absorbs the stepper rotor lag
  (the firmware does not pay it out; 1/1665 mm/N per line at 1.5 A), so it
  comes out about 1 um/N higher than the posts alone (300 N/mm posts fit as
  about 200-225 N/mm without load-cell noise).
* solve-cal warns when the result is implausible (EA factor outside
  0.6-1.6 or posts below 150 N/mm): average the tensions longer per record
  and check the load cells.

On success it writes OUT with the new anchors, offsets c_i, scales s_i, EA,
anchor_stiffness, the yaw map and `calibration` = `export.calibration_record`
plus `verdict`, `poses`, `tape_residual_mm`, `data_file`, `fit_ea`,
`fit_post`, `EA_factor`, `EA_config_N`, `post_compliance_mm_per_N`,
`tension_levels`, `yaw_map`. It prints the rms payout residual, the anchors
with their 1-sigma, drum scales, EA and post stiffness, tape residuals and a
quality verdict:

* good: rms <= 0.1 mm and every anchor sigma <= 1 mm
* fair: rms <= 0.3 mm and sigma <= 3 mm (or a tape residual > 5 mm)
* poor: otherwise

`--json` prints a single JSON object instead (converged, iterations,
rms_mm, verdict, anchors_xy, anchor_sigma_mm, scales, offsets,
tape_residual_mm, fit_ea, fit_post, EA_factor, EA_N,
post_compliance_mm_per_N, anchor_stiffness_N_per_mm, tension_levels,
poses_with_two_levels, warnings, seconds, output, yaw_map).

Exit codes: 0 written; 1 invalid input (unreadable file, shape mismatch,
NaN, bad tape key, wrong line count); 2 usage error; 3 not converged
(nothing written); 4 quality poor (nothing written unless `--force`).

**On the Klipper host** (BTT CB1 image: Python 3.9, numpy only) solve-cal
imports nothing beyond numpy. The yaw map rebuild needs scipy (LP); without
it solve-cal keeps the yaw map of the input machine JSON (built for the old
anchors; small anchor changes move the optimal yaw very little) and prints
a warning; rebuild it on a PC with `opentether export --yaw-map` or `tape
--update ... --yaw-map` if needed. The CLI installs a `tomllib` shim on
Python < 3.11 (machine JSON files do not need TOML;
`opentether._compat`). Checked with Python 3.9.6 + numpy 2.0.2 and scipy
blocked (`tests/test_cli.py::test_solve_cal_runs_without_scipy` blocks
scipy in a subprocess).

Synthetic tests (`tests/test_cli.py`, data from `simcal.perturbed_truth` /
`measure`, tape sigma 1 mm, load-cell noise 0.4 N): 15 poses at one level,
anchors within 2 mm; 28 poses x 2 levels with EA 20 % low and 300 N/mm
posts: default (EA only) anchors within 1.5 mm; `--fit-post`: EA within
12 %, post stiffness within 50 %, anchors within 1 mm.

## Other commands

* `export --machine pro|lite|file.toml -o out.machine.json [--yaw-map]`
* `workspace --machine pro -o results/workspace_pro.png [--step 40] [--optimize-yaw]`:
  four maps (tension margin / feasible area, min stiffness, friction
  deflection, support margin) and a JSON summary next to the PNG.
* `tape --bl-br .. --br-tr .. --tr-tl .. --tl-bl .. --bl-tr .. [--br-tl ..]
  [--update M.machine.json [-o OUT] [--yaw-map]]`: post positions
  (calibration.anchors_from_tape); the second diagonal is a consistency check.
* `calibrate-sim --machine pro --trials 10`: Monte Carlo (simcal.run_experiment),
  shape-error p95 and scale ppm per trial and summary.
