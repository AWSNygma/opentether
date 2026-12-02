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
machine file (the sheet's bottom-left corner, (250, 250) for the reference
layout). `--rotation DEG` rotates the work frame. Klipper's G92 offset is a
pure translation, so with a rotation use `post --frame anchor`: the output
is then in anchor coordinates and needs no G92 offset.

At the machine: jog the bit to the work origin (or use a macro that moves
to the anchor position given in the G-code header), touch off Z on the
stock top, `G92 X0 Y0 Z0`, then run the post-processed file.

The sheet corners are outside the usable workspace (tension margin < 0
within about 50 mm of each corner for the Pro with a yaw map, about 75 mm
for the Lite). An origin at the sheet corner is fine as a coordinate, but
the bit cannot go there; nor can a CAM end move `G0 X0 Y0`.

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
| `--cut-angle` | 25 deg | rotation of the cutting force from -feed (sign depends on climb/conventional) |
| `--torque` | 60 N*mm | router reaction torque while cutting |
| `--surface-z` | 0 | stock top in work z |
| `--window` | 1.5 mm | half-width of the direction blend |
| `--v0` | 3 mm/s | speed ramp tanh(v / v0) |
| `--resample` | 1 mm | max segment length while shifting (<= 2 mm); unneeded points are removed again (Douglas-Peucker, 0.002 mm) |
| `--max-dev` | 2 mm | cap of the shift (warning with count if hit) |
| `--accel` | 300 mm/s^2 | planner model acceleration |
| `--corner-model` | plan | junction speeds: `plan` = dynamics.plan (stop above 8 deg), `klipper` = junction deviation from `--scv` (square_corner_velocity, 5 mm/s) |
| `--rapid-feed` | 3000 mm/min | G0 feed |
| `--yaw-model`, `--yaw-tau` | lag, 1.5 s | pod yaw response (see below) |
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
  and yaw (strongly near the edges). `free` uses the settled yaw (yaw
  condensed out, like workspace.evaluate_grid); `held` assumes the yaw never
  slips; `lag` (default) lets the yaw follow the settled value with a time
  constant `--yaw-tau` along the planned motion. 1.5 s fits dynamics.py.
  The yaw state is kept through stops and Z moves, so plunges stay vertical.

Measured with `opentether simulate` (dynamics.simulate on the re-parsed
output, without wrench feed-forward, error against the original path):
95-97 % lower mean and p95 contour error at the sheet centre, 64-89 % near
the sheet edges (numbers in `examples/README.md`).

Limits:

* It is a quasi-static compensation of the expected load. Wrong mu or cut
  force leave the difference (`simulate --plant-mu/--plant-cut-force`
  checks the sensitivity). Cut force direction depends on climb vs
  conventional milling; the default matches dynamics.py.
* Inertia (m a, about 2.5 N at 300 mm/s^2) and line oscillation are not
  compensated.
* The yaw coupling near the edges limits position-only compensation (see
  above). The ideal wrench-level feed-forward in the firmware would remove
  it; that needs a load/feed-forward input in the Klipper kinematics.
* The speed model must match the firmware planner. `plan` matches the
  simulator; with Klipper's junction deviation use `--corner-model klipper
  --scv <square_corner_velocity> --accel <max_accel>`.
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
length, estimated time (dynamics.plan trapezoid model in 3D with `--accel`,
plus dwells; tool changes not included), tools, spindle speeds, deepest z
and cut levels, max feed, the minimum tension margin and every
**out-of-bounds** range with line numbers (tension margin < 0 with the yaw
map; LP on a 50 mm grid, exact evaluation in cells near the boundary),
pod **overhang** beyond the sheet (280 x 280 footprint at the bit, rotated by
the yaw map; ranges above `--overhang-allow`, default 20 mm) and where a
foot leaves the sheet, cutting outside the sheet (wrong origin?) and rapids
below the surface. Exit code 1 if anything is out of bounds or the program
has errors.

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

The solver is `calibration.calibrate` (Levenberg-Marquardt, offsets and drum
scales fitted; `--no-scales`, `--sigma-q 0.05`, `--sigma-tape 1.0`,
`--max-iter 200`). On success it writes OUT with the new anchors, offsets
c_i, scales s_i, a rebuilt yaw map (`--yaw-step 100`, `--no-yaw-map`) and
`calibration` = `export.calibration_record` plus `verdict`, `poses`,
`tape_residual_mm`, `data_file`. It prints the rms payout residual, the
anchors with their 1-sigma, drum scales, tape residuals and a quality
verdict:

* good: rms <= 0.1 mm and every anchor sigma <= 1 mm
* fair: rms <= 0.3 mm and sigma <= 3 mm (or a tape residual > 5 mm)
* poor: otherwise

`--json` prints a single JSON object instead (converged, iterations,
rms_mm, verdict, anchors_xy, anchor_sigma_mm, scales, offsets,
tape_residual_mm, seconds, output).

Exit codes: 0 written; 1 invalid input (unreadable file, shape mismatch,
NaN, bad tape key, wrong line count); 2 usage error; 3 not converged
(nothing written); 4 quality poor (nothing written unless `--force`).

Synthetic test (`tests/test_cli.py`, data from `simcal.perturbed_truth` /
`measure`, 15 poses, tape sigma 1 mm): anchors recovered within 1.24 mm
(Pro) and 0.60 mm (Lite).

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
