# OpenTether Klipper module

Klipper integration for the OpenTether tether-driven CNC pod: a custom
kinematics (C step generation plus Python), a `[opentether]` module with the
machine procedures and a load-cell watchdog, board configs and CNC macros.
The math is the contract in `docs/kinematics.md`. The golden tests check the C
code against `src/opentether` to 1e-6 mm.

```
firmware/klipper/
  klippy/chelper/kin_opentether.c   stepper kinematics, one per line (C)
  klippy/kinematics/opentether.py   [printer] kinematics: opentether
  klippy/extras/opentether.py       [opentether]: TETHER_* commands, watchdog
  install.sh                        symlinks + chelper patch + host package
  config/opentether-pro.cfg         Manta M8P v2.0 + EBB42 (CAN) + Pico
  config/opentether-lite.cfg        Manta M5P + Pico
  config/macros.cfg                 M3/M4/M5, M6, M7-M9, G54-G59, TOUCH_OFF_Z, ...
  test/                             build harness, shims, batch-mode runner
```

## Architecture

**Step generation (`kin_opentether.c`).** Each line stepper owns a small
`stepper_kinematics`. All lines of a machine point to one shared
`struct opentether_shared`, which holds the geometry, EA, internal length,
t_min/t_max/t_ref, the controlled wrench rows (3 for Lite, 5 for Pro), the
offsets c_i and scales s_i, the drum model and the yaw map. A call to
`calc_position(move, t)` does the following:

1. Gets x, y from the move and psi from the yaw map (bilinear, clamped).
2. Computes the state of every line: tangent point, wrap angle, free span,
   path length, unit vector and lever arm.
3. Solves the tension distribution with the improved closed form (Pott): moment
   rows are scaled by 1e-2, then `T = t_ref + pinv(W)(w - W t_ref)`, clamping
   the worst violator and repeating. The pseudo-inverse uses normal equations
   on the smaller side with a Cholesky solve. A Jacobi eigen pseudo-inverse is
   the fallback for rank-deficient cases.
4. Computes `L0 = (L_int + l)/(1 + T/EA)`, then `q = (L0 - c)/s`, then
   `theta = drum_angle(q)` (Newton on the helix and fleet-angle drum model).
   The returned stepper position is `theta * drum_radius`.

The results for all lines are cached in the shared struct. The cache key is
the move pointer, the time and the evaluated (x, y), plus a configuration
generation counter. The coordinate is part of the key because
`itersolve_calc_position_from_coord` and the input shaper reuse a
stack-allocated `struct move` at the same address with different contents.
The hot path does not allocate memory.

**Threading.** Klipper generates each stepper's steps in its own background
thread (`steppersync.c`), so the shared cache is protected by a mutex that is
only ever *try*-locked. A thread that finds it busy computes the result
privately. In practice the 8 threads evaluate different times, so the cache
mostly helps `set_position` and other main-thread queries. Measured cost on
an Apple M-series host:

| | Pro (8 lines, 5 rows) | Lite (4 lines, 3 rows) |
|---|---|---|
| full solve per `calc_position` | 0.44 us | 0.23 us |
| cache hit | 0.06 us | 0.06 us |

Expect roughly 5-10x these numbers on a Raspberry Pi 4.

**Invalid geometry.** If the distance from a pulley centre to its anchor is at
most r (times 1.0001, as in the Python reference), the stepper returns its
last valid position (or its commanded position if it never had one) and
increments `geometry_errors`. `wrap_warnings` and `infeasible` count
evaluations outside the wrap window or the tension box. The counters appear in
`TETHER_STATUS` and in `printer.toolhead.kinematics_errors`.

**Kinematics class (`OpenTetherKinematics`).**

- Reads `machine_file` (schema 1). Anchors come from `anchors_xy` +
  `stock_thickness` + `anchor_height_above_stock`, as in
  `Machine.anchor_point`. A mismatch with the per-line `anchor` entries is
  logged.
- Builds one `[stepper_<line>]` per line in machine-file order and a cartesian
  `[stepper_z]` with an endstop.
- Checks that `rotation_distance = 2*pi*drum_radius`. The 5:1 belongs in
  `gear_ratio`.
- `calc_position` runs forward kinematics: inverse drum model, scale and
  offset give L0, then Gauss-Newton on path lengths. Stretch uses the planned
  tensions at the previous estimate, iterated as a fixed point (2-3 passes,
  at most 6).
- `check_move` rejects XY moves while the pod is not located. It samples each
  segment every half grid cell against a feasibility grid: 20 mm nodes over
  the anchor rectangle, valid wrap and a tension distribution inside
  [t_min + margin, t_max - margin]. A point is accepted only if all four
  surrounding nodes are feasible. Z works like cartesian Z.
- `reload_machine()` re-reads the JSON and pushes it into the C state, then
  re-derives the pose from the unchanged stepper positions. TETHER_TAPE,
  TETHER_SET_STOCK, TETHER_CALIBRATE and TETHER_RELOAD use it.
- `home()` homes Z normally. For X/Y it raises an error pointing to
  TETHER_HOME / TETHER_RESTORE (the `[opentether]` G28 wrapper catches this
  first, see below).

**Absolute drum references.** Klipper re-offsets a stepper's commanded
position on every `set_position`, so `[opentether]` keeps its own reference
per line: the MCU step count at drum angle 0 (`ref_mcu`). TETHER_ZERO sets it
at the terminal seat. TETHER_RESTORE re-establishes it after a power loss.
The absolute position is `(mcu_pos - ref) * step_dist`. Every
"locate the pod" step runs FK on these absolute positions and then
`toolhead.set_position(pose)`.

**Single-line moves.** `LineMover` works like `force_move.manual_move`, but
moves several lines at once. Each line gets its own trapq and a cartesian 'x'
stepper kinematics for the duration of a session. MCU step counts are kept,
so the drum references stay valid.

## Install

```
cd ~ && git clone <opentether repo> opentether
~/opentether/firmware/klipper/install.sh ~/klipper ~/klippy-env
cp ~/opentether/config/machines/pro.machine.json ~/printer_data/config/opentether_machine.json
cp ~/opentether/firmware/klipper/config/{opentether-pro.cfg,macros.cfg} ~/printer_data/config/
# printer.cfg:  [include opentether-pro.cfg]   (fill in the serial / canbus_uuid)
sudo systemctl restart klipper
```

`install.sh` is idempotent: re-run it after every Klipper update. It does the
following:

- Symlinks the three files into the checkout.
- Adds `kin_opentether.c` to `SOURCE_FILES`, and the cffi declarations (taken
  from the `CFFI_DEFS` block in the C file) to `defs_all`, inside
  `# OpenTether` markers in `klippy/chelper/__init__.py`.
- Adds the links to `.git/info/exclude`.
- Runs `pip install -e <repo> --no-deps` and installs numpy into the klippy
  env.

The patched `__init__.py` makes the Klipper repo "dirty" for Moonraker's
update manager: update Klipper, then re-run `install.sh`.

## Configuration

`[printer]` takes the following options:

- `kinematics: opentether`, `machine_file:` (relative to the config dir).
- Optional: `use_yaw_map: True`, `feasibility_grid_step: 20`,
  `feasibility_margin: 0` (N), `max_z_velocity`, `max_z_accel`.

Line steppers use `[stepper_bl_lo]` ... `[stepper_tl_lo]` (Lite) and also
`[stepper_bl_hi]` ... `[stepper_tl_hi]` (Pro):

- `rotation_distance: 130.376095` (2*pi*20.75), `gear_ratio: 5:1`,
  `microsteps: 16`.
- TMC2209 `run_current: 1.2`, `stealthchop_threshold: 0`, `interpolate: True`.
- **Positive stepper motion must pay out line.** Check each line with
  `TETHER_DEPLOY LINE=<name> LENGTH=20` before hooking up.

`[stepper_z]` is the bit-tip height above the foot plane (the stock top). It
homes up to a top switch.

`[opentether]` options and defaults:

| option | default | meaning |
|---|---|---|
| `load_cell_prefix` | `load_cell` | objects `load_cell <line>` |
| `tension_scale` | 1.0 | N of line tension per N on the cell |
| `zero_threshold` | 4.0 N | terminal seated |
| `zero_speed` / `zero_max_travel` | 8 mm/s / 3500 mm | TETHER_ZERO |
| `deploy_speed` | 40 mm/s | TETHER_DEPLOY LENGTH= |
| `pull_threshold` / `pull_rate` / `pull_speed` / `pull_release_time` | 6 N / 20 Hz / 60 mm/s / 2 s | PULL_TO_EXTEND |
| `tension_tolerance` / `tension_speed` / `slack_threshold` | 1.5 N / 10 mm/s / 2 N | TETHER_TENSION |
| `settle_time` | 0.4 s | wait after a move before reading cells |
| `move_speed` | 40 mm/s | calibration / restore moves |
| `max_rebalance` | 15 mm | refuse larger "move to the plan" corrections |
| `restore_spread` | 120 mm | TETHER_RESTORE pose pattern |
| `data_dir` | config dir | calibration data files |
| `solver_python` / `solver_timeout` | klippy's python / 600 s | `opentether.cli solve-cal` |
| `safety_enable` / `safety_action` | True / pause | watchdog (`pause` or `shutdown`) |
| `safety_low_factor` / `safety_high_factor` / `safety_time` | 0.5 / 1.2 / 0.1 s | slack below 0.5 t_min, overload above 1.2 t_max |
| `safety_stale_time` | 0.5 s | load-cell data timeout while moving |

The board configs also set the following:

- `[idle_timeout]` without M84, plus macros that turn M84/M18 into a message.
  Disabling the line motors drops tension and loses the position. Use
  `TETHER_RELEASE CONFIRM=1` to release on purpose.
- `[save_variables]` for the pose and the tape values.
- `[virtual_sdcard]`, `[pause_resume]`, `[display_status]`, `[respond]`,
  `[exclude_object]` and `[gcode_arcs]` for Mainsail/Fluidd.

`macros.cfg` defines CNC-aware PAUSE/RESUME/CANCEL_PRINT. Do not also include
`mainsail.cfg` or `fluidd.cfg`.

Pin sources are cited in each config file:

- Manta M8P v2.0: BTT's `V2.0/Firmware/generic-bigtreetech-manta-m8p-V2_0.cfg`.
  Klipper only ships the STM32G0B1 v1.0/v1.1 boards, which have different
  pins.
- EBB42: `sample-bigtreetech-ebb-canbus-v1.2.cfg`.
- Manta M5P: `generic-bigtreetech-manta-m5p.cfg`.
- Pico: RP2040 `gpioN` names.

## Command reference

| command | what it does |
|---|---|
| `TETHER_STATUS [MAP=1]` | Per line: payout, planned tension, measured tension, wrap angle, reference source. Also the pose, calibration record, tape, kinematics counters and watchdog state. `MAP=1` prints the feasibility grid. |
| `TETHER_ZERO [LINE=name\|ALL] [SPEED=] [THRESHOLD=]` | Lines unhooked. Retracts in 2 mm chunks until measured tension > threshold, backs off 3 mm, re-approaches in 0.2 mm chunks. Sets the drum reference at the contact point (corrected by T/k with k = EA/internal_length). Clears XY. |
| `TETHER_DEPLOY LINE=name\|a,b\|ALL LENGTH=mm` | Pays out the length for hooking. |
| `TETHER_DEPLOY LINE=.. PULL_TO_EXTEND=1 [LENGTH=max]` | While a line is pulled above `pull_threshold`, pays out in chunks at ~20 Hz, keeping at most ~0.4 s queued. Ends after 2 s without a pull (or 30 s with none). |
| `TETHER_TENSION [TOLERANCE=]` | Needs drum references. Reels in slack lines, then reels all lines in together until the mean tension is t_ref +- tolerance. Locates the pod by FK with the measured tensions, moves every line to its IK position for the planned distribution, then sets the position and marks XY homed. |
| `TETHER_TAPE BL_BR= BR_TR= TR_TL= TL_BL= BL_TR= [BR_TL=]` | Anchors from the closed form (`opentether.calibration.anchors_from_tape`, local copy if the package is missing). BR_TL is reported as a check. Writes `anchors_xy` and the per-line anchors to the machine file (`.bak` kept), saves the tape, reloads. |
| `TETHER_CALIBRATE [NX=7 NY=4 FRACTION=0.7 SPEED= SOLVE=1]` | Serpentine poses (same grid as `plan_poses`). At each pose: up to 4 small per-line corrections toward the planned tensions, then records q and T. Writes `opentether_caldata_<time>.json` and runs the solver in a subprocess without blocking the reactor. Reloads and reports rms and anchor sigmas. Prints the command if `opentether.cli` is not importable. |
| `TETHER_HOME` | TETHER_TENSION if the drum references are valid, else TETHER_RESTORE. |
| `TETHER_RESTORE [X= Y=] [POSES=5] [SPREAD=120]` | Power-loss recovery, see below. |
| `TETHER_SET_STOCK THICKNESS=mm` | Sets `stock_thickness` and every anchor z (collars at fixed heights above the stock), then reloads. |
| `TETHER_SAFETY [ENABLE=0\|1] [ACTION=pause\|shutdown] [RESET=1]` | Watchdog status and control. |
| `TETHER_RELOAD` | Re-reads the machine file. |
| `TETHER_SAVE_STATE` | Saves the pose (save_variables). |
| `TETHER_RELEASE CONFIRM=1` | Motors off (position lost). |
| `G28` / `G28 Z` | Homes Z. `G28 X`/`G28 Y` raise an error that names TETHER_HOME/TETHER_RESTORE. A bare G28 homes Z only. |

The calibration data file has this format:

```
{"schema": 1, "machine_file": path, "names": [...],
 "poses_guess": [[x, y, psi], ...], "q": [[...]], "T": [[...]],
 "tape": {"bl-br": mm, ...}, "timestamp": ...}
```

The solver command is
`python -m opentether.cli solve-cal <data.json> --machine <machine.json> -o <machine.json>`.
A copy is kept as `<machine.json>.precal` and restored if the solver fails.

**TETHER_RESTORE** runs these steps:

1. Takes up slack (load cells only).
2. Sets provisional drum references from the X/Y guess, or the saved pose,
   or the rectangle centre.
3. Visits 4-9 poses `SPREAD` apart and re-balances the tensions at each one.
4. Solves the line offsets and the poses with Levenberg-Marquardt, anchors and
   scales fixed, weak priors on pose (50 mm) and psi (2 deg).
5. Folds the offset change into the drum references, so the machine-file
   offsets stay the seat references.
6. Locates the pod, rebalances to the plan and sets the position.

It refuses to apply the result if the fit rms is above 1 mm, a pose moved
more than 3x the spread, or |psi| > 0.2 rad.

## Setup workflow

`SETUP_WIZARD` prints the list. `SETUP_WIZARD STEP=n` opens a Mainsail/Fluidd
dialog with a button that runs the step.

1. Set the post collars at the machine-file heights, then run
   `TETHER_TAPE ...`.
2. Unhook all terminals and run `TETHER_ZERO`.
3. Run `TETHER_DEPLOY LINE=ALL PULL_TO_EXTEND=1`, then walk each line to its
   post and hook it.
4. Put the pod near the middle of the sheet and run `TETHER_TENSION`.
5. Run `G28 Z`.
6. Run `TETHER_CALIBRATE`.

Before each job: `TETHER_SET_STOCK THICKNESS=..`, jog to the stock origin,
`SET_WORK_ORIGIN`, `TOUCH_OFF_Z`. The job uses `START_JOB` ... `END_JOB`.
After a restart or power loss, run `TETHER_HOME`.

## Macros

- `M3 [S]`/`M4`: router SSR on, waiting `spinup_time` only when it was off.
  With `variable_spindle: "laser"`, `laser_pwm` is set to S/s_max instead.
  M4 equals M3 because Klipper has no dynamic laser mode.
- `M5`: router or laser off.
- `M6 T`: M5, spin-down wait, raise to safe Z, PAUSE. Then run `TOUCH_OFF_Z`
  and `RESUME`. RESUME re-applies the new Z zero after
  `RESTORE_GCODE_STATE` restores the old G92.
- `M7`/`M8`/`M9`: dust collector relay.
- `G54`-`G59`: accepted with a notice. There is one work offset, set with
  G92 or `SET_WORK_ORIGIN`.
- `TOUCH_OFF_Z [THICKNESS=]`: probes the plate (`[probe]` pin), then
  `G92 Z<thickness>`.
- `PEN_UP`/`PEN_DOWN`, `CROSS_LASER ON=`.
- `START_JOB [DUST=1]` checks that XY and Z are homed and arms the watchdog.
  `END_JOB`/`M30` stop the router and dust, raise and save the pose.
- `M0`/`M1` map to PAUSE.

## Safety behaviour

The watchdog evaluates every load-cell sample (HX711 at 80 SPS). It trips
when a line stays below `0.5 * t_min` (slack, unhooked or cut) or above
`1.2 * t_max` for more than 100 ms while the toolhead is moving. "Moving"
means queued motion ahead of the MCU clock or a non-empty lookahead, checked
at 20 Hz. It also trips when a load cell sends no data for 0.5 s while
moving.

- `safety_action: pause` calls `pause_resume.send_pause_command()` at once
  and then runs `PAUSE` (router off, lift). Moves already queued (up to about
  2 s) still execute.
- `safety_action: shutdown` stops everything immediately. Steppers are
  disabled and the router SSR drops (`shutdown_value: 0`).

The trip is latched; `TETHER_SAFETY RESET=1` (or `ENABLE=1`) clears it.
During TETHER_ZERO/DEPLOY/TENSION/RESTORE the slack check is suspended (lines
are slack on purpose), but the overload check stays armed. HX711 data arrives
in 100 ms batches, so the worst-case reaction is about 0.2-0.3 s.

## Limits

- Klipper has no inch mode: its built-in G20 errors. The host post-processor
  converts to mm.
- There is one work offset (G92). G54-G59 are ignored with a notice.
- The tension distribution is planned, not closed-loop. Load cells are used
  for zeroing, tensioning, calibration and supervision (docs/kinematics.md).
- Near-ties in the clamp step (symmetric lo/hi pairs on the Pro, only at
  infeasible poses) go to the lowest line index. numpy's argmax picks by
  rounding noise there, so outside the feasible workspace the Pro can differ
  from the Python reference. Feasible poses match to 1e-12 mm.
- Reconfiguration (`reload_machine`) must happen with motion idle. The code
  calls `toolhead.wait_moves()` first.
- `TETHER_TENSION` cannot make every line exactly t_ref: a free pod must
  balance (W T = 0). It sets the mean, then moves the lines to the planned
  distribution once the pose is known.
- The Lite's yaw is weakly observable in TETHER_RESTORE (about 1 deg in
  simulation). Position recovers to well under 1 mm in simulation.

## Tests

```
.venv/bin/python -m pytest tests/test_klipper_*.py -q
```

- `test_klipper_kinematics.py`: golden test of the C code. It is compiled
  with cc together with Klipper's `trapq.c` (or the layout-compatible shim in
  `test/shim`) and `test/ot_harness.c`, and loaded with cffi using the
  install.sh declarations. It covers pro/lite, random offsets and scales,
  with and without the yaw map, real trapezoidal moves, the clamp path,
  rank-deficient rows, the cache, invalid geometry and the per-call cost.
- `test_klipper_python.py`: FK round trip, kinematics class with mocked
  Klipper objects, check_move, G28, reload, TETHER_TAPE / SET_STOCK math, the
  offset solver, the watchdog and the load-cell monitor.
- `test_klipper_procedures.py`: TETHER_ZERO, TENSION, RESTORE and CALIBRATE
  (SOLVE=0) against a simulated machine (drum step counters, elastic lines,
  pod in static equilibrium, noisy load cells).
- `test_klipper_batch.py` (optional, skips when the toolchain is missing):
  - Runs real Klipper in batch mode with install.sh applied to
    `third_party/klipper-batch`. MCU data dictionaries (STM32H723, STM32G0B1,
    RP2040) are built with `arm-none-eabi-gcc`.
  - Step counts at 8 stops, from GET_POSITION and from the decoded
    `queue_step` stream, match the Python reference within 0.5 step.
  - TETHER_DEPLOY moves exactly two lines by 20 mm.
  - A move through a post is refused.
  - Both shipped board configs plus macros run a small job.

  macOS notes:
  - Homebrew's arm-none-eabi-gcc has no newlib, so `test/arm_libc_shim`
    declares the few libc symbols. The objects are compiled, never linked.
  - `klippy/chelper` needs Linux headers, so `test/macos_host_shim` provides
    them and the C helper is prebuilt with clang.
  - In batch mode, steps are generated lazily and klippy exits before the
    flush timer catches up. The test G-code flushes at each stop with
    `SET_STEPPER_ENABLE` before `GET_POSITION`.
