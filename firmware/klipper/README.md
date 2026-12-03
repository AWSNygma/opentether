# OpenTether Klipper module

Klipper integration for the OpenTether tether-driven CNC pod: a custom
kinematics (C step generation plus Python), a `[opentether]` module with the
machine procedures, the E-stop input and a load-cell watchdog, board configs
and CNC macros. The math is the contract in `docs/kinematics.md`. The golden
tests check the C code against `src/opentether` (`statics.commanded_unstretched`)
to 1e-6 mm, with rigid and compliant posts.

Router: Makita RT0701C (on/off through an SSR, its lock-on switch stays on,
speed on its dial). Wiring, mains safety and commissioning: `docs/wiring.md`.

```
firmware/klipper/
  klippy/chelper/kin_opentether.c   stepper kinematics, one per line (C)
  klippy/kinematics/opentether.py   [printer] kinematics: opentether
  klippy/extras/opentether.py       [opentether]: TETHER_* commands, E-stop, watchdog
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
offsets c_i and scales s_i, the post of each line and the post stiffness, the
drum model and the yaw map. A call to `calc_position(move, t)` does the
following:

1. Gets x, y from the move and psi from the yaw map (bilinear, clamped).
2. Computes the state of every line at the nominal anchors: tangent point,
   wrap angle, free span, path length, unit vector and lever arm.
3. Solves the tension distribution with the improved closed form (Pott): moment
   rows are scaled by 1e-2, then `T = t_ref + pinv(W)(w - W t_ref)`, clamping
   the worst violator and repeating. The pseudo-inverse uses normal equations
   on the smaller side with a Cholesky solve. A Jacobi eigen pseudo-inverse is
   the fallback for rank-deficient cases.
4. **Post compliance** (machine JSON `anchor_stiffness`, N/mm per post,
   `null` = rigid), exactly as `statics.commanded_unstretched`: up to 4
   passes of "move every post by (sum over its lines of -T u_xy) / k, then
   recompute the line states and the distribution". Lines on one corner post
   (Pro: lo and hi) deflect together. A pass whose anchors equal the previous
   ones to 1e-12 mm would recompute identical states, so the loop stops there.
   The posts lean along the lines, which keeps the line directions, so this
   happens after pass 2. The result matches the 4-pass reference to 1e-9 mm
   (tested).
5. Computes `L0 = (L_int + l)/(1 + T/EA)`, then `q = (L0 - c)/s`, then
   `theta = drum_angle(q)` (Newton on the helix and fleet-angle drum model;
   with `fleet_distance = 0`, the self-traversing drum, it is linear).
   The returned stepper position is `theta * drum_radius`.

The results for all lines are cached in the shared struct. The cache key is
the move pointer, the time and the evaluated (x, y), plus a configuration
generation counter. The coordinate is part of the key because
`itersolve_calc_position_from_coord` and the input shaper reuse a
stack-allocated `struct move` at the same address with different contents.
The hot path does not allocate memory.

`opentether_eval_ex` evaluates a pose without touching the shared state,
optionally with given tensions (stretch and post deflection from measured
tensions, used by forward kinematics and TETHER_RESTORE) or another `t_ref`
(the two-level calibration). `opentether_set_offset` changes one offset
atomically and may be called while steps are being generated (TETHER_TRIM,
continuous trim).

**Threading.** Klipper generates each stepper's steps in its own background
thread (`steppersync.c`), so the shared cache is protected by a mutex that is
only ever *try*-locked. A thread that finds it busy computes the result
privately. In practice the 8 threads evaluate different times, so the cache
mostly helps `set_position` and other main-thread queries. Measured cost on
an Apple M-series host (best of 7 runs of 20000 calls, `test_cost_per_call`
prints it):

| | Pro (8 lines, 5 rows) | Lite (4 lines, 3 rows) |
|---|---|---|
| full solve, rigid posts | 0.37 us | 0.19 us |
| full solve, posts 500 N/mm (shipped) | 0.76 us | 0.38 us |
| full solve, 4 full compliance passes (no early stop) | 1.69 us | 0.83 us |

Expect roughly 5-10x these numbers on a Raspberry Pi 4 or a BTT CB1 (not
measured). Worst case: all 8 lines moving at 50 mm/s is about 7400
microsteps/s per line (0.0068 mm each), and itersolve makes 2-3
`calc_position` calls per step. That is about 150,000 calls/s, or 0.11 s of
CPU per second on the M-series host and roughly 0.6-1.1 s/s on a Pi 4 or
CB1, spread over the 8 step-generation threads on 4 cores. Typical cutting
moves are much slower. Check the host load (Klipper's `sysload` and
`Stats` lines in klippy.log) on the real host before raising
`max_velocity`.

**Invalid geometry.** If the distance from a pulley centre to its anchor is at
most r (times 1.0001, as in the Python reference), the stepper returns its
last valid position (or its commanded position if it never had one) and
increments `geometry_errors`. `wrap_warnings` and `infeasible` count
evaluations outside the wrap window or the tension box. The counters and the
(x, y) of the last invalid and the last infeasible evaluation appear in
`TETHER_STATUS`; the counters also in `printer.toolhead.kinematics_errors`.

**Kinematics class (`OpenTetherKinematics`).**

- Reads `machine_file` (schema 1, JSON only: the firmware never reads TOML).
  Anchors come from `anchors_xy` + `stock_thickness` +
  `anchor_height_above_stock`, as in `Machine.anchor_point`. A mismatch with
  the per-line `anchor` entries is logged. `anchor_stiffness` sets the post
  compliance.
- Builds one `[stepper_<line>]` per line in machine-file order and a cartesian
  `[stepper_z]` with an endstop.
- Checks that `rotation_distance = 2*pi*drum_radius`. The 6:1 belongs in
  `gear_ratio`.
- `calc_position` runs forward kinematics: inverse drum model, scale and
  offset give L0, then Gauss-Newton on path lengths. Stretch and post
  deflection use the planned tensions at the previous estimate, iterated as a
  fixed point (2-3 passes, at most 6), or the given measured tensions.
  FK(IK(p)) = p to 1e-6 mm with compliant posts.
- `check_move` rejects XY moves while the pod is not located. It samples each
  segment every half grid cell against a feasibility grid: 20 mm nodes over
  the anchor rectangle, valid wrap and a tension distribution inside
  [t_min + margin, t_max - margin]. A point is accepted only if all four
  surrounding nodes are feasible. Z works like cartesian Z.
- `reload_machine()` re-reads the JSON and pushes it into the C state, then
  re-derives the pose from the unchanged stepper positions. TETHER_TAPE,
  TETHER_SET_STOCK, TETHER_CALIBRATE and TETHER_RELOAD use it.
- `offset_trim`: per-line offset corrections from TETHER_TRIM, added to the
  file offsets, kept across reloads, cleared by TETHER_ZERO, TETHER_RESTORE,
  a calibration and a motor-off.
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
so the drum references stay valid. It does not need `[force_move]`.

## Install

```
cd ~ && git clone <opentether repo> opentether
~/opentether/firmware/klipper/install.sh ~/klipper ~/klippy-env
cp ~/opentether/config/machines/pro.machine.json ~/printer_data/config/opentether_machine.json
cp ~/opentether/firmware/klipper/config/{opentether-pro.cfg,macros.cfg} ~/printer_data/config/
# printer.cfg:  [include opentether-pro.cfg]   (fill in the serial / canbus_uuid)
sudo systemctl restart klipper
```

Requirements: a Klipper with the `motion_queuing` API (tested with commit
`e6c3e65fd583`, 2026-11-27; `install.sh` refuses older checkouts) and
Python >= 3.9 in the klippy env (the BTT CB1 image has 3.9). The firmware
code itself was run on 3.9.6.

`install.sh` is idempotent: re-run it after every Klipper update. It does the
following:

- Symlinks the three files into the checkout.
- Adds `kin_opentether.c` to `SOURCE_FILES`, and the cffi declarations (taken
  from the `CFFI_DEFS` block in the C file) to `defs_all`, inside
  `# OpenTether` markers in `klippy/chelper/__init__.py`.
- Adds the links to `.git/info/exclude`.
- Runs `pip install -e <repo> --no-deps --ignore-requires-python` (pyproject
  asks for a newer Python for the TOML toolchain; the JSON path the firmware
  uses runs on 3.9), installs numpy, tries scipy (optional: without it
  `solve-cal` keeps the old yaw map), and checks that
  `python -m opentether.cli solve-cal --help` starts and offers `--fit-ea`.

The patched `__init__.py` makes the Klipper repo "dirty" for Moonraker's
update manager: update Klipper, then re-run `install.sh`.

## Configuration

`[printer]` takes the following options:

- `kinematics: opentether`, `machine_file:` (relative to the config dir).
- Optional: `use_yaw_map: True`, `feasibility_grid_step: 20`,
  `feasibility_margin: 0` (N), `max_z_velocity`, `max_z_accel`
  (<= max_accel).
- Shipped motion limits (docs/simulation.md section 3): `max_velocity: 50`,
  `max_accel: 100`, `square_corner_velocity: 0.5`. An `[input_shaper]` block
  is included commented out (`2hump_ei` at 5.5 Hz Lite / 7 Hz Pro); it is not
  needed at 100 mm/s^2. The post-processor's feed-forward timing must use the
  same accel and corner model.

Line steppers use `[stepper_bl_lo]` ... `[stepper_tl_lo]` (Lite) and also
`[stepper_bl_hi]` ... `[stepper_tl_hi]` (Pro):

- `rotation_distance: 130.376095` (2*pi*20.75), `gear_ratio: 6:1`,
  `microsteps: 16`.
- TMC2209 `run_current: 1.5` (17HS19-2004S1, rated 2.0 A), `stealthchop_threshold:
  0` (spreadCycle), `interpolate: True`. 1.5 A holds about 0.44 N*m, about
  115 N at the line with 90 % gear efficiency. t_max is 80 N (70 %), the
  overload trip 95 N.
- Thermal: the lines are always energised, so all drivers run at 1.5 A
  continuously. Fit heatsinks; `[controller_fan drivers]` keeps a fan on
  while the motors are enabled. A driver over-temperature makes Klipper shut
  down, which drops every line. Use metal motor mounts (about 6 W per motor).
- **Positive stepper motion must pay out line.** Check each line with
  `TETHER_DEPLOY LINE=<name> LENGTH=20` before hooking up.

`[stepper_z]` is the bit-tip height above the foot plane (the stock top). It
homes up to a top switch. The carriage stroke is 50 mm: `position_endstop` =
measured bit-tip height at the switch (shipped: 30), `position_max` = the same,
`position_min = position_endstop - 49` (shipped: -19).

Router, laser and lasers:

- `[pwm_tool router]` (values 0/1) with `maximum_mcu_duration: 2.0` on a
  heater MOSFET output driving the SSR's DC input. If the host stops
  refreshing the value (klippy crash, CB1 hang) the MCU shuts down and the
  SSR drops. Klipper allows at most 3 s here.
- `[pwm_tool laser_pwm]` (commented): on a 3.3 V GPIO with hardware PWM (Pro:
  EBB42 PB9, Lite: M5P PB6 on EXP1) through a 5 V buffer, never on a 24 V
  MOSFET output.
- `[output_pin cross_laser]`: 5 V module switched low-side by a fan MOSFET
  (module + to 5 V, module - to the fan "-" pin only).

`[opentether]` options and defaults:

| option | default | meaning |
|---|---|---|
| `estop_pin` | none | E-stop second NC contact (e.g. `^PF4`): pressed or broken wire -> emergency stop |
| `load_cell_prefix` | `load_cell` | objects `load_cell <line>` |
| `tension_scale` | 1.0 | N of line tension per N on the cell |
| `zero_threshold` | 4.0 N | terminal seated |
| `zero_speed` / `zero_max_travel` | 8 mm/s / 3500 mm | TETHER_ZERO |
| `zero_current` | 0.4 A | motor current while zeroing (slip at about 31 N); 0 = unchanged |
| `zero_fine_step` / `zero_backoff` | 0.02 mm / 0.3 mm | fine approach of the seat |
| `seat_stiffness` / `seat_check` | EA / internal_length / True | stiffness signature check of the seat |
| `deploy_speed` | 40 mm/s | TETHER_DEPLOY LENGTH= |
| `pull_threshold` / `pull_rate` / `pull_speed` / `pull_release_time` | 6 N / 20 Hz / 60 mm/s / 2 s | PULL_TO_EXTEND |
| `tension_tolerance` / `tension_speed` / `slack_threshold` | 1.5 N / 10 mm/s / 2 N | TETHER_TENSION |
| `slack_step` / `slack_max_travel` | 1 mm / 500 mm | slack take-up chunk (overshoot <= k_line * step) |
| `settle_time` | 0.4 s | wait after a move before reading cells |
| `move_speed` / `travel_segment` | 40 mm/s / 50 mm | procedure travel, split so a trip can stop it |
| `max_rebalance` | 15 mm | refuse larger "move to the plan" corrections |
| `restore_spread` / `restore_safe_z` | 120 mm / Z max - 1 | TETHER_RESTORE pose pattern and lift height |
| `release_tension` | 3 N | TETHER_RELEASE pays out until every line is below this |
| `cal_t_refs` | 15, 45 | N, TETHER_CALIBRATE pretension levels |
| `data_dir` | config dir | calibration data, job checkpoint |
| `solver_python` / `solver_timeout` | klippy's python / 600 s | `opentether.cli solve-cal` (run with `nice -n 10`) |
| `trim_time` / `trim_passes` / `trim_max_step` / `trim_tolerance` | 0.5 s / 2 / 0.3 mm / 1 N | TETHER_TRIM |
| `trim_sigma_tension` / `trim_sigma_offset` / `trim_max_total` | 1 N / 0.2 mm / 2 mm | trim damping prior, recalibration warning |
| `continuous_trim` | False | EXPERIMENTAL trim while cutting (below) |
| `continuous_trim_deadband` / `_limit` / `_interval` / `_filter` | 3 N / 0.5 mm / 0.1 s / 2 s | its settings |
| `safety_enable` / `safety_action` | True / auto | watchdog; `auto`, `pause` or `shutdown` (below) |
| `safety_low_factor` / `safety_overload_force` / `safety_time` | 0.5 / 95 N / 0.1 s | slack below 0.5 t_min (3 N), overload above 95 N |
| `safety_stale_time` | 0.5 s | no load-cell data (always armed) |
| `safety_max_rate` / `safety_stuck_samples` | 2000 N/s / 40 | glitch rate limit, stuck raw counts |
| `safety_sum_tolerance` / `safety_sum_min` / `safety_plausible_time` | 0.35 / 25 N / 0.5 s | sum of measured vs planned tensions while moving |
| `safety_line_tolerance` | 0 (off) | optional per-line measured vs planned limit (N) |
| `router_pins` / `router_off_margin` | `router, laser_pwm` / 0.05 s | outputs switched off on a trip |
| `checkpoint_interval` / `job_file` | 2 s / `opentether_job.json` | job checkpoints for TETHER_RESUME_JOB |
| `resume_plunge_feed` / `resume_travel_feed` | 300 / 1500 mm/min | TETHER_RESUME_JOB moves |

The board configs also set the following:

- `[idle_timeout]` without M84, plus macros that turn M84/M18 into a message.
- `[force_move] enable_force_move: False` (enable only while commissioning).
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
- Hardware PWM pins: Klipper `src/stm32/hard_pwm.c` (PB9 and PB6 are TIM4 on
  the STM32G0B1).

## Command reference

| command | what it does |
|---|---|
| `TETHER_STATUS [MAP=1]` | Per line: payout, planned and measured tension, wrap angle, post deflection, trim, reference source. Also the pose, post stiffness, calibration record, tape, kinematics counters, watchdog state and sensor events, E-stop state, job checkpoint. `MAP=1` prints the feasibility grid. |
| `TETHER_ZERO [LINE=name\|ALL] [SPEED=] [THRESHOLD=]` | Lines unhooked. Force limited, see below. Sets the drum reference at the contact point and clears XY and the trims. |
| `TETHER_DEPLOY LINE=name\|a,b\|ALL LENGTH=mm` | Pays out the length for hooking. |
| `TETHER_DEPLOY LINE=.. PULL_TO_EXTEND=1 [LENGTH=max]` | While a line is pulled above `pull_threshold`, pays out in chunks at ~20 Hz, keeping at most ~0.4 s queued. Ends after 2 s without a pull (or 30 s with none). |
| `TETHER_TENSION [TOLERANCE=]` | Needs drum references. Reels slack lines in by 1 mm steps, then all lines together until the mean tension is t_ref +- tolerance. Locates the pod by FK with the measured tensions, moves every line to its IK position for the planned distribution, then sets the position and marks XY homed. |
| `TETHER_TRIM [PASSES=2] [MAX_STEP=0.3] [AVG=0.5] [DRY_RUN=1]` | At rest: tension trim, see below. `START_JOB` runs it (`TRIM=0` skips). |
| `TETHER_TAPE BL_BR= BR_TR= TR_TL= TL_BL= BL_TR= [BR_TL=]` | Anchors from the closed form (`opentether.calibration.anchors_from_tape`, local copy if the package is missing). BR_TL is reported as a check. Writes `anchors_xy` and the per-line anchors to the machine file (`.bak` kept), saves the tape, reloads. |
| `TETHER_CALIBRATE [NX=7 NY=4 FRACTION=0.7 SPEED= LEVELS=15,45 SOLVE=1]` | Serpentine poses (same grid as `plan_poses`), each recorded at every pretension level, see below. |
| `TETHER_HOME` | TETHER_TENSION if the drum references are valid, else TETHER_RESTORE. |
| `TETHER_RESTORE [X= Y=] [POSES=5] [SPREAD=120] [HOME_Z=1]` | Power-loss recovery, see below. |
| `TETHER_RESUME_JOB [FILE=] [LINE=\|POSITION=] [KEEP_OFFSET=1] [CONFIRM=1]` | Re-enters a virtual_sdcard job at the last checkpoint or a given line, see below. Without CONFIRM=1 it only prints the plan. |
| `TETHER_SET_STOCK THICKNESS=mm` | Sets `stock_thickness` and every anchor z (collars at fixed heights above the stock), then reloads. |
| `TETHER_SAFETY [ENABLE=0\|1] [ACTION=auto\|pause\|shutdown] [RESET=1]` | Watchdog status and control. Only RESET=1 clears a trip. |
| `TETHER_RELOAD` | Re-reads the machine file. |
| `TETHER_SAVE_STATE` | Saves the pose (save_variables). |
| `TETHER_RELEASE CONFIRM=1 [FORCE=1]` | Pays out every line in 2 mm steps until all read below `release_tension`, then disables the motors (position lost). Without load cells it needs FORCE=1. |
| `G28` / `G28 Z` | Homes Z. `G28 X`/`G28 Y` raise an error that names TETHER_HOME/TETHER_RESTORE. A bare G28 homes Z only. |

**TETHER_ZERO** (S-5, F-2). The seat is stiff (k = EA / internal_length =
450 N/mm), so a chunk that overshoots it demands hundreds of newtons. The
procedure:

1. Lowers the motor current of the zeroed lines to `zero_current` with
   `SET_TMC_CURRENT` (0.4 A: the motor slips at about 31 N instead of 115 N),
   restored afterwards, also on errors.
2. Approaches in 2 mm chunks, backs off 1 mm, 0.2 mm chunks, backs off
   0.3 mm, then 0.02 mm steps with a load-cell read between steps until the
   tension exceeds `zero_threshold` (overshoot at most 0.02 x 450 = 9 N).
3. Takes one more 0.02 mm step and requires the tension rise to match the
   seat stiffness (> 40 % of 450 N/mm). A terminal still caught on a post or
   snagged is about 15x softer: the command fails and asks to unhook.
4. Sets the reference at the contact point (current position + T/k), warns if
   it moved more than 20 mm from the previous reference, and unloads the seat.

In the procedure test (seat 450 N/mm, motor slip force from the current) the
seat sees at most 31 N and the references are within 0.01 mm. At full
current (no TMC driver found) the seat takes up to the 115 N slip force and
the overload check aborts the zero. Klipper's `load_cell_probe` endstop is
not usable here: it creates its own load cell and probe object (one per
printer, Z only), while the 8 line cells are plain `[load_cell]`s on the Pico
and the steppers are on another MCU.

**TETHER_CALIBRATE.** At every pose the lines move to the IK positions of the
distribution planned around each level in `LEVELS` (default 15 and 45 N,
inside [t_min, t_max]); the pod stays where it is. A few per-line corrections
toward the planned tensions follow, then q and T are recorded. Each level is
a separate sample (`poses_guess` repeated), so EA and the post compliance
become observable. After the pose the lines return to the nominal
distribution. Then the data file is written and the solver runs in a
subprocess at `nice 10` without blocking the reactor (also the import /
`--help` probe). With two or more levels and a solve-cal that offers them,
`--fit-ea --fit-post` are passed; otherwise the command runs without them and
says so. The machine file is reloaded (trims reset) and the fitted EA and
post stiffness are reported. If solve-cal does not start, the command to run
on a PC is printed.

```
{"schema": 1, "machine_file": path, "names": [...],
 "poses_guess": [[x, y, psi], ...], "q": [[...]], "T": [[...]],
 "t_ref": [15, 45, 15, 45, ...], "t_ref_levels": [15, 45],
 "tape": {"bl-br": mm, ...}, "timestamp": ...}
```

The solver command is
`python -m opentether.cli solve-cal <data.json> --machine <machine.json> -o <machine.json> [--fit-ea --fit-post]`.
A copy is kept as `<machine.json>.precal` and restored if the solver fails.
In the end-to-end test (machine with EA 20 % below the model and 300 N/mm
posts) solve-cal recovers EA to 0.6 % and the post stiffness to 6 %.

**TETHER_TRIM.** At rest it averages the load cells over 0.5 s and compares
them with the planned distribution at the current pose. It assumes the pod
is held by friction, so line i responds with k_i = 1 / (L0_i / EA + 1/k_post),
and solves a damped least-squares problem for the length corrections:
`d_i = k_i e_i / (k_i^2 + (sigma_T / sigma_c)^2)`, with e the tension error,
sigma_T = 1 N (load-cell noise and bias) and sigma_c = 0.2 mm (expected
offset drift). Corrections are limited to 0.3 mm per line per call. It then
sets c_i -= d_i in the shared C state (no restart), moves the lines to the
new IK positions at the same pose, and repeats (2 passes). Run it before
every job: in docs/simulation.md a rest trim cut the runs with a slack line
at rest from 143 to 24 (Pro). A total trim above 2 mm on a line prints a
recalibration warning. In the procedure test a 0.2-0.3 mm length error
(5-6 N) is trimmed to 0.2-0.5 N.

**Continuous trim (experimental, `continuous_trim: True`, default off).**
While cutting, every 0.1 s the error between measured and planned tension at
the live pose is low-pass filtered (2 s). When it stays above 3 N the line
offset moves by one microstep toward the plan, at most one microstep per line
per 100 ms and 0.5 mm in total. The offset change is applied atomically
while steps are generated, which makes that line's stepper take one extra
step. Cutting and friction forces also cause tension errors, so this can
trim the wrong thing. It has not run on hardware.

**TETHER_RESTORE** (S-4) runs these steps:

1. Refuses to start while the router or laser is on. Refuses to move until Z
   is homed (after a power loss the bit is usually in the cut and Z homing
   lifts it straight up), unless `HOME_Z=1`, which runs `G28 Z` first. Then
   raises Z to `restore_safe_z` (default Z max - 1 mm) before any line
   moves.
2. Takes up slack (load cells only) and sets provisional drum references from
   the X/Y guess, or the saved pose, or the job checkpoint, or the rectangle
   centre.
3. Visits 4-9 poses `SPREAD` apart. It travels in 25 mm segments and
   re-tensions whenever a line leaves [t_min, 0.85 t_max] (the provisional
   model drifts with distance).
4. Solves the line offsets and the poses with Levenberg-Marquardt, anchors and
   scales fixed, weak priors on pose (50 mm) and psi (2 deg). Post deflection
   uses the measured tensions.
5. Folds the offset change into the drum references, so the machine-file
   offsets stay the seat references.
6. Locates the pod, rebalances to the plan and sets the position.

It refuses to apply the result if the fit rms is above 1 mm, a pose moved
more than 3x the spread, or |psi| > 0.2 rad. Expected accuracy: about 1 mm in
XY (simulation and test tolerance), so a resumed cut shows a step of up to
about 1 mm.

**Job checkpoints and TETHER_RESUME_JOB.** While a virtual_sdcard print runs,
every 2 s the current file position is tagged with a toolhead lookahead
callback. Once the machine has executed everything queued before it, that
position becomes the checkpoint and is written to `opentether_job.json` with
the work offset (machine minus G-code position) and the pose. It is rewritten
on a trip and on shutdown. The resume point is never later than the last
executed move; at most the line in progress is cut again.

After a power loss or E-stop: `FIRMWARE_RESTART`, `G28 Z`, `TETHER_RESTORE`,
check the bit, then `TETHER_RESUME_JOB` (prints the plan), then
`TETHER_RESUME_JOB CONFIRM=1`. The command scans the file up to the resume
line for the modal state (G90/G91, G20 refused, last X/Y/Z, F, M3/M5 and S,
M7/M8/M9, G92 in the file). It restores the work offset from the checkpoint
(`KEEP_OFFSET=1` keeps the current G92, as do explicit `FILE=` / `LINE=`).
It raises Z, travels to the last XY, starts dust and router (M3 waits for the
spin-up), plunges to the last Z at 300 mm/min, and starts the file there
with `M23` / `M26 S<byte>` / `M24`. If the tool changed after the checkpoint,
re-touch Z first. Prefer resuming at the start of a pass: `LINE=` picks any
line.

## Setup workflow

`SETUP_WIZARD` prints the list. `SETUP_WIZARD STEP=n` opens a Mainsail/Fluidd
dialog with a button that runs the step. Commission the wiring first
(docs/wiring.md checklist).

1. Set the post collars at the machine-file heights, then run
   `TETHER_TAPE ...`.
2. Unhook all terminals and run `TETHER_ZERO`.
3. Run `TETHER_DEPLOY LINE=ALL PULL_TO_EXTEND=1`, then walk each line to its
   post and hook it.
4. Put the pod near the middle of the sheet and run `TETHER_TENSION`.
5. Run `G28 Z`.
6. Run `TETHER_CALIBRATE` (both pretension levels, fits EA and posts).

Before each job: `TETHER_SET_STOCK THICKNESS=..`, jog to the stock origin,
`SET_WORK_ORIGIN`, `TOUCH_OFF_Z`. The job uses `START_JOB` ... `END_JOB`;
`START_JOB` refuses to start with a tripped watchdog or a pressed E-stop and
runs `TETHER_TRIM`. After a restart or power loss, run `G28 Z` and
`TETHER_HOME`.

## Macros

- `M3 [S]`/`M4`: router SSR on, waiting `spinup_time` only when it was off.
  The RT0701C speed is set on its dial; S is ignored in router mode. With
  `variable_spindle: "laser"`, `laser_pwm` is set to S/s_max instead. M4
  equals M3 because Klipper has no dynamic laser mode.
- `M5`: router or laser off.
- `M6 T`: M5, spin-down wait (the RT0701C has no brake), raise to safe Z,
  PAUSE. Then run `TOUCH_OFF_Z` and `RESUME`. RESUME re-applies the new Z zero
  after `RESTORE_GCODE_STATE` restores the old G92.
- `M7`/`M8`/`M9`: dust collector relay.
- `G54`-`G59`: accepted with a notice. There is one work offset, set with
  G92 or `SET_WORK_ORIGIN`.
- `TOUCH_OFF_Z [THICKNESS=]`: probes the plate (`[probe]` pin), then
  `G92 Z<thickness>`. The RT0701C is double insulated: clip the plate ground
  to the bit.
- `PEN_UP`/`PEN_DOWN`, `CROSS_LASER ON=`.
- `START_JOB [DUST=1] [TRIM=0]`, `END_JOB`/`M30`.
- `M0`/`M1` map to PAUSE.

## Safety behaviour

**E-stop** (S-1). The mushroom has two NC contacts. Contact 1 is in the coil
circuit of the no-volt-release contactor ahead of the router SSR: pressing
it, or a mains loss, drops the router at once, and the router only restarts
after a deliberate START press (docs/wiring.md). Contact 2 goes to an MCU
input (`estop_pin`, NC to GND with pull-up, so a broken wire also trips).
`[opentether]` registers the pin with Klipper's `buttons` module and calls
`invoke_shutdown` directly. That is quicker than a `[gcode_button]` with
`M112`: a gcode_button runs its script through the G-code mutex, which a
running TETHER_ procedure holds. Klipper has no host-independent MCU input
that shuts the MCU down, so contact 2 depends on the host; the contactor
does not. Latency (not measured): MCU button scan 2 ms plus debounce, USB or
CAN to the host, then `emergency_stop` to every MCU, roughly 10-30 ms.

**What an MCU shutdown (M112, E-stop, watchdog shutdown, host loss through
`maximum_mcu_duration`) does.** All outputs go to their shutdown values
(router SSR off, laser off) and every stepper driver is disabled. The lines
are then held only by the motors' detent torque through the 6:1 gears,
roughly 5-10 N at the line (not measured). Lines above that backdrive: each
pays out (T - T_detent) / k, about 1 mm at 30 N on a 1.5 m line. The pod
stays roughly where it is, because the pulls are balanced and the skids hold
it, but the drum references are gone. Recover with `FIRMWARE_RESTART`,
`G28 Z`, `TETHER_RESTORE`. The router has no brake and coasts for several
seconds.

**Motors are never disabled while the lines may be tensioned**, except by an
MCU shutdown: `[idle_timeout]` has no M84; M84/M18 only print a message;
`SET_STEPPER_ENABLE ENABLE=0` on a line stepper, `RESTART`,
`FIRMWARE_RESTART` and `SAVE_CONFIG` are refused while the pod is located
or a drum reference exists (CONFIRM=1 overrides; after a shutdown they pass);
`TETHER_RELEASE CONFIRM=1` slackens all lines before it disables the motors.

**Watchdog** (S-3). Checks per load-cell sample (HX711 at 80 SPS):

- Slack: below 0.5 t_min (3 N) for 100 ms while moving (suspended during
  ZERO, DEPLOY, TENSION, RESTORE, RELEASE, where lines are slack on purpose).
- Overload: above 95 N for 100 ms, always armed.
- Sensor integrity, always armed: raw counts identical for 40 samples
  (stuck), a saturated HX711, sample-to-sample jumps above 2000 N/s (4 within
  1 s trip), data gaps over 4 sample periods or overflow increments (3 within
  2 s trip), and any increase of the reported HX711 error counter. In the
  bundled Klipper the hx71x driver restarts the sensor on an error and reports
  the counter as 0 afterwards, so in practice errors show up as gaps.

Checks in the 20 Hz supervisor:

- Stale data: no sample for 0.5 s, always armed (also idle and during
  procedures).
- Plausibility while moving (not during procedures): |sum of measured minus
  sum of planned tensions at the live pose (toolhead trapq)| above
  max(25 N, 35 % of the planned sum) for 0.5 s. A per-line limit is
  available (`safety_line_tolerance`, off by default).

Actions, `safety_action: auto` (default):

- Router or laser on: the output is switched off at estimated print time +
  50 ms, outside the motion queue (a value already queued for a later time
  cannot be overtaken), then `invoke_shutdown` (M112).
- A TETHER_ procedure running: the procedure stops at its next step with an
  error (every line move, settle and travel segment checks). Travel moves are
  split into 50 mm segments, so the remaining motion is at most one segment.
- A virtual_sdcard job with the router off: PAUSE (queued moves, up to about
  1-2 s, still run; the checkpoint is written).
- Otherwise the trip is reported and latched.

`pause` always pauses (after switching the router off), `shutdown` always
shuts down. A trip is latched: procedures and `START_JOB` refuse to run until
`TETHER_SAFETY RESET=1`.

Reaction to a line break, from docs/simulation.md: the slack condition is met
112.5 ms after the break, and the host sees it with the next load-cell batch,
about 200 ms after the break. With the router on, the shutdown then stops
motion and router within a few more ms. The Lite has drifted about 2 mm by
then; the Pro stays within 0.7 mm.

## Limits

- Klipper has no inch mode: its built-in G20 errors. The host post-processor
  converts to mm.
- There is one work offset (G92). G54-G59 are ignored with a notice.
- The tension distribution is planned, not closed-loop. Load cells are used
  for zeroing, tensioning, calibration, trim and supervision
  (docs/kinematics.md). The firmware always plans for zero external wrench:
  `opentether_set_wrench` exists but nothing calls it, so the wrench
  feed-forward results in the top-level README and design.md are not what
  this firmware does (review C-1). The post-processor's XY feed-forward is
  what runs.
- Near-ties in the clamp step (symmetric lo/hi pairs on the Pro, only at
  infeasible poses) go to the lowest line index. numpy's argmax picks by
  rounding noise there, so outside the feasible workspace the Pro can differ
  from the Python reference. Feasible poses match to 1e-9 mm in L0.
- The stepper rotor lag T/k_s is not compensated (0.044 mm p95 in
  simulation).
- Reconfiguration (`reload_machine`, TETHER_TRIM) happens with motion idle.
  The code calls `toolhead.wait_moves()` first. Only the continuous trim
  changes offsets while moving.
- `TETHER_TENSION` cannot make every line exactly t_ref: a free pod must
  balance (W T = 0). It sets the mean, then moves the lines to the planned
  distribution once the pose is known.
- The Lite's yaw is weakly observable in TETHER_RESTORE (about 1 deg in
  simulation). Position recovers to about 1 mm in simulation.
- Every restart (FIRMWARE_RESTART, SAVE_CONFIG after LOAD_CELL_CALIBRATE, an
  MCU error) disables the motors: TETHER_RESTORE afterwards.

## Tests

```
.venv/bin/python -m pytest tests/test_klipper_*.py -q
```

- `test_klipper_kinematics.py`: golden test of the C code. It is compiled
  with cc together with Klipper's `trapq.c` (or the layout-compatible shim in
  `test/shim`) and `test/ot_harness.c`, and loaded with cffi using the
  install.sh declarations. It covers pro/lite with rigid, 500 N/mm and
  50 N/mm posts against `statics.commanded_unstretched`, random offsets and
  scales, with and without the yaw map, real trapezoidal moves, the clamp
  path, rank-deficient rows, given tensions and other t_ref
  (`opentether_eval_ex`), the post and offset setters, the cache, invalid
  geometry and the per-call cost.
- `test_klipper_python.py`: FK round trip with compliant posts, kinematics
  class with mocked Klipper objects, check_move, G28, reload, TETHER_TAPE /
  SET_STOCK math, the offset solver, the watchdog limits and sensor checks,
  the supervisor (stale always armed, plausibility), trip actions (router off
  outside the queue + shutdown, pause, procedure abort), E-stop, motor-off
  guards, trim math, the G-code scanner, TETHER_RESUME_JOB, checkpoints and
  the solver probe and flag fallback.
- `test_klipper_procedures.py`: TETHER_ZERO (seat 450 N/mm, finite motor force
  from the TMC current, snag detection), TENSION, RESTORE (Z first), the
  two-level CALIBRATE data, TRIM, RELEASE, a watchdog abort, and an
  end-to-end calibration through the installed solve-cal against a
  simulated machine (stepper slip, elastic lines, compliant posts, pod in
  static equilibrium, noisy load cells with raw counts).
- `test_klipper_batch.py` (optional, skips when the toolchain is missing):
  - Runs real Klipper in batch mode with install.sh applied to
    `third_party/klipper-batch`. MCU data dictionaries (STM32H723, STM32G0B1,
    RP2040) are built with `arm-none-eabi-gcc`.
  - Step counts at 8 stops, from GET_POSITION and from the decoded
    `queue_step` stream, match the Python reference (with post compliance)
    within 0.5 step.
  - TETHER_DEPLOY moves exactly two lines by 20 mm.
  - A move through a post is refused.
  - Both shipped board configs plus macros (pwm_tool router, E-stop button
    pin, controller fan, the command guards) run a small job.

  macOS notes:
  - Homebrew's arm-none-eabi-gcc has no newlib, so `test/arm_libc_shim`
    declares the few libc symbols. The objects are compiled, never linked.
  - `klippy/chelper` needs Linux headers, so `test/macos_host_shim` provides
    them and the C helper is prebuilt with clang.
  - In batch mode, steps are generated lazily and klippy exits before the
    flush timer catches up. The test G-code flushes at each stop with
    `SET_STEPPER_ENABLE` before `GET_POSITION`.
  - Batch mode does not run the reactor in real time, so the watchdog
    timers (stale, plausibility) and the E-stop are only covered by the mocked
    tests.
