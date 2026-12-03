# OpenTether v0.1: independent design review

Reviewer scope: README, docs/, config/machines/, src/opentether/, firmware/klipper/
(C kinematics, Python kinematics, extras, configs, macros), cad/ notes and build
artefacts, bom/, examples/, tests/. Nothing was built; every number below is a
calculation or a simulation with the repo's own models (scripts listed in the
appendix). Router baseline: **Makita RT0701C** (65 mm clamp), as the CAD already
assumes.

Test suite at review time: `132 passed, 1 skipped in 632 s` (README says ~2 min;
the machine was loaded by a parallel job).

## Summary

The math core is sound. The line model, its Jacobian (finite-difference check:
max relative error 1.9e-6 over 200 random poses), the drum/fleet payout model,
the C/Python agreement and the calibration gauge are all correct. The Pott
closed form loses almost nothing against an LP (0.08 % / 0.32 % of feasible
poses, Lite / Pro). The software is careful and well tested in simulation.

The problems sit at the boundary to hardware, and several will show up on
first power-up:

1. **Safety chain.** The E-stop's "second contact to Klipper" is not wired to
   anything in either config. Releasing the E-stop restarts the router if the
   SSR was on, and motion never stops. The router and laser outputs have no
   host-loss timeout. The watchdog's PAUSE cannot interrupt a TETHER_ procedure
   and lets up to about 1 s of queued motion run.
2. **The winch cannot be built as drawn.** A fixed grooved drum with its
   departure point walking ±26 mm and the fairlead 85 mm away has a **17° fleet
   angle**. Grooved-drum practice is 2-4° at most. Separately, the stepper
   current in the configs (1.2 A) holds only 77-85 N at the line, below
   t_max = 90 N.
3. **The accuracy claims assume rigid posts.** The modelled post (12 mm rod in
   a printed socket on a 240 mm 2020 arm) moves 0.7-1.8 mm at 2 x 90 N when the
   line pulls along the arm, and several mm to tens of mm when it pulls at 45°
   (arm torsion). Feeding a 100 N/mm or 50 N/mm anchor compliance through the
   repo's own calibration pipeline turns the 0.2-0.33 mm shape error into
   1.3 mm and 2.3-3.4 mm (Lite). The calibration still reports rms below
   0.1 mm ("good"). A ±20 % error in EA does similar damage (1.1-3.1 mm),
   because calibration trusts the fixed EA.
4. **README headline numbers use a controller the firmware does not have.**
   The 0.13 / 0.08 mm contour errors use the wrench feed-forward inside the
   kinematics. The firmware never calls `opentether_set_wrench`. Pro leveling is
   likewise listed as a capability but not implemented.
5. **On-device calibration fails on a stock install.** `solve-cal` imports
   scipy through `yawmap`, but `install.sh` installs numpy only, and
   `config.py` needs Python ≥ 3.11 (`tomllib`).

## Findings

Severity: critical = can injure someone, destroy hardware, or make the machine
non-functional; high = a first build will hit it or a headline claim is wrong;
medium = real defect with a workaround; low = cleanup.

### Safety

**S-1 (critical) E-stop is not connected to Klipper; the router restarts on E-stop release.**
`firmware/klipper/config/opentether-pro.cfg` (whole file), `opentether-lite.cfg`, `docs/operation.md:17-19`, `bom/BOM.md` (E-stop row)
- What: The docs and BOM say one NC contact breaks router mains and the second goes to Klipper. Neither config has a `[gcode_button]`, an emergency input or anything else on that contact. While the E-stop is pressed, Klipper keeps moving the pod and keeps `router=1`. Twisting the E-stop out restores mains to a router whose switch is locked on (needed for SSR control), and it starts immediately, possibly with the bit in the work and the pod moving. The RT0701C has soft start but no restart protection and no brake.
- Evidence: `grep -i "estop\|gcode_button\|M112"` over firmware/ and docs/ finds nothing beyond the two doc sentences.
- Fix: Wire the second contact to an MCU input. Add `[gcode_button estop]` with `press_gcode: M112` (or better, a pin that triggers MCU shutdown without the host). Put the router behind a contactor or relay with no-volt release and a separate "router start" button, so mains loss or E-stop needs a deliberate restart. Document it in a wiring diagram (G-1).

**S-2 (high) Router and laser outputs keep running if the host dies; SSR failure mode not covered.**
`opentether-pro.cfg:225-229, 238-244`, `opentether-lite.cfg:137-160`
- What: `[output_pin router]` / `laser_pwm` have no host-loss timeout. If the CB1 hangs or klippy crashes while the MCUs stay powered, the router (or a 10 W laser) stays on. In the bundled Klipper, `output_pin` forces `setup_max_duration(0.)` (third_party/klipper/klippy/extras/output_pin.py:217); `maximum_mcu_duration` is only available on `[pwm_tool]`. SSRs usually fail shorted, and nothing backs that up except the E-stop.
- Fix: Define the router and laser as `[pwm_tool router]` (on/off via value 0/1) with `maximum_mcu_duration: 5`, and refresh the value from a 1-2 s host timer while on. Add the contactor from S-1 as the second, independent switching element.

**S-3 (high) The watchdog cannot stop TETHER_ procedures; reaction during jobs is about 1 s plus queued motion; cell faults are ignored.**
`firmware/klipper/klippy/extras/opentether.py:526-571, 251-268, 695-698, 1217-1230`
- What:
  - (a) `_safety_trip` schedules `gcode.run_script("PAUSE")` from a reactor callback. `run_script` takes the G-code mutex, which a running TETHER_ZERO/TENSION/CALIBRATE/RESTORE holds. The PAUSE runs only after the procedure finishes, and the procedures never poll `watchdog.tripped`. The firmware README claim that "the overload check stays armed" during procedures is therefore true only for logging.
  - (b) The stale-data check is skipped when `busy` is set (line 536), which is exactly when the procedures depend on the cells.
  - (c) In a job, `send_pause_command()` stops reading the file, but the lookahead and step queue (BUFFER_TIME_HIGH = 1.0 s in the bundled toolhead.py:195) still execute. `M5` inside PAUSE is a toolhead-synchronised SET_PIN, so the router turns off only after that motion. The firmware README says both "0.2-0.3 s" and "up to about 2 s".
  - (d) `TensionMonitor.on_samples` counts `msg["errors"]` (a cumulative counter, so it increments on every batch after the first error) and never acts on it.
  - (e) A cell stuck at a plausible value, such as a jammed yoke or a roller rubbing, is not detected. Measured tension is never compared with planned tension during motion.
- Fix: For overload/slack/stale while the spindle is on or a procedure is running, use `invoke_shutdown` by default (lines drop to detent hold at about 5 N, router drops at the MCU). Check `watchdog.tripped` inside every procedure loop and abort. Keep the stale check armed in procedures. Trip on HX711 error deltas. Add a plausibility trip when |T_meas − T_plan| exceeds about 15 N for 0.5 s while moving. Fix the README numbers.

**S-4 (high) TETHER_RESTORE drives the pod ±120 mm without checking Z; there is no resume-from-line.**
`extras/opentether.py:1081-1158`, `docs/operation.md:65-66`, `docs/design.md:208-212`
- What: After a power loss the bit is usually in the cut and Z is unhomed (`z_limits` reset). RESTORE moves through 4-9 poses `SPREAD`=120 mm apart with `manual_move([x, y, z])` at the current, unknown z. That drags a stationary bit through the workpiece and can snap it or tear out the part. The docs then say "resume from the last completed line", but nothing implements that (no saved file position, no SDCARD resume macro). Restore accuracy is about 1 mm by design: the test tolerance is `< 1.0` mm (tests/test_klipper_procedures.py:300), which leaves a visible step in the resumed cut.
- Fix: Make RESTORE refuse to move unless Z is homed and at or above a safe height (or home Z first; it homes upward). Document "G28 Z first". Add a resume macro that stores the virtual_sdcard file position with the pose. State the expected ~1 mm resume step.

**S-5 (medium) TETHER_ZERO can false-seat, and it hammers the seat.**
`extras/opentether.py:765-798`
- What: "Seated" means tension > 4 N. A line snagged on the post, on a hand, or still hooked (no check for that) is declared seated, and the reference is wrong by the remaining length. Only `max_rebalance` (15 mm) in TENSION may catch it. Seat overshoot is covered in F-2.
- Fix: Require the tension jump to coincide with the expected payout window (from the previous reference or saved pose), require a stiffness signature (dT/dq ≈ k_seat), and warn the user to unhook.

**S-6 (medium) Laser module: open-frame 10 W diode with no interlock.**
`docs/mechanical-spec.md:112-113`, `docs/operation.md:29-30`
- What: A Class 4 beam on a machine that moves over a whole sheet, controlled by a plain output pin (S-2), with goggles as the only protection. See also F-8 (24 V on the TTL input).
- Fix: Enclosure or skirt plus interlock in series with the laser supply, `maximum_mcu_duration`, and a key switch. Or drop the laser from v0.1.

**S-7 (low) Line release energy.** At 90 N a 3 m line stores T²L/(2EA) = 0.27 J, plus 0.16 J in a 25 N/mm post. A 2-6 g terminal and ring can reach about 10-15 m/s. Eye protection is the right advice; add "stand outside the line planes while tensioning" and use a captive (non-printed) hook on the swivel ring.

### Physics / math

**P-1 (critical) Anchor (post) compliance is missing from every model, and it dominates the error budget.**
`cad/opentether_cad/posts.py:30-36` (arm 240 mm, 45°), `docs/kinematics.md:122-129`, `src/opentether/simcal.py:38-57`
- What: Lines attach to a 12 mm rod clamped in a printed socket on a 20x20 arm that cantilevers diagonally 240 mm (as modelled) from a printed spoilboard bracket. The kinematics treat anchors as fixed points.
- Evidence (beam theory, steel E = 200 GPa, Al E = 69 GPa, I_2020 = 7000 mm⁴, J_2020 1000-4000 mm⁴; /tmp/otrev/beam.py):

  | case | load direction | anchor displacement (lo / hi line) | effective stiffness |
  |---|---|---|---|
  | as modelled: 240 mm arm, rod 54/134 mm above socket, 2 x 90 N | along arm | 0.72 / 1.81 mm | 99-249 N/mm |
  | as modelled, 2 x 90 N | 45° to arm, J = 4000 | 3.8 / 7.2 mm (mostly torsion) | 25-47 N/mm |
  | as modelled, 2 x 90 N | 45° to arm, J = 1000 | 10 / 21 mm | 9-18 N/mm |
  | asked case: 350 mm arm, loads 140/200 mm, 2 x 90 N | along arm | 4.2 / 6.3 mm | 29-43 N/mm |
  | asked case | 45° to arm | 27 / 38 mm | 5-7 N/mm |
  | rod only, 12 mm, loads at 140/200 mm | (any) | 1.07 / 1.84 mm | 98 N/mm |

  The line direction at a corner post spans 0-90°, so it is up to 45° off the arm axis. The printed pockets add play: 0.4 mm clearance over a 52 mm pocket is 7.7 mrad, or 1.1 mm at 150 mm height. They also add PETG creep. None of that is in the table.
- Effect on accuracy (repo calibration pipeline, 28 poses + 1 mm tape, true per-line anchor compliance k, 3 seeds; /tmp/otrev/compliance.py, comp2.py):

  | | shape err p95 | scale err | calibration rms (verdict) |
  |---|---|---|---|
  | Lite, rigid (baseline) | 0.28-0.33 mm | 48-52 ppm | 0.01 mm (good) |
  | Lite, k = 100 N/mm | 1.30-1.37 mm | 800-935 ppm | 0.07 mm (**good**) |
  | Lite, k = 50 N/mm | 2.3-3.4 mm | 530-1660 ppm | 0.15 mm (fair) |
  | Lite, k = 25 N/mm | 15.6 mm | 4750 ppm | 0.21 mm (fair) |
  | Pro, rigid | 0.35 mm | 192 ppm | 0.02 mm |
  | Pro, k = 50 N/mm | 7.5 mm | 1305 ppm | 0.14 mm |

  The fit still has an rms of 0.07 mm with a 1.3 mm shape error, so the solve-cal verdict cannot detect the problem. Post compliance also softens the line set: at k = 50 N/mm in series with a 1.5 m line (28 N/mm), the stiffness drops by 36 %, which the README stiffness and friction-lag numbers ignore.
- Fix: Redesign the post for at least 500 N/mm in every direction. Options: a triangulated bracket or two arms (x and y) instead of one diagonal arm; a short arm with the post close to the spoilboard; clamp the rod in metal; or anchor the lines low on a stiff block and bring the line height up at the pod. Add a per-line lumped compliance κ_i (mm/N) and a global EA to the calibration unknowns. Both are observable because tensions vary 8-90 N between poses. Add a post-stiffness bench test to design.md §4. Re-run the error budget with the measured stiffness.

**P-2 (high) Calibration is sensitive to EA, which is an assumption (45 kN).**
`config/machines/pro.toml:29`, `src/opentether/calibration.py:128-129`
- What: In operation EA error is harmless at zero external wrench: all tensions scale and the pod stays put (direct check: 0.00 mm). Calibration is different. It converts measured T to stretch with the fixed EA, the error varies with l·T between poses, and the solver absorbs it into anchors and scales.
- Evidence (same pipeline): EA true −20 % gives shape p95 1.05-1.13 mm and 510-650 ppm. EA true +20 % gives 2.8-3.1 mm and 150-220 ppm. EA −40 % gives > 12 mm. A 1.5 mm braid at 1-4 % of break load is in its toe region, so a 30-40 % gap to the 45 kN secant value is plausible, and the stiffness also depends on tension.
- Fix: Fit EA (or a stretch curve) in calibration, or record calibration poses at one common tension so stretch folds into c_i. Pre-stretch new line (constructional stretch) and make the bench test (design.md §4.1) a gate before printing.

**P-3 (medium) The dynamics model has several optimistic simplifications.**
`src/opentether/dynamics.py:126-139, 202-235` (being edited in parallel; reviewed as found)
- Friction is regularised viscous below v_eps = 0.5 mm/s: c = μmg/v_eps = 36 N/(mm/s) on the Pro. That gives no stiction and no stick-slip. Against K ≈ 40 N/mm the pod creeps to the target with τ ≈ 0.9 s, which a real UHMW-on-plywood skid will not do. The real stop band is μmg/K ≈ 0.44 mm (design.md §2.8 states it but the simulation does not show it).
- Yaw friction is an ad hoc μN·100 mm torque. examples/README.md shows that this choice moves the post-processor result between 67 % and 86 % reduction.
- Winches are ideal position sources. At 1.2 A, the stepper load angle alone shifts line length by 0.008 / 0.030 / 0.065 / 0.093 mm at 8 / 30 / 60 / 77 N. Gear backlash on a printed 12T pinion, braid flattening in the groove (a tension-dependent drum radius) and post compliance (P-1) are absent.
- No umbilical. The 38 mm hose, router cord and 24 V cable drag a few N, depending on position and direction. That is comparable to the 8 N cutting force and cannot be fed forward.
- Calibration Monte Carlo uses 8 trials (summary.json). The Pro 28-pose result (0.27 mm) is worse than Lite (0.20 mm), which looks like sampling noise. Report a CI or use ≥ 30 trials.
- Fix: Add Karnopp-style stiction with μ_s > μ_k, the stepper load-angle term, an anchor-compliance option and an umbilical force band. Rerun the README table.

**P-4 (low) Pott improved closed form vs LP: negligible loss, quantified.**
`src/opentether/statics.py:29-66`, `kin_opentether.c:411-470`
- Evidence: 4000 random poses per variant over the sheet, half with yaw ±12°, half with a 20 N + 60 N·mm external wrench (/tmp/otrev/pott_lp.py). Lite: 2 of 2561 LP-feasible poses are rejected by Pott (0.08 %), with LP margin 3.8 and 12.3 N at the misses. Pro: 8 of 2518 (0.32 %), LP margin median 2.8 N, max 4.1 N. Pott never accepted an LP-infeasible pose. The firmware grid uses Pott, so it is slightly conservative relative to the coverage numbers, which use the LP. That is acceptable. One gap: an infeasible pose inside a move only increments a counter (`kin_opentether.c:523`) and still commands the clamped solution.
- Fix: None needed for accuracy. Optionally log the first infeasible evaluation with its pose.

**P-5 (low) Checks that passed.** The Jacobian `dl/dpose = −W_planar^T` matches finite differences (rel. err 1.9e-6). Moment-row scaling by 1e-2 does not change the minimum-norm solution, because row scaling leaves the affine solution set unchanged. N·mm units are consistent in dynamics (Iz in kg·mm², factor 1e3). Sag is negligible as stated. Line capacity is enough: the longest path at a sheet corner is 2891 mm plus the 100 mm internal run, against 3390 mm. The wrap angle over the sheet at yaw 0 is 2.8-85.3°. The scale-observability claim holds, but only because per-drum scales s_i are fitted. With s_i fixed, the absolute step length sets scale, at about ±4000 ppm for a printed drum's radius tolerance. Say so in design.md §2.9.

### Firmware

**F-1 (high) Motor current cannot deliver t_max.**
`opentether-pro.cfg:71,87,...,183`, `opentether-lite.cfg:51-99`, `docs/design.md:48`
- Evidence: 17HS19-2004S1 holds 0.59 N·m at 2.0 A. At 1.2 A that is about 0.35 N·m, so the line force at holding torque is 0.35·5/0.02075 = 85 N, or 77 N with 90 % gear efficiency. With a 70 % margin for running torque it is 54-60 N. The planned tensions reach 89.6 N (summary.json `planned_tension_max_N`). The motor slips before the 108 N overload trip, and with no encoder the position is lost silently. design.md says "holding torque supports about 90 N", which is true only at 2 A.
- Fix: Either cap t_max at about 55 N (and rerun the workspace study: coverage drops, see design.md §2.4: at 60 N and posts 250 mm out it is 84 %), or raise current to 1.7-1.8 A with metal motor plates. At 1.2 A, 8 motors already dissipate about 30 W inside a PETG pod (PETG Tg about 80 °C, and the motor mounts are printed). Or change the ratio or the motor. Add a slip detector: measured tension collapsing while the commanded tension rises.

**F-2 (high) TETHER_ZERO overloads the seat and the motor on every line.**
`extras/opentether.py:765-797`; the test sim uses unlimited motor force (`tests/test_klipper_procedures.py:77-81`)
- What: The coarse phase moves in 2 mm chunks, the fine phase in 0.2 mm chunks, and only checks after each chunk. With the terminal seated, the line stiffness is EA/internal_length = 450 N/mm. A 2 mm overshoot demands 900 N and a 0.2 mm one 90 N, so the motor stalls (F-1) at every coarse seat and is at the limit in the fine phase. A stall skips steps in 4-full-step groups (0.52 mm of line), and `ref_mcu` silently absorbs the error. The printed terminal and seat take about 80-140 N every session.
- Fix: Use an MCU-side trigger. Klipper's `load_cell_probe` already supports a trigger force (third_party/klipper/klippy/extras/load_cell_probe.py:268). Or use 0.02 mm fine steps at low speed with a compliant (sprung) seat. Model a force-limited motor in the test sim.

**F-3 (high) On-device calibration fails on the documented install.**
`src/opentether/cli.py:279-281`, `src/opentether/yawmap.py:17`, `src/opentether/workspace.py:8`, `firmware/klipper/install.sh` step 4, `src/opentether/config.py:6`, `pyproject.toml:11`
- What: `solve-cal` imports `yawmap`, which imports `workspace`, which imports `scipy.optimize`. install.sh installs the package `--no-deps` plus numpy only. Verified: with scipy blocked, `import opentether.yawmap` raises ModuleNotFoundError. `_solver_available()` only tests `import opentether.cli`, so it returns True and the solver then crashes (exit 1, machine file restored). The `export --yaw-map` command in operation.md:38 also runs on the CB1 and needs scipy. `config.py` uses `tomllib` (Python ≥ 3.11) while pyproject says ≥ 3.10. The BTT CB1 Debian 11 image ships 3.9. design.md:162 says "numpy only, runs on the CB1".
- Fix: Make solve-cal import yawmap lazily and default to keeping the old yaw map when scipy is missing, or write a numpy-only LP or margin heuristic. Use `tomli` as a fallback. Set requires-python correctly. Make `_solver_available` run `solve-cal --help` or a tiny solve.

**F-4 (medium) Z soft limits exceed the 50 mm stroke.**
`opentether-pro.cfg:197-200`, `opentether-lite.cfg:112-114`
- What: position_endstop 100 and position_min −40 give 140 mm of commanded travel on a 50 mm stroke (cad/DESIGN_NOTES.md "carriage ... stroke 50"). A deep Z or a wrong touch-off drives the T8 carriage into its bottom stop.
- Fix: Set position_min = position_endstop − 50 + margin, and set position_endstop from the measured bit stickout (or make Z machine coordinates carriage-based and keep the tool offset in G92).

**F-5 (medium) Post-processor feed-forward timing defaults do not match the Klipper config.**
`src/opentether/post.py:204-205`, `docs/toolchain.md:89-90`, `opentether-*.cfg` `[printer]`
- What: The post uses accel 300 and corner model `plan` (scv 5). The configs use max_accel 400 and square_corner_velocity 2.0. The lead is placed by planned speed, so it lands in the wrong place at every corner.
- Fix: Default the post to `--corner-model klipper --accel 400 --scv 2`, or have it read them from the machine JSON (export them from the cfg).

**F-6 (medium) Reactor blocking.**
`extras/opentether.py:1029-1036`
- What: `_solver_available` uses blocking `subprocess.run(..., timeout=30)`. Importing numpy on a CB1 takes a few seconds, during which the reactor, load-cell batches and the 20 Hz supervisor stall. The solver subprocess then competes for CPU with klippy. Motion is idle at that point, so the risk is mainly bulk-sensor overflow and "timer too close" errors.
- Fix: Use Popen and poll with `reactor.pause` (as `_run_solver` already does), and run the solver at `nice 10`.

**F-7 (medium) Restarts and SAVE_CONFIG silently drop line tension and references.**
`extras/opentether.py:572-575`, macros
- What: LOAD_CELL_CALIBRATE ends with SAVE_CONFIG, which restarts Klipper. FIRMWARE_RESTART and MCU errors disable all line motors. `enable_force_move: True` (`opentether-pro.cfg:341`) leaves FORCE_MOVE and SET_STEPPER_ENABLE available on line steppers.
- Fix: Document that every restart needs TETHER_RESTORE. Disable force_move after commissioning, or guard it with a macro.

**F-8 (high) The laser TTL and the 5 V cross laser are wired to 24 V MOSFET outputs.**
`opentether-lite.cfg:154-160` (laser on the bed heater output PA5), `opentether-pro.cfg:237-244` (laser on FAN2), cross laser on FAN0/FAN1, `bom/BOM.md` "Cross-line laser module ... 5 V"
- What: Heater and fan outputs are low-side switches on a 24 V rail. A diode-laser TTL input expects 0-5 V, so this either destroys the input or gives an inverted, floating signal. A 5 V laser module on a 24 V fan output burns out unless that fan header's voltage jumper (if the board has one) is set to 5 V.
- Fix: Drive the TTL from a logic GPIO (3.3 V, buffered to 5 V if needed). Use a 5 V fan header (jumper) or a regulator for the cross laser. Note it in the config comments.

**F-9 (low) Smaller firmware issues.**
- An invalid geometry inside a move holds `last_valid` (`kin_opentether.c:541-543`), and step generation jumps when the pose becomes valid again. The grid check prevents it in practice, but log it once.
- The firmware depends on very recent Klipper APIs (`motion_queuing`, string `homing_axes`). Pin a Klipper commit in the README and check it in install.sh.
- design.md:125 says 0.44 µs per call for 8 lines; the suite measured 0.98 µs on a loaded machine. Quote as "< 1 µs".
- `kinematics.py:128-135`: the `drum_payout` docstring still describes a self-traversing drum as the reference, but the machine uses a fixed drum (D = 85).

### Mechanical / CAD

**M-1 (critical) The fleet angle on the fixed grooved drum is 17°.**
`config/machines/pro.toml:37-42`, `cad/DESIGN_NOTES.md` "y stack", `docs/mechanical-spec.md:63-79`
- Evidence: 26 turns at 2 mm pitch walk the departure point from y = 150 to 98 (±26 mm about the fairlead line). atan(26/85) = 17.0°. Keeping 2° needs D = 745 mm, and 1.5° needs 993 mm. Common practice is ≤ 1.5° for smooth drums and ≤ 2-4° for grooved ones (wire rope, FEM/ISO). Synthetic braid is less forgiving because it flattens and can climb a shallow printed groove (2 mm pitch for a 1.5 mm line leaves a 0.5 mm land). Expect groove jumping and riding on the previous wrap near both ends. That makes the payout model (fleet term up to 3.9 mm, modelled to the micron) meaningless and grinds the line on the fairlead at 17°. The three-roller sensor also sees the line at up to 17° across its rollers: a cos error of up to 4.4 % in measured tension, plus axial scrubbing on the sleeves.
- Fix: Use a self-traversing drum, which the model already supports with `fleet_distance = 0`: the drum screws on a lead with lead = pitch, Hangprinter/skycam style. Or use a level-wind, or a larger radius with fewer turns plus a fairlead that pivots. A 40 mm radius and 13.5 turns still gives about 9°, so a larger drum alone does not solve it. Bench test design.md §4.2 must run before printing eight modules.

**M-2 (medium) The printed spur gears are marginal at t_max.**
`docs/mechanical-spec.md:68-72`, `cad/parts.md` (winch_pinion12 PA/PETG, set screw in a printed hub)
- Evidence: At 90 N the drum torque is 1.87 N·m and the mesh force Ft is 62 N (60T, r = 30 mm). Lewis bending stress (m = 1, b = 20 mm): pinion 12T (Y ≈ 0.245) gives 12.7 MPa, or 19 MPa with Kv = 1.5; the 60T gear gives 7.4 / 11 MPa. 12T is below the 17-tooth undercut limit at 20°, so the real Y is lower. Hertz contact stress is about 28 MPa (PETG, E 2.1 GPa). Printed PETG long-life bending allowables are roughly 8-15 MPa, so the pinion is at or over the limit at t_max and fine at t_ref (4.2 MPa). The pinion carries 0.37 N·m through an M3 set screw in a plastic hub, which will loosen and creep.
- Fix: Make the steel M1 12T pinion the default (BOM already lists it at $2). Print the 60T in PA or POM. Or switch to a GT2 20T:100T belt stage, which also gets the motor out of the drum envelope.

**M-3 (medium) The pod is 280 x 328 mm, but the spec and toolchain say 280 x 280.**
`config/machines/pro.toml:17` (328), `docs/design.md:41` (328), `docs/mechanical-spec.md:3, 27` (280 x 280, "pulley rim flush with the outer faces"), `docs/toolchain.md:172` (280 x 280 for the overhang check)
- What: `jobs.py:350` uses `pod_size` (328 in y), so the code is right and the docs are wrong. The 56 mm groove forces the outer walls to |y| = 160 (DESIGN_NOTES "Consequence"). The pulley rims at y = ±140 are therefore 24 mm inside the y faces. The CAD ray check passes (`checks_pro.json`: 0 hits on 8 lines), but the spec sentence is false and the feet (±118) sit 46 mm in from the y faces.
- Fix: Update mechanical-spec and toolchain. If M-1 is fixed with a traversing drum, re-derive the pod size, since 280 x 280 may become possible again.

**M-4 (medium) Base plate.** 12 mm PETG in four keyed quadrants, 236 mm between feet, with a 110 mm opening. A uniform 99 N weight gives about 0.2-0.3 mm of static sag at the centre before creep (I = 47,000 mm⁴ less the opening). The deck frames will stiffen it, and touch-off absorbs the static part, but long-term PETG creep under 30 N × 8 line pretension, carried through printed tie-rod bosses, is unquantified. The DXF option (6 mm aluminium or 12 mm ply) should be the recommended base.

**M-5 (low) Router (RT0701C) fit.** The CAD clamp (65 mm) matches the RT0701C collar. `params.py:36` uses 1.40 kg for the router, but Makita lists about 1.8 kg (3.9 lb) with the standard base, and the motor unit alone is less. Weigh it and update mass_kg, which drives friction lag and the dynamics. Practical notes for the RT0701C:
- The speed dial is manual (M3 S is ignored in router mode). Document a dial setting per material.
- It is double-insulated, so the touch plate needs a clip on the bit or collet (BOM has one).
- There is no brake. Coast-down is several seconds, and `spindown_time` 6 s is fine.
- Soft start is about 1 s. The macro's 4 s spin-up plus the post's `G4 P2000` add up to 6 s, which is harmless.
- The lock-on switch must stay on for SSR control, and that is what makes S-1 dangerous.

### Consistency

**C-1 (high) README headline numbers come from a mode the firmware lacks.**
`README.md:16-18`, `docs/design.md:143-157`, `sim/run_studies.py:182-186`
- What: The "contour error, skids + feed-forward 0.13 / 0.08 mm p95" and the dynamics table rows use `SimConfig(feedforward=True)`, the wrench feed-forward inside the tension distribution. `opentether_set_wrench` exists in C but is never called from Python (grep), so the firmware always commands w = 0. What the firmware can execute is the post-processor XY shift. Its numbers are in examples/README and differ: 64-89 % reduction near edges, and 0.147 mm p95 on the edge nest against an "ideal" 0.009 mm.
  - Also: "leveling over edges / cut-outs: table reaction can shift 56-116 mm" in the README table is a capability the firmware does not implement (design.md:93-95 admits this).
  - examples/README.md:57-58 says "OK for the Pro, which can level".
  - The job check only warns when a foot leaves the sheet (`jobs.py:371-379`, no exit code), and it never checks that the CoG stays inside the support polygon on the Lite.
- Fix: Label the README rows "simulated, wrench feed-forward (not in firmware v0.1)" and add the post-processor row. Mark leveling "planned". Make `check` fail (exit 1) when two feet leave the sheet or the CoG support margin drops below about 20 mm.

**C-2 (medium) Stale numbers and artefacts.**
- examples/README.md:22 says the Pro is 8.2 kg; the TOML says 10.1. All example results predate the current mass.
- `cad/build/as_modeled_pro.json` has `internal_length_toml: 320` (the TOML is now 100), `mass_toml: 8.2` and `internal_length_diff: −220.5`.
- The pinwheel coverage drop is "96 % to 75 %" in `pro.toml:78` and "97 % to 77 %" in design.md:117 and summary.json (0.772).
- design.md §2.4 table says 96 % at 250 mm / 90 N; the text and README say 97 %.
- kinematics.md:41 writes "wrap_to (−π, π]", but the code wraps to [−π, π).
- design.md:125 says the C solve is checked "to 1e-5 mm"; the C header says 1e-6 and the README says 1e-12.
- Firmware README reaction time: "0.2-0.3 s" against "up to about 2 s".
- Fix: Regenerate the examples and CAD artefacts in CI, and pull numbers into the docs from summary.json.

**C-3 (medium) BOM vs CAD hardware counts.** `bom/BOM.md` vs `cad/parts.md`
- 625 bearings: parts.md needs 2 per sensor roller (24 rollers on the Pro, i.e. 48) plus 4 per exit block (2 for the pulley, 2 for the fairlead) × 8 = 32, total 80 on the Pro and 40 on the Lite. The BOM has 72 / 36.
- Shoulder bolts: the BOM has 32 × M5×30 (Pro). parts.md needs 16 × M5×70 (fixed rollers), 8 × M5×65 (centre rollers), 8-16 × M5×30 (fairlead, 1-2 per exit block, depending on how the "2x 625 on M5x30" is meant) and 8 × 5 mm × 23 mm pins (exit pulleys).
- Drum axles: the BOM says 8 mm hardened rod, 8 x 80 mm; parts.md says "M8x110 axle bolt + nut".
- The arm is 240 mm in CAD (`posts.py:36`, `post_socket` note); the BOM's 400 mm stock is fine, but say "cut to 240".
- M3x25 (gear to drum, 4 per gear), M2x12 and the 12x40 springs are missing from the BOM; the screw assortment may cover them, but list them.
- Fix: Generate the BOM hardware lines from the CAD part registry.

**C-4 (low) Claims stated as facts that are assumptions.**
- EA = 45 kN vs "about 25 kN measured for 9 mm fiberglass GT3" (design.md:69-70). One is assumed and the other measured by someone else; the stiffness advantage is unproven.
- Skid μ = 0.18.
- "Creep should be small".
- "Backlash does not reach the cut" (mechanical-spec.md:71-72) is true only while every line stays above 0 N and the motor never reverses torque, which feed-forward transients can violate.
- design.md:41 "~220 mm" pod height vs DESIGN_NOTES z up to 200 + handle.
- Fix: Mark these as assumptions with the validation item that tests each.

### Gaps that block a first build

**G-1 (high) No wiring diagram, and no statement of where mains lives.** operation.md:17-19 says "wire per the cfg pin comments". The BOM implies an IEC inlet, fuse and switch, the PSU, and SSR/relay mains on the pod, plus an "E-stop jack 16 mm" on the connector panel. If the E-stop is a pendant on a jack, router mains would run through a hand-pluggable connector. The docs need:
- a schematic showing mains (inlet, fuse, E-stop contact 1, contactor or SSR, router socket, PE bonding of any metal on the pod, the PSU) and low voltage (24 V distribution and fusing, E-stop contact 2 to an MCU pin, SSR input, HX711 harness, CAN termination);
- strain relief and a drag-chain or overhead umbilical for the router cord, hose and 24 V;
- the rule that mains never goes through GX12/GX16 jacks.

**G-2 (medium) The assembly order is one sentence** (operation.md:13-16). Missing:
- torque and orientation for heat-set inserts;
- the gear mesh / backlash setting procedure (the slotted mount);
- the drum winding procedure (direction per hand; which end of the groove is θ = 0);
- tie-rod preload;
- load-cell mounting orientation;
- collar setting with the gauges;
- the spoilboard size requirement. The CAD assumes the spoilboard extends 60 mm beyond the stock corner (`posts.py:17`), so the spoilboard must be at least 2560 x 1340 mm. That is in no doc.

**G-3 (medium) Licence texts are missing on a public repository.** LICENSE.md:15 says "Add the full licence texts before publishing". GPL-3.0 §4 and CERN-OHL-S §3 require the text to accompany distribution. Add LICENSE-GPL-3.0.txt, CERN-OHL-S-2.0.txt and CC-BY-SA-4.0.txt plus SPDX headers.

**G-4 (medium) Paths not tested.**
- Real-Klipper behaviour of `_supervise` and the stale trip. The batch test disables stale with `safety_stale_time: 100000` (tests/test_klipper_batch.py:199-200).
- PAUSE dispatch while a procedure holds the mutex (S-3a).
- PULL_TO_EXTEND (no test references it).
- TETHER_CALIBRATE with SOLVE=1 on a numpy-only env (F-3).
- Motor force limits in ZERO (F-2).
- Fix: Add these to the suite.

## Prioritised fix list

1. **S-1, S-2, G-1:** Wire the E-stop into an MCU input that shuts down the MCU. Put a no-volt-release contactor ahead of the SSR. Move the router and laser to `[pwm_tool]` with `maximum_mcu_duration`. Publish a mains/LV wiring diagram. Do this before anyone powers a router.
2. **M-1:** Replace the fixed drum with a self-traversing drum (or level-wind). Bench test one module (design.md §4.2) before printing the rest.
3. **F-1, F-2:** Match t_max to the motor (≈ 55 N at 1.2 A, or more current with metal mounts). Make TETHER_ZERO force-limited at the MCU (`load_cell_probe`-style trigger or 0.02 mm steps with a sprung seat).
4. **S-3, S-4, S-5:** Make watchdog trips abort procedures and default to shutdown while the spindle is on. Keep the stale check armed. Add tension plausibility and HX711 error trips. Require Z homed or raised before RESTORE. Add resume-from-line and state the ~1 mm resume step.
5. **P-1:** Redesign the posts for ≥ 500 N/mm. Add a lumped anchor compliance per line to the kinematics and calibration. Bench test post stiffness.
6. **P-2:** Fit EA (or a stretch curve) in calibration. Measure EA versus tension on the bench and pre-stretch the line.
7. **C-1:** Relabel the README/design numbers that rely on the unimplemented wrench feed-forward and leveling. Make `check` fail on loss of support.
8. **F-3:** Make solve-cal work numpy-only (lazy yawmap import), add a tomllib fallback, fix requires-python, and make the availability check real.
9. **F-8, F-4, F-5:** Fix the laser and cross-laser output voltages. Limit Z to the 50 mm stroke. Align post-processor planner defaults with the cfg.
10. **M-2, M-4:** Make the steel pinion the default, use a PA/POM 60T gear, and recommend the aluminium/ply base plate.
11. **P-3:** Add stiction, the stepper load angle, anchor compliance and umbilical drag to dynamics.py. Rerun with ≥ 30 calibration trials and report CIs.
12. **C-2, C-3, M-3, M-5, G-2, G-3, G-4, F-6, F-7, F-9:** Doc and artefact consistency, BOM from CAD, pod size in the docs, router mass, assembly guide with the spoilboard size, licence texts, missing tests, reactor-safe subprocess, restart documentation, Klipper pin.

## Appendix: analysis scripts (throwaway, not in the repo)

| script | what |
|---|---|
| /tmp/otrev/pott_lp.py | 4000 random poses per variant, Pott vs LP feasibility (statics.tension_distribution vs workspace.tension_margin) |
| /tmp/otrev/beam.py | post rod and 2020 arm deflection (bending, lateral, torsion) |
| /tmp/otrev/compliance.py, comp2.py | calibration + cut error with per-line anchor compliance and EA mismatch in the truth model (simcal pipeline, 7 x 4 poses, tape 1 mm, sigma_q 0.02 and 0.05) |
| /tmp/otrev/direct.py | the same compliance and EA errors without calibration (true parameters) |
| /tmp/otrev/checks.py | Jacobian FD check, wrap range, fleet angle, line capacity, motor torque vs current, stepper load angle, Lewis and Hertz gear stress |
