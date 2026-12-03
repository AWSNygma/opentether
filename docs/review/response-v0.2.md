# Response to the v0.1 review (status at v0.2)

Each finding from `review-v0.1.md` with what changed. "Fixed" means
changed in the design, code or docs and covered by a test or check where
one is possible. Nothing is verified on hardware yet.

| ID | sev | status | what changed |
|---|---|---|---|
| S-1 | critical | fixed (design) | E-stop second NC contact on an MCU input that calls Klipper's shutdown directly (not through the G-code queue). Router mains through a 24 V-coil contactor with self-hold (no-volt release): after an E-stop or power loss the router cannot restart until START is pressed. `docs/wiring.md`. |
| S-2 | high | fixed | Router on `[pwm_tool]` with `maximum_mcu_duration: 2.0`: a dead host turns it off. The contactor is the independent element if the SSR fails closed. |
| S-3 | high | fixed | Watchdog trips abort TETHER_ procedures, switch the router off at "now + 50 ms" outside the motion queue, then M112; stale-data, overload (95 N), stuck/saturated/dropout and plausibility checks always armed; trips latch until reset. Host-side latency simulated at about 200 ms. |
| S-4 | high | fixed | TETHER_RESTORE requires router off and Z homed, raises Z before any line moves. Checkpointed resume (`TETHER_RESUME_JOB`), stated step at the resume point up to about 1 mm. |
| S-5 | medium | fixed | TETHER_ZERO at 0.4 A (slip about 31 N) with 0.02 mm final steps and a seat-stiffness check. |
| S-6 | medium | open, documented | Laser is optional and open-frame: enclosure, goggles and interlock advice in docs; no interlock hardware yet. |
| S-7 | low | documented | Eye protection, stand outside line planes while tensioning, captive metal hook recommended. |
| P-1 | critical | fixed | Posts redesigned as braced truss (25 mm tube mast, 2020 struts): about 1900 N/mm modelled (target 500). Post compliance added to statics, dynamics, the C kinematics and calibration (optional fit). |
| P-2 | high | fixed | EA fitted in calibration from two pretension levels per pose (15 and 45 N); poses at one location are tied. Synthetic tests: EA within about 3 % with 0.3 N tension noise, shape error p95 about 0.2 mm with EA 20 % off. 1 s load-cell averaging per sample. |
| P-3 | medium | fixed | Per-foot friction with stiction, stepper compliance and slip, microsteps, post compliance in the plant. |
| P-4 | low | accepted | Pott closed form loses 0.1-0.3 % of feasible poses near the margin; the C code breaks ties by lowest index. |
| F-1 | high | fixed | 6:1 reduction, 1.5 A, t_max 80 N (about 70 % of the 115 N slip force), overload trip 95 N. |
| F-2 | high | fixed | see S-5. |
| F-3 | high | fixed | solve-cal runs with numpy only; Python 3.9 path works (`_compat`, `config.py` fallback); `install.sh` checks. |
| F-4 | medium | fixed | Z limits match the 50 mm stroke. |
| F-5 | medium | fixed | Post-processor defaults: accel 100, Klipper corner model, scv 0.5. |
| F-6 | medium | fixed | Solver runs as a non-blocking subprocess. |
| F-7 | medium | fixed | RESTART/FIRMWARE_RESTART/SAVE_CONFIG/stepper disable refused while lines may be tensioned; TETHER_RELEASE slackens first. |
| F-8 | high | fixed | Laser TTL from a 3.3 V PWM GPIO through a 74AHCT buffer; cross laser from 5 V. |
| F-9 | low | fixed | see firmware README. |
| M-1 | critical | partly fixed | Self-traversing drum on an 8 mm REX shaft with a follower tooth: departure point fixed, no fleet angle. **Open:** the drum's 56 mm stroke does not fit the bay at the end positions (`winch_calc.drum_envelope` reports `fits: false`). To be solved on the bench prototype: fewer usable turns (pitch 1.8 mm with 1.5 mm line), a larger drum with a stronger motor, or moving the departure point. |
| M-2 | medium | fixed | Printed spur gears replaced by a GT2 9 mm belt stage (16T : printed 96T, 214 mm loop). Belt must be glass-fibre cord; only 4.8 teeth in mesh on the 16T, so tooth jump at 80 N must be checked on the bench. |
| M-3 | medium | fixed | Docs say 280 x 328. |
| M-4 | medium | open | Base plate creep: aluminium/plywood plate (DXF) recommended over printed quadrants. |
| M-5 | low | fixed | Makita RT0701C at 1.8 kg in the mass; speed-dial table in `cutting.py`. |
| C-1 | high | fixed | README/design numbers now come from the XY-shift feed-forward the toolchain actually produces, plus the Monte Carlo with calibration errors. Leveling claim narrowed: the Pro cannot hang further over a sheet edge than the Lite (simulated), it only helps over a cut-out under one foot. `check` fails on loss of support. |
| C-2 | medium | fixed | Numbers regenerated (`sim/run_studies.py`, `sim/run_robustness.py`). |
| C-3 | medium | fixed | BOM quantities come from the CAD hardware export. |
| C-4 | low | fixed | Assumptions marked in design.md and simulation.md. |
| G-1 | high | fixed | `docs/wiring.md` with commissioning checklist. |
| G-2 | medium | fixed | `docs/assembly.md`, minimum table size stated. |
| G-3 | medium | fixed | Full licence texts in `LICENSE` and `LICENSES/`. |
| G-4 | medium | partly | More procedure tests with a simulated machine; real-time reactor behaviour (stale trip, E-stop) only tested with mocks. |

## New findings during v0.2

* **Loaded workspace.** The v0.1 "97 % of the sheet" was at zero load.
  With friction plus 8 N of cutting force in any direction, the share of the
  sheet where every line stays in its tension window is 97 % (Pro) and 89 %
  (Lite) on ball feet, 81 % / 61 % on skids, with posts 400 mm out. This is
  why v0.2 moves the posts from 250 to 400 mm and makes ball feet the default.
* **Yaw model.** With per-foot friction the pod's yaw is almost free while
  it slides; the post-processor now assumes that (2-5x lower edge error).
* **Pre-job tension trim matters.** Without it, the Pro had 141 of 576
  simulated runs with a line going slack during the cut; with it, 1.
