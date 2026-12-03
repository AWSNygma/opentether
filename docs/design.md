# OpenTether design (v0.2)

OpenTether is an open, mostly printed CNC router in the GORDIX form factor:
one pod that sits on the stock and moves itself with lines to four corner
posts. It stores on a shelf; any flat surface plus a sheet becomes a 4 x 8 ft
CNC.

Status: **design and simulation only; nothing has been built.** v0.2 follows
an independent review (`docs/review/review-v0.1.md`, response in
`docs/review/response-v0.2.md`) and a robustness campaign
(`docs/simulation.md`). Where the two disagree with v0.1, v0.2 is the
current state.

| | **Lite** | **Pro** (recommended) |
|---|---|---|
| lines | 4 (one deck) | 8 (two decks, 80 mm apart) |
| controller | Manta M5P + CB1 + Pico | Manta M8P v2 + CB1 + EBB42 + Pico |
| pod mass with Makita RT0701C | 7.7 kg | 10.5 kg |
| parts cost incl. router (docs/shopping-list.md) | about $1,250 (estimate) | about $1,480 |

## 1. Architecture

```
          post (TL)                                   post (TR)
             o.                                       .o
               ' .  line (UHMWPE 1.5-1.75 mm)     . '
                   ' .                        . '
                      +------- pod --------+
                      | drums+load cells   |   lines leave from exit pulleys
                      |   [router on Z]    |   at the 4 pod corners,
                      | drums+load cells   |   at 60 mm (and 140 mm on Pro)
                      +--------------------+
                   . '                        ' .
               . '         stock (sheet)          ' .
             o'                                       'o
          post (BL)                                   post (BR)
```

* **Pod** (280 x 328 x ~220 mm): base plate on four 25 mm ball transfer
  units (UHMW skids optional), one or two decks of four winch modules, 50 mm
  Z axis carrying a Makita RT0701C (pen and laser plugs share the 65 mm
  clamp), electronics bays left and right, dust shoe under the base.
* **Winch module** (per line): NEMA17 (17HS19-2004S1, 1.5 A) -> GT2 9 mm
  belt, 16T : printed 96T (6:1) -> self-traversing drum on an 8 mm REX shaft
  (a follower tooth in the empty groove advances the drum one pitch per
  turn, so the line leaves from a fixed point) -> three-roller tension
  sensor on a 5 kg load cell -> fairlead -> vertical exit pulley at the pod
  corner. Slip force about 115 N, line limit 80 N, 0.0068 mm of line per
  microstep.
* **Posts**: braced truss (25 mm tube mast, six 2020 struts on three feet),
  about 1,900 N/mm modelled, standing 400 mm out from each stock corner in x
  and y. Collars set the line heights to stock + 60 (+ 140); lines hook to
  swivel rings so their extension passes through the post axis.
* **Control**: Klipper on a CB1 with the `opentether` kinematics in C
  (geometry, tension distribution, post compliance, drum model),
  load cells read by Klipper on a Pico, procedures and a load-cell watchdog
  in `[opentether]`. Router mains through a 24 V-coil contactor with
  no-volt release and a 2-NC E-stop (`docs/wiring.md`). Host tools
  (`opentether` CLI): calibration solving, G-code post-processing with load
  feed-forward, job checks (including loaded workspace and support),
  simulation.

## 2. Decisions and why

### 2.1 Lines on drums instead of belts on spools
A spool's radius grows as belt layers build up, so payout per step drifts.
A single-layer grooved drum keeps the radius constant. v0.1 used a fixed
drum, which the review showed gives a 17 deg fleet angle (grooved drums
tolerate 2-4 deg); v0.2 makes the drum self-traversing. **Open issue:** the
56 mm drum stroke does not fit the bay at its end positions
(`cad/opentether_cad/winch_calc.py`). Candidate fixes for the bench
prototype: 1.8 mm groove pitch with 1.5 mm line, a bigger drum with a
stronger motor, or moving the departure point.

### 2.2 Lines at the pod corners (GORDIX) instead of at the bit (Maslow)
Corner attachment gives yaw stiffness and allows compact posts. It couples
yaw and tension balance, which limits the usable area near the edges.

### 2.3 Eight lines (Pro) vs four (Lite)
* Stiffness doubles: median minimum stiffness 33 N/mm (Pro) vs 17 N/mm (Lite).
* Robustness: in the Monte Carlo (A4 in simulation.md) a line went slack
  during the cut in 6 of 576 Pro runs vs 76 of 576 Lite runs (ball feet).
  After a line break the Pro moves 0.5-0.9 mm, the Lite 4.6-15 mm.
* Leveling: the Pro can shift the table reaction under the pod by about
  50-100 mm, which helps over a cut-out under one foot. It does **not** let
  the pod hang further over the sheet edge than the Lite (simulated); keep
  the support surface around the sheet (`check` enforces it).
* Recommendation: **build the Pro.** The Lite works with ball feet and
  modest cuts, but its margins are thin.

### 2.4 Post layout, line force and the loaded workspace
v0.1 quoted 97 % of the sheet at zero load. What matters is the area where
every line stays inside its tension window while resisting friction and
cutting force in any direction. Share of the full 2440 x 1220 sheet with
8 N cutting force, posts 400 mm out, t_max 80 N:

| | ball feet | skids |
|---|---|---|
| Pro | 97 % | 81 % |
| Lite | 89 % | 61 % |

Hence v0.2: posts 400 mm out (footprint about 3.24 x 2.02 m), ball feet by
default, t_max 80 N matched to the motor (the v0.1 90 N exceeded what 1.2 A
could hold). `opentether check` tests each job against the loaded workspace
in its actual motion directions.

### 2.5 Mirror-symmetric line routing
Pinwheel routing adds the pulley-radius offsets into a yaw bias; it loses
10 % of the sheet at v0.2 geometry (23 % at v0.1). Kept mirror-symmetric.

### 2.6 Flex and post compensation in the step generator
`kin_opentether.c` solves the tension distribution for every pose, deflects
the posts by their line pulls, and commands the unstretched line length that
yields those tensions. Matches the Python reference to 1e-6 mm. Cost: about
0.8 us per call for 8 lines with compliant posts (dev Mac; the CB1 is
slower, estimated up to about 1 s of CPU per second at 50 mm/s).

### 2.7 Yaw is free
The bit is on the yaw axis, so yaw does not move the cut. The firmware takes
yaw from a smooth map; the post-processor assumes the pod yaws freely while
sliding, which the per-foot friction model shows (2-5x lower edge error than
the v0.1 assumption).

### 2.8 Friction, cutting force and feed-forward
Klipper's kinematics only know positions, so `opentether post` shifts the
G-code XY by the predicted lag (friction plus cutting force from a chip-load
model for the RT0701C, direction set by its clockwise rotation; **the sign
must be checked on hardware**). Recommended starting cuts (6.35 mm 2-flute,
birch ply, speed dial 1 = 10k rpm): Pro 2000-3000 mm/min x up to 6 mm;
Lite on ball feet 2000 mm/min x 5 mm (simulation.md A7).

### 2.9 Calibration
The machine records payouts and tensions at 28 poses (7 x 4), each at two
pretension levels (15 and 45 N, 1 s averages), and solves for anchors, line
offsets, drum scales, the line stiffness EA (needs the two levels) and
optionally post compliance. Samples at one pose are tied. Three findings
shape the procedure:
* **Scale needs the tape.** From line lengths alone the overall scale is
  nearly unobservable; the GORDIX-style tape measurement of post distances
  fixes it (no tape: 2-5 mm shape error p95).
* **EA must be fitted.** With EA 20 % wrong and not fitted, shape error rises
  from about 0.2 to 1-3 mm. With the two-level fit, EA comes out within about
  3 % at 0.3 N load-cell noise.
* **Trim before every job.** A rest tension trim (`TETHER_TRIM`, run by
  `START_JOB`) matters: without it 141 of 576 simulated Pro runs had a line go
  slack; with it and the current calibration, 6.

### 2.10 Klipper
Klipper runs any number of steppers across several MCUs, reads load cells
natively, has input shaping, and its kinematics run on the host in C. Its
CNC gaps (G20, G54-G59, cutter compensation, canned cycles) are handled by
the post-processor and macros.

## 3. Predicted accuracy (Monte Carlo, simulation.md A4)

64 simulated machines x 9 places on the sheet per column, each machine with
random errors (EA +-30 %, friction, mass, cut force 0-20 N and direction,
router torque, anchor placement, drum scale drift, collar and stock height,
load-cell noise and bias, post stiffness 300-1000 N/mm), calibrated with the
v0.2 procedure, then cutting a 200 mm square and a circle through the
post-processor. Median / p95 over runs, mm:

| | Pro, ball feet | Pro, skids | Lite, ball feet | Lite, skids |
|---|---|---|---|---|
| square side length error | 0.14 / 0.38 | 0.14 / 0.40 | 0.24 / 0.93 | 0.25 / 1.00 |
| circle diameter error | 0.12 / 0.38 | 0.13 / 0.39 | 0.23 / 0.85 | 0.23 / 0.89 |
| part shape error (p95 per run) | 0.15 / 0.33 | 0.16 / 0.35 | 0.27 / 0.72 | 0.29 / 0.80 |
| path error incl. placement (p95 per run) | 0.52 / 1.18 | 0.54 / 1.21 | 0.75 / 1.77 | 0.76 / 1.89 |
| runs with a line below 1 N while cutting | 6 / 576 | 5 / 576 | 76 / 576 | 215 / 576 |

For comparison GORDIX states +-0.5 mm and Maslow 4 +-0.5 mm. The largest
remaining drivers are drum-scale drift, cutting-force size and direction,
and load-cell noise (A5): measure them first.

## 4. Setup and homing (what "homing" means here)

1. `TETHER_ZERO`: reel each line at reduced current until its terminal seats
   on the exit-pulley stop (absolute length).
2. `TETHER_DEPLOY`: pay out for hooking (fixed length or pull-to-extend).
3. Hook lower then upper lines; set collars with the gauge block.
4. `TETHER_TENSION`: take up slack, solve the pose, mark XY homed.
5. `TETHER_TAPE`: post-to-post distances, four sides and a diagonal.
6. `TETHER_CALIBRATE` (first time on a layout): 28 poses x 2 levels.
7. Jog the cross laser to the stock origin, `G92 X0 Y0`, `TOUCH_OFF_Z`.
8. `START_JOB` (runs `TETHER_TRIM`), cut.
9. Power loss: `TETHER_RESTORE` (router off, Z homed and raised first),
   then `TETHER_RESUME_JOB`.

## 5. What has to be proven on hardware (in this order)

1. **Winch module on the bench**: drum winding and the traverse stroke (open
   issue 2.1), belt tooth jump at 80 N (only 4.8 teeth in mesh on the 16T),
   follower tooth wear, zero seat.
2. **Line EA and creep**: 2 / 5 / 8 kg on 3 m for 24 h.
3. **Load cells**: three-roller sensor linear within 1 N from 5-80 N; noise
   after 1 s averaging (target <= 0.3 N); temperature drift.
4. **Drum scale drift** over full payout cycles (largest error driver).
5. **Friction** of ball feet and skids on your sheet; slot-crossing dips.
6. **Post stiffness** with a force gauge and dial indicator (target >= 500 N/mm).
7. **Safety chain**: E-stop kills router and motion, host-loss test, watchdog
   trip with a line unhooked at low tension (commissioning list in wiring.md).
8. **Calibration and test cuts**: examples/calibration_square.nc at 9 places;
   compare with section 3.
9. **Cutting force direction**: cut with feed-forward sign +-; keep the better one.

## 6. Roadmap

* Resolve the drum stroke packaging (2.1) from the bench results.
* Wrench feed-forward inside the kinematics (velocity-aware), so edge
  regions get the full compensation.
* Job-aware leveling targets (known cut-outs).
* Continuous tension trim while cutting (implemented, off by default).
* grblHAL/FluidNC port of the Lite for single-MCU builds.

## 7. Licences

Code and firmware GPL-3.0-or-later, hardware CERN-OHL-S-2.0, docs CC BY-SA
4.0 (`LICENSE`, `LICENSES/`). No MPCNC (CC BY-NC-SA), Maslow or GORDIX files
are used.
