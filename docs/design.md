# OpenTether design (v0.1)

OpenTether is an open, mostly printed CNC router in the GORDIX form factor:
one pod that sits on the stock and moves itself with lines to four corner
posts. Nothing in the setup is bigger than the pod and a bag of posts, so it
stores on a shelf and turns any flat surface plus a sheet into a 4 x 8 ft CNC.

Two builds share one pod, CAD, firmware and toolchain:

| | **Lite** | **Pro** |
|---|---|---|
| lines | 4 (one deck) | 8 (two decks, 80 mm apart) |
| controller | Manta M5P + CB1 + Pico | Manta M8P v2 + CB1 + EBB42 + Pico |
| pod mass (CAD estimate, with router) | 7.3 kg | 10.1 kg |
| parts cost, no router (bom/BOM.md) | about $530 | about $730 |
| upgrade path | add the upper deck later | |

Every number in this file comes from `sim/run_studies.py`
(`results/summary.json`) unless stated otherwise. All of it is simulation of
a machine that has not been built yet; see "What has to be proven on
hardware".

## 1. Architecture

```
          post (TL)                                   post (TR)
             o.                                       .o
               ' .  line (UHMWPE 1.5 mm)          . '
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

* **Pod** (280 x 328 x ~220 mm): base plate on four feet (UHMW skids or ball
  transfer units), one or two decks of four winch modules, a 50 mm Z axis in
  the middle carrying a 65 mm trim router (pen and laser plugs share the
  clamp), electronics bays on the left and right, dust shoe under the base.
* **Winch module** (per line): NEMA17 -> 12T:60T spur gears (5:1) -> printed
  helically grooved drum (r = 20.75 mm, 26 turns = 3.39 m) -> three-roller
  tension sensor on a 5 kg load cell -> fairlead -> vertical exit pulley at the
  pod corner. Holding torque at the drum supports about 90 N per line.
  Resolution is 0.008 mm of line per microstep.
* **Posts**: corner brackets clamp to the spoilboard and cantilever a 12 mm
  post 250 mm out in x and y from each stock corner. Collars set the line
  heights to stock thickness + 60 (+ 140). Lines hook to swivel rings, so their
  extension passes through the post axis.
* **Control**: Klipper on a CB1 with a custom `opentether` kinematics in C,
  load cells read by Klipper on a Pico, procedures in an `[opentether]`
  module. Host tools (`opentether` CLI) do calibration solving, G-code
  post-processing with load feed-forward, job checks and simulation.

## 2. Decisions and why

### 2.1 Lines on drums instead of belts on spools
GORDIX uses fiberglass belts; Maslow 4 uses steel-cored belts on spools and
measures length with an encoder on a toothed roller. On a stepper-driven
machine a spool's radius changes as the belt layers build up, which makes
the payout per step change with how much belt is on the spool. A single-layer
grooved drum keeps the radius constant, so payout is linear in steps. The
remaining fleet-angle effect (the departure point walks 52 mm along the drum)
is deterministic and in the model. UHMWPE braid is cheap, light, works on
16 mm pulleys and is stiffer than a 9 mm GT2 belt (assumed EA 45 kN vs about
25 kN measured for 9 mm fiberglass GT3). The kinematics keep a generic drum
model, so a belt-spool winch can be added by adding a buildup term.
*Risk:* UHMWPE creeps under sustained load; at 30 N on a 1.5 mm braid (about
1-2 % of break load) creep should be small but must be measured.

### 2.2 Lines at the pod corners (GORDIX) instead of at the bit (Maslow)
Corner attachment gives yaw stiffness against router reaction torque and
uneven friction, and it allows the compact cantilevered posts. The cost is
that yaw and tension balance couple: away from the centre the lines can only
balance with uneven tensions. That is what sets the workspace (2.4).

### 2.3 Eight lines (Pro) vs four (Lite)
* **Stiffness doubles.** Median minimum stiffness over the sheet: Pro
  40.5 N/mm, Lite 20.2 N/mm. Worst point: 12.0 vs 6.0 N/mm.
* **Coverage does not change** (97.0 % of the full sheet for both). Tension
  feasibility scales with the line count, so doubling the lines does not
  enlarge the area.
* **Leveling is new.** With two line heights the Pro can apply a pitch/roll
  moment at zero net force and move the table reaction under the pod by up to
  about 116 mm (x) / 64 mm (y) at the sheet centre and 56-65 mm near a corner.
  The Lite's shift is zero. So the Pro can stay level with part of its base
  hanging over the sheet edge or a cut-out. The GORDIX reviewer had to pack
  scrap around small parts to avoid exactly that (research.md).
  `tension_distribution(..., rows=LEVELING)` takes the target moment; the
  firmware currently commands zero moment (centred reaction). Driving it from
  the job's cut-out map is on the roadmap.

### 2.4 Post layout and line force
Usable fraction of the full 2440 x 1220 sheet (Pro, yaw 0):

| posts out | t_max 60 N | 90 N | 120 N |
|---|---|---|---|
| 150 mm | 68 % | 78 % | 80 % |
| 200 mm | 78 % | 85 % | 89 % |
| **250 mm** | 84 % | **96 %** | 98 % |
| 300 mm | 94 % | 99 % | 99.8 % |
| 400 mm | 99 % | 100 % | 100 % |

Chosen: posts 250 mm out, 90 N per line. That gives 96-97 % of the sheet; the
missing parts are the extreme corners. The `check` command rejects jobs that
reach them. Moving the posts to 300 mm gives 99 %; the bracket supports
either.

### 2.5 Mirror-symmetric line routing
Each line reaches its corner pulley running along x, and the four corners are
mirror images. A pinwheel routing (all lines wrapping clockwise) looks neater,
but the pulley-radius offsets then all add the same way, which creates a yaw
bias. Coverage drops from 97 % to 77 %.

### 2.6 Flex compensation and the tension distribution in the step generator
With position-controlled steppers on a redundant cable robot, pretension
pulls a purely geometric model off position (Klipper discourse, research.md).
`kin_opentether.c` solves the tension distribution (improved closed form,
3 or 5 wrench rows) for every pose and commands the **unstretched** length
that gives those tensions. With a correct model the pod lands on the target
with the planned tensions; tests check this to 1e-5 mm. Cost: 0.44 us per
step-generator call for 8 lines, 0.23 us for 4, measured on the dev Mac.

### 2.7 Yaw is a free coordinate
The bit is on the pod's yaw axis, so rotating the pod does not move the cut.
The firmware takes psi from a smooth yaw map that keeps every line inside its
tension window where yaw 0 would not. After smoothing it adds about one
percentage point of coverage. It is cheap, and it is all zero where it is not
needed.

### 2.8 Friction is the main error source; feed-forward fixes most of it
The pod slides on skids (mu 0.18 assumed) and lags its command by
K^-1 * mu * m * g. At the sheet centre the static lag is 0.44 mm (Pro) and
0.64 mm (Lite) in the soft direction; the p95 over the sheet is 1.3 / 1.9 mm.
Ball-transfer feet (mu 0.03) cut that to 0.07 / 0.11 mm but dip into cut
slots. Because friction opposes the direction of motion, which is known, the
post-processor shifts the G-code XY by the predicted lag (docs/toolchain.md).

Dynamic simulation, 200 mm square + 60 mm circle, 33 mm/s, 8 N cutting force,
contour error p95 (mm):

| | Pro centre | Pro near BL | Lite centre | Lite near BL |
|---|---|---|---|---|
| skids, no compensation | 0.19 | 0.61 | 0.33 | 0.95 |
| skids, feed-forward with friction 30 % and cut force 50 % wrong | 0.08 | 0.12 | 0.13 | 0.17 |
| ball feet, no compensation | 0.11 | 0.35 | 0.20 | 0.65 |
| ball feet, feed-forward (model wrong) | 0.04 | 0.09 | 0.08 | 0.20 |

The post-processor's XY-shift version (what Klipper can execute) reached
0.007 mm p95 on the centre test with an exact model and 64-89 % reduction
near the sheet edges (examples/README.md). Near the edges, x, y and yaw
couple, and an XY shift cannot set the yaw moment; a wrench input to the
kinematics would close that gap (roadmap).

### 2.9 Calibration: auto-calibrate shape, tape-measure scale
The machine measures payouts and tensions at a grid of poses and solves for
anchors, line offsets, per-drum scale and every pose
(Levenberg-Marquardt, numpy only, runs on the CB1). One finding drives the
setup procedure: **from line lengths alone the overall scale is nearly
unobservable** (lengths and anchors can grow together). The GORDIX-style tape
measurement of post distances fixes it.

Monte Carlo (8 trials, true anchors +-15 mm from nominal, drum radii
+-0.4 %), shape error p95 after zeroing on the stock / scale error:

| | Lite | Pro |
|---|---|---|
| 15 poses + tape (1 mm) | 0.63 mm / 125 ppm | 0.54 mm / 117 ppm |
| 28 poses + tape (1 mm) | 0.20 mm / 90 ppm | 0.27 mm / 148 ppm |
| 28 poses + tape (0.5 mm) | 0.16 mm / 53 ppm | 0.20 mm / 78 ppm |
| 28 poses, no tape | 1.53 mm / 1248 ppm | 2.84 mm / 2349 ppm |

So the default is 28 poses (7 x 4) plus tape. 100 ppm means 0.1 mm over 1 m.
A cut-and-measure scale check (examples/calibration_square.nc) can trim the
scale further.

### 2.10 Klipper as the motion stack
FluidNC (Maslow) and grblHAL cap the number of independent motors below
8 + Z for this kinematics. Klipper already has cable-robot heritage (`winch`),
runs any number of steppers across several MCUs with shared clocks, reads
load cells natively, has input shaping, and its kinematics run on the host
in C, where an 8-line tension solve per step is cheap. Its CNC gaps are G20,
G54-G59, cutter compensation and canned cycles. The host post-processor and
macros fill them: units are converted, G54 is ignored with a notice and the
work origin comes from G92, and cutter compensation and canned cycles are
rejected.

## 3. Setup and homing model (what "homing" means here)

There are no end stops in XY. The sequence (firmware README, operation.md):

1. **Zero**: `TETHER_ZERO` reels each line until its terminal seats on the
   exit-pulley stop (tension jump), which gives an absolute length per line.
2. **Deploy**: `TETHER_DEPLOY` pays out lines for hooking, either a fixed
   length or pull-to-extend (the winch follows your pull).
3. **Hook** lower then upper lines on the posts; set collars with the gauge.
4. **Tension**: `TETHER_TENSION` takes up slack, brings the mean tension to
   t_ref, solves the pose and marks XY homed.
5. **Tape**: enter BL-BR, BR-TR, TR-TL, TL-BL and a diagonal
   (`TETHER_TAPE`).
6. **Calibrate**: `TETHER_CALIBRATE` runs 28 poses (7 x 4; duration not yet measured on hardware) and
   writes the result to the machine file. It only needs repeating when the
   posts move.
7. **Work zero**: jog the cross laser to the stock corner, `G92 X0 Y0`; touch
   off Z with the plate.
8. **Power loss mid-job**: `TETHER_RESTORE` re-tensions, takes a few small
   poses and re-solves only the line offsets with the anchors known. Then the
   job resumes.

## 4. What has to be proven on hardware (validation plan)

1. **Line EA and creep**: hang 2 / 5 / 8 kg on 3 m of line and log stretch
   for 24 h. Feeds `EA_N`.
2. **Drum winding**: 26 turns wind and unwind in the groove without jumping
   under 10-90 N; fleet model error < 0.05 mm over full payout (dial
   indicator on the terminal).
3. **Load cell sensor**: three-roller sensor linear within 1 N from 5-90 N,
   with temperature drift checked.
4. **Friction**: pull the pod with a force gauge on plywood and MDF, with
   skids and ball feet, and fit mu. Measure slot-crossing dips.
5. **Stiffness**: push the tensioned pod at the centre and corners with a
   force gauge and dial indicator; compare with `results/workspace_pro.png`.
6. **Calibration**: run TETHER_CALIBRATE, cut examples/calibration_square.nc
   at 9 places on a sheet, and measure. The target is the simulated
   0.2-0.3 mm p95 shape error and < 150 ppm scale.
7. **Cutting**: 6.35 mm 2-flute in 18 mm birch ply, 3 mm DOC, 2000 mm/min,
   with and without feed-forward; measure profile errors, check line tensions
   stay in 8-90 N, and check for chatter (input shaper on the pod, ADXL345 on
   the EBB42).
8. **Pro leveling**: drive the pod 100 mm over the sheet edge with leveling on
   and off.

## 5. Roadmap after v0.1

* Wrench feed-forward inside the kinematics (velocity-aware), so edge regions
  get the full compensation, not just the XY shift.
* Job-aware leveling targets (known cut-outs).
* Belt-spool winch option with buildup compensation.
* Camera fiducials for stock registration; GORDIX-Studio-like image-to-path
  in the web UI.
* grblHAL/FluidNC port of the 4-line Lite for single-MCU builds.

## 6. Licences

Software and firmware: GPL-3.0-or-later (the Klipper module must be GPLv3).
Hardware (CAD, BOM): CERN-OHL-S-2.0. Docs: CC BY-SA 4.0. No MPCNC (CC BY-NC-SA)
or Maslow files are used.
