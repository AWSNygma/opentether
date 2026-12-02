# Building and operating OpenTether

## 1. Build overview

1. **Print** the parts for your variant: `cad/parts.md` lists quantity,
   material (PETG/ASA), orientation and the hardware each part takes. Build
   the files with `.venv/bin/python cad/build.py --variant pro` (STL/STEP in
   `cad/build/`).
2. **Buy** the hardware: `bom/BOM.md` (about $730 Pro / $530 Lite without the
   router).
3. **Bench-test one winch module first** (section 5) before printing all
   eight.
4. Assemble: base quadrants + keys -> feet -> lower deck winch modules ->
   (upper deck) -> Z rods, carriage, Z top plate -> electronics bays -> covers
   and handle -> dust shoe. Wind 3.5 m of line onto each drum with the anchor
   knot in the inner pocket and the terminal on the free end.
5. Wire per `firmware/klipper/config/opentether-*.cfg` (pin comments cite the
   board docs). The E-stop's first NC contact breaks the router mains
   directly; the second goes to Klipper.
6. Install software (section 3).

## 2. Safety

* The router is a hand tool used unattended; stay within reach of the E-stop.
* Lines are under up to 90 N. Wear eye protection when hooking or unhooking,
  and never cut through or across a line. The load-cell watchdog pauses the
  job when a line goes slack or overloads, but it cannot stop a released line
  from whipping.
* The laser module is open-frame: use the right wavelength goggles and
  ventilation, and keep people and pets out.
* Dust: run a vacuum on the 38 mm port; MDF dust needs a fine filter.

## 3. Software install (on the CB1 / Pi running Klipper)

```sh
git clone <this repo> ~/opentether
~/opentether/firmware/klipper/install.sh ~/klipper ~/klippy-env
python3 -m opentether.cli export --machine pro -o ~/printer_data/config/opentether_machine.json --yaw-map
cp ~/opentether/firmware/klipper/config/{opentether-pro.cfg,macros.cfg} ~/printer_data/config/
# printer.cfg:  [include opentether-pro.cfg]   then fill in serial / canbus_uuid
```

On your desktop: `pip install -e .[sim]` gives the `opentether` CLI for
checking, post-processing and simulating jobs.

## 4. Setting up on a sheet (every session)

| step | what you do | command |
|---|---|---|
| 1 | Clamp the four corner brackets to the spoilboard corners (posts point outward). The layout does not need to be square. | |
| 2 | Lay the stock; set each post's collars with the height gauge block for your stock thickness. | `TETHER_SET_STOCK THICKNESS=18` |
| 3 | Put the pod near the middle of the stock, power on. | |
| 4 | Zero the lines (terminals seat on their stops). | `TETHER_ZERO` |
| 5 | Pay out and hook the lower lines, then the upper lines (Pro). Pull-to-extend lets you just pull each line to its post. | `TETHER_DEPLOY LINE=ALL PULL_TO_EXTEND=1` |
| 6 | Tension. XY is now homed. | `TETHER_TENSION` |
| 7 | First time on this layout: tape-measure post-to-post (axis to axis) on four sides and one diagonal, to the nearest 0.5-1 mm. | `TETHER_TAPE BL_BR=2940 BR_TR=1720 TR_TL=2940 TL_BL=1720 BL_TR=3406` |
| 8 | First time on this layout: auto-calibrate (28 poses). Keep the area clear. | `TETHER_CALIBRATE` |
| 9 | Home Z, fit the bit, jog the cross laser to the stock origin, set XY zero, touch off Z with the plate. | `G28 Z`, jog, `G92 X0 Y0`, `TOUCH_OFF_Z` |
| 10 | Check and post-process the job on your desktop, upload, run. | `opentether check job.nc ...`, `opentether post job.nc -o job.gcode ...` |

`SETUP_WIZARD` walks through steps 4-8 with prompts in Mainsail/Fluidd.
Once calibrated, keep the brackets in place (or mark their positions) and
the next session only needs steps 3-6 and 9-10.

After a power loss mid-job: leave everything hooked, power on, run
`TETHER_RESTORE`, then resume from the last completed line.

## 5. Bench tests for the first winch module

Do these before printing the rest. They check the assumptions the
simulations rest on (docs/design.md section 4).

1. **Line stiffness**: fix 3.0 m of line, hang 2, 5 and 8 kg, measure the
   elongation. EA = F * L / dL. Put the value in `tether.EA_N`.
2. **Drum scale**: with the module clamped to a bench, `TETHER_DEPLOY
   LINE=bl_lo LENGTH=2000` against a steel tape. The ratio sets a first value
   for the drum scale before auto-calibration.
3. **Load cell**: hang known weights over a pulley through the sensor,
   then run `LOAD_CELL_CALIBRATE` and check linearity.
4. **Winding**: run 50 full deploy/retract cycles under a 5 kg weight, and
   watch for the line jumping a groove.

## 6. Jobs: CAM settings in short

* Output **grbl, mm** (inch is converted, but mm avoids surprises), absolute,
  arcs allowed, no cutter compensation, no canned cycles.
* Origin at the stock corner you will jog to; Z0 at the stock top.
* Start at about 2000 mm/min, 3 mm DOC, 6.35 mm 2-flute in plywood; use tabs.
* Keep the toolpath at least about 60 mm inside the sheet corners
  (`opentether check` tells you exactly what is reachable).
* Details per CAM package are in `docs/toolchain.md`.
