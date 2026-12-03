# OpenTether wiring (Pro and Lite)

This is the wiring the firmware configs (`firmware/klipper/config/`) assume:
mains, E-stop, router switching, 24 V, the boards, load cells, motors,
lasers, grounding, strain relief, and a commissioning checklist. Review
finding G-1 (no wiring diagram), S-1 (E-stop not connected), S-2 (outputs
without host-loss timeout) and F-8 (laser logic on 24 V outputs) are
addressed here.

Mains wiring must be done or checked by a qualified person and must follow
local rules (IEC 60204-1 / NFPA 79 principles, your national wiring code).
Feed the machine from a socket with an RCD / GFCI (30 mA). Nothing here has
been built or measured yet; the commissioning checklist at the end is the
gate before the first cut.

Router: **Makita RT0701C** (710 W, double insulated (class II), no PE pin,
soft start, no brake, speed dial 1-6). Its own on/off switch is locked ON;
the machine switches its mains. That is why the router must never restart by
itself: after an E-stop or a mains loss only a deliberate START press may
re-enable it.

## 1. Layout: control box, umbilical, pod

```
   wall socket (RCD/GFCI)
          |
 +--------+---------------------------------------------+
 | CONTROL BOX (stationary, at the sheet edge,          |
 | metal or class II enclosure, all mains lives here)   |
 |                                                      |
 |  IEC inlet + fuse + main switch                      |
 |  24 V PSU                                            |
 |  NVR contactor (24 V DC coil) + START / STOP buttons |
 |  router SSR (on heatsink)                            |
 |  router socket                                       |
 |  E-STOP mushroom (2 NC contacts)                     |
 |  dust collector relay (optional)                     |
 |  24 V fuse block, PE star point                      |
 +---+----------+-------------+-------------------------+
     |          |             |
     | router   | 24 V power  | control cable (signals)
     | cord     | + PE        | SSR, dust relay, E-stop contact 2
     |          |             |
  ===+==========+=============+====  umbilical, hung from above
     |          |             |      (boom or ceiling retractor over
     |          |             |       the sheet centre), + dust hose
 +---+----------+-------------+-------------------------+
 | POD (SELV/PELV 24 V only; the router's own cord is   |
 | the only mains conductor and it is double insulated) |
 |                                                      |
 |  Manta board + CB1, Pico + HX711s, motors,           |
 |  (Pro) EBB42 on the Z carriage over CAN              |
 |  router in the 65 mm clamp                           |
 +------------------------------------------------------+
```

Rules:

- No mains on the pod except the router's own cord. No mains through
  GX12/GX16 (aviation) connectors or any other low-voltage connector, ever.
- The E-stop sits on the control box, where the operator stands. A second
  E-stop on the pod or a pendant is fine: wire its two contacts in series
  with the box E-stop's contacts (both circuits are 24 V, see section 2).
- 24 V and signals may use GX16 connectors (different pin counts for power
  and signals so they cannot be swapped).

## 2. Mains and the E-stop chain

Values for 230 V; 120 V values in brackets.

```
 Mains (L, N, PE from the inlet):

 L  ──[inlet]──[F1 T6.3A (T10A)]──[S1]──┬──[F2 T2A (T4A)]────────── PSU L
 N  ──[inlet]─────────────────────[S1]──┼──┬────────────────────────── PSU N
 PE ──[inlet]── PE star point           │  │                           PSU PE ── PE star
                                        │  │
                                        │  │   K1 = NVR contactor main contacts
                                        └──┼──[K1]──[SSR load L1-L2]── router socket L
                                           └──[K1]──────────────────── router socket N
                                     PE star ───────────────────────── router socket PE

 PSU +24 V / 0 V: to section 3.  0 V is bonded to PE at the PSU only (PELV).
 PE star point: enclosure, door, DIN rail, PSU PE, sockets, cable shields,
 and the PE conductor in the umbilical to the pod frame stud.

 K1 coil circuit (24 V DC, fused F10 1 A):

   +24V ─[F10 1A]─[ESTOP-1 NC]─[ESTOP pod/pendant NC, optional]─[STOP NC]─┬─[START NO]─┬─ K1 coil A1
                                                                           └─[K1 13-14]─┘       A2 ─ 0V
                                                                             (aux NO, self-hold)
   +24V ───────── K1 aux 23-24 (NO) ──> laser enable relay K2 coil (only if a laser is fitted)

 E-stop contact 2 (to Klipper, separate contact block on the same mushroom):

   MCU input ──[ESTOP-2 NC]── GND        (Pro: Manta M1-STOP PF4, Lite: M5P X-STOP PD3;
                                         estop_pin: ^PF4 / ^PD3 = internal pull-up)
```

How it behaves:

- START pulls K1 in, and its aux contact 13-14 holds it. The SSR (controlled
  by Klipper, M3/M5) then switches the router.
- Pressing an E-stop opens the coil circuit: K1 drops out and cuts L and N to
  the SSR and router within one contactor drop-out time (~10-20 ms), with no
  software involved. Twisting the E-stop out does nothing until START is
  pressed again (no-volt release).
- Mains loss: the PSU output collapses (hold-up ~20 ms), K1 drops out. When
  mains returns the router stays off until START.
- ESTOP-2 opens the MCU input. `[opentether] estop_pin` sees it and calls an
  emergency stop (MCU shutdown): motion stops, every motor and output is
  disabled. A broken wire in that loop has the same effect. Klipper has no
  MCU-side path that does this without the host, so motion stopping depends
  on klippy running. The router does not: K1 drops on its own.
- Host dies (klippy crash, CB1 hang): `[pwm_tool router]` has
  `maximum_mcu_duration: 2.0`, so the MCU shuts down and the SSR input drops
  within about 2 s.
- SSRs usually fail shorted. K1 is the independent second switching element,
  so a shorted SSR still cannot keep the router on after an E-stop.

Optional, stronger stop: a third NC contact (or a relay driven by the coil
circuit) can cut the motor supply (Manta motor power input) so motion stops
even with a hung host. The effect on the lines is the same as an MCU
shutdown: the motors are unpowered and tensioned lines backdrive (see
firmware/klipper/README.md, "What an MCU shutdown does"). Klipper then
reports driver errors; FIRMWARE_RESTART and TETHER_RESTORE recover.

Parts (examples, check ratings for your mains):

| item | rating |
|---|---|
| IEC C14 inlet with fuse drawer and 2-pole switch | 10 A, fuse 5x20 mm T6.3A (230 V) / T10A (120 V) |
| K1 contactor, 2 or 3 pole | >= 9 A AC-3, 24 V DC coil, 1 NO aux (self-hold) + 1 NO aux (laser) |
| START (NO, green, flush) / STOP (NC, red) | 22 mm, 24 V |
| E-stop | 40 mm mushroom, push-to-lock, twist-to-release, 2 NC contact blocks, yellow enclosure |
| SSR | zero-cross, >= 25 A, 3-32 V DC input, on a heatsink (Omron G3NA-225B or equivalent) |
| router socket | panel socket for your region, >= 10 A |
| PSU | 24 V; Lite 150 W, Pro 240-350 W (8 motors at 1.5 A run continuously, ~80 W at rest) |
| dust collector relay | contact rated for the vacuum motor (>= 16 A AC-15), 24 V coil with flyback diode, on its own socket and fuse, never on the router branch |

## 3. 24 V distribution and fusing

```
 PSU +24V ──┬─[F11 10A]── umbilical 24 V (2 x 1.5 mm2 + PE 1.5 mm2) ── pod: Manta power input
            │                                                             (motors + board; the
            │                                                              Manta's own fuses follow)
            ├─[F12 3A]─── Pro: Manta -> EBB42 over the CAN cable (24 V, GND, CAN-H, CAN-L)
            │             (taken from the Manta's CAN/power header on the pod)
            ├─[F10 1A]─── K1 coil circuit (section 2)
            ├─[F13 5A]─── K2 laser relay contact -> key switch -> interlock -> laser V+ (if fitted)
            └─[F14 1A]─── dust relay coil supply (switched low-side by the Manta, section 4)
 PSU 0V ─────── common 0 V, bonded to PE at the PSU terminal only
```

Blade fuses in a DIN fuse block next to the PSU. Fuse values protect the
wiring, so size them to the smallest wire on that circuit.

Wire gauges:

| circuit | gauge |
|---|---|
| mains in the box | 1.0 mm2 (230 V) / 16 AWG (120 V), H07V-K / MTW with ferrules; PE green-yellow, same size |
| router cord | the RT0701C's own cord; extension only as one piece of rubber cable H05RN-F 3G1.0 / SJOOW 16/3, no splices |
| 24 V to the pod (<= 5 m) | 2 x 1.5 mm2 (16 AWG) + PE 1.5 mm2; drop at 6 A about 0.7 V |
| EBB42 CAN cable | 4-core: 2 x 0.5 mm2 power + twisted pair 0.25 mm2 for CAN-H/CAN-L |
| motors | 4 x 0.25-0.5 mm2 (22-20 AWG), twisted pairs per coil, <= 1 m |
| control cable (umbilical) | 6 x 0.5 mm2 shielded (LiYCY), shield to PE at the box end only |
| HX711 / load cells / switches | 0.14-0.25 mm2, cell leads twisted, as short as possible |

## 4. Boards and signals

### Pro: Manta M8P v2.0 + CB1, EBB42 v1.2 (CAN), Pico

```
                       ┌────────────────────── Manta M8P v2.0 (+ CB1) ──────────────────────┐
 24 V from umbilical ─>│ POWER in                                                            │
                       │ Motor1 bl_lo  Motor2 br_lo  Motor3 tr_lo  Motor4 tl_lo              │──> 8 x NEMA17 17HS19-2004S1
                       │ Motor5 bl_hi  Motor6 br_hi  Motor7 tr_hi  Motor8 tl_hi   (1.5 A)    │    (2 m max, heatsinks on drivers)
                       │ HE0  (PA0)  + / - ──> control cable ──> SSR DC input + / -         │
                       │ FAN0 (PF7)  driver cooling fan 24 V   ([controller_fan drivers])   │
                       │ FAN1 (PF9)  - ──> control cable ──> dust relay coil - (coil + from F14)
                       │ M1-STOP (PF4) signal + GND ──> control cable ──> ESTOP-2 NC          │
                       │             (remove the Motor1 DIAG jumper)                         │
                       │ USB-A ──> Pico (USB)                                                 │
                       │ CAN (H, L, 24 V, GND) ──> EBB42  (120 ohm termination at both ends) │
                       └──────────────────────────────────────────────────────────────────────┘

                       ┌────────────── EBB42 v1.2 on the Z carriage ──────────────┐
                       │ Motor     Z stepper (T8x8, 0.65 A)                       │
                       │ PB3       Z top switch, NC to GND ("^ebb:PB3")           │
                       │ PB4       touch plate (plate to PB4, clip on the bit to GND, "^!ebb:PB4")
                       │ FAN1 (PA0)  "-" only ──> cross laser -   (cross laser + to 5 V)
                       │ RGB/BLTouch header 5 V, GND ──> cross laser +, laser TTL buffer
                       │ PB9 (BLTouch servo pin, TIM4 PWM) ──> 74AHCT1G125 ──> laser TTL
                       │ ADXL345 on board (resonance tests)                       │
                       └──────────────────────────────────────────────────────────┘
```

The Manta is flashed as a USB-to-CAN bridge (or use a U2C) so the CB1 sees
`can0`; set the EBB42's `canbus_uuid` in the cfg. CAN needs exactly two
120 ohm terminations, one at each end of the bus (jumpers on both boards).

### Lite: Manta M5P + CB1, Pico

```
                       ┌──────────────────────── Manta M5P (+ CB1) ─────────────────────────┐
 24 V from umbilical ─>│ POWER in (check that the HB output is powered on your board)       │
                       │ X bl_lo   Y br_lo   E0 tr_lo   E1 tl_lo      (1.5 A)               │──> 4 x NEMA17
                       │ Z  Z stepper (0.65 A)                                              │
                       │ HE0 (PC5)  + / - ──> control cable ──> SSR DC input + / -         │
                       │ FAN0 (PA4) "-" only ──> cross laser -   (cross laser + to 5 V)      │
                       │ FAN1 (PA3) "-" ──> control cable ──> dust relay coil -             │
                       │ HB  (PA5)  driver cooling fan 24 V   ([controller_fan drivers])    │
                       │ X-STOP (PD3) signal + GND ──> control cable ──> ESTOP-2 NC          │
                       │             (remove the X driver DIAG jumper)                      │
                       │ Z-STOP (PC3) Z top switch, NC to GND                               │
                       │ PROBE  (PC15) touch plate (plate to PC15, clip on the bit to GND)  │
                       │ EXP1 pin 8 (PB6, TIM4 PWM) ──> 74AHCT1G125 ──> laser TTL           │
                       │ EXP1 pin 10 (5 V), pin 9 (GND) ──> buffer and cross laser +       │
                       │ USB-A ──> Pico                                                      │
                       └─────────────────────────────────────────────────────────────────────┘
```

### Load cells: Pico + HX711 (both variants)

```
  Pico 3V3(OUT, pin 36) ──┬── VCC of every HX711 (3.3 V: the RP2040 pins are not 5 V tolerant)
  Pico GND ───────────────┴── GND of every HX711

  line    HX711 SCK   HX711 DOUT       load cell (4-wire)          HX711
  bl_lo   gpio2       gpio3            red    E+  ───────────────── E+
  br_lo   gpio4       gpio5            black  E-  ───────────────── E-
  tr_lo   gpio6       gpio7            green  A+  ───────────────── A+   (swap A+/A- if the
  tl_lo   gpio8       gpio9            white  A-  ───────────────── A-    reading drops under tension)
  bl_hi   gpio10      gpio11   (Pro)
  br_hi   gpio12      gpio13   (Pro)
  tr_hi   gpio14      gpio15   (Pro)
  tl_hi   gpio16      gpio17   (Pro)
```

- RATE pin of every HX711 to VCC (80 SPS). Many modules tie it to GND
  (10 SPS): lift the pin or cut the trace. The watchdog timings assume 80 SPS.
- Mount each HX711 at its sensor module, keep the cell leads short and
  twisted; run SCK/DOUT/VCC/GND to the Pico as a twisted bundle under 0.5 m.
- Colour codes vary between cell makers; go by the cell's datasheet.

### Lasers

Cross-line alignment laser (5 V, ~30-50 mA): + to a 5 V pin (board header,
or a small 24-to-5 V buck), - to the fan output's "-" terminal. The fan
MOSFET switches the return. Never connect the 24 V fan "+" to a 5 V module.
If your board has a fan-voltage jumper set to 5 V, a normal two-wire
connection to that header also works.

Diode laser module (optional, instead of the router):

```
  MCU pin (Pro: EBB42 PB9, Lite: M5P PB6, 3.3 V)
        │
        ├──[10 k to GND]           (off while the MCU boots)
        ▼
   74AHCT1G125 (VCC 5 V, OE to GND) ── Y ──┬── laser TTL/PWM in
                                           └──[10 k to GND]
  laser GND ───── 0 V (common with the board)

  laser V+ (12 or 24 V, per module) <── key switch <── enclosure interlock (closed = safe)
                                    <── K2 relay contact (energised only while K1 is latched)
                                    <── F13 5 A <── PSU (or a separate 12 V PSU with its own fuse)
```

The TTL input wants 0-5 V logic. A heater or fan output is a 24 V low-side
switch and either destroys the input or gives an inverted, floating signal
(review F-8). Klipper drives the pin as `[pwm_tool laser_pwm]` with
`hardware_pwm: True` and `maximum_mcu_duration: 2.0`. Class 4 beam: use an
enclosure or skirt with the interlock, the key switch and goggles for the
wavelength (review S-6).

## 5. Grounding and earthing

- One PE star point in the control box. Connect to it: the inlet PE, the
  enclosure and door (if metal), the DIN rail, the PSU PE terminal, the
  router socket PE, the dust collector socket PE, the cable shields (box end
  only) and the umbilical PE conductor.
- The 24 V system is PELV: bond PSU 0 V to PE at the PSU, at that one point
  only. Do not bond 0 V to PE again on the pod.
- On the pod, run the umbilical PE conductor to a frame stud and bond every
  exposed metal part to it with green-yellow 1.5 mm2: aluminium plates, metal
  motor plates, the Z carriage frame, the router clamp. The RT0701C itself is
  class II and has no PE; the bond protects against a damaged cord
  energising the pod frame and drains static.
- Dust hose: use hose with a helix wire and connect the wire to PE at the
  collector end (dry wood dust charges plastic hose; discharges into the
  electronics otherwise).
- Touch plate: plate to the probe input, the clip on the bit to board GND.
  With the router class II, the bit is isolated from mains; the clip is the
  only connection.

## 6. Strain relief and the umbilical

- The umbilical carries the router cord, the 24 V + PE cable, the control
  cable and the dust hose. Hang it from above (a boom or a ceiling
  retractor near the sheet centre) so it never drags across the work or the
  lines and pulls the pod as little as possible. Its pull is a few newtons
  that the firmware cannot feed forward (review P-3).
- Strain relief at both ends: cable glands at the box; on the pod a clamp
  bar or P-clips on the frame that take any pull before a connector or
  terminal does. Leave a drip/service loop between the clamp and the board.
- The router cord: clamp it on the pod next to the router so a pull on the
  umbilical cannot reach the router's cord entry; protect it with a sleeve
  where it passes the frame edge.
- Inside the box: ferrules on every stranded wire, mains and 24 V in
  separate ducts, the SSR on its heatsink with clearance, terminal covers on
  everything at mains potential.
- Motor and load-cell cables on the pod: away from the moving lines and the
  drums; secure them every 100 mm.

## 7. Commissioning checklist

Do these in order, with the router unplugged until step 9 says otherwise.
Use a lamp (or a mains test lamp) plugged into the router socket as a
stand-in. Record the results.

1. **Mains, power off.** PE continuity from the inlet PE pin to: enclosure,
   router socket PE, the pod frame stud (through the umbilical), each bonded
   pod part. Below 0.3 ohm (or your code's limit). Insulation resistance test
   of the mains circuits by a qualified person. Check the fuse values.
2. **24 V.** Power on with the boards disconnected: 24 V at the Manta input
   and the EBB42 (Pro) with the right polarity; each blade fuse feeds only
   its circuit. 0 V to PE measures 0 ohm at the PSU only (disconnect the bond
   and check there is no second bond on the pod).
3. **Contactor and NVR.** Press START: K1 pulls in and holds. Press STOP: it
   drops. Press START, then switch S1 off and on: K1 stays out. Press START,
   press the E-stop: K1 drops. Twist the E-stop out: K1 stays out until
   START.
4. **E-stop to Klipper.** Klipper running, `TETHER_STATUS` shows "E-stop
   (..): released". Press the E-stop: klippy shuts down with "E-stop pressed".
   `FIRMWARE_RESTART` with the E-stop still pressed: it shuts down again.
   Unplug the contact-2 wire with the E-stop released: shutdown (broken-wire
   test).
5. **E-stop kills router and motion.** START, `M3`: the lamp lights. Jog the
   pod (lines unhooked, motors enabled) and press the E-stop during the move:
   the lamp goes out and the motors are disabled at once. Repeat with
   `M5` / `M3` to check the SSR alone switches the lamp.
6. **Host loss.** START, `M3` (lamp on), then stop klippy hard
   (`sudo kill -STOP $(pgrep -f klippy.py)`): the lamp goes out within about
   2 s (MCU shutdown from `maximum_mcu_duration`). `kill -CONT`, then
   `FIRMWARE_RESTART`.
7. **Line directions.** Lines unhooked. For each line,
   `TETHER_DEPLOY LINE=<name> LENGTH=20` must pay out 20 mm (measure). If it
   reels in, flip `!` on that `dir_pin`.
8. **Load cells.** `TETHER_STATUS` shows data on every line (no stale trip).
   Hang a known weight on each line through its sensor (e.g. 5 kg): the
   reading rises (positive) by about 49 N. If it drops, swap A+/A- on that
   HX711. Calibrate each cell (`LOAD_CELL_CALIBRATE LOAD_CELL=<name>`, then
   SAVE_CONFIG while the lines are released; SAVE_CONFIG asks for CONFIRM=1
   while they are tensioned). Check the sample rate is 80 SPS.
   Pull a DOUT wire off one HX711: the watchdog trips (stale or dropouts).
9. **Z and touch plate.** `G28 Z` triggers the top switch. Measure the
   bit-tip height at the switch and set `position_endstop` / `position_max`,
   `position_min = position_endstop - 49`. Move slowly to `position_min`:
   no contact with the bottom stop. `TOUCH_OFF_Z` with the clip on the bit
   stops on the plate.
10. **Zero, deploy, tension.** `TETHER_ZERO` (it lowers the motor current;
    each line reports a seat stiffness near 450 N/mm). Hook the lines,
    `TETHER_TENSION`, then `TETHER_STATUS`: planned and measured tensions
    agree within a few N. Feel the driver heatsinks and motors after
    30 minutes tensioned at rest (drivers and motors well below 80 C; the
    motor mounts must not soften).
11. **Watchdog trip test, line unhooked at low tension.** Router unplugged,
    bit raised, everyone outside the line planes, eye protection. Run a slow
    air move from a file (virtual_sdcard, e.g. a 300 mm line at F600) and
    unhook one line by hand at its post. The watchdog trips "slack" and
    pauses the job. Check in klippy.log that the trip came about 0.1-0.25 s
    after the tension dropped. Repeat with the lamp in the router socket and
    `M3` in the file: the lamp goes out and klippy shuts down (router on ->
    shutdown). Then `TETHER_SAFETY RESET=1`, rehook, `TETHER_HOME`.
12. **Restore and resume.** With a short air job running, switch S1 off.
    Power on, `FIRMWARE_RESTART`, `G28 Z`, `TETHER_RESTORE`,
    `TETHER_RESUME_JOB` (read the plan), `TETHER_RESUME_JOB CONFIRM=1`.
    Check where the job continues and how far the pod is off (expect up
    to ~1 mm).
13. **Router.** Router lock-on switch ON, speed dial set (docs/simulation.md
    section 7: dial 1-2 for 2000-3000 mm/min in ply), plug it in, START,
    `M3` / `M5`. Only then cut.
