"""Optional end-to-end test: real Klipper in batch mode with the OpenTether
kinematics (install.sh applied to a copy of third_party/klipper), MCU =
STM32H723 data dictionary.  Decodes the generated step commands and
compares the stepper positions at every stop with the Python reference.

Skipped (with the reason) when the prerequisites are missing: Klipper
checkout, arm-none-eabi-gcc, klippy's Python modules.  Set
OPENTETHER_SKIP_BATCH=1 to skip explicitly.
"""
import json
import math
import os
import sys
from pathlib import Path

import numpy as np
import pytest

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO / "firmware" / "klipper" / "test"))

import batchrun  # noqa: E402
from opentether import kinematics as K  # noqa: E402
from opentether import statics as S  # noqa: E402
from opentether.export import machine_from_json  # noqa: E402

START = (1470.0, 860.0)
WAYPOINTS = [(1600.0, 900.0), (1300.0, 700.0), (1000.0, 1100.0), (2000.0, 500.0),
             (2200.0, 700.0), (700.0, 600.0), (2300.0, 1200.0), (1800.0, 1000.0)]


@pytest.fixture(scope="module")
def batch():
    if os.environ.get("OPENTETHER_SKIP_BATCH"):
        pytest.skip("OPENTETHER_SKIP_BATCH set")
    try:
        batchrun.check_prereqs()
    except batchrun.Unavailable as e:
        pytest.skip(str(e))
    kdir = batchrun.prepare_klipper()
    batchrun.build_host_chelper(kdir)
    dic = batchrun.build_dictionary(kdir)
    # In batch mode steps are generated lazily and klippy exits before the
    # flush timer catches up; SET_STEPPER_ENABLE flushes step generation
    # (toolhead.flush_step_generation) without touching positions, so the
    # GET_POSITION after it reports the steps generated up to that stop.
    stop = ["G4 P800", "SET_STEPPER_ENABLE STEPPER=stepper_z ENABLE=1", "GET_POSITION"]
    lines = ["SET_KINEMATIC_POSITION X=%.3f Y=%.3f Z=50" % START] + stop
    for i, (x, y) in enumerate(WAYPOINTS):
        if i == 4:      # one arc segment (gcode_arcs), ends exactly on the waypoint
            lines.append("G2 X%.3f Y%.3f I100 J100 F6000" % (x, y))
        else:
            lines.append("G1 X%.3f Y%.3f F%d" % (x, y, 3000 if i % 2 else 6000))
        lines += stop
    lines += ["G1 Z40 F600"] + stop + ["TETHER_STATUS"]
    # single-line moves through LineMover (force_move style, own trapqs)
    lines += ["TETHER_DEPLOY LINE=bl_lo,tr_hi LENGTH=20"] + stop[1:] + ["TETHER_STATUS"]
    gcode = batchrun.BUILD / "batch-moves.gcode"
    gcode.write_text("\n".join(lines) + "\n")
    cfg = REPO / "firmware" / "klipper" / "test" / "batch" / "opentether-batch.cfg"
    text, log = batchrun.run_batch(cfg, gcode, dic, kdir, tag="pro")
    with open(dic) as fh:
        freq = float(json.load(fh)["config"]["CLOCK_FREQ"])
    # second run: a move through the BL post must be refused (klippy batch
    # mode exits with an error status on the first G-code error)
    bad = batchrun.BUILD / "batch-out-of-bounds.gcode"
    bad.write_text("SET_KINEMATIC_POSITION X=1470 Y=860 Z=50\nG1 X1500 Y800 F3000\n"
                   "G1 X100 Y100\n")
    _, badlog = batchrun.run_batch(cfg, bad, dic, kdir, tag="oob", expect_fail=True)
    return text, log, freq, badlog


def ik_positions(d, x, y):
    """Python reference IK incl. post compliance (commanded_unstretched)."""
    m, off, sc, ym = machine_from_json(d)
    pose = (x, y, ym(x, y))
    L0, _ = S.commanded_unstretched(m, pose, rows=d["rows"])
    return np.array([K.drum_angle(m, q) for q in (L0 - off) / sc]) * m.winch.drum_radius


def _reference(d):
    base = ik_positions(d, *START)
    step_dist = 2 * math.pi * d["winch"]["drum_radius"] / (200 * 16 * d["winch"]["gear_ratio"])
    return [(ik_positions(d, x, y) - base) / step_dist for x, y in WAYPOINTS], step_dist


NAMES = ["bl_lo", "br_lo", "tr_lo", "tl_lo", "bl_hi", "br_hi", "tr_hi", "tl_hi"]


def test_batch_host_positions_match_reference(batch):
    """GET_POSITION 'mcu:' step counts (host step generation through
    itersolve + kin_opentether.c) at every stop."""
    text, log, freq, _ = batch
    with open(REPO / "config" / "machines" / "pro.machine.json") as fh:
        d = json.load(fh)
    exp, step_dist = _reference(d)
    reports = [dict(kv.split(":") for kv in line.split()[1:])
               for line in log.splitlines() if line.startswith("mcu: ")]
    assert len(reports) == len(WAYPOINTS) + 3          # start, waypoints, Z, deploy
    assert all(int(reports[0]["stepper_" + n]) == 0 for n in NAMES)
    worst = 0.0
    for k in range(len(WAYPOINTS)):
        for i, n in enumerate(NAMES):
            worst = max(worst, abs(int(reports[k + 1]["stepper_" + n]) - exp[k][i]))
    assert worst <= 0.51, "max deviation %.3f steps" % worst
    assert int(reports[-2]["stepper_z"]) == -4000      # 10 mm at 400 steps/mm
    # TETHER_DEPLOY paid out 20 mm (stepper position) on two lines only
    for n in NAMES:
        delta = int(reports[-1]["stepper_" + n]) - int(reports[-2]["stepper_" + n])
        assert delta == (round(20.0 / step_dist) if n in ("bl_lo", "tr_hi") else 0), n
    assert "pose unknown" in log or "NOT homed" in log
    print("\n[batch] host: %d stops, max deviation %.3f steps (%.4f mm)"
          % (len(WAYPOINTS), worst, worst * step_dist))


def test_batch_serial_steps_match_reference(batch):
    """The queue_step commands written for the MCU, decoded with
    parsedump.py and integrated, reach the same positions at each stop."""
    text, log, freq, _ = batch
    with open(REPO / "config" / "machines" / "pro.machine.json") as fh:
        d = json.load(fh)
    exp, step_dist = _reference(d)
    pins, steps = batchrun.decode_steps(text)
    line_pins = ["PE6", "PE2", "PB8", "PB4", "PG13", "PG9", "PD4", "PC7"]   # cfg order
    oid_of = {p: o for o, p in pins.items()}
    line_steps = {o: steps[oid_of[p]] for o, p in enumerate(line_pins)}
    rests = batchrun.rest_windows(line_steps, 0.5 * freq)
    # one rest after every waypoint (the last one lasts through the Z move
    # until TETHER_DEPLOY)
    assert len(rests) >= len(WAYPOINTS)
    checks = [(exp[k], rests[k][0]) for k in range(len(WAYPOINTS))]
    worst = 0.0
    for e, clock in checks:
        for i in range(8):
            worst = max(worst, abs(batchrun.position_at(line_steps[i], clock) - e[i]))
    assert worst <= 0.51, "max deviation %.3f steps" % worst
    last = rests[len(WAYPOINTS) - 1][0]
    for i, n in enumerate(NAMES):
        delta = batchrun.position_at(line_steps[i], float("inf")) - \
            batchrun.position_at(line_steps[i], last)
        assert delta == (round(20.0 / step_dist) if n in ("bl_lo", "tr_hi") else 0), n
    assert steps[oid_of["PE7"]][-1][1] == -4000
    print("\n[batch] serial: %d stops, max deviation %.3f steps (%.4f mm)"
          % (len(checks), worst, worst * step_dist))


def test_batch_rejects_move_outside_workspace(batch):
    text, log, freq, badlog = batch
    assert "Move leaves the tether workspace" in badlog
    assert "Move leaves" not in log
    assert "opentether: feasibility grid" in log
    assert "0 geometry errors" in log


JOB = """SET_KINEMATIC_POSITION X=1470 Y=860 Z=50
G28 Z
START_JOB DUST=1 TRIM=0
G21
G54
SET_WORK_ORIGIN
M3 S12000
G1 X40 Y20 F3000
G1 Z-3 F300
G2 X60 Y40 I10 J10 F1500
M6 T2
TOUCH_OFF_Z THICKNESS=0
RESUME
M3 S12000
G1 X10 Y10 F2000
PEN_UP
PAUSE
RESUME
M84
END_JOB
TETHER_SAFETY
TETHER_STATUS MAP=1
SETUP_WIZARD
SETUP_WIZARD STEP=3
"""


@pytest.mark.parametrize("variant", ["pro", "lite"])
def test_batch_shipped_config_and_macros(batch, variant, tmp_path):
    """The shipped board configs parse and run a small job through the
    macros (spindle, M6 + touch-off, pause/resume, work offsets, wizard)
    with all MCUs present (STM32H723 / STM32G0B1 / RP2040 dictionaries).
    In batch mode the probe never triggers (it reports contact at
    position_min = -40), hence THICKNESS=0 to keep later moves in range."""
    import re
    kdir = batchrun.KDIR
    cfgdir = REPO / "firmware" / "klipper" / "config"
    data = tmp_path / "printer_data"
    (data / "gcodes").mkdir(parents=True)
    (data / "config").mkdir()
    for f in ("macros.cfg", "opentether-%s.cfg" % variant):
        txt = (cfgdir / f).read_text().replace("~/printer_data", str(data))
        txt = re.sub(r"canbus_uuid: CHANGE-ME", "canbus_uuid: 0e0d81e4210c", txt)
        # batch mode has no load-cell data: keep the stale-data trip quiet
        txt = txt.replace("safety_action: auto", "safety_action: auto\nsafety_stale_time: 100000")
        # SET_KINEMATIC_POSITION (stands in for TETHER_HOME) needs force_move
        txt = txt.replace("enable_force_move: False", "enable_force_move: True")
        (tmp_path / f).write_text(txt)
    (tmp_path / "opentether_machine.json").write_text(
        (REPO / "config" / "machines" / ("%s.machine.json" % variant)).read_text())
    (tmp_path / "printer.cfg").write_text("[include opentether-%s.cfg]\n" % variant)
    job = tmp_path / "job.gcode"
    job.write_text(JOB)
    main = "stm32h723" if variant == "pro" else "stm32g0b1"
    dicts = {"": batchrun.build_dictionary(kdir, main),
             "pico": batchrun.build_dictionary(kdir, "rp2040")}
    if variant == "pro":
        dicts["ebb"] = batchrun.build_dictionary(kdir, "stm32g0b1")
    text, log = batchrun.run_batch(tmp_path / "printer.cfg", job, dicts, kdir, tag="cfg-" + variant,
                                   timeout=120)
    assert "G54 ignored" in log
    assert "M84 ignored" in log
    assert "Work Z set" in log
    assert "Setup step 3/7: Hook the lines" in log
    assert "Move leaves" not in log
    assert "queue_step" in text
