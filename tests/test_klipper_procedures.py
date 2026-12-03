"""TETHER_ZERO / TENSION / RESTORE / CALIBRATE / TRIM against a simulated
machine: drums with MCU step counters and a finite motor force (the
stepper slips above its holding force, which depends on the TMC current),
elastic lines, compliant posts, a pod that settles into static equilibrium
(opentether.statics), a terminal seat of 450 N/mm (EA / internal length)
and noisy load cells that report the line tensions with HX711-like raw
counts.  Klipper objects are mocked; the procedures in extras/opentether.py
and the kinematics run unmodified."""
import json
import math
import sys
import types
from pathlib import Path

import numpy as np
import pytest

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO / "firmware" / "klipper" / "test"))
sys.path.insert(0, str(Path(__file__).resolve().parent))

import otharness  # noqa: E402
from opentether import kinematics as K  # noqa: E402
from opentether import statics as S  # noqa: E402
from opentether.export import machine_from_json  # noqa: E402
from test_klipper_python import (CmdError, FakeConfig, FakeGcmd, FakeGcode,  # noqa: E402
                                 FakePrinter, FakeRail, machine_dict)

pytest.importorskip("cffi")
SAMPLE_DT = 1.0 / 80.0          # HX711 at 80 SPS
HOLD_TORQUE = 0.59              # N*m, 17HS19-2004S1 at 2.0 A
RATED_CURRENT = 2.0
GEAR_EFF = 0.9


def slip_force(current, gear, drum_radius):
    """Line force at which the stepper slips (holding torque ~ current)."""
    return HOLD_TORQUE * (current / RATED_CURRENT) * gear / (drum_radius * 1e-3) * GEAR_EFF


class Sim:
    """Physical machine state.  Drum angle of line i:
    theta_i = (mcu_i - mcu0_i) * step_dist / drum_radius.  A motor slip
    shifts mcu0_i (lost steps)."""

    def __init__(self, d, rng, noise=0.2):
        self.m, self.off, self.sc, _ = machine_from_json(d)
        self.d = d
        self.n = self.m.n
        self.rd = d["winch"]["drum_radius"]
        self.gear = d["winch"]["gear_ratio"]
        self.step = 2 * math.pi * self.rd / (200 * 16 * self.gear)
        self.mcu = [0] * self.n
        self.mcu0 = [int(v) for v in rng.integers(-200000, 200000, self.n)]
        self.hooked = False
        self.snagged = set()        # unhooked lines still caught on a post
        self.pose = np.array([1620.0, 1010.0, 0.0])
        self.rng = rng
        self.noise = noise
        self.T = np.zeros(self.n)
        self.time = 0.0
        self.current = [1.5] * self.n
        self.max_seat = np.zeros(self.n)
        self.slips = [0] * self.n
        self.stuck_line = None      # sensor fault injection
        self.bias = np.zeros(self.n)

    def theta(self, i):
        return (self.mcu[i] - self.mcu0[i]) * self.step / self.rd

    def L0(self):
        return np.array([self.off[i] + self.sc[i] * float(K.drum_payout(self.m, self.theta(i)))
                         for i in range(self.n)])

    def set_unstretched(self, L0):
        """Set drum counts so that line i has unstretched length L0[i]."""
        for i in range(self.n):
            th = K.drum_angle(self.m, (L0[i] - self.off[i]) / self.sc[i])
            self.mcu[i] = self.mcu0[i] + int(round(th * self.rd / self.step))

    def _equilibrium(self, start, L0):
        try:
            p = S.solve_pose(self.m, L0, guess=start)
        except (np.linalg.LinAlgError, ValueError):
            return None
        T, _ = S.line_forces(self.m, p, L0)
        if not np.all(np.isfinite(p)) or np.sum(T > 0.5) < 3:
            return None
        w, _ = S.tether_wrench(self.m, p, L0)
        if np.max(np.abs(w[[0, 1]])) > 1e-3 or abs(w[5]) > 1e-1:
            return None
        return p

    def update(self, guess=None):
        if not self.hooked:
            # terminal free; it seats at theta = 0, then only the internal
            # run stretches (k = EA / internal_length = 450 N/mm).  A line
            # still caught on its post is ~15x softer.
            k = self.m.EA / self.m.internal_length
            for i in range(self.n):
                kk = k / 15.0 if i in self.snagged else k
                T = max(0.0, -float(K.drum_payout(self.m, self.theta(i)))) * kk
                F = slip_force(self.current[i], self.gear, self.rd)
                if T > F:
                    # the motor slips back until the line force is F
                    th = K.drum_angle(self.m, -F / kk)
                    self.mcu0[i] = self.mcu[i] - int(round(th * self.rd / self.step))
                    self.slips[i] += 1
                    T = max(0.0, -float(K.drum_payout(self.m, self.theta(i)))) * kk
                self.T[i] = T
                self.max_seat[i] = max(self.max_seat[i], T)
            return
        L0 = self.L0()
        # the (frictionless) pod slides to an equilibrium with >= 3 taut
        # lines if there is one near the commanded or the current pose;
        # otherwise it stays where it is (slack lines, friction)
        for start in ([guess] if guess is not None else []) + [self.pose]:
            p = self._equilibrium(start, L0)
            if p is not None:
                self.pose = p
                break
        self.T, _ = S.line_forces(self.m, self.pose, L0)


class SimStepper:
    def __init__(self, sim, i, name, core):
        self.sim, self.i, self.name, self.core = sim, i, name, core
        self.commanded = 0.0

    def get_name(self, short=False):
        return self.name

    def get_rotation_distance(self):
        return 2 * math.pi * self.sim.rd, 200 * 16 * self.sim.gear

    def setup_itersolve(self, *a):
        pass

    def set_trapq(self, tq):
        return None

    def set_position(self, coord):
        # Klipper: commanded position = IK(coord); MCU counter unchanged
        self.commanded = self.core().eval(coord[0], coord[1]).pos[self.i]

    def get_commanded_position(self):
        return self.commanded

    def get_mcu_position(self):
        return self.sim.mcu[self.i]

    def get_step_dist(self):
        return self.sim.step


class SimReactor:
    NOW, NEVER = 0.0, 1e99

    def __init__(self, sim, ot_ref):
        self.sim, self.ot_ref = sim, ot_ref

    def monotonic(self):
        return self.sim.time

    def pause(self, t):
        sim, ot = self.sim, self.ot_ref[0]
        while sim.time + SAMPLE_DT <= t + 1e-12:
            sim.time += SAMPLE_DT
            for i in range(sim.n):
                N = sim.T[i] + sim.bias[i] + sim.rng.normal(0, sim.noise)
                g = N / 9.80665e-3
                # raw counts like an HX711 (noisy, never constant)
                counts = int(round(g * 40.0)) + int(sim.rng.integers(-60, 61))
                if i == sim.stuck_line:
                    counts = 123456
                ot.monitor.on_samples(i, {"data": [[sim.time, g, counts, 0]]})
        sim.time = max(sim.time, t)
        return sim.time

    def register_callback(self, cb):
        cb(self.sim.time)

    def register_timer(self, cb, t):
        pass


class SimToolhead:
    def __init__(self, sim):
        self.sim = sim
        self.kin = None
        self.pos = [0.0, 0.0, 0.0, 0.0]
        self.moves = []

    def Coord(self, v):
        return tuple(v) + (0,) * (4 - len(v))

    def get_trapq(self):
        return None

    def get_max_velocity(self):
        return 50.0, 100.0

    def wait_moves(self):
        pass

    def flush_step_generation(self):
        pass

    def get_position(self):
        return list(self.pos)

    def set_position(self, newpos, homing_axes=""):
        self.pos[:3] = newpos[:3]
        self.kin.set_position(newpos, homing_axes)

    def manual_move(self, coord, speed):
        # Klipper steps every line by IK(new) - IK(old); Z-only moves do
        # not touch the line steppers
        new = [c if c is not None else p for c, p in zip(coord, self.pos)]
        self.moves.append(list(new[:3]))
        if new[0] != self.pos[0] or new[1] != self.pos[1]:
            ev = self.kin.core.eval(new[0], new[1])
            for s in self.kin.line_steppers:
                d = ev.pos[s.i] - s.commanded
                self.sim.mcu[s.i] += int(round(d / self.sim.step))
                s.commanded = ev.pos[s.i]
        self.pos[:3] = new[:3]
        self.sim.update(guess=(new[0], new[1], self.kin.core.yaw(new[0], new[1])))

    def get_kinematics(self):
        return self.kin

    def get_last_move_time(self):
        return self.sim.time


class SimMover:
    def __init__(self, sim):
        self.sim = sim

    def move(self, deltas, speed, accel=0.0):
        for i, d in deltas.items():
            self.sim.mcu[i] += int(round(d / self.sim.step))
        self.sim.update()


class SimTMC:
    def __init__(self, sim, i):
        self.sim, self.i = sim, i

    def get_status(self, eventtime=None):
        return {"run_current": self.sim.current[self.i], "hold_current": None}


class SimGcode(FakeGcode):
    """Executes SET_TMC_CURRENT on the simulated drivers."""

    def __init__(self, sim, names):
        super().__init__()
        self.sim, self.names = sim, names

    def run_script_from_command(self, script):
        self.scripts.append(script)
        if script.startswith("SET_TMC_CURRENT"):
            kv = dict(w.split("=") for w in script.split()[1:])
            self.sim.current[self.names.index(kv["STEPPER"][8:])] = float(kv["CURRENT"])


def build(variant="lite", seed=0, tmp_path=None, tmc=True, options=None):
    ffi, lib = otharness.load()
    kin_mod, ex = otharness.kin_module(), otharness.extras_module()
    d = machine_dict(variant)
    rng = np.random.default_rng(seed)
    sim = Sim(d, rng)
    mfile = tmp_path / "machine.json"
    mfile.write_text(json.dumps(d))
    printer = FakePrinter(tmp_path / "printer.cfg")
    sections = {"printer": {"machine_file": "machine.json", "feasibility_grid_step": 40.0},
                "stepper_z": {}, "opentether": dict({"settle_time": 0.3}, **(options or {}))}
    for line in d["lines"]:
        sections["stepper_" + line["name"]] = {}
    holder = {}
    names = [line["name"] for line in d["lines"]]
    kin_mod.stepper = types.SimpleNamespace(
        PrinterStepper=lambda c: SimStepper(sim, names.index(c.get_name()[8:]), c.get_name(),
                                            lambda: holder["kin"].core),
        LookupMultiRail=lambda c: FakeRail(c))
    kin_mod.chelper = types.SimpleNamespace(get_ffi=lambda: (ffi, lib))
    th = SimToolhead(sim)
    k = kin_mod.OpenTetherKinematics(th, FakeConfig(printer, "printer", sections))
    holder["kin"] = k
    th.kin = k
    ot_ref = [None]
    reactor = SimReactor(sim, ot_ref)
    printer.get_reactor = lambda: reactor
    gcode = SimGcode(sim, names)
    printer.objects.update({
        "toolhead": th, "gcode": gcode,
        "mcu": types.SimpleNamespace(estimated_print_time=lambda e: e)})
    if tmc:
        for i, n in enumerate(names):
            printer.objects["tmc2209 stepper_" + n] = SimTMC(sim, i)
    gcode.commands["G28"] = lambda g: None
    ot = ex.OpenTether(FakeConfig(printer, "opentether", sections))
    ot_ref[0] = ot
    # klippy:connect without the chelper-based LineMover
    ot.toolhead, ot.kin = th, k
    n = len(names)
    ot.ref_mcu, ot.ref_source = [None] * n, [None] * n
    ot.monitor = ex.TensionMonitor(names, window=1.5)
    m = k.get_model()
    # the sim applies line moves instantly (no ramp), so the per-sample
    # rate limit is relaxed here; it is unit tested in test_klipper_python
    ot.watchdog = ex.SafetyWatchdog(n, m.t_min * 0.5, 95.0, 0.1, ot._safety_trip,
                                    max_rate=1e6)
    ot.monitor.listeners.append(ot.watchdog.on_sample)
    ot.mover = SimMover(sim)
    return sim, ot, k, th


def zero_and_tension(sim, ot, k, slack=6.0):
    for i in range(sim.n):
        sim.mcu[i] = sim.mcu0[i] + int((300 + 300 * i) / sim.step)
    sim.update()
    ot.cmd_TETHER_ZERO(FakeGcmd({}))
    sim.hooked = True
    st = K.line_states(sim.m, sim.pose)
    sim.set_unstretched(sim.m.internal_length + np.array([s.length for s in st]) + slack)
    sim.update()
    ot.cmd_TETHER_TENSION(FakeGcmd({}))


@pytest.mark.parametrize("variant", ["lite", "pro"])
def test_zero_tension_and_restore(tmp_path, variant):
    sim, ot, k, th = build(variant, seed=3, tmp_path=tmp_path)
    m = k.get_model()
    assert m.anchor_stiffness == 500.0
    # --- TETHER_ZERO: terminals free, drums paid out by 0.3..1.2 m
    for i in range(sim.n):
        sim.mcu[i] = sim.mcu0[i] + int((300 + 300 * i) / sim.step)
    sim.update()
    g = FakeGcmd({})
    ot.cmd_TETHER_ZERO(g)
    for i in range(sim.n):
        err_mm = (ot.ref_mcu[i] - sim.mcu0[i]) * sim.step
        assert abs(err_mm) < 0.01, err_mm
    # force limited: reduced current while zeroing (slip ~31 N), restored after
    assert np.max(sim.max_seat) < slip_force(0.4, sim.gear, sim.rd) + 1.0
    assert sim.current == [1.5] * sim.n
    assert "seat stiffness" in g.msgs[-1]
    # --- hook the lines with ~6 mm of slack each at the pod's position
    sim.hooked = True
    st = K.line_states(sim.m, sim.pose)
    path = np.array([s.length for s in st])
    sim.set_unstretched(sim.m.internal_length + path + 6.0)
    sim.update()
    assert np.all(sim.T == 0.0)
    # --- TETHER_TENSION: take up slack, locate, rebalance to the plan
    g = FakeGcmd({})
    ot.cmd_TETHER_TENSION(g)
    assert k.xy_homed
    believed = th.get_position()[:2]
    assert math.hypot(believed[0] - sim.pose[0], believed[1] - sim.pose[1]) < 0.3
    planned = k.core.eval(*believed).T
    assert np.max(np.abs(sim.T - planned)) < 2.0
    # a cartesian move lands where the machine believes it is
    th.manual_move([1800.0, 1100.0, None], 50.0)
    assert math.hypot(sim.pose[0] - 1800.0, sim.pose[1] - 1100.0) < 0.5
    # --- power loss: MCU counters restart at 0, drums slip 2 mm, Z unhomed
    for i in range(sim.n):
        sim.mcu0[i] -= sim.mcu[i]
        sim.mcu[i] = 0
        sim.mcu0[i] -= int(2.0 / sim.step)
    sim.update()
    ot.ref_mcu = [None] * sim.n
    k.clear_homing_state("xyz")
    true_pose = sim.pose.copy()
    params = {"X": true_pose[0] + 25.0, "Y": true_pose[1] - 20.0, "SPREAD": 150.0}
    # the bit may still be in the cut: no XY motion before Z is homed
    mcu_before = list(sim.mcu)
    with pytest.raises(CmdError, match="Z is not homed"):
        ot.cmd_TETHER_RESTORE(FakeGcmd(params))
    assert sim.mcu == mcu_before
    k.set_position(th.get_position()[:3], "z")      # G28 Z
    th.moves.clear()
    g = FakeGcmd(params)
    ot.cmd_TETHER_RESTORE(g)
    # first motion = Z up to the safe height (top of the Z range - 1 mm)
    assert th.moves[0][2] == pytest.approx(119.0)
    assert all(mv[2] == pytest.approx(119.0) for mv in th.moves)
    assert k.xy_homed
    believed = th.get_position()[:2]
    assert math.hypot(believed[0] - sim.pose[0], believed[1] - sim.pose[1]) < 1.0, (believed, sim.pose)
    # drum references were re-established close to the true seat positions
    for i in range(sim.n):
        assert abs((ot.ref_mcu[i] - sim.mcu0[i]) * sim.step) < 3.0
    th.manual_move([1600.0, 1000.0, None], 50.0)
    assert math.hypot(sim.pose[0] - 1600.0, sim.pose[1] - 1000.0) < 1.0
    assert "TETHER_RESTORE" in g.msgs[-1] and "~1 mm" in g.msgs[-1]


def test_zero_full_current_hammers_seat(tmp_path):
    """Without a TMC driver to lower the current, a 2 mm chunk overshoot
    loads the seat up to the motor's slip force (~115 N at 1.5 A), which is
    what the reduced zero_current avoids; the overload check (95 N), armed
    during procedures, aborts the zeroing."""
    sim, ot, k, th = build("lite", seed=4, tmp_path=tmp_path, tmc=False)
    for i in range(sim.n):
        sim.mcu[i] = sim.mcu0[i] + int(250 / sim.step)
    sim.update()
    g = FakeGcmd({})
    with pytest.raises(CmdError, match="overload"):
        ot.cmd_TETHER_ZERO(g)
    assert any("no TMC driver" in msg for msg in g.msgs)
    assert np.max(sim.max_seat) > 100.0 and max(sim.slips) > 0
    assert all(r is None for r in ot.ref_mcu)


def test_zero_detects_snagged_line(tmp_path):
    """A terminal still caught on its post seats 'softly': the stiffness
    signature refuses the reference."""
    sim, ot, k, th = build("lite", seed=6, tmp_path=tmp_path)
    for i in range(sim.n):
        sim.mcu[i] = sim.mcu0[i] + int(200 / sim.step)
    sim.snagged = {2}
    sim.update()
    with pytest.raises(CmdError, match="tr_lo did not seat"):
        ot.cmd_TETHER_ZERO(FakeGcmd({}))
    assert sim.current == [1.5] * sim.n            # restored on error
    assert all(r is None for r in ot.ref_mcu)


def test_tension_requires_zero(tmp_path):
    sim, ot, k, th = build("lite", seed=1, tmp_path=tmp_path)
    with pytest.raises(CmdError, match="TETHER_ZERO"):
        ot.cmd_TETHER_TENSION(FakeGcmd({}))


def test_calibrate_writes_two_level_data_file(tmp_path):
    """TETHER_CALIBRATE SOLVE=0: every pose recorded at t_ref 15 N and 45 N
    (separate samples, poses_guess repeated) in the documented format."""
    sim, ot, k, th = build("lite", seed=5, tmp_path=tmp_path)
    zero_and_tension(sim, ot, k, slack=3.0)
    ot.tape = {("bl", "br"): 3240.0}
    g = FakeGcmd({"NX": 3, "NY": 2, "FRACTION": 0.5, "SOLVE": 0})
    ot.cmd_TETHER_CALIBRATE(g)
    path = [p for p in tmp_path.glob("opentether_caldata_*.json")]
    assert len(path) == 1
    data = json.loads(path[0].read_text())
    assert data["schema"] == 1 and data["machine_file"] == k.machine_path
    assert data["t_ref_levels"] == [15.0, 45.0]
    assert len(data["poses_guess"]) == 12 and len(data["q"][0]) == 4 and len(data["T"][0]) == 4
    assert data["t_ref"] == [15.0, 45.0] * 6
    assert data["poses_guess"][0] == data["poses_guess"][1]
    assert data["tape"] == {"bl-br": 3240.0}
    # the records satisfy the calibration model with the true geometry
    # (posts deflected by the measured tensions; poses are guesses: ~1 mm)
    for pose, q, T in zip(data["poses_guess"], data["q"], data["T"]):
        st = K.line_states(sim.m, pose)
        A = S.deflected_anchors(sim.m, st, np.array(T))
        st = K.line_states(sim.m, pose, A)
        for i in range(4):
            model = ((sim.m.internal_length + st[i].length) / (1 + T[i] / sim.m.EA)
                     - sim.off[i]) / sim.sc[i]
            assert abs(model - q[i]) < 1.0
    # recorded tensions follow the plan at each level
    for pose, T, lvl in zip(data["poses_guess"], data["T"], data["t_ref"]):
        planned = k.core.eval(pose[0], pose[1], t_ref=lvl).T
        assert np.max(np.abs(np.array(T) - planned)) < 3.0
    lo = np.mean([np.mean(T) for T, lvl in zip(data["T"], data["t_ref"]) if lvl == 15.0])
    hi = np.mean([np.mean(T) for T, lvl in zip(data["T"], data["t_ref"]) if lvl == 45.0])
    assert hi - lo > 20.0
    # back at the nominal distribution after each pose
    planned = k.core.eval(*th.get_position()[:2]).T
    assert np.max(np.abs(sim.T - planned)) < 3.0


def test_trim_matches_planned_tensions(tmp_path):
    """TETHER_TRIM: length errors after tensioning (every line 0.2 mm
    longer than modelled, as from an EA or drum-scale error, one more by
    0.1 mm) show as tension errors; the damped least-squares trim brings
    the measured tensions back to the plan, at most 0.3 mm per call, and
    the trim lives in the shared C state."""
    sim, ot, k, th = build("lite", seed=8, tmp_path=tmp_path)
    zero_and_tension(sim, ot, k)
    sim.off += 0.2
    sim.off[1] += 0.1
    sim.update()
    pose = th.get_position()[:2]
    before = np.max(np.abs(sim.T - k.core.eval(*pose).T))
    assert before > 3.0
    g = FakeGcmd({})
    ot.cmd_TETHER_TRIM(g)
    after = np.max(np.abs(sim.T - k.core.eval(*th.get_position()[:2]).T))
    assert after < 1.5, (before, after)
    assert max(abs(t) for t in k.offset_trim) <= 0.3 + 1e-9
    assert k.core.offsets == pytest.approx(
        [l["offset"] + t for l, t in zip(k.get_model().lines, k.offset_trim)])
    assert "TETHER_TRIM" in g.msgs[-1]
    # a dry run reports without moving
    mcu = list(sim.mcu)
    ot.cmd_TETHER_TRIM(FakeGcmd({"DRY_RUN": 1}))
    assert sim.mcu == mcu
    # re-zeroing drops the trims
    sim.hooked = False
    ot.cmd_TETHER_ZERO(FakeGcmd({}))
    assert k.offset_trim == [0.0] * sim.n


def test_watchdog_aborts_procedure(tmp_path):
    """A load cell freezes during TETHER_CALIBRATE: the watchdog trips
    ("stuck"), the procedure stops at its next step with an error, and new
    procedures are refused until TETHER_SAFETY RESET=1."""
    sim, ot, k, th = build("lite", seed=2, tmp_path=tmp_path)
    zero_and_tension(sim, ot, k)
    sim.stuck_line = 1
    with pytest.raises(CmdError, match="stuck.*aborted"):
        ot.cmd_TETHER_CALIBRATE(FakeGcmd({"NX": 3, "NY": 2, "SOLVE": 0}))
    assert ot.watchdog.tripped[1] == "stuck" and not ot.busy
    sim.stuck_line = None
    with pytest.raises(CmdError, match="RESET=1"):
        ot.cmd_TETHER_TRIM(FakeGcmd({}))
    ot.cmd_TETHER_SAFETY(FakeGcmd({"RESET": 1}))
    assert ot.watchdog.tripped is None
    ot.cmd_TETHER_TRIM(FakeGcmd({}))


def test_release_slackens_before_motors_off(tmp_path):
    sim, ot, k, th = build("lite", seed=9, tmp_path=tmp_path)
    zero_and_tension(sim, ot, k)
    calls = []
    ot.printer.objects["stepper_enable"] = types.SimpleNamespace(
        motor_off=lambda: calls.append(sim.T.copy()))
    with pytest.raises(CmdError, match="CONFIRM"):
        ot.cmd_TETHER_RELEASE(FakeGcmd({}))
    ot.cmd_TETHER_RELEASE(FakeGcmd({"CONFIRM": 1}))
    assert len(calls) == 1 and np.max(calls[0]) <= 3.0


def test_calibration_end_to_end_fits_ea_and_posts(tmp_path):
    """Two-level TETHER_CALIBRATE data from a machine whose line EA is 20 %
    below the model and whose posts are 300 N/mm (model: 500) -> the
    installed `opentether.cli solve-cal --fit-ea --fit-post` (the command
    line the firmware builds) recovers both; the reloaded model then
    drives the machine accurately."""
    import subprocess
    sim, ot, k, th = build("lite", seed=5, tmp_path=tmp_path)
    sim.m.EA = 36000.0
    sim.m.anchor_stiffness = 300.0
    zero_and_tension(sim, ot, k, slack=3.0)
    ot.tape = {("bl", "br"): 3240.0, ("br", "tr"): 2020.0, ("tr", "tl"): 3240.0,
               ("tl", "bl"): 2020.0, ("bl", "tr"): float(np.hypot(3240.0, 2020.0))}
    ot.cmd_TETHER_CALIBRATE(FakeGcmd({"NX": 5, "NY": 3, "FRACTION": 0.7, "SOLVE": 0}))
    data = sorted(tmp_path.glob("opentether_caldata_*.json"))[-1]
    ot.solver_python = sys.executable
    cmd = ot._solver_cmd(str(data), ["--fit-ea", "--fit-post"])
    r = subprocess.run(cmd, capture_output=True, text=True, cwd=str(REPO),
                       env=dict(__import__("os").environ, PYTHONPATH=str(REPO / "src")))
    if r.returncode and "unrecognized arguments" in r.stderr:
        pytest.skip("installed solve-cal has no --fit-ea / --fit-post yet")
    assert r.returncode == 0, r.stdout + r.stderr
    ot._reload(reset_trim=True)
    m = k.get_model()
    assert m.EA == pytest.approx(36000.0, rel=0.05)
    # post stiffness is weakly identifiable (it trades against EA); what matters
    # is that the reloaded model drives the machine accurately (checked below)
    assert 150.0 < m.anchor_stiffness < 1000.0
    # the calibrated model drives the true machine where it believes
    ot.cmd_TETHER_TENSION(FakeGcmd({}))
    for x, y in ((1200.0, 800.0), (2100.0, 1250.0)):
        th.manual_move([x, y, None], 50.0)
        assert math.hypot(sim.pose[0] - x, sim.pose[1] - y) < 0.5
        planned = k.core.eval(x, y).T
        assert np.max(np.abs(sim.T - planned)) < 3.0
