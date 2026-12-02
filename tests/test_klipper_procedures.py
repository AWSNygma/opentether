"""TETHER_ZERO / TETHER_TENSION / TETHER_RESTORE against a simulated
machine: drums with MCU step counters, elastic lines, a pod that settles
into static equilibrium (opentether.statics) and load cells that report
the line tensions.  Klipper objects are mocked; the procedures in
extras/opentether.py and the kinematics run unmodified."""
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


class Sim:
    """Physical machine state.  Drum angle of line i:
    theta_i = (mcu_i - mcu0_i) * step_dist / drum_radius."""

    def __init__(self, d, rng, noise=0.2):
        self.m, self.off, self.sc, _ = machine_from_json(d)
        self.d = d
        self.n = self.m.n
        self.rd = d["winch"]["drum_radius"]
        self.step = 2 * math.pi * self.rd / (200 * 16 * 5)
        self.mcu = [0] * self.n
        self.mcu0 = [int(v) for v in rng.integers(-200000, 200000, self.n)]
        self.hooked = False
        self.pose = np.array([1300.0, 700.0, 0.0])
        self.rng = rng
        self.noise = noise
        self.T = np.zeros(self.n)
        self.time = 0.0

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
            # run stretches (k = EA / internal_length)
            k = self.m.EA / self.m.internal_length
            self.T = np.array([max(0.0, -float(K.drum_payout(self.m, self.theta(i)))) * k
                               for i in range(self.n)])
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
        return 2 * math.pi * self.sim.rd, 16000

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
                N = sim.T[i] + sim.rng.normal(0, sim.noise)
                ot.monitor.on_samples(i, {"data": [[sim.time, N / 9.80665e-3, 0, 0]]})
        sim.time = max(sim.time, t)
        return sim.time

    def register_callback(self, cb):
        pass

    def register_timer(self, cb, t):
        pass


class SimToolhead:
    def __init__(self, sim):
        self.sim = sim
        self.kin = None
        self.pos = [0.0, 0.0, 0.0, 0.0]

    def Coord(self, v):
        return tuple(v) + (0,) * (4 - len(v))

    def get_trapq(self):
        return None

    def get_max_velocity(self):
        return 150.0, 1500.0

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
        # Klipper steps every line by IK(new) - IK(old)
        new = [c if c is not None else p for c, p in zip(coord, self.pos)]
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


def build(variant="lite", seed=0, tmp_path=None):
    ffi, lib = otharness.load()
    kin_mod, ex = otharness.kin_module(), otharness.extras_module()
    d = machine_dict(variant)
    rng = np.random.default_rng(seed)
    sim = Sim(d, rng)
    mfile = tmp_path / "machine.json"
    import json
    mfile.write_text(json.dumps(d))
    printer = FakePrinter(tmp_path / "printer.cfg")
    sections = {"printer": {"machine_file": "machine.json", "feasibility_grid_step": 40.0},
                "stepper_z": {}, "opentether": {"settle_time": 0.3}}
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
    printer.objects.update({
        "toolhead": th, "gcode": FakeGcode(),
        "mcu": types.SimpleNamespace(estimated_print_time=lambda e: e)})
    printer.objects["gcode"].commands["G28"] = lambda g: None
    ot = ex.OpenTether(FakeConfig(printer, "opentether", sections))
    ot_ref[0] = ot
    # klippy:connect without the chelper-based LineMover
    ot.toolhead, ot.kin = th, k
    n = len(names)
    ot.ref_mcu, ot.ref_source = [None] * n, [None] * n
    ot.monitor = ex.TensionMonitor(names)
    m = k.get_model()
    ot.watchdog = ex.SafetyWatchdog(n, m.t_min * 0.5, m.t_max * 1.2, 0.1, lambda *a: None)
    ot.mover = SimMover(sim)
    return sim, ot, k, th


@pytest.mark.parametrize("variant", ["lite", "pro"])
def test_zero_tension_and_restore(tmp_path, variant):
    sim, ot, k, th = build(variant, seed=3, tmp_path=tmp_path)
    m = k.get_model()
    # --- TETHER_ZERO: terminals free, drums paid out by 0.3..1.2 m
    for i in range(sim.n):
        sim.mcu[i] = sim.mcu0[i] + int((300 + 300 * i) / sim.step)
    sim.update()
    g = FakeGcmd({})
    ot.cmd_TETHER_ZERO(g)
    for i in range(sim.n):
        err_mm = (ot.ref_mcu[i] - sim.mcu0[i]) * sim.step
        assert abs(err_mm) < 0.01, err_mm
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
    th.manual_move([1500.0, 800.0, None], 50.0)
    assert math.hypot(sim.pose[0] - 1500.0, sim.pose[1] - 800.0) < 0.5
    # --- power loss: MCU counters restart at 0, drums slip 2 mm
    for i in range(sim.n):
        sim.mcu0[i] -= sim.mcu[i]
        sim.mcu[i] = 0
        sim.mcu0[i] -= int(2.0 / sim.step)
    sim.update()
    ot.ref_mcu = [None] * sim.n
    k.clear_homing_state("xy")
    true_pose = sim.pose.copy()
    g = FakeGcmd({"X": true_pose[0] + 25.0, "Y": true_pose[1] - 20.0, "SPREAD": 150.0})
    ot.cmd_TETHER_RESTORE(g)
    assert k.xy_homed
    believed = th.get_position()[:2]
    assert math.hypot(believed[0] - sim.pose[0], believed[1] - sim.pose[1]) < 1.0, (believed, sim.pose)
    # drum references were re-established close to the true seat positions
    for i in range(sim.n):
        assert abs((ot.ref_mcu[i] - sim.mcu0[i]) * sim.step) < 3.0
    th.manual_move([1300.0, 900.0, None], 50.0)
    assert math.hypot(sim.pose[0] - 1300.0, sim.pose[1] - 900.0) < 1.0
    assert "TETHER_RESTORE" in g.msgs[-1]


def test_tension_requires_zero(tmp_path):
    sim, ot, k, th = build("lite", seed=1, tmp_path=tmp_path)
    with pytest.raises(CmdError, match="TETHER_ZERO"):
        ot.cmd_TETHER_TENSION(FakeGcmd({}))


def test_calibrate_writes_data_file(tmp_path):
    """TETHER_CALIBRATE SOLVE=0: poses, payouts and tensions recorded in
    the documented data format."""
    import json
    sim, ot, k, th = build("lite", seed=5, tmp_path=tmp_path)
    # start from a located, balanced machine
    for i in range(sim.n):
        sim.mcu[i] = sim.mcu0[i] + int(500 / sim.step)
    sim.update()
    ot.cmd_TETHER_ZERO(FakeGcmd({}))
    sim.hooked = True
    st = K.line_states(sim.m, sim.pose)
    sim.set_unstretched(sim.m.internal_length + np.array([s.length for s in st]) + 3.0)
    sim.update()
    ot.cmd_TETHER_TENSION(FakeGcmd({}))
    ot.tape = {("bl", "br"): 2940.0}
    g = FakeGcmd({"NX": 3, "NY": 2, "FRACTION": 0.5, "SOLVE": 0})
    ot.cmd_TETHER_CALIBRATE(g)
    path = [p for p in tmp_path.glob("opentether_caldata_*.json")]
    assert len(path) == 1
    data = json.loads(path[0].read_text())
    assert data["schema"] == 1 and data["machine_file"] == k.machine_path
    assert len(data["poses_guess"]) == 6 and len(data["q"][0]) == 4 and len(data["T"][0]) == 4
    assert data["tape"] == {"bl-br": 2940.0}
    # the records satisfy the calibration model s q = (L_int + l)/(1 + T/EA) - c
    # with the true geometry (the poses are only guesses: allow ~1 mm)
    for pose, q, T in zip(data["poses_guess"], data["q"], data["T"]):
        st = K.line_states(sim.m, pose)
        for i in range(4):
            model = ((sim.m.internal_length + st[i].length) / (1 + T[i] / sim.m.EA)
                     - sim.off[i]) / sim.sc[i]
            assert abs(model - q[i]) < 1.0
    # recorded tensions are near the plan
    for pose, T in zip(data["poses_guess"], data["T"]):
        planned = k.core.eval(pose[0], pose[1]).T
        assert np.max(np.abs(np.array(T) - planned)) < 3.0
