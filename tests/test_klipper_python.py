"""Unit tests for the Klipper-side Python (kinematics/opentether.py and
extras/opentether.py) with mocked Klipper objects."""
import copy
import json
import math
import sys
import types
from pathlib import Path

import numpy as np
import pytest

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO / "firmware" / "klipper" / "test"))

import otharness  # noqa: E402
from opentether import calibration as CAL  # noqa: E402
from opentether.export import machine_from_json  # noqa: E402

pytest.importorskip("cffi")


def machine_dict(variant):
    with open(REPO / "config" / "machines" / f"{variant}.machine.json") as fh:
        return json.load(fh)


@pytest.fixture(scope="module")
def env():
    ffi, lib = otharness.load()
    return ffi, lib, otharness.kin_module(), otharness.extras_module()


# --------------------------------------------------------------- Klipper mocks
class CmdError(Exception):
    pass


class FakeConfig:
    error = CmdError

    def __init__(self, printer, name, sections):
        self.printer, self.name, self.sections = printer, name, sections

    def _raw(self, key, default):
        v = self.sections.get(self.name, {}).get(key, default)
        if v is KeyError:
            raise CmdError("missing option %s" % key)
        return v

    def get(self, key, default=KeyError):
        return self._raw(key, default)

    def getfloat(self, key, default=KeyError, **kw):
        v = self._raw(key, default)
        return None if v is None else float(v)

    def getint(self, key, default=KeyError, **kw):
        v = self._raw(key, default)
        return None if v is None else int(v)

    def getboolean(self, key, default=KeyError):
        return bool(self._raw(key, default))

    def getchoice(self, key, choices, default=KeyError):
        return choices[self._raw(key, default)]

    def has_section(self, name):
        return name in self.sections

    def getsection(self, name):
        return FakeConfig(self.printer, name, self.sections)

    def get_printer(self):
        return self.printer

    def get_name(self):
        return self.name


class FakePrinter:
    command_error = CmdError
    config_error = CmdError

    def __init__(self, cfgfile):
        self.objects = {}
        self.cfgfile = cfgfile
        self.handlers = {}

    def get_start_args(self):
        return {"config_file": str(self.cfgfile)}

    def register_event_handler(self, ev, cb):
        self.handlers.setdefault(ev, []).append(cb)

    def lookup_object(self, name, default=KeyError):
        if name in self.objects:
            return self.objects[name]
        if default is KeyError:
            raise CmdError("no object " + name)
        return default

    def load_object(self, config, name):
        return self.objects.setdefault(name, types.SimpleNamespace())

    def get_reactor(self):
        return types.SimpleNamespace(monotonic=lambda: 0.0)


class FakeMCUStepper:
    def __init__(self, lib, config):
        self.lib = lib
        self.name = config.get_name()
        self.rot = float(config.get("rotation_distance"))
        self.sk = None
        self.pos = 0.0

    def get_name(self, short=False):
        return self.name

    def get_rotation_distance(self):
        return self.rot, 200 * 16 * 5

    def setup_itersolve(self, alloc, *params):
        self.sk = getattr(self.lib, alloc)(*params)

    def set_trapq(self, tq):
        return None

    def set_position(self, coord):
        self.pos = self.lib.ot_harness_calc_coord(self.sk, coord[0], coord[1], coord[2])

    def get_commanded_position(self):
        return self.pos


class FakeRail:
    def __init__(self, config):
        self.name = config.get_name()
        self.z = 0.0
        self.range = (0.0, 120.0)

    def setup_itersolve(self, *a):
        pass

    def get_steppers(self):
        return []

    def get_range(self):
        return self.range

    def set_position(self, coord):
        self.z = coord[2]

    def get_name(self, short=False):
        return self.name

    def get_homing_info(self):
        return types.SimpleNamespace(position_endstop=120.0, positive_dir=True)


class FakeToolhead:
    def __init__(self):
        self.kin = None
        self.pos = [0.0, 0.0, 0.0, 0.0]

    def Coord(self, v):
        return tuple(v) + (0,) * (4 - len(v))

    def get_trapq(self):
        return None

    def get_max_velocity(self):
        return 200.0, 1000.0

    def wait_moves(self):
        pass

    def get_position(self):
        return list(self.pos)

    def set_position(self, newpos, homing_axes=""):
        self.pos[:3] = newpos[:3]
        self.kin.set_position(newpos, homing_axes)

    def get_kinematics(self):
        return self.kin


class FakeMove:
    def __init__(self, sp, ep):
        self.start_pos, self.end_pos = tuple(sp) + (0,), tuple(ep) + (0,)
        self.axes_d = [e - s for s, e in zip(self.start_pos, self.end_pos)]
        self.move_d = math.sqrt(sum(d * d for d in self.axes_d[:3]))
        self.limited = None

    def limit_speed(self, v, a):
        self.limited = (v, a)

    def move_error(self, msg="Move out of range"):
        return CmdError(msg)


def build_kin(env, tmp_path, variant="pro", d=None, rotation=None):
    ffi, lib, kin, _ = env
    d = machine_dict(variant) if d is None else d
    mfile = tmp_path / "machine.json"
    mfile.write_text(json.dumps(d))
    printer = FakePrinter(tmp_path / "printer.cfg")
    rd = 2 * math.pi * d["winch"]["drum_radius"] if rotation is None else rotation
    sections = {"printer": {"machine_file": "machine.json", "use_yaw_map": True,
                            "feasibility_grid_step": 40.0, "feasibility_margin": 0.0,
                            "max_z_velocity": 10.0, "max_z_accel": 100.0},
                "stepper_z": {}}
    for line in d["lines"]:
        sections["stepper_" + line["name"]] = {"rotation_distance": rd}
    kin.stepper = types.SimpleNamespace(
        PrinterStepper=lambda c: FakeMCUStepper(lib, c),
        LookupMultiRail=lambda c: FakeRail(c))
    kin.chelper = types.SimpleNamespace(get_ffi=lambda: (ffi, lib))
    th = FakeToolhead()
    k = kin.OpenTetherKinematics(th, FakeConfig(printer, "printer", sections))
    th.kin = k
    printer.objects["toolhead"] = th
    return k, th, printer, mfile


# ---------------------------------------------------------------- FK
@pytest.mark.parametrize("variant", ["pro", "lite"])
def test_forward_kinematics_round_trip(env, variant):
    ffi, lib, kin, _ = env
    rng = np.random.default_rng(42)
    d = machine_dict(variant)
    for line in d["lines"]:
        line["offset"] = d["internal_length"] + rng.normal(0, 20)
        line["scale"] = 1 + rng.normal(0, 0.004)
    core = kin.OTCore(ffi, lib, kin.MachineModel(d))
    x0, y0 = d["sheet_origin"]
    sx, sy = d["sheet_size"]
    n = 0
    while n < 25:
        x, y = rng.uniform(x0, x0 + sx), rng.uniform(y0, y0 + sy)
        e = core.eval(x, y)
        if not e.feasible:
            continue
        n += 1
        guess = (x + rng.normal(0, 30), y + rng.normal(0, 30), 0.0)
        pose, rms, _ = core.forward(e.pos, guess=guess)
        assert abs(pose[0] - x) < 1e-6 and abs(pose[1] - y) < 1e-6
        assert abs(pose[2] - e.psi) < 1e-8
        assert rms < 1e-6
        # with "measured" tensions equal to the planned ones
        pose2, _, _ = core.forward(e.pos, guess=guess, tensions=e.T)
        assert abs(pose2[0] - x) < 1e-6 and abs(pose2[1] - y) < 1e-6


def test_forward_kinematics_matches_opentether(env):
    """FK of IK lengths agrees with opentether.kinematics.forward_kinematics
    on the path lengths."""
    from opentether import kinematics as K
    ffi, lib, kin, _ = env
    d = machine_dict("lite")
    m, _, _, _ = machine_from_json(d)
    core = kin.OTCore(ffi, lib, kin.MachineModel(d))
    e = core.eval(1100.0, 700.0)
    p_ref = K.forward_kinematics(m, e.length, guess=[1000, 800, 0])
    pose, _, _ = core.forward(e.pos)
    assert np.allclose(pose, p_ref, atol=1e-6)


# --------------------------------------------------------- kinematics class
def test_kinematics_class_basics(env, tmp_path):
    k, th, printer, _ = build_kin(env, tmp_path, "pro")
    assert len(k.line_steppers) == 8
    assert k.axes_min[:2] == (0.0, 0.0) and k.axes_max[:2] == (2940.0, 1720.0)
    assert k.get_status(0)["homed_axes"] == ""
    # moves before locating the pod are refused
    with pytest.raises(CmdError, match="TETHER_HOME"):
        k.check_move(FakeMove((1000, 800, 10), (1100, 800, 10)))
    th.set_position([1400.0, 850.0, 30.0], homing_axes="xy")
    assert k.get_status(0)["homed_axes"] == "xy"
    ev = k.core.eval(1400.0, 850.0)
    assert np.allclose(k.get_line_positions(), ev.pos, atol=1e-12)
    # calc_position inverts set_position
    sp = {s.get_name(): s.get_commanded_position() for s in k.line_steppers}
    sp["stepper_z"] = 30.0
    x, y, z = k.calc_position(sp)
    assert abs(x - 1400.0) < 1e-6 and abs(y - 850.0) < 1e-6 and z == 30.0
    # inside the workspace: accepted; through the BL post: rejected
    k.check_move(FakeMove((1400, 850, 30), (2000, 1000, 30)))
    with pytest.raises(CmdError, match="workspace"):
        k.check_move(FakeMove((1400, 850, 30), (60, 60, 30)))
    # Z needs homing; then limits and speed scaling apply
    with pytest.raises(CmdError, match="home Z"):
        k.check_move(FakeMove((1400, 850, 30), (1400, 850, 20)))
    k.set_position([1400.0, 850.0, 30.0], "z")
    mv = FakeMove((1400, 850, 30), (1400, 850, 20))
    k.check_move(mv)
    assert mv.limited == (10.0, 100.0)
    with pytest.raises(CmdError):
        k.check_move(FakeMove((1400, 850, 30), (1400, 850, 130)))


def test_g28_xy_raises_clear_error(env, tmp_path):
    k, th, printer, _ = build_kin(env, tmp_path, "lite")
    hs = types.SimpleNamespace(get_axes=lambda: [0, 1, 2], home_rails=lambda *a: calls.append(a))
    calls = []
    with pytest.raises(CmdError, match="TETHER_HOME"):
        k.home(hs)
    assert len(calls) == 1          # Z was homed first
    calls.clear()
    k.home(types.SimpleNamespace(get_axes=lambda: [2], home_rails=lambda *a: calls.append(a)))
    assert calls and calls[0][2][2] == 120.0


def test_rotation_distance_checked(env, tmp_path):
    with pytest.raises(CmdError, match="rotation_distance"):
        build_kin(env, tmp_path, "lite", rotation=40.0)


def test_missing_stepper_section(env, tmp_path):
    ffi, lib, kin, _ = env
    d = machine_dict("lite")
    d2 = copy.deepcopy(d)
    d2["lines"].append(dict(d2["lines"][0], name="extra"))
    (tmp_path / "machine.json").write_text(json.dumps(d2))
    # build_kin writes sections for every line; drop one by hand
    with pytest.raises(CmdError, match="stepper_extra"):
        printer = FakePrinter(tmp_path / "printer.cfg")
        sections = {"printer": {"machine_file": "machine.json"}, "stepper_z": {}}
        for line in d["lines"]:
            sections["stepper_" + line["name"]] = {"rotation_distance": 2 * math.pi * 20.75}
        kin.stepper = types.SimpleNamespace(PrinterStepper=lambda c: FakeMCUStepper(lib, c),
                                            LookupMultiRail=lambda c: FakeRail(c))
        kin.chelper = types.SimpleNamespace(get_ffi=lambda: (ffi, lib))
        kin.OpenTetherKinematics(FakeToolhead(), FakeConfig(printer, "printer", sections))


def test_reload_machine_rederives_pose(env, tmp_path):
    k, th, printer, mfile = build_kin(env, tmp_path, "lite")
    th.set_position([1500.0, 900.0, 0.0], homing_axes="xy")
    before = list(k.get_line_positions())
    # new offsets under which the same drum angles mean the pod sits at
    # (1510, 895): c_new = c_old + L0(new pose) - L0(old pose)
    e0, e1 = k.core.eval(1500.0, 900.0), k.core.eval(1510.0, 895.0)
    d = json.loads(mfile.read_text())
    for i, line in enumerate(d["lines"]):
        line["offset"] += e1.L0[i] - e0.L0[i]
    mfile.write_text(json.dumps(d))
    pose = k.reload_machine()
    assert pose[0] == pytest.approx(1510.0, abs=1e-6)
    assert pose[1] == pytest.approx(895.0, abs=1e-6)
    # the steppers did not move: commanded positions are unchanged
    assert np.allclose(k.get_line_positions(), before, atol=1e-6)
    assert th.get_position()[:2] == pytest.approx([1510.0, 895.0], abs=1e-6)
    assert k.get_status(0)["homed_axes"] == "xy"


def test_feasibility_grid(env, tmp_path):
    k, th, printer, _ = build_kin(env, tmp_path, "pro")
    g = k.grid
    assert g.point_ok(1470.0, 860.0)
    assert not g.point_ok(20.0, 20.0)
    assert not g.point_ok(-10.0, 500.0)
    # most of the sheet is usable
    xs = np.linspace(260, 2680, 40)
    ys = np.linspace(260, 1460, 20)
    frac = np.mean([g.point_ok(x, y) for x in xs for y in ys])
    assert frac > 0.85


# ------------------------------------------------------------- extras pieces
def test_tape_math_matches_host_package(env):
    _, _, _, ex = env
    rng = np.random.default_rng(1)
    for _ in range(20):
        a = {"bl": np.zeros(2), "br": np.array([rng.uniform(2000, 3500), 0.0]),
             "tr": np.array([rng.uniform(2000, 3500), rng.uniform(1200, 2200)]),
             "tl": np.array([rng.uniform(-200, 200), rng.uniform(1200, 2200)])}
        tape = CAL.tape_from_anchors(a)
        ref = CAL.anchors_from_tape(tape)
        loc = ex.anchors_from_tape_local(tape)
        host, src = ex.anchors_from_tape(tape)
        assert src == "opentether"
        for c in ("bl", "br", "tr", "tl"):
            assert np.allclose(loc[c], ref[c], atol=1e-9)
            assert np.allclose(host[c], a[c], atol=1e-6)
        assert abs(ex.tape_check(tape, loc)) < 1e-6


def test_plan_poses_matches_host_package(env):
    ffi, lib, kin, ex = env
    d = machine_dict("pro")
    m, _, _, _ = machine_from_json(d)
    ref = CAL.plan_poses(m, 7, 4, 0.7)
    loc = ex.plan_poses_local(kin.MachineModel(d), 7, 4, 0.7)
    assert np.allclose(ref, loc)


@pytest.mark.parametrize("variant", ["pro", "lite"])
def test_solve_offsets_recovers_offsets(env, variant):
    ffi, lib, kin, ex = env
    rng = np.random.default_rng(9)
    d = machine_dict(variant)
    truth = copy.deepcopy(d)
    for line in truth["lines"]:
        line["offset"] = d["internal_length"] + rng.normal(0, 30)
        line["scale"] = 1 + rng.normal(0, 0.003)
    for line, lt in zip(d["lines"], truth["lines"]):
        line["scale"] = lt["scale"]          # scales known, offsets unknown
    core_t = kin.OTCore(ffi, lib, kin.MachineModel(truth))
    core = kin.OTCore(ffi, lib, kin.MachineModel(d))
    cx, cy = 1300.0, 800.0
    pat = [(0, 0), (1, 0), (-1, 0), (0, 1), (0, -1), (1, 1)]
    poses, Q, TT, guess = [], [], [], []
    for dx, dy in pat:
        x, y = cx + 150 * dx, cy + 150 * dy
        e = core_t.eval(x, y)
        T = np.array(e.T) + rng.normal(0, 0.3, len(e.T))   # load-cell noise
        # payouts consistent with the measured tensions
        q = []
        for i, line in enumerate(truth["lines"]):
            L0 = (d["internal_length"] + e.length[i]) / (1 + T[i] / d["EA"])
            q.append((L0 - line["offset"]) / line["scale"])
        Q.append(q)
        TT.append(list(T))
        guess.append((x + rng.normal(0, 15), y + rng.normal(0, 15), 0.0))
        poses.append((x, y, e.psi))
    c, est, rms = ex.solve_offsets(core, guess, Q, TT)
    c_true = [l["offset"] for l in truth["lines"]]
    assert rms < 1e-3
    assert np.max(np.abs(np.array(c) - c_true)) < 0.05
    assert np.max(np.abs(np.array(est)[:, :2] - np.array(poses)[:, :2])) < 0.5


def test_safety_watchdog(env):
    _, _, _, ex = env
    trips = []
    wd = ex.SafetyWatchdog(4, 4.0, 108.0, 0.1, lambda i, k, t: trips.append((i, k)))
    # idle: slack lines are fine
    for k in range(30):
        wd.on_sample(0, k * 0.0125, 0.0)
    assert not trips
    wd.moving = True
    for k in range(7):                  # 75 ms of slack: not yet
        wd.on_sample(1, 1.0 + k * 0.0125, 2.0)
    assert not trips
    wd.on_sample(1, 1.0875, 30.0)       # recovers: timer resets
    for k in range(7):
        wd.on_sample(1, 2.0 + k * 0.0125, 2.0)
    assert not trips
    for k in range(7, 10):              # > 100 ms continuous
        wd.on_sample(1, 2.0 + k * 0.0125, 2.0)
    assert trips == [(1, "slack")]
    wd.on_sample(1, 3.0, 1.0)           # latched: reported once
    assert len(trips) == 1
    wd.reset()
    wd.check_low = False                # zeroing: slack allowed, overload not
    for k in range(12):
        wd.on_sample(2, 5.0 + k * 0.0125, 0.0)
        wd.on_sample(3, 5.0 + k * 0.0125, 150.0)
    assert trips[-1] == (3, "overload") and len(trips) == 2


def test_tension_monitor(env):
    _, _, _, ex = env
    mon = ex.TensionMonitor(["a", "b"], scale=2.0)
    got = []
    mon.listeners.append(lambda i, t, v: got.append((i, t, v)))
    mon.on_samples(0, {"data": [[1.0, 1000.0, 5, 0], [1.05, 2000.0, 5, 0],
                                [1.1, None, 5, 0]]})
    assert mon.tension(1) is None
    assert mon.tension(0, avg_time=0.01) == pytest.approx(2.0 * 9.80665 * 2.0)
    assert mon.tension(0, avg_time=0.2) == pytest.approx(1.5 * 9.80665 * 2.0)
    assert len(got) == 2
    assert mon.latest_time(0) == 1.05


def test_machine_json_updates(env):
    _, _, _, ex = env
    d = machine_dict("pro")
    anchors = {"bl": (0.0, 0.0), "br": (2900.0, 0.0), "tr": (2905.0, 1700.0), "tl": (-3.0, 1702.0)}
    d2 = ex.update_machine_anchors(d, anchors)
    m, *_ = machine_from_json(d2)
    for t, line in zip(m.tethers, d2["lines"]):
        assert np.allclose(m.anchor_point(t), line["anchor"])
    d3 = ex.update_machine_stock(d2, 12.0)
    m3, *_ = machine_from_json(d3)
    assert m3.stock_thickness == 12.0
    for t, line in zip(m3.tethers, d3["lines"]):
        assert np.allclose(m3.anchor_point(t), line["anchor"])
    assert d["stock_thickness"] == 18.0          # input untouched


# ------------------------------------------------------ TETHER_TAPE command
class FakeGcmd:
    def __init__(self, params):
        self.params = params
        self.msgs = []

    def get_float(self, k, default=KeyError, **kw):
        if k in self.params:
            return float(self.params[k])
        if default is KeyError:
            raise CmdError("missing " + k)
        return default

    def get_int(self, k, default=KeyError, **kw):
        return int(self.get_float(k, default))

    def get(self, k, default=KeyError):
        return self.params.get(k, default)

    def respond_info(self, msg):
        self.msgs.append(msg)

    def error(self, msg):
        return CmdError(msg)


class FakeGcode:
    def __init__(self):
        self.commands = {}

    def register_command(self, name, func, desc=None, **kw):
        old = self.commands.get(name)
        if func is None:
            self.commands.pop(name, None)
        else:
            self.commands[name] = func
        return old


def build_extras(env, tmp_path, variant="pro"):
    _, _, _, ex = env
    k, th, printer, mfile = build_kin(env, tmp_path, variant)
    gcode = FakeGcode()
    gcode.commands["G28"] = lambda g: None
    printer.objects["gcode"] = gcode
    ot = ex.OpenTether(FakeConfig(printer, "opentether", {"opentether": {}}))
    ot.toolhead, ot.kin = th, k
    ot.monitor = ex.TensionMonitor(k.get_model().names)
    ot.watchdog = ex.SafetyWatchdog(k.get_model().n, 4.0, 108.0, 0.1, lambda *a: None)
    ot.ref_mcu = [None] * k.get_model().n
    ot.ref_source = [None] * k.get_model().n
    return ot, k, th, mfile, gcode


def test_tether_tape_command(env, tmp_path):
    ot, k, th, mfile, gcode = build_extras(env, tmp_path)
    assert "TETHER_TAPE" in gcode.commands and "TETHER_CALIBRATE" in gcode.commands
    anchors = {"bl": np.zeros(2), "br": np.array([3010.0, 0.0]),
               "tr": np.array([3002.0, 1810.0]), "tl": np.array([6.0, 1795.0])}
    tape = CAL.tape_from_anchors(anchors)
    params = {"BL_BR": tape[("bl", "br")], "BR_TR": tape[("br", "tr")],
              "TR_TL": tape[("tr", "tl")], "TL_BL": tape[("tl", "bl")],
              "BL_TR": tape[("bl", "tr")], "BR_TL": tape[("br", "tl")] + 2.0}
    g = FakeGcmd(params)
    gcode.commands["TETHER_TAPE"](g)
    d = json.loads(mfile.read_text())
    for c in ("bl", "br", "tr", "tl"):
        assert np.allclose(d["anchors_xy"][c], anchors[c], atol=1e-6)
    assert d["calibration"]["tape"]["bl-br"] == pytest.approx(3010.0)
    assert (tmp_path / "machine.json.bak").exists()
    # kinematics reloaded with the new anchors
    assert k.core.model.anchors_xy["br"] == pytest.approx((3010.0, 0.0))
    assert k.axes_max[0] == pytest.approx(3010.0)
    assert "BR-TL check: +2.0" in g.msgs[-1] or "BR-TL check: -2.0" in g.msgs[-1]
    with pytest.raises(CmdError, match="BL_TR"):
        gcode.commands["TETHER_TAPE"](FakeGcmd({k_: v for k_, v in params.items() if k_ != "BL_TR"}))


def test_set_stock_command(env, tmp_path):
    ot, k, th, mfile, gcode = build_extras(env, tmp_path, "lite")
    gcode.commands["TETHER_SET_STOCK"](FakeGcmd({"THICKNESS": 12.5}))
    d = json.loads(mfile.read_text())
    assert d["stock_thickness"] == 12.5
    assert all(line["anchor"][2] == 12.5 + 60.0 for line in d["lines"])
    assert k.core.model.stock_thickness == 12.5


def test_g28_wrapper(env, tmp_path):
    ot, k, th, mfile, gcode = build_extras(env, tmp_path, "lite")
    seen = []
    ot.prev_G28 = lambda g: seen.append(g)
    ot.gcode.create_gcode_command = lambda c, line, params: FakeGcmd(params)
    with pytest.raises(CmdError, match="TETHER_HOME"):
        gcode.commands["G28"](FakeGcmd({"X": "0"}))
    with pytest.raises(CmdError, match="TETHER_RESTORE"):
        gcode.commands["G28"](FakeGcmd({"Y": ""}))
    assert not seen
    g = FakeGcmd({})
    gcode.commands["G28"](g)
    assert seen and seen[0].params == {"Z": "0"}
    assert "homing Z only" in g.msgs[0]


def test_calibration_data_format(env, tmp_path):
    """The solver command line and data file follow the documented CLI."""
    ot, k, th, mfile, gcode = build_extras(env, tmp_path)
    cmd = ot._solver_cmd("/tmp/data.json")
    assert cmd[1:5] == ["-m", "opentether.cli", "solve-cal", "/tmp/data.json"]
    assert cmd[5:] == ["--machine", k.machine_path, "-o", k.machine_path]
