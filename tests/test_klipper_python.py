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
        self.shutdown_msgs = []

    def is_shutdown(self):
        return bool(self.shutdown_msgs)

    def invoke_shutdown(self, msg):
        self.shutdown_msgs.append(msg)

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
    assert k.axes_min[:2] == (0.0, 0.0) and k.axes_max[:2] == (3240.0, 2020.0)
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
    mon.listeners.append(lambda i, t, v, c: got.append((i, t, v)))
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
        v = self.get_float(k, default)
        return None if v is None else int(v)

    def get(self, k, default=KeyError):
        return self.params.get(k, default)

    def respond_info(self, msg):
        self.msgs.append(msg)

    def error(self, msg):
        return CmdError(msg)


class FakeGcode:
    def __init__(self):
        self.commands = {}
        self.scripts = []
        self.raw = []

    def run_script_from_command(self, script):
        self.scripts.append(script)

    def run_script(self, script):
        self.scripts.append(script)

    def respond_raw(self, msg):
        self.raw.append(msg)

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


# ------------------------------------------------- watchdog: sensor checks
def _feed(wd, i, t0, values, counts=None, dt=0.0125):
    for k, v in enumerate(values):
        wd.on_sample(i, t0 + k * dt, v, None if counts is None else counts[k])


def test_watchdog_sensor_integrity(env):
    _, _, _, ex = env
    trips = []
    mk = lambda: ex.SafetyWatchdog(2, 3.0, 95.0, 0.1, lambda i, k, v: trips.append((i, k)))
    rng = np.random.default_rng(0)
    # healthy: noisy counts, plausible changes -> nothing
    wd = mk()
    _feed(wd, 0, 0.0, [30.0] * 200, list(rng.integers(1000, 2000, 200)))
    assert not trips
    # stuck: identical raw counts for 40 samples (0.5 s), even at rest
    _feed(wd, 1, 0.0, [30.0] * 45, [777] * 45)
    assert trips == [(1, "stuck")]
    # saturated HX711
    trips.clear()
    wd = mk()
    _feed(wd, 0, 0.0, [30.0, 30.0], [5, ex.HX711_SAT])
    assert trips == [(0, "saturated")]
    # erratic: two spikes (4 jumps > max_rate) within 1 s
    trips.clear()
    wd = mk()
    vals = [30.0] * 10 + [80.0] + [30.0] * 10 + [80.0] + [30.0] * 3
    _feed(wd, 0, 0.0, vals, list(range(len(vals))))
    assert trips == [(0, "erratic")]
    # one spike alone is only counted
    trips.clear()
    wd = mk()
    vals = [30.0] * 10 + [80.0] + [30.0] * 100
    _feed(wd, 0, 0.0, vals, list(range(len(vals))))
    assert not trips and wd.events["erratic"] == 2
    # dropouts: three gaps of > 4 sample periods within 2 s
    trips.clear()
    wd = mk()
    for k, t in enumerate([0.0, 0.1, 0.2, 0.3]):
        wd.on_sample(0, t, 30.0, k)
    assert trips == [(0, "dropouts")]
    # reported HX711 error counter increases -> immediate trip
    trips.clear()
    wd = mk()
    wd.on_errors(1, 0, 0)
    wd.on_errors(1, 0, 0)
    assert not trips
    wd.on_errors(1, 1, 0)
    assert trips == [(1, "sensor error")]


def test_watchdog_limits_with_counts(env):
    _, _, _, ex = env
    trips = []
    wd = ex.SafetyWatchdog(2, 3.0, 95.0, 0.1, lambda i, k, v: trips.append((i, k, v)))
    # overload is armed at rest too (motors near their slip force)
    _feed(wd, 0, 0.0, [96.0] * 10, list(range(10)))
    assert trips and trips[0][:2] == (0, "overload")
    wd.reset()
    trips.clear()
    # slack only while moving
    _feed(wd, 1, 5.0, [0.5] * 20, list(range(20)))
    assert not trips
    wd.moving = True
    _feed(wd, 1, 6.0, [0.5] * 20, list(range(20)))
    assert trips[0][:2] == (1, "slack")


# --------------------------------------------- supervisor and trip actions
class FakePwmTool:
    """[pwm_tool router]: value + an MCU pin that records set_pwm calls."""

    def __init__(self, value=0.0):
        self.last_value = value
        self.last_print_time = 0.0
        self.calls = []
        mcu = types.SimpleNamespace(estimated_print_time=lambda e: 100.0)
        self.mcu_pin = types.SimpleNamespace(
            get_mcu=lambda: mcu, set_pwm=lambda pt, v: self.calls.append((pt, v)))

    def get_status(self, eventtime):
        return {"value": self.last_value}


def build_ot_connected(env, tmp_path, variant="lite", opts=None):
    """[opentether] with the parts of klippy:connect that need no chelper."""
    ot, k, th, mfile, gcode = build_extras(env, tmp_path, variant)
    _, _, _, ex = env
    if opts:
        for key, v in opts.items():
            setattr(ot, key, v)
    m = k.get_model()
    ot.watchdog = ex.SafetyWatchdog(m.n, m.t_min * 0.5, 95.0, 0.1, ot._safety_trip)
    ot.monitor.listeners.append(ot.watchdog.on_sample)
    ot.reactor = types.SimpleNamespace(monotonic=lambda: 10.0, register_callback=lambda cb: cb(10.0),
                                       pause=lambda t: t, NOW=0.0)
    ot.printer.get_reactor = lambda: ot.reactor
    ot.printer.objects["mcu"] = types.SimpleNamespace(estimated_print_time=lambda e: e)
    th.check_busy = lambda e: (e + 1.0, e, True)        # moving
    return ot, k, th, gcode


def test_trip_with_router_on_turns_it_off_then_shuts_down(env, tmp_path):
    ot, k, th, gcode = build_ot_connected(env, tmp_path)
    router = FakePwmTool(1.0)
    ot.printer.objects["pwm_tool router"] = router
    assert ot._spindle_on()
    ot.watchdog.trip(0, "slack", 1.0, 10.0)
    # off scheduled at estimated print time + margin, outside the queue
    assert router.calls == [(100.0 + ot.router_off_margin, 0.0)]
    assert router.last_value == 0.0
    assert ot.printer.shutdown_msgs and "slack" in ot.printer.shutdown_msgs[0]


def test_trip_router_off_job_pauses_procedure_aborts(env, tmp_path):
    ot, k, th, gcode = build_ot_connected(env, tmp_path)
    ot.printer.objects["pwm_tool router"] = FakePwmTool(0.0)
    # printing (virtual_sdcard active), router off -> pause, no shutdown
    ot.printer.objects["virtual_sdcard"] = types.SimpleNamespace(is_active=lambda: True)
    ot.printer.objects["pause_resume"] = types.SimpleNamespace(
        send_pause_command=lambda: gcode.scripts.append("<pause>"))
    ot.watchdog.moving = True
    ot.watchdog.trip(1, "overload", 99.0, 10.0)
    assert not ot.printer.shutdown_msgs
    assert gcode.scripts[:2] == ["<pause>", "PAUSE"]
    # procedure running -> abort flag, the procedure raises at its next step
    ot.watchdog.reset()
    gcode.scripts.clear()
    ot.busy = True
    ot.watchdog.trip(2, "stale", 0.7, 10.0)
    assert not gcode.scripts and ot.abort_msg
    with pytest.raises(CmdError, match="stopped.*aborted"):
        ot._check_abort()
    ot.busy = False
    # ACTION=shutdown always shuts down
    ot.watchdog.reset()
    ot.safety_action = "shutdown"
    ot.watchdog.trip(0, "stuck", 30.0, 10.0)
    assert ot.printer.shutdown_msgs


def test_supervisor_stale_always_armed_and_plausibility(env, tmp_path):
    ot, k, th, gcode = build_ot_connected(env, tmp_path, "lite")
    th.set_position([1620.0, 1010.0, 0.0], homing_axes="xy")
    n = k.get_model().n
    ev = k.core.eval(1620.0, 1010.0)
    # idle (not moving) and busy: a silent cell still trips "stale"
    th.check_busy = lambda e: (e, e, True)
    ot.busy = True
    for i in range(n):
        ot.monitor.on_samples(i, {"data": [[9.0, ev.T[i] / 9.80665e-3, i, 0]]})
    ot.ready_time = 0.0
    ot._supervise(9.2)
    assert ot.watchdog.tripped is None
    ot._supervise(9.6)
    assert ot.watchdog.tripped[1] == "stale"
    assert ot.abort_msg                  # busy -> procedure abort
    # plausibility: moving, a cell reads 45 N too high for 0.5 s (sum off
    # by more than 35 % of the planned sum, no single-line limit hit)
    ot.busy = False
    ot.abort_msg = None
    ot.watchdog.reset()
    th.check_busy = lambda e: (e + 1.0, e, False)
    mr = types.SimpleNamespace(trapqs={"toolhead": types.SimpleNamespace(
        get_trapq_position=lambda pt: ((1620.0, 1010.0, 0.0), 10.0))})
    ot.printer.objects["motion_report"] = mr
    t = 20.0
    rng = np.random.default_rng(1)
    for step in range(14):
        for k_ in range(4):
            t += 0.0125
            for i in range(n):
                T = ev.T[i] + (45.0 if i == 0 else 0.0)
                ot.monitor.on_samples(i, {"data": [[t, T / 9.80665e-3, int(rng.integers(0, 1e6)), 0]]})
        ot._supervise(t + 0.01)
        if ot.watchdog.tripped:
            break
    assert ot.watchdog.tripped and ot.watchdog.tripped[1] == "implausible"


def test_estop_button(env, tmp_path):
    ot, k, th, gcode = build_ot_connected(env, tmp_path)
    router = FakePwmTool(1.0)
    ot.printer.objects["pwm_tool router"] = router
    ot.estop_pin = "^PD3"
    ot._estop_cb(1.0, 0)
    assert not ot.printer.shutdown_msgs and ot.estop_pressed is False
    ot._estop_cb(2.0, 1)
    assert ot.estop_pressed and router.calls and "E-stop" in ot.printer.shutdown_msgs[0]


def test_estop_pin_registers_button(env, tmp_path):
    _, _, _, ex = env
    k, th, printer, mfile = build_kin(env, tmp_path, "lite")
    gcode = FakeGcode()
    printer.objects["gcode"] = gcode
    regs = []
    printer.objects["buttons"] = types.SimpleNamespace(register_buttons=lambda pins, cb: regs.append((pins, cb)))
    ot = ex.OpenTether(FakeConfig(printer, "opentether", {"opentether": {"estop_pin": "^PD3"}}))
    assert regs and regs[0][0] == ["^PD3"] and regs[0][1] == ot._estop_cb


def test_motor_disable_guards(env, tmp_path):
    ot, k, th, gcode = build_ot_connected(env, tmp_path)
    seen = []
    ot.prev_stepper_enable = lambda g: seen.append(("enable", g.params))
    ot.prev_restart = {"FIRMWARE_RESTART": lambda g: seen.append(("restart", g.params))}
    # nothing tensioned yet: pass through
    ot._cmd_set_stepper_enable(FakeGcmd({"STEPPER": "stepper_bl_lo", "ENABLE": 0}))
    ot._cmd_guarded_restart("FIRMWARE_RESTART", FakeGcmd({}))
    assert len(seen) == 2
    th.set_position([1620.0, 1010.0, 0.0], homing_axes="xy")
    with pytest.raises(CmdError, match="holds a line"):
        ot._cmd_set_stepper_enable(FakeGcmd({"STEPPER": "stepper_bl_lo", "ENABLE": 0}))
    ot._cmd_set_stepper_enable(FakeGcmd({"STEPPER": "stepper_z", "ENABLE": 0}))
    ot._cmd_set_stepper_enable(FakeGcmd({"STEPPER": "stepper_bl_lo", "ENABLE": 1}))
    ot._cmd_set_stepper_enable(FakeGcmd({"STEPPER": "stepper_bl_lo", "ENABLE": 0, "CONFIRM": 1}))
    with pytest.raises(CmdError, match="backdrive"):
        ot._cmd_guarded_restart("FIRMWARE_RESTART", FakeGcmd({}))
    ot._cmd_guarded_restart("FIRMWARE_RESTART", FakeGcmd({"CONFIRM": 1}))
    ot.printer.shutdown_msgs.append("M112")          # after M112: allowed
    ot._cmd_guarded_restart("FIRMWARE_RESTART", FakeGcmd({}))
    assert len(seen) == 7


def test_procedures_refuse_with_router_on(env, tmp_path):
    ot, k, th, gcode = build_ot_connected(env, tmp_path)
    ot.printer.objects["pwm_tool router"] = FakePwmTool(1.0)
    with pytest.raises(CmdError, match="M5"):
        ot.cmd_TETHER_DEPLOY(FakeGcmd({"LINE": "bl_lo", "LENGTH": 5}))
    with pytest.raises(CmdError, match="M5"):
        ot.cmd_TETHER_RESTORE(FakeGcmd({}))


# ----------------------------------------------------------- trim / resume
def test_trim_update(env):
    _, _, _, ex = env
    k = [30.0, 45.0, 500.0]
    d = ex.trim_update([3.0, -4.5, 0.0], k, sigma_T=1.0, sigma_c=0.2)
    # damped LS: d = k e / (k^2 + (sigma_T/sigma_c)^2)
    assert d[0] == pytest.approx(30 * 3.0 / (900 + 25))
    assert d[1] == pytest.approx(45 * -4.5 / (2025 + 25))
    assert d[2] == 0.0
    # clipped to max_step including what this call already applied
    d = ex.trim_update([30.0, -30.0], [30.0, 30.0], max_step=0.3, done=[0.25, 0.0])
    assert d == pytest.approx([0.05, -0.3])


GCODE = """; OpenTether job
G21
G90
M3 S18000
G0 X10 Y10
G1 Z-3 F300
G1 X50 Y10 F2000
G1 X50 Y40
TETHER_SAFETY
G91
G1 X5
G90
M8
G2 X60 Y50 I5 J5 F1500
G1 Z-6
X70 Y55
M5
"""


def test_scan_gcode_state(env):
    _, _, _, ex = env
    lines = GCODE.splitlines()
    st = ex.scan_gcode_state(lines, line_no=8)
    assert (st["x"], st["y"], st["z"]) == (50.0, 10.0, -3.0)
    assert st["feed"] == 2000 and st["spindle"] and st["s"] == 18000 and st["absolute"]
    assert st["text"] == "G1 X50 Y40"
    assert st["position"] == sum(len(l) + 1 for l in lines[:7])
    st2 = ex.scan_gcode_state(lines, position=st["position"])
    assert st2["line"] == 8 and st2["x"] == 50.0
    st = ex.scan_gcode_state(lines, line_no=17)
    assert (st["x"], st["y"], st["z"]) == (70.0, 55.0, -6.0)    # incl. G91 X5, modal X Y
    assert st["dust"] and st["feed"] == 1500 and st["text"] == "M5"
    st = ex.scan_gcode_state(lines, line_no=12)
    assert st["x"] == 55.0 and not st["absolute"]
    assert ex.scan_gcode_state(["G20", "G0 X1"], line_no=3)["inch"]


def test_resume_job(env, tmp_path):
    ot, k, th, gcode = build_ot_connected(env, tmp_path)
    gdir = tmp_path / "gcodes"
    gdir.mkdir()
    (gdir / "job.gcode").write_text(GCODE)
    ot.printer.objects["virtual_sdcard"] = types.SimpleNamespace(
        sdcard_dirname=str(gdir), is_active=lambda: False)
    lines = GCODE.splitlines()
    pos = sum(len(l) + 1 for l in lines[:7])
    ot.checkpoint = {"file": "job.gcode", "position": pos, "work_offset": [1400.0, 800.0, -25.0],
                     "pose": [1450.0, 810.0, 0.0], "reason": "shutdown"}
    g = FakeGcmd({})
    ot.cmd_TETHER_RESUME_JOB(g)                  # dry run
    assert "dry run" in g.msgs[-1] and "line 8" in g.msgs[-1] and not gcode.scripts
    with pytest.raises(CmdError, match="not located"):
        ot.cmd_TETHER_RESUME_JOB(FakeGcmd({"CONFIRM": 1}))
    th.set_position([1600.0, 900.0, 40.0], homing_axes="xyz")
    ot.cmd_TETHER_RESUME_JOB(FakeGcmd({"CONFIRM": 1}))
    sc = gcode.scripts
    assert sc[:2] == ["G90", "G21"]
    assert sc[2] == "G92 X200.0000 Y100.0000 Z65.0000"
    assert sc[3] == "_OT_RAISE" and sc[4].startswith("G0 X50.0000 Y10.0000")
    assert "M3 S18000" in sc and "G1 Z-3.0000 F300" in sc
    assert sc[-3:] == ["M23 job.gcode", "M26 S%d" % pos, "M24"]
    assert sc.index("M3 S18000") < sc.index("G1 Z-3.0000 F300") < sc.index("M24")
    # explicit LINE= on another file keeps the current G92
    gcode.scripts.clear()
    ot.cmd_TETHER_RESUME_JOB(FakeGcmd({"FILE": "job.gcode", "LINE": 15, "CONFIRM": 1}))
    assert not any(s.startswith("G92") for s in gcode.scripts) and "M8" in gcode.scripts


def test_checkpoint_tick(env, tmp_path):
    ot, k, th, gcode = build_ot_connected(env, tmp_path)
    th.set_position([1600.0, 900.0, 40.0], homing_axes="xy")
    sd = types.SimpleNamespace(is_active=lambda: True, file_path=lambda: "/g/job.gcode",
                               file_position=1234)
    ot.printer.objects["virtual_sdcard"] = sd
    ot.printer.objects["gcode_move"] = types.SimpleNamespace(get_status=lambda e: {
        "position": [1600.0, 900.0, 40.0, 0.0], "gcode_position": [200.0, 100.0, 5.0, 0.0]})
    cbs = []
    th.register_lookahead_callback = lambda cb: cbs.append(cb)
    ot._checkpoint_tick(1.0, 50.0)
    assert len(cbs) == 1 and ot.checkpoint is None
    cbs[0](55.0)                                 # moves up to here end at t = 55
    ot._checkpoint_tick(1.1, 54.0)
    assert ot.checkpoint is None
    ot._checkpoint_tick(1.2, 55.5)
    cp = json.loads((tmp_path / "opentether_job.json").read_text())
    assert cp["position"] == 1234 and cp["work_offset"] == [1400.0, 800.0, 35.0]
    assert cp["reason"] == "periodic"
    ot._handle_shutdown()
    assert json.loads((tmp_path / "opentether_job.json").read_text())["reason"] == "shutdown"


def test_solver_support_detection(env, tmp_path):
    """The installed solve-cal is probed in a subprocess (never blocking
    the reactor) for importability and the --fit-ea / --fit-post flags."""
    ot, k, th, gcode = build_ot_connected(env, tmp_path)
    import time as _time
    ot.reactor.pause = lambda t: _time.sleep(0.01)
    ot.reactor.monotonic = _time.monotonic
    ok, flags, why = ot._solver_support()
    assert ok, why
    assert flags <= {"--fit-ea", "--fit-post"}
    # a fake solver: reports the flags and records its command line
    fake = tmp_path / "fakepy"
    log = tmp_path / "args.txt"
    fake.write_text("#!/bin/sh\nif [ \"$1\" = \"-c\" ]; then exit 0; fi\n"
                    "case \"$*\" in *--help*) echo 'usage: --fit-ea --fit-post'; exit 0;; esac\n"
                    "echo \"$*\" > %s\nexit 0\n" % log)
    fake.chmod(0o755)
    ot.solver_python = str(fake)
    ot._reload = lambda reset_trim=False: None
    g = FakeGcmd({})
    ot._run_solver(g, str(tmp_path / "data.json"), n_levels=2)
    args = log.read_text()
    assert "solve-cal" in args and "--fit-post" in args and "--fit-ea" in args
    ot._run_solver(g, str(tmp_path / "data.json"), n_levels=1)
    assert "--fit-ea" not in log.read_text() and "--fit-post" not in log.read_text()
    # an older solve-cal without the flags: run without them, say so
    fake.write_text(fake.read_text().replace("usage: --fit-ea --fit-post", "usage: --no-scales"))
    g = FakeGcmd({})
    ot._run_solver(g, str(tmp_path / "data.json"), n_levels=2)
    assert "--fit" not in log.read_text()
    assert any("line EA and post compliance not fitted" in msg for msg in g.msgs)
