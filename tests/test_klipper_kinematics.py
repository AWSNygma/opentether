"""Golden tests: firmware/klipper/klippy/chelper/kin_opentether.c against the
Python reference in src/opentether (docs/kinematics.md).

The C file is compiled with cc together with Klipper's trapq.c (or the
layout-compatible shim) and a small harness that builds `struct move`
objects, then loaded with cffi using the same declarations install.sh
patches into Klipper.
"""
import copy
import json
import math
import sys
from pathlib import Path

import numpy as np
import pytest

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO / "firmware" / "klipper" / "test"))

import otharness  # noqa: E402
from opentether import kinematics as K  # noqa: E402
from opentether import statics as S  # noqa: E402
from opentether.export import machine_from_json  # noqa: E402

pytest.importorskip("cffi")

TOL = 1e-6  # mm
VARIANTS = ["pro", "lite"]


@pytest.fixture(scope="module")
def ffi_lib():
    return otharness.load()


@pytest.fixture(scope="module")
def kin():
    return otharness.kin_module()


def machine_dict(variant):
    with open(REPO / "config" / "machines" / f"{variant}.machine.json") as fh:
        return json.load(fh)


def randomize(d, rng):
    """Random per-line offsets (around internal_length) and drum scales."""
    d = copy.deepcopy(d)
    for line in d["lines"]:
        line["offset"] = d["internal_length"] + rng.normal(0, 25.0)
        line["scale"] = 1.0 + rng.normal(0, 0.005)
    return d


def with_stiffness(d, k):
    d = copy.deepcopy(d)
    d["anchor_stiffness"] = k
    return d


def reference(d, pose, rows=None):
    """Python reference for every line at pose: (pos, T, L0, q, valid).

    Same steps as statics.commanded_unstretched (distribution at the nominal
    anchors, then 4 passes: deflect the posts by the line pulls, recompute
    line states and distribution); the result is also checked against
    commanded_unstretched itself."""
    m, off, sc, _ = machine_from_json(d)
    rows = d["rows"] if rows is None else rows
    A0 = m.anchor_array()
    st = K.line_states(m, pose)
    if not all(np.isfinite(s.length) for s in st):
        return None
    dist = S.tension_distribution(m, pose, rows=rows, states=st)
    defl = np.zeros((m.n, 2))
    if math.isfinite(m.anchor_stiffness):
        for _ in range(4):
            A = S.deflected_anchors(m, st, dist.tension, A0)
            defl = A[:, :2] - A0[:, :2]
            st = K.line_states(m, pose, A)
            if not all(np.isfinite(s.length) for s in st):
                return None
            dist = S.tension_distribution(m, pose, rows=rows, states=st)
    path = np.array([s.length for s in st])
    L0 = K.unstretched(m, path, dist.tension)
    L0_cu, dist_cu = S.commanded_unstretched(m, pose, rows=rows)
    assert np.array_equal(L0, L0_cu) and np.array_equal(dist.tension, dist_cu.tension)
    q = (L0 - off) / sc
    theta = np.array([K.drum_angle(m, v) for v in q])
    return dict(pos=theta * m.winch.drum_radius, T=dist.tension, L0=L0, q=q,
                feasible=dist.feasible, wrap_ok=all(s.valid for s in st), states=st,
                defl=defl)


def yaw_of(d, x, y, use_map):
    if not use_map or not d.get("yaw_map"):
        return 0.0
    _, _, _, ym = machine_from_json(d)
    return ym(x, y)


class Setup:
    def __init__(self, ffi, lib, kin, d, use_map=True):
        self.ffi, self.lib, self.d = ffi, lib, d
        self.core = kin.OTCore(ffi, lib, kin.MachineModel(d), use_yaw_map=use_map)
        self.sks = [ffi.gc(lib.opentether_stepper_alloc(self.core.shared, i), lib.free)
                    for i in range(len(d["lines"]))]
        self.move = ffi.gc(lib.ot_harness_move_new(), lib.free)

    def at_coord(self, x, y):
        return np.array([self.lib.ot_harness_calc_coord(sk, x, y, 0.0) for sk in self.sks])

    def along_move(self, start, direction, v0, accel, t):
        lib = self.lib
        lib.ot_harness_move_set(self.move, 10.0, 5.0, v0, accel, start[0], start[1], 3.0,
                                direction[0], direction[1], 0.0)
        return np.array([lib.ot_harness_calc(sk, self.move, t) for sk in self.sks])


def sheet_poses(d, rng, n, use_map, feasible_only=True, inset=0.0):
    x0, y0 = d["sheet_origin"]
    sx, sy = d["sheet_size"]
    out = []
    while len(out) < n:
        x = rng.uniform(x0 + inset, x0 + sx - inset)
        y = rng.uniform(y0 + inset, y0 + sy - inset)
        pose = (x, y, yaw_of(d, x, y, use_map))
        ref = reference(d, pose)
        if ref is None or (feasible_only and not ref["feasible"]):
            continue
        out.append((pose, ref))
    return out


# post stiffness (N/mm per post): rigid, the machine file's 500, and a soft
# 50 N/mm post (deflections of several mm) that stresses the fixed point
STIFFNESS = [None, "file", 50.0]


@pytest.mark.parametrize("stiffness", STIFFNESS, ids=["rigid", "k500", "k50"])
@pytest.mark.parametrize("use_map", [True, False], ids=["yawmap", "noyaw"])
@pytest.mark.parametrize("variant", VARIANTS)
def test_golden_positions(ffi_lib, kin, variant, use_map, stiffness):
    ffi, lib = ffi_lib
    rng = np.random.default_rng(VARIANTS.index(variant) * 2 + int(use_map))
    base = machine_dict(variant)
    assert base["anchor_stiffness"] == 500.0
    if stiffness != "file":
        base = with_stiffness(base, stiffness)
    for trial in range(3):
        d = randomize(base, rng)
        s = Setup(ffi, lib, kin, d, use_map)
        worst = worst_L0 = 0.0
        for pose, ref in sheet_poses(d, rng, 120, use_map):
            got = s.at_coord(pose[0], pose[1])
            worst = max(worst, float(np.max(np.abs(got - ref["pos"]))))
            e = s.core.eval(pose[0], pose[1])
            assert e.valid and e.feasible
            assert e.psi == pytest.approx(pose[2], abs=1e-12)
            np.testing.assert_allclose(e.T, ref["T"], atol=1e-7)
            np.testing.assert_allclose(e.L0, ref["L0"], atol=1e-7)
            worst_L0 = max(worst_L0, float(np.max(np.abs(np.array(e.L0) - ref["L0"]))))
            np.testing.assert_allclose(e.q, ref["q"], atol=1e-7)
            np.testing.assert_allclose(e.length, [st.length for st in ref["states"]], atol=1e-9)
            np.testing.assert_allclose(e.wrap, [st.wrap for st in ref["states"]], atol=1e-12)
            np.testing.assert_allclose(e.defl, ref["defl"], atol=1e-9)
        assert worst <= TOL, worst
        # the C fixed point stops once a pass leaves the anchors unchanged;
        # that must not move the result away from the 4-pass reference
        assert worst_L0 <= 1e-9, worst_L0
        if stiffness is None:
            assert np.all(np.array(e.defl) == 0.0)
        else:
            assert np.max(np.abs(e.defl)) > 0.01
        st = s.core.stats()
        assert st["geometry_errors"] == 0


@pytest.mark.parametrize("variant", VARIANTS)
def test_golden_along_moves(ffi_lib, kin, variant):
    """Positions from real trapezoidal `struct move`s (move_get_coord)."""
    ffi, lib = ffi_lib
    rng = np.random.default_rng(7)
    d = randomize(machine_dict(variant), rng)
    s = Setup(ffi, lib, kin, d)
    worst = 0.0
    for pose, _ in sheet_poses(d, rng, 60, True, inset=150.0):
        a = rng.uniform(0, 2 * math.pi)
        r = (math.cos(a), math.sin(a))
        v0, acc, t = rng.uniform(0, 40), rng.uniform(-500, 500), rng.uniform(0, 0.5)
        dist = (v0 + 0.5 * acc * t) * t
        x, y = pose[0] + r[0] * dist, pose[1] + r[1] * dist
        got = s.along_move(pose[:2], r, v0, acc, t)
        ref = reference(d, (x, y, yaw_of(d, x, y, True)))
        worst = max(worst, float(np.max(np.abs(got - ref["pos"]))))
    assert worst <= TOL, worst


def test_golden_lite_including_infeasible(ffi_lib, kin):
    """Lite (3 rows, no symmetric line pairs): the clamp-and-repeat path
    must agree even where the distribution saturates."""
    ffi, lib = ffi_lib
    rng = np.random.default_rng(3)
    d = randomize(machine_dict("lite"), rng)
    s = Setup(ffi, lib, kin, d)
    n_inf, worst = 0, 0.0
    for _ in range(400):
        x, y = rng.uniform(140, 2800), rng.uniform(140, 1580)
        ref = reference(d, (x, y, yaw_of(d, x, y, True)))
        if ref is None:
            continue
        n_inf += not ref["feasible"]
        worst = max(worst, float(np.max(np.abs(s.at_coord(x, y) - ref["pos"]))))
    assert n_inf > 10
    assert worst <= TOL, worst


def test_drum_model_without_fleet(ffi_lib, kin):
    """fleet_distance = 0 (self-traversing drum): linear payout."""
    ffi, lib = ffi_lib
    rng = np.random.default_rng(11)
    d = randomize(machine_dict("pro"), rng)
    d["winch"]["fleet_distance"] = 0.0
    s = Setup(ffi, lib, kin, d)
    m, _, _, _ = machine_from_json(d)
    for th in np.linspace(-3, 160, 17):
        assert s.core.drum_payout(th) == pytest.approx(float(K.drum_payout(m, th)), abs=1e-9)
    for pose, ref in sheet_poses(d, rng, 40, True):
        np.testing.assert_allclose(s.at_coord(*pose[:2]), ref["pos"], atol=TOL)


def test_drum_model_inverse(ffi_lib, kin):
    ffi, lib = ffi_lib
    d = machine_dict("pro")
    s = Setup(ffi, lib, kin, d)
    m, _, _, _ = machine_from_json(d)
    for q in np.linspace(-50, 3300, 31):
        th = s.core.drum_angle(q)
        assert th == pytest.approx(K.drum_angle(m, q), abs=1e-11)
        assert s.core.drum_payout(th) == pytest.approx(q, abs=1e-9)


def test_rank_deficient_rows_use_pinv_fallback(ffi_lib, kin):
    """Pro with both decks at the same height but 5 controlled rows: Mx/My
    rows are multiples of Fy/Fx (rank 3), Cholesky fails and the Jacobi
    pseudo-inverse must reproduce numpy.linalg.pinv."""
    ffi, lib = ffi_lib
    rng = np.random.default_rng(5)
    d = randomize(machine_dict("pro"), rng)
    d["anchor_height_above_stock"]["hi"] = d["anchor_height_above_stock"]["lo"]
    for line in d["lines"]:
        line["exit"][2] = 60.0
        line["anchor"][2] = d["stock_thickness"] + 60.0
    assert d["rows"] == [0, 1, 5, 3, 4]
    s = Setup(ffi, lib, kin, d)
    for pose, ref in sheet_poses(d, rng, 40, True, inset=300.0):
        np.testing.assert_allclose(s.at_coord(*pose[:2]), ref["pos"], atol=TOL)


def test_cache_hits_and_invalidation(ffi_lib, kin):
    ffi, lib = ffi_lib
    d = machine_dict("pro")
    s = Setup(ffi, lib, kin, d)
    n = len(s.sks)
    s.core.reset_stats()
    p1 = s.along_move((900.0, 700.0), (1.0, 0.0), 20.0, 0.0, 0.25)
    st = s.core.stats()
    assert st["calls"] == n and st["cache_hits"] == n - 1
    # same move pointer + time again: all hits, same values
    p1b = s.along_move((900.0, 700.0), (1.0, 0.0), 20.0, 0.0, 0.25)
    assert s.core.stats()["cache_hits"] == 2 * n - 1
    assert np.array_equal(p1, p1b)
    # same move pointer and time but different contents (like the stack move
    # in itersolve_calc_position_from_coord or the input shaper): no stale hit
    p2 = s.along_move((1500.0, 900.0), (1.0, 0.0), 20.0, 0.0, 0.25)
    ref2 = reference(d, (1505.0, 900.0, yaw_of(d, 1505.0, 900.0, True)))
    np.testing.assert_allclose(p2, ref2["pos"], atol=TOL)
    a = s.at_coord(1000.0, 800.0)
    b = s.at_coord(1100.0, 800.0)
    np.testing.assert_allclose(b, reference(d, (1100.0, 800.0, yaw_of(d, 1100, 800, True)))["pos"], atol=TOL)
    assert not np.allclose(a, b)
    # reconfiguration invalidates the cache (generation counter)
    gen = s.core.stats()["generation"]
    d2 = copy.deepcopy(d)
    d2["lines"][0]["offset"] += 10.0
    s.core.set_model(kin.MachineModel(d2))
    assert s.core.stats()["generation"] > gen
    b2 = s.at_coord(1100.0, 800.0)
    np.testing.assert_allclose(b2, reference(d2, (1100.0, 800.0, yaw_of(d2, 1100, 800, True)))["pos"], atol=TOL)
    assert b2[0] != b[0]


def test_invalid_geometry_returns_last_valid(ffi_lib, kin):
    ffi, lib = ffi_lib
    d = machine_dict("pro")
    s = Setup(ffi, lib, kin, d)
    s.core.reset_stats()
    good = s.at_coord(1000.0, 800.0)
    # put the bl exit pulley centre on the BL anchor: d = 0 < r
    bad_xy = (132.0, 132.0)
    e = s.core.eval(*bad_xy, psi=0.0)
    assert not e.valid
    s2 = Setup(ffi, lib, kin, copy.deepcopy(d), use_map=False)
    fresh = s2.at_coord(*bad_xy)          # never had a valid value
    assert np.all(fresh == 0.0)           # = sk->commanded_pos
    assert s2.core.stats()["geometry_errors"] == len(s2.sks)
    # with a valid history every stepper holds its last valid position
    got = np.array([lib.ot_harness_calc_coord(sk, 132.0, 132.0, 0.0) for sk in s.sks])
    assert np.array_equal(got, good)
    assert s.core.stats()["geometry_errors"] >= len(s.sks)
    # recovers once the geometry is valid again
    np.testing.assert_allclose(s.at_coord(1200.0, 800.0),
                               reference(d, (1200.0, 800.0, yaw_of(d, 1200, 800, True)))["pos"],
                               atol=TOL)


def test_warning_counters(ffi_lib, kin):
    ffi, lib = ffi_lib
    d = machine_dict("lite")
    s = Setup(ffi, lib, kin, d)
    s.core.reset_stats()
    s.at_coord(1470.0, 860.0)
    st = s.core.stats()
    assert st["wrap_warnings"] == 0 and st["infeasible"] == 0
    s.at_coord(160.0, 1560.0)             # far corner: saturated tensions
    st = s.core.stats()
    assert st["infeasible"] + st["wrap_warnings"] >= 1


def test_config_validation(ffi_lib):
    ffi, lib = ffi_lib
    sh = ffi.gc(lib.opentether_shared_alloc(), lib.free)
    rows = ffi.new("int[]", [0, 1, 5])
    assert lib.opentether_set_params(sh, 9, 3, rows, 1., 0., 1., 2., 1.5, 8., 0., 1., 0.) != 0
    assert lib.opentether_set_params(sh, 4, 3, rows, 1., 0., 3., 2., 1.5, 8., 0., 1., 0.) != 0
    assert lib.opentether_set_line(sh, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1.) != 0  # wrap must be +-1
    psi = ffi.new("double[]", 4097)
    assert lib.opentether_set_yaw_map(sh, 4097, 1, 0, 0, 1, 1, psi) != 0
    buf = ffi.new("double[]", 200)
    assert lib.opentether_eval(sh, 0., 0., 0., 0, buf, 200) == -2  # not configured


@pytest.mark.parametrize("variant", VARIANTS)
def test_eval_with_given_tensions_and_tref(ffi_lib, kin, variant):
    """opentether_eval_ex: (a) given (e.g. measured) tensions: posts
    deflected by those tensions (fixed point on the anchors), stretch from
    them; (b) t_ref: distribution planned around another pretension (used by
    the two-level calibration), same fixed point as commanded_unstretched."""
    ffi, lib = ffi_lib
    rng = np.random.default_rng(21)
    d = randomize(machine_dict(variant), rng)
    s = Setup(ffi, lib, kin, d)
    m, off, sc, _ = machine_from_json(d)
    for pose, _ in sheet_poses(d, rng, 25, True, inset=200.0):
        T = rng.uniform(10, 70, m.n)
        A0 = m.anchor_array()
        st = K.line_states(m, pose)
        for _ in range(4):
            st = K.line_states(m, pose, S.deflected_anchors(m, st, T, A0))
        L0 = K.unstretched(m, np.array([x.length for x in st]), T)
        e = s.core.eval(pose[0], pose[1], pose[2], tensions=T)
        np.testing.assert_allclose(e.length, [x.length for x in st], atol=1e-9)
        np.testing.assert_allclose(e.L0, L0, atol=1e-9)
        np.testing.assert_allclose(e.T, T, atol=0)
        for lvl in (15.0, 45.0):
            st = K.line_states(m, pose)
            dist = S.tension_distribution(m, pose, rows=d["rows"], states=st, t_ref=lvl)
            for _ in range(4):
                st = K.line_states(m, pose, S.deflected_anchors(m, st, dist.tension, A0))
                dist = S.tension_distribution(m, pose, rows=d["rows"], states=st, t_ref=lvl)
            L0 = K.unstretched(m, np.array([x.length for x in st]), dist.tension)
            e = s.core.eval(pose[0], pose[1], t_ref=lvl)
            np.testing.assert_allclose(e.T, dist.tension, atol=1e-7)
            np.testing.assert_allclose(e.L0, L0, atol=1e-9)
            assert abs(np.mean(e.T) - lvl) < 12.0
    # eval_ex never changes the shared configuration
    before = s.at_coord(1620.0, 1010.0)
    s.core.eval(1620.0, 1010.0, t_ref=45.0)
    np.testing.assert_array_equal(s.at_coord(1620.0, 1010.0), before)


def test_posts_and_offset_setters(ffi_lib, kin):
    ffi, lib = ffi_lib
    d = machine_dict("pro")
    s = Setup(ffi, lib, kin, d)
    model = kin.MachineModel(d)
    assert model.posts == [0, 1, 2, 3, 0, 1, 2, 3]       # lo and hi share a post
    assert model.anchor_stiffness == 500.0
    assert kin.MachineModel(with_stiffness(d, None)).anchor_stiffness is None
    bad = ffi.new("int[]", [0, 1, 2, 9, 0, 1, 2, 3])
    assert lib.opentether_set_posts(s.core.shared, 8, bad, 500.0) != 0
    assert lib.opentether_set_posts(s.core.shared, 4, bad, 500.0) != 0
    # live offset change: one line moves by exactly the offset change
    p0 = s.at_coord(1620.0, 1010.0)
    gen = s.core.stats()["generation"]
    s.core.set_offset(2, s.core.offsets[2] - 0.05)
    assert s.core.stats()["generation"] > gen
    p1 = s.at_coord(1620.0, 1010.0)
    dq = p1 - p0
    assert np.all(dq[[0, 1, 3, 4, 5, 6, 7]] == 0.0)
    m, _, _, _ = machine_from_json(d)
    assert dq[2] == pytest.approx(0.05 / d["lines"][2]["scale"] / K.helix_factor(m), rel=1e-9)
    assert lib.opentether_set_offset(s.core.shared, 8, 1.0) != 0


def test_cost_per_call(ffi_lib, kin, capsys):
    """Report the cost of calc_position (printed with -s), rigid posts and
    the machine file's compliant posts."""
    ffi, lib = ffi_lib
    out = {}
    for variant in VARIANTS:
        for label, k in (("rigid", None), ("posts 500 N/mm", 500.0)):
            s = Setup(ffi, lib, kin, with_stiffness(machine_dict(variant), k))
            arr = ffi.new("struct stepper_kinematics *[]", s.sks)
            lib.ot_harness_move_set(s.move, 0.0, 10.0, 50.0, 0.0, 800.0, 600.0, 0.0, 0.8, 0.6, 0.0)
            sink = ffi.new("double *")
            miss = min(lib.ot_harness_bench(arr, len(s.sks), s.move, 20000, 0, sink)
                       for _ in range(3))
            hit = lib.ot_harness_bench(arr, len(s.sks), s.move, 20000, 1, sink)
            out[(variant, label)] = (miss * 1e6, hit * 1e6)
            assert miss < 50e-6
    with capsys.disabled():
        for (v, label), (miss, hit) in out.items():
            print(f"\n[kin_opentether] {v}, {label}: {miss:.3f} us per calc_position (full solve,"
                  f" all lines), {hit:.3f} us average with cache hits")
