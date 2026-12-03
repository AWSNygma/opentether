"""Fast checks of the modal, cutting-load, fault and Monte Carlo helpers."""
import math

import numpy as np
import pytest

from opentether import cutting as CUT
from opentether import dynamics as D
from opentether import faults as F
from opentether import modal as MO
from opentether import robust as R
from opentether.config import load_machine


@pytest.fixture(scope="module")
def lite():
    return load_machine("lite")


@pytest.fixture(scope="module")
def pro():
    return load_machine("pro")


def test_modal_frequencies_match_time_domain(lite):
    pose = (*(lite.sheet_origin + 450), 0.0)
    md = MO.modes(lite, MO.plant_stiffness(lite, [pose])[0])
    peaks, _ = MO.step_response_freqs(lite, pose, seconds=2.0)
    for f in md.freq_hz:
        assert np.min(np.abs(peaks - f)) < 0.04 * f + 0.3


def test_pro_stiffer_than_lite_and_stepper_softens(lite, pro):
    c = (*lite.sheet_center(), 0.0)
    fl = MO.modes(lite, MO.plant_stiffness(lite, [c])[0]).freq_hz
    fp = MO.modes(pro, MO.plant_stiffness(pro, [c])[0]).freq_hz
    assert fp[0] > fl[0]
    Kr = MO.plant_stiffness(pro, [c], D.SimConfig(stepper=False, quantize=False))[0]
    assert MO.modes(pro, Kr).freq_hz[0] > fp[0]


def test_shaper_definitions():
    for name in MO.SHAPERS:
        A, T = MO.shaper(name, 10.0, 0.0)
        assert MO.residual_vibration(A, T, [10.0], 0.0)[0] < 0.06
        assert MO.residual_vibration(A, T, [25.0], 0.0)[0] <= 1.0 + 1e-9
    A, T = MO.shaper("ei", 10.0)
    assert MO.shaper_smoothing(A, T, 2000) > MO.shaper_smoothing(A, T, 500)
    a = MO.max_accel_for_smoothing(A, T, 0.1, scv=0.0)
    assert MO.shaper_smoothing(A, T, a, 0.0) == pytest.approx(0.1, rel=1e-3)


def test_slot_load_model():
    L = CUT.slot_load(2000, 3.0, 18000)
    assert L.chip_load == pytest.approx(2000 / 36000)
    assert 3 < L.force < 15
    assert -90 < L.angle_deg < 0                    # left of the feed for a clockwise router
    L6 = CUT.slot_load(2000, 6.0, 18000)
    assert L6.force == pytest.approx(2 * L.force)
    assert CUT.slot_load(3000, 3.0).force > L.force
    # force direction in the dynamics convention: feed +x -> force has +y
    a = math.radians(L.angle_deg)
    fd = -np.array([math.cos(a), math.sin(a)])
    assert fd[0] < 0 and fd[1] > 0


def test_ball_dip_and_plate():
    assert F.ball_dip(25.0, 6.35) == pytest.approx(12.5 - math.sqrt(12.5 ** 2 - 3.175 ** 2))
    feet = np.array([[-118, -118], [118, -118], [118, 118], [-118, 118]], float)
    z0, tx, ty, loads = F.plate_on_feet(feet, [0.4, 0.4, 0, 0], 100.0, k_foot=500.0)
    assert z0 == pytest.approx(-0.2, abs=1e-6)
    assert loads.sum() == pytest.approx(100.0)
    h, s = F.foot_profile(np.array([-10.0, 0.0, 1.0, 10.0]), 25.0, 6.35)
    assert h[0] == 0 and h[3] == 0 and h[1] == pytest.approx(-F.ball_dip(25.0, 6.35))
    assert s[2] > 0


def test_watchdog_timing():
    t = np.arange(0, 2, 0.001)
    T = np.full((len(t), 2), 30.0)
    T[t >= 1.0, 1] = 0.0
    tc, tr, i, kind = F.watchdog_trip(t, T, 4.0, 108.0)
    assert i == 1 and kind == "slack"
    assert 1.1 <= tc <= 1.1 + 1 / 80 + 1e-9
    assert tr >= tc and tr - tc <= 0.1 + 1e-9


def test_overhang_limits(lite, pro):
    r = F.max_overhang(lite, "x+", "ball", step=1.0, o_max=40)
    assert 21 <= r["no_leveling_mm"] <= 22              # feet 22 mm inside the body edge
    r = F.max_overhang(lite, "y+", "skid", step=1.0, o_max=90)
    assert 60 <= r["no_leveling_mm"] <= 66              # 46 mm + part of the 40 mm pad
    hole = F.hole_under_foot(pro, [(*pro.sheet_center(), 0.0)])[0]
    assert abs(hole["margin_planned"]) < 1e-6 and hole["margin_leveling"] > 30
    hl = F.hole_under_foot(lite, [(*lite.sheet_center(), 0.0)])[0]
    assert hl["margin_leveling"] < 1e-6


def test_part_metrics_measure_scale_and_shift(lite):
    c = lite.sheet_center()
    segs = [D.Segment(c + p0, c + p1, 30.0, True) for p0, p1 in
            [((-100, -100), (100, -100)), ((100, -100), (100, 100)), ((100, 100), (-100, 100)),
             ((-100, 100), (-100, -100))]]
    n = 144
    circ = [c + 60 * np.array([math.cos(2 * math.pi * k / n), math.sin(2 * math.pi * k / n)]) for k in range(n + 1)]
    segs += [D.Segment(circ[k], circ[k + 1], 30.0, True) for k in range(n)]
    t, xy, v, cut = D.plan(segs)
    act = c + (xy - c) * 1.001 + np.array([0.05, -0.02])
    T = np.full((len(t), 4), 30.0)
    ref = R.part_metrics(D.SimResult(t, xy, xy, np.zeros(len(t)), T, cut, {}), c)
    assert abs(ref["square_size_err"]) < 1e-6 and ref["contour_max"] < 1e-6
    res = D.SimResult(t, xy, act, np.zeros(len(t)), T, cut, {})
    pm = R.part_metrics(res, c)
    assert pm["square_size_err"] == pytest.approx(0.2, abs=2e-3)
    assert pm["circle_dD"] - ref["circle_dD"] == pytest.approx(0.12, abs=2e-3)
    assert pm["placement_x"] == pytest.approx(0.05, abs=1e-3)
    assert pm["shape_p95"] < pm["contour_p95"]


def test_perfect_instance_payout_map_is_identity(lite):
    inst = R.make_instance(lite, R.nominal_params(), seed=3, perfect_cal=True)
    L0 = np.array([[1000.0, 1500.0, 2000.0, 2500.0]])
    assert np.allclose(R.payout_map(inst)(L0), L0)
    z = R.zero_error(inst, R.nominal_params(), lite.sheet_origin + 150)
    assert np.linalg.norm(z) < 0.05          # only the (uncompensated) stepper compliance


def test_sensitivity_ranks_a_dominant_input():
    rng = np.random.default_rng(0)
    X = rng.uniform(0, 1, (200, 4))
    y = 3 * X[:, 2] + 0.3 * X[:, 0] + 0.05 * rng.normal(size=200)
    s, r2 = R.sensitivity(X, y, ["a", "b", "c", "d"])
    assert max(s, key=lambda k: s[k]["S1"]) == "c"
    assert max(s, key=lambda k: abs(s[k]["src_rank"])) == "c"
    assert r2 > 0.9
