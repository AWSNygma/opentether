import math
import time

import numpy as np
import pytest

from opentether import dynamics as D
from opentether.config import load_machine
from opentether.gcode import parse
from opentether.jobs import contour_error_segments, plan_time, simulate_job
from opentether.post import (ComplianceGrid, PostOptions, junction_speeds, post_process,
                             post_process_ex, trapezoid_times)
from opentether.statics import commanded_unstretched, planar_stiffness_from_L0


@pytest.fixture(scope="module")
def pro():
    return load_machine("pro")


FUSION_JOB = """%
(T1 D=6.35 CR=0. - flat end mill)
G90 G94
G17
G21
T1 M6
S18000 M3
G54
G0 X0 Y0
Z5.
G1 Z-1. F300.
G1 X50. F1200.
G3 X60. Y10. I0. J10.
G1 Y50.
G2 X50. Y60. I-10. J0.
G1 X0.
Y0.
G0 Z5.
M8
M0
G4 P1.
G0 X100. Y0.
G1 Z-2. F300.
G2 X100. Y0. I-20. J0. F900.
G0 Z5.
M9
G28 G91 Z0.
G90
M5
M30
%
"""

SQUARE_CIRCLE = """G21 G90
M3 S18000
G0 Z5
G0 X-100 Y-100
G1 Z-1 F300
G1 X100 F1500
G1 Y100
G1 X-100
G1 Y-100
G0 Z5
G0 X30 Y0
G1 Z-1 F300
G3 X30 Y0 I-30 J0 F1500
G0 Z5
M5
"""


def seg_dist(path_moves, pts):
    A = np.array([m.start[:2] for m in path_moves])
    B = np.array([m.end[:2] for m in path_moves])
    keep = np.hypot(*(B - A).T) > 1e-9
    return contour_error_segments(A[keep], B[keep], pts)


def test_output_is_klipper_ready_and_reparses(pro):
    res = post_process_ex(FUSION_JOB, pro, pro.sheet_center(), PostOptions(), source_name="t.nc")
    txt = res.text
    body = [l for l in txt.splitlines() if l and not l.startswith(";")]
    words = {l.split()[0] for l in body}
    assert words <= {"G90", "G0", "G1", "G4", "M3", "M5", "M6", "M8", "M9", "PAUSE"}
    assert "M3 S18000" in body and "M6 T1" in body
    i = body.index("M3 S18000")
    assert body[i + 1] == "G4 P2000"                    # spin-up dwell
    assert "G4 P1000" in body                           # G4 P1. (seconds) -> 1000 ms
    assert any(l.startswith("PAUSE") for l in body)
    btxt = "\n".join(body)
    assert not any(w in btxt for w in ("G2 ", "G3 ", "G54", "G28", "G21", "G17", "G91"))
    assert "; OpenTether post-processor" in txt and "feed-forward: on" in txt
    # every G0 and the first G1 after a G0 carry F (Klipper's G0 uses the modal F)
    last_g = None
    for l in body:
        g = l.split()[0]
        if g in ("G0", "G1") and g != last_g:
            assert " F" in l, l
        if g in ("G0", "G1"):
            last_g = g
    p2 = parse(txt)
    assert not p2.errors
    assert p2.moves[-1].end[2] == pytest.approx(5.0)
    feeds = {round(m.feed * 60) for m in p2.moves if not m.rapid}
    assert feeds == {300, 1200, 900}


def test_no_ff_reproduces_linearised_path(pro):
    opt = PostOptions(feedforward=False)
    txt = post_process(FUSION_JOB, pro, pro.sheet_center(), opt)
    orig = parse(FUSION_JOB).moves
    out = parse(txt).moves
    d = seg_dist(orig, np.array([m.end[:2] for m in out]))
    assert d.max() < 1e-3
    # the original vertices are all still there
    d2 = seg_dist(out, np.array([m.end[:2] for m in orig if m.start_known]))
    assert d2.max() < 1e-3


@pytest.mark.parametrize("cap", [2.0, 0.08])
def test_shift_stays_within_cap_and_is_continuous(pro, cap):
    opt = PostOptions(max_deviation=cap, cut_force=8.0 if cap > 1 else 40.0)
    res = post_process_ex(FUSION_JOB, pro, pro.sheet_center() + (300, 200), opt)
    mag = np.hypot(*res.shift.T)
    assert mag.max() <= cap + 1e-9
    assert res.stats["shift_max_mm"] > 0.05
    if cap < 1:
        assert res.stats["shift_capped"] > 0
        assert any("capped" in w for w in res.warnings)
    out = parse(res.text).moves
    orig = parse(FUSION_JOB).moves
    d = seg_dist(orig, np.array([m.end[:2] for m in out]))
    assert d.max() <= cap + 2e-3
    # plunges and retracts stay vertical (the shift does not jump at stops)
    n_z = sum(1 for m in parse(FUSION_JOB).moves if m.xy_length < 1e-9 and m.start_known)
    assert sum(1 for m in out if m.xy_length < 1e-9) >= n_z
    # continuity: where the machine runs at speed, the shift changes smoothly
    # along the path (no kinks in the commanded path away from stops)
    dshift = np.hypot(*np.diff(res.shift, axis=0).T)
    dl = np.hypot(*np.diff(res.vertices[:, :2], axis=0).T)
    cruise = (res.speed[:-1] > 8.0) & (res.speed[1:] > 8.0) & (dl > 1e-6)
    assert cruise.sum() > 50
    assert np.max(dshift[cruise] / dl[cruise]) < 0.1
    assert dshift.max() <= 2 * mag.max() + 1e-9


def test_inch_input_is_mm_output(pro):
    vc = "G20 G90\nG0 X1 Y1 Z0.2\nG1 Z-0.1 F30\nG1 X2 F60\nG0 Z0.2\n"
    txt = post_process(vc, pro, pro.sheet_center(), PostOptions(feedforward=False))
    mv = parse(txt).moves
    assert np.allclose(mv[-1].end, [50.8, 25.4, 5.08], atol=1e-3)
    assert {round(m.feed * 60, 1) for m in mv if not m.rapid} == {762.0, 1524.0}


def test_unprogrammed_start_axes_not_emitted(pro):
    txt = post_process("G21 G90\nG0 X10 Y10\nG0 Z5\nG1 Z-1 F100\nG1 X20 F600\n", pro, pro.sheet_center())
    first = next(l for l in txt.splitlines() if l.startswith("G0"))
    assert first.startswith("G0 X10 Y10") and "Z" not in first


def test_rotation_and_output_frame(pro):
    o = np.array([900.0, 700.0])
    opt = PostOptions(feedforward=False, rotation_deg=30.0)
    w = parse(post_process(FUSION_JOB, pro, o, opt)).moves
    a = parse(post_process(FUSION_JOB, pro, o, PostOptions(feedforward=False, rotation_deg=30.0,
                                                           output_frame="anchor"))).moves
    c, s = math.cos(math.radians(30)), math.sin(math.radians(30))
    R = np.array([[c, -s], [s, c]])
    W = np.array([m.end[:2] for m in w])
    A = np.array([m.end[:2] for m in a])
    assert np.allclose(W @ R.T + o, A, atol=2e-3)
    # with feed-forward, the shift is rotated consistently: friction lead along the motion
    res = post_process_ex("G21 G90\nG0 X0 Y0\nG1 X300 F1200\n", pro, o,
                          PostOptions(rotation_deg=30.0, cut_force=0, mu=0.18))
    mid = len(res.shift) // 2
    assert res.shift[mid, 0] > 0.05 and abs(res.shift[mid, 1]) < res.shift[mid, 0]


def test_compliance_grid_matches_exact(pro):
    lo, hi = np.array([600.0, 400.0]), np.array([2000.0, 1300.0])
    g = ComplianceGrid(pro, lo, hi, 100.0)
    for x, y in [(1234.0, 777.0), (701.0, 455.0), (1890.0, 1222.0)]:
        L0, _ = commanded_unstretched(pro, (x, y, 0.0))
        C = np.linalg.inv(planar_stiffness_from_L0(pro, (x, y, 0.0), L0))[:2]
        Ci = g(np.array([[x, y]]))[0]
        F = np.array([14.0, -6.0, 60.0])
        assert np.linalg.norm(Ci @ F - C @ F) < 0.03 * np.linalg.norm(C @ F)


def test_planner_model_matches_dynamics_plan():
    rng = np.random.default_rng(3)
    P = np.cumsum(rng.normal(0, 5, (40, 2)), axis=0)
    P[10:20] = P[10] + np.outer(np.arange(10), [1.0, 0.05])     # a nearly straight run
    feeds = rng.uniform(10, 40, 39)
    segs = [D.Segment(P[k], P[k + 1], feeds[k], False) for k in range(39)]
    t, *_ = D.plan(segs, accel=300)
    d = np.diff(P, axis=0)
    L = np.hypot(*d.T)
    vj = junction_speeds(d / L[:, None], L, feeds, 300.0)
    assert trapezoid_times(L, vj[:-1], vj[1:], feeds, 300.0).sum() == pytest.approx(t[-1], rel=1e-9)
    from opentether.gcode import Move

    mv = [Move(np.r_[P[k], 0], np.r_[P[k + 1], 0], feeds[k], False, k) for k in range(39)]
    assert plan_time(mv) == pytest.approx(t[-1], rel=1e-9)


def test_processing_speed(pro):
    lines = ["G21 G90", "M3 S18000", "G0 X0 Y0 Z5", "G1 Z-1 F600"]
    y = 0.0
    while len(lines) < 30000:
        for i in range(400):
            x = i * 0.5 if int(y) % 2 == 0 else 200 - i * 0.5
            lines.append(f"G1 X{x:.2f} Y{y:.2f} Z{-1 - 0.3 * math.sin(x / 9):.3f} F1800")
        y += 1.0
    t = time.perf_counter()
    res = post_process_ex("\n".join(lines), pro, pro.sheet_center() - (100, 50))
    dt = time.perf_counter() - t
    assert res.stats["output_lines"] > 0.9 * len(lines)
    assert len(lines) / dt > 10000, f"{len(lines) / dt:.0f} lines/s"


def test_feedforward_halves_contour_error_square_and_circle(pro):
    """200 mm square + 60 mm circle at the sheet centre, skid feet: the
    post-processed G-code (simulated without wrench feed-forward) must cut
    at least 50 % closer to the original path than the raw G-code."""
    rep = simulate_job(SQUARE_CIRCLE, pro, pro.sheet_center(), PostOptions(), cases=("raw", "post"),
                       max_seconds=None, sim_dt=5e-4)
    raw, post = rep.cases["raw"].stats, rep.cases["post"].stats
    assert raw["n"] > 1000 and post["n"] > 1000
    assert raw["p95"] > 0.05                       # the problem is real (skid feet, mu 0.18)
    assert post["mean"] <= 0.5 * raw["mean"]
    assert post["p95"] <= 0.5 * raw["p95"]
    assert post["max"] <= raw["max"]
