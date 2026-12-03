"""Limit cases of the dynamics plant (per-foot friction, stiction, stepper
compliance, quantisation)."""
import math

import numpy as np
import pytest

from opentether import dynamics as D
from opentether.config import load_machine
from opentether.statics import (commanded_unstretched, planar_stiffness_from_L0,
                                support_reaction)


@pytest.fixture(scope="module")
def pro():
    return load_machine("pro")


@pytest.fixture(scope="module")
def lite():
    return load_machine("lite")


def hold(m, xy, seconds, step_to=None, t_step=0.05):
    """Planner samples that hold xy (optionally jump to step_to at t_step)."""
    t = np.arange(0, seconds, 0.002)
    P = np.tile(np.asarray(xy, float), (len(t), 1))
    if step_to is not None:
        P[t >= t_step] = step_to
    return t, P, np.zeros_like(P), np.zeros(len(t), bool)


def test_batched_commands_match_statics(pro, lite):
    rng = np.random.default_rng(1)
    for m in (pro, lite):
        c = m.sheet_center()
        poses = np.column_stack([c[0] + rng.uniform(-1000, 1000, 25), c[1] + rng.uniform(-450, 450, 25),
                                 rng.uniform(-0.05, 0.05, 25)])
        w = np.zeros((25, 5 if m.n == 8 else 3))
        w[:, :2] = rng.normal(0, 15, (25, 2))
        w[:, 2] = rng.normal(0, 300, 25)
        L0, T = D.command_lengths(m, poses, w)
        for k in range(25):
            L0s, dist = commanded_unstretched(m, poses[k], w_target=w[k])
            assert np.allclose(L0[k], L0s, atol=1e-9)
            assert np.allclose(T[k], dist.tension, atol=1e-7)


def test_stepper_spring_constant(pro):
    Fs, d0, ks, fs = D.stepper_params(pro)
    step_angle = 2 * math.pi / 200
    k_theta = 0.59 * (math.pi / 2) / step_angle * 5 ** 2       # N*m/rad at the drum
    assert ks == pytest.approx(k_theta / 0.02075 ** 2 / 1e3, rel=1e-9)   # N/mm
    assert 1650 < ks < 1780 and 140 < Fs < 145
    assert fs == pytest.approx(0.1304, abs=1e-3)


@pytest.mark.parametrize("name", ["pro", "lite"])
def test_no_load_stays_exactly_on_commanded_pose(name):
    m = load_machine(name)
    xy = m.sheet_center() + np.array([-640.0, 210.0])
    t, P, V, C = hold(m, xy, 1.0)
    for cfg in (D.SimConfig(quantize=False, stepper=False),
                D.SimConfig(quantize=False, stepper=True, stepper_comp=True)):
        r = D.simulate(m, t, P, V, C, cfg)
        assert np.max(np.linalg.norm(r.actual - xy, axis=1)) < 1e-6
        assert np.max(np.abs(r.yaw)) < 1e-9


def test_stepper_compliance_shifts_pose_without_compensation(pro):
    """Uncompensated stepper compliance: small systematic offset (< 0.1 mm)
    where the planned tensions are unequal, none at the centre."""
    xy = pro.sheet_center() + np.array([-900.0, 350.0])
    t, P, V, C = hold(pro, xy, 0.5)
    r = D.simulate(pro, t, P, V, C, D.SimConfig(quantize=False, stepper=True, mu=0.0))
    off = np.linalg.norm(r.actual[-1] - xy)
    assert 1e-4 < off < 0.1


def test_frictionless_step_settles_on_target_and_conserves_energy(lite):
    m = lite.copy(damping_ratio=0.0)
    a = m.sheet_center()
    b = a + np.array([0.4, -0.3])
    t, P, V, C = hold(m, a, 1.5, step_to=b)
    cfg = D.SimConfig(mu=0.0, quantize=False, stepper=False, dt=2.5e-4, record_dt=2.5e-4)
    r = D.simulate(m, t, P, V, C, cfg)
    # energy after the step: kinetic + elastic (lines), commanded L0 constant
    L0, _ = commanded_unstretched(m, (*b, 0.0))
    lm = D.LineModel(m)
    sel = r.t > 0.1
    vel = r.info["vel"][sel]
    E = []
    for p, v in zip(np.column_stack([r.actual, r.yaw])[sel][::20], vel[::20]):
        L, _, _ = lm.geometry(p)
        e = np.maximum(m.internal_length + L - L0, 0)
        Ue = np.sum(0.5 * m.EA / L0 * e ** 2) * 1e-3           # N*mm -> J
        Ke = 0.5 * m.mass * (v[0] ** 2 + v[1] ** 2) * 1e-6 + 0.5 * m.inertia_z * v[2] ** 2
        E.append(Ue + Ke)
    E = np.array(E)
    U_ref = np.sum(0.5 * m.EA / L0 * (m.internal_length + np.array(
        [s for s in lm.geometry((*b, 0.0))[0]]) - L0) ** 2) * 1e-3
    osc = E - U_ref
    assert osc.max() > 1e-6                                   # it does oscillate
    assert (osc.max() - osc.min()) < 0.03 * osc.max()         # energy conserved (symplectic)
    # with damping (and still no friction) it settles on the target
    r2 = D.simulate(lite, *hold(lite, a, 8.0, step_to=b), cfg)
    assert np.linalg.norm(r2.actual[-1] - b) < 2e-3


def test_push_below_stiction_does_not_creep(pro):
    m = pro
    xy = m.sheet_center()
    mu = 0.18
    Fpush = 0.85 * 1.2 * mu * m.weight                       # 85 % of breakaway
    push = lambda t, pose, vel: np.where(t > 0.1, 1.0, 0.0) * np.array([[Fpush, 0.0, 0.0]])
    t, P, V, C = hold(m, xy, 2.0)
    r = D.simulate(m, t, P, V, C, D.SimConfig(mu=mu, quantize=False, stepper=False, extra_wrench=push))
    d = r.actual[:, 0] - xy[0]
    i1 = np.searchsorted(r.t, 0.8)
    assert 0 < d[-1] < 0.05                                   # presliding only
    assert abs(d[-1] - d[i1]) < 1e-6                          # no creep
    assert r.info["feet_stuck"][-1] == 4


def test_push_above_stiction_slides_and_sticks_in_band(pro):
    m = pro
    xy = m.sheet_center()
    mu = 0.18
    Fpush = 2.5 * 1.2 * mu * m.weight
    push = lambda t, pose, vel: np.where(t > 0.1, 1.0, 0.0) * np.array([[Fpush, 0.0, 0.0]])
    t, P, V, C = hold(m, xy, 3.0)
    r = D.simulate(m, t, P, V, C, D.SimConfig(mu=mu, quantize=False, stepper=False, extra_wrench=push))
    L0, _ = commanded_unstretched(m, (*xy, 0.0))
    K = planar_stiffness_from_L0(m, (*xy, 0.0), L0)
    dx = np.array([r.actual[-1, 0] - xy[0], r.actual[-1, 1] - xy[1], r.yaw[-1]])
    resid = Fpush - (K @ dx)[0]                               # what friction holds
    assert dx[0] > 0.2
    assert abs(resid) <= 1.2 * mu * m.weight * 1.02
    assert np.linalg.norm(r.info["vel"][-1][:2]) < 1e-3


def test_yaw_torque_below_stiction_from_foot_friction(lite):
    """Pure torque: the per-foot model resists up to mu_s * N * r_foot
    (167 mm at the feet; the old model used 100 mm)."""
    m = lite
    xy = m.sheet_center()
    mu = 0.18
    r_f = math.hypot(118, 118)
    tq = 0.9 * 1.2 * mu * m.weight * r_f
    push = lambda t, pose, vel: np.array([[0.0, 0.0, tq]]) * (t > 0.1)
    t, P, V, C = hold(m, xy, 1.5)
    r = D.simulate(m, t, P, V, C, D.SimConfig(mu=mu, quantize=False, stepper=False, extra_wrench=push))
    i1 = np.searchsorted(r.t, 0.7)
    assert abs(r.yaw[-1] - r.yaw[i1]) < 1e-9
    assert abs(r.yaw[-1]) < 2e-4


def test_foot_loads_match_support_reaction(pro):
    m = pro
    pose = np.array([*(m.sheet_center() + [500, -200]), 0.03])
    L0, dist = commanded_unstretched(m, pose)
    P = D._Plant([m], [D.SimConfig()])
    T, geo, _ = P.lines(pose[None], np.zeros((1, 3)), L0[None])
    Ni, N, lift = D.foot_loads(P, pose[None], T, geo, np.zeros((1, 3)))
    sup = support_reaction(m, pose, T[0])
    assert N[0] == pytest.approx(sup.normal, rel=1e-6)
    cop = (Ni[0][:, None] * np.asarray(m.feet)).sum(0) / Ni[0].sum()
    assert np.allclose(cop, sup.cop, atol=1e-6)
    assert not lift.any()


def test_line_break_drops_tension_and_quantisation_is_one_microstep(lite):
    m = lite
    xy = m.sheet_center()
    t, P, V, C = hold(m, xy, 0.4)
    r = D.simulate(m, t, P, V, C, D.SimConfig(line_break={0: 0.2}))
    after = r.t > 0.2 + 1e-9
    assert np.all(r.tensions[after, 0] == 0.0)
    assert r.tensions[r.t < 0.2 - 1e-9, 0].min() > 20
    cfg = D.SimConfig(quantize=True)
    L0q, _, _ = D.controller_commands(m, t[:3], P[:3], V[:3], C[:3], cfg)
    L0, _ = D.command_lengths(m, np.column_stack([P[:3], np.zeros(3)]))
    assert np.max(np.abs(L0q - L0)) <= 0.5 * m.winch.mm_per_microstep + 1e-12


def test_legacy_friction_model_still_available(pro):
    xy = pro.sheet_center()
    segs = [D.Segment(xy, xy + [60.0, 0.0], 30.0, True)]
    t, P, V, C = D.plan(segs)
    r_new = D.simulate(pro, t, P, V, C, D.SimConfig())
    r_old = D.simulate(pro, t, P, V, C, D.SimConfig(friction_model="legacy"))
    # same steady lag direction (pod lags behind in -x) and similar size
    mid = (r_new.t > 0.8) & (r_new.t < 1.6)
    lag_new = np.mean(r_new.actual[mid, 0] - r_new.target[mid, 0])
    lag_old = np.mean(r_old.actual[mid, 0] - r_old.target[mid, 0])
    assert lag_new < 0 and lag_old < 0
    assert lag_new == pytest.approx(lag_old, rel=0.35)
