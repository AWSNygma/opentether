import math

import numpy as np
import pytest

from opentether import kinematics as K
from opentether import statics as S
from opentether.config import load_machine


@pytest.fixture(params=["pro", "lite"])
def m(request):
    return load_machine(request.param)


# sheet-relative poses (sheet origin added below) so the tests follow the layout
_REL = [(1220.0, 610.0, 0.0), (300.0, 250.0, 0.0), (2050.0, 1050.0, 0.01), (650.0, 1000.0, -0.02)]
_O = load_machine("pro").sheet_origin
POSES = [(x + _O[0], y + _O[1], p) for x, y, p in _REL]


def test_all_lines_valid_at_center(m):
    st = K.line_states(m, (*m.sheet_center(), 0.0))
    assert all(s.valid for s in st)
    # symmetric layout -> equal wraps of 45 deg-ish
    for s in st:
        assert 0.3 < s.wrap < 1.3


@pytest.mark.parametrize("pose", POSES)
def test_length_jacobian_matches_virtual_work(m, pose):
    J = K.length_jacobian(m, pose)
    h = [1e-4, 1e-4, 1e-7]
    for j in range(3):
        dp = np.zeros(3)
        dp[j] = h[j]
        num = (K.path_lengths(m, np.add(pose, dp)) - K.path_lengths(m, np.subtract(pose, dp))) / (2 * h[j])
        assert np.allclose(num, J[:, j], rtol=1e-5, atol=1e-6)


@pytest.mark.parametrize("pose", POSES)
def test_forward_kinematics_roundtrip(m, pose):
    L = K.path_lengths(m, pose)
    p = K.forward_kinematics(m, L, guess=(1400, 800, 0))
    assert np.allclose(p[:2], pose[:2], atol=1e-6)
    assert abs(p[2] - pose[2]) < 1e-8


def test_drum_inverse(m):
    for q in [0.0, 10.0, 1500.0, 3000.0]:
        th = K.drum_angle(m, q)
        assert abs(K.drum_payout(m, th) - q) < 1e-9
    # self-traversing drum variant: linear, helix adds a tiny constant scale
    m1 = m.copy()
    m1.winch.fleet_distance = 0.0
    th = 20 * 2 * math.pi
    assert 0.0 < K.drum_payout(m1, th) - m1.winch.drum_radius * th < 0.5
    # fixed drum (reference design): fleet path change is modelled and invertible
    m2 = m.copy()
    for q in [0.0, 1500.0, 3000.0]:
        assert abs(K.drum_payout(m2, K.drum_angle(m2, q)) - q) < 1e-9


@pytest.mark.parametrize("pose", POSES[:3])
def test_flex_compensated_command_reaches_pose(m, pose):
    L0, dist = S.commanded_unstretched(m, pose)
    assert dist.feasible
    p = S.solve_pose(m, L0, guess=np.add(pose, (3, -2, 0.001)))
    assert np.allclose(p[:2], pose[:2], atol=1e-5)
    T, _ = S.line_forces(m, p, L0)
    assert np.allclose(T, dist.tension, atol=1e-3)


def test_distribution_balances_requested_wrench(m):
    pose = (*m.sheet_center(), 0.0)
    rows = S.default_rows(m)
    w = np.zeros(len(rows))
    w[0] = 15.0  # lines must push +x by 15 N (resist friction pointing -x)
    d = S.tension_distribution(m, pose, w_target=w)
    assert d.feasible
    W = K.structure_matrix(m, pose)[rows]
    assert np.allclose(W @ d.tension, w, atol=1e-6)


def test_pro_can_level_lite_cannot():
    pro, lite = load_machine("pro"), load_machine("lite")
    pose = (*pro.sheet_center(), 0.0)
    # ask for a 3 N*m pitch moment (would hold the pod over an edge)
    d = S.tension_distribution(pro, pose, w_target=[0, 0, 0, 0, 3000.0], rows=K.LEVELING)
    assert d.feasible
    d2 = S.tension_distribution(lite, pose, w_target=[0, 0, 0, 0, 3000.0], rows=K.LEVELING)
    assert not d2.feasible


def test_support_center_of_pressure_centered(m):
    pose = (*m.sheet_center(), 0.0)
    d = S.tension_distribution(m, pose)
    sup = S.support_reaction(m, pose, d.tension)
    assert sup.normal > 0.8 * m.weight
    assert np.linalg.norm(sup.cop) < 5.0
    assert sup.margin > 100


def test_compliant_posts_command_reaches_pose():
    m = load_machine("pro")
    assert np.isfinite(m.anchor_stiffness)
    pose = np.array([*m.sheet_center(), 0.0]) + (400, 250, 0)
    L0, dist = S.commanded_unstretched(m, pose)
    p = S.solve_pose(m, L0, guess=pose + (2, -2, 0))
    assert np.allclose(p[:2], pose[:2], atol=1e-4)
    # ignoring the post flex in the controller costs accuracy, more so for
    # soft posts (here 500 vs 100 N/mm)
    errs = []
    for k in (500.0, 100.0):
        soft = m.copy(anchor_stiffness=k)
        rigid = m.copy(anchor_stiffness=float("inf"))
        L0r, _ = S.commanded_unstretched(rigid, pose)
        pr = S.solve_pose(soft, L0r, guess=pose)
        errs.append(np.linalg.norm(pr[:2] - pose[:2]))
    assert 0.005 < errs[0] < errs[1]
