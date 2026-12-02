import math

import numpy as np
import pytest

from opentether import kinematics as K
from opentether import statics as S
from opentether.config import load_machine


@pytest.fixture(params=["pro", "lite"])
def m(request):
    return load_machine(request.param)


POSES = [(1420.0, 810.0, 0.0), (500.0, 400.0, 0.0), (2300.0, 1300.0, 0.01), (900.0, 1250.0, -0.02)]


def test_all_lines_valid_at_center(m):
    st = K.line_states(m, (1420.0, 810.0, 0.0))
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
    pose = (1420.0, 810.0, 0.0)
    rows = S.default_rows(m)
    w = np.zeros(len(rows))
    w[0] = 15.0  # lines must push +x by 15 N (resist friction pointing -x)
    d = S.tension_distribution(m, pose, w_target=w)
    assert d.feasible
    W = K.structure_matrix(m, pose)[rows]
    assert np.allclose(W @ d.tension, w, atol=1e-6)


def test_pro_can_level_lite_cannot():
    pro, lite = load_machine("pro"), load_machine("lite")
    pose = (1420.0, 810.0, 0.0)
    # ask for a 3 N*m pitch moment (would hold the pod over an edge)
    d = S.tension_distribution(pro, pose, w_target=[0, 0, 0, 0, 3000.0], rows=K.LEVELING)
    assert d.feasible
    d2 = S.tension_distribution(lite, pose, w_target=[0, 0, 0, 0, 3000.0], rows=K.LEVELING)
    assert not d2.feasible


def test_support_center_of_pressure_centered(m):
    pose = (1420.0, 810.0, 0.0)
    d = S.tension_distribution(m, pose)
    sup = S.support_reaction(m, pose, d.tension)
    assert sup.normal > 0.8 * m.weight
    assert np.linalg.norm(sup.cop) < 5.0
    assert sup.margin > 100
