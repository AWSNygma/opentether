"""Statics of the tethered pod: tension distribution, forward statics,
stiffness, support / tipping analysis and wrench capacity."""
from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from .config import Machine
from .kinematics import (LEVELING, PLANAR, line_states, structure_matrix,
                         stretched_path, unstretched)

G = 9.81


def default_rows(m: Machine):
    """Leveling (Mx, My control) is only possible with lines at two heights."""
    return LEVELING if len(set(t.level for t in m.tethers)) > 1 else PLANAR


@dataclass
class Distribution:
    tension: np.ndarray
    feasible: bool
    residual: float


def tension_distribution(m: Machine, pose, w_target=None, rows=None, t_ref=None,
                         t_min=None, t_max=None, states=None) -> Distribution:
    """Tensions T minimising |T - t_ref| subject to W_rows T = w_target and
    t_min <= T <= t_max ("improved closed form", Pott 2009).

    w_target is the wrench the lines must deliver (= minus all other loads)."""
    rows = default_rows(m) if rows is None else rows
    W = structure_matrix(m, pose, states)[rows]
    n = W.shape[1]
    w = np.zeros(len(rows)) if w_target is None else np.asarray(w_target, float)
    t_ref = m.t_ref if t_ref is None else t_ref
    t_min = m.t_min if t_min is None else t_min
    t_max = m.t_max if t_max is None else t_max
    # scale moment rows to N so the pseudo-inverse is well conditioned
    scale = np.array([1.0 if r < 3 else 1e-2 for r in rows])
    W = W * scale[:, None]
    w = w * scale
    fixed = np.zeros(n, bool)
    T = np.full(n, float(t_ref))
    for _ in range(n + 1):
        free = ~fixed
        Wf = W[:, free]
        rhs = w - W[:, fixed] @ T[fixed]
        if Wf.shape[1] == 0:
            break
        Tf0 = np.full(free.sum(), float(t_ref))
        Tf = Tf0 + np.linalg.pinv(Wf) @ (rhs - Wf @ Tf0)
        T[free] = Tf
        viol = np.where(free & ((T < t_min - 1e-9) | (T > t_max + 1e-9)))[0]
        if len(viol) == 0:
            break
        # clamp the worst offender, repeat
        k = viol[np.argmax(np.maximum(t_min - T[viol], T[viol] - t_max))]
        T[k] = np.clip(T[k], t_min, t_max)
        fixed[k] = True
    res = float(np.linalg.norm(W @ T - w))
    feasible = res < 1e-6 and np.all(T >= t_min - 1e-6) and np.all(T <= t_max + 1e-6)
    return Distribution(T, bool(feasible), res)


def base_anchors(m: Machine, anchors=None) -> np.ndarray:
    return m.anchor_array() if anchors is None else np.asarray(anchors, float)


def deflected_anchors(m: Machine, states, T, anchors=None) -> np.ndarray:
    """Post compliance: each post moves by (sum of line pulls on it) / k in xy.
    A line pulls its post toward the pod with force -T u."""
    A = base_anchors(m, anchors).copy()
    k = m.anchor_stiffness
    if not math.isfinite(k):
        return A
    F = {}
    for t, s, Ti in zip(m.tethers, states, T):
        F[t.corner] = F.get(t.corner, np.zeros(2)) - Ti * s.u[:2]
    for i, t in enumerate(m.tethers):
        A[i, :2] += F[t.corner] / k
    return A


def line_forces(m: Machine, pose, L0, anchors=None):
    """Tensions given unstretched line lengths L0 (no compression). With
    compliant posts the anchor positions are found by fixed-point iteration
    (posts are much stiffer than lines, so it contracts fast)."""
    A0 = base_anchors(m, anchors)
    A = A0
    for _ in range(1 if not math.isfinite(m.anchor_stiffness) else 6):
        st = line_states(m, pose, A)
        path = np.array([s.length for s in st])
        stretch = (m.internal_length + path) - L0
        T = np.maximum(0.0, m.EA * stretch / L0)
        A = deflected_anchors(m, st, T, A0)
    return T, st


def tether_wrench(m: Machine, pose, L0, anchors=None):
    T, st = line_forces(m, pose, L0, anchors)
    W = structure_matrix(m, pose, st)
    return W @ T, T


def commanded_unstretched(m: Machine, pose, rows=None, w_target=None):
    """What the controller commands for a target pose: unstretched lengths
    that produce the planned tension distribution (flex compensation)."""
    A0 = m.anchor_array()
    st = line_states(m, pose)
    dist = tension_distribution(m, pose, w_target=w_target, rows=rows, states=st)
    if math.isfinite(m.anchor_stiffness):
        for _ in range(4):
            A = deflected_anchors(m, st, dist.tension, A0)
            st = line_states(m, pose, A)
            dist = tension_distribution(m, pose, w_target=w_target, rows=rows, states=st)
    path = np.array([s.length for s in st])
    return unstretched(m, path, dist.tension), dist


def solve_pose(m: Machine, L0, w_ext=np.zeros(3), guess=None, anchors=None, iters=40):
    """Forward statics: planar pose where line forces balance the external
    planar wrench w_ext = (Fx, Fy, Mz[N*mm]) acting on the pod."""
    p = np.array(guess if guess is not None else [*m.sheet_center(), 0.0], float)
    w_ext = np.asarray(w_ext, float)
    for _ in range(iters):
        w, _ = tether_wrench(m, p, L0, anchors)
        f = w[PLANAR] + w_ext
        K = planar_stiffness_from_L0(m, p, L0, anchors)
        try:
            dp = np.linalg.solve(K, f)
        except np.linalg.LinAlgError:
            dp = np.linalg.lstsq(K + 1e-6 * np.eye(3), f, rcond=None)[0]
        step = np.linalg.norm(dp[:2])
        if step > 50.0:                      # damp wild steps (slack lines)
            dp *= 50.0 / step
        p = p + dp
        if np.max(np.abs(dp[:2])) < 1e-9:
            break
    return p


def planar_stiffness_from_L0(m: Machine, pose, L0, anchors=None, h=1e-4):
    """K = -d(w_planar)/d(pose) with L0 fixed. Units N/mm and N*mm/rad."""
    pose = np.asarray(pose, float)
    K = np.zeros((3, 3))
    steps = [h, h, h * 1e-3]
    for j in range(3):
        dp = np.zeros(3)
        dp[j] = steps[j]
        wp, _ = tether_wrench(m, pose + dp, L0, anchors)
        wm, _ = tether_wrench(m, pose - dp, L0, anchors)
        K[:, j] = -(wp[PLANAR] - wm[PLANAR]) / (2 * steps[j])
    return K


def planar_stiffness(m: Machine, pose):
    L0, _ = commanded_unstretched(m, pose)
    return planar_stiffness_from_L0(m, pose, L0)


# -------------------------------------------------------------- support / tip
def convex_hull(pts):
    pts = sorted(map(tuple, pts))
    if len(pts) <= 2:
        return np.array(pts)

    def cross(o, a, b):
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])

    lower, upper = [], []
    for p in pts:
        while len(lower) >= 2 and cross(lower[-2], lower[-1], p) <= 0:
            lower.pop()
        lower.append(p)
    for p in reversed(pts):
        while len(upper) >= 2 and cross(upper[-2], upper[-1], p) <= 0:
            upper.pop()
        upper.append(p)
    return np.array(lower[:-1] + upper[:-1])


def polygon_margin(poly, p):
    """Signed distance from p to the polygon boundary (positive = inside).
    poly must be counter-clockwise."""
    best = math.inf
    for i in range(len(poly)):
        a, b = poly[i], poly[(i + 1) % len(poly)]
        e = b - a
        nrm = np.array([e[1], -e[0]]) / np.linalg.norm(e)  # outward for CCW
        best = min(best, -float(np.dot(p - a, nrm)))
    return best


@dataclass
class Support:
    normal: float        # total table reaction (N)
    cop: np.ndarray      # centre of pressure, pod frame xy (mm)
    margin: float        # distance of CoP inside support polygon (mm), <0 = tipping


def support_reaction(m: Machine, pose, T, states=None, F_ext=np.zeros(3),
                     ext_point=np.zeros(3), feet=None) -> Support:
    """Table reaction for a pod that carries tensions T plus an external force
    F_ext applied at ext_point (pod frame, e.g. bit tip). Friction at the feet
    acts in the foot plane and does not shift the CoP."""
    W = structure_matrix(m, pose, states)
    w = W @ T
    psi = pose[2]
    c, s = math.cos(psi), math.sin(psi)
    Rt = np.array([[c, s, 0], [-s, c, 0], [0, 0, 1]])  # world -> pod
    F_l = Rt @ w[:3]
    M_l = Rt @ w[3:]
    Fe = Rt @ np.asarray(F_ext, float)
    Me = np.cross(np.asarray(ext_point, float), Fe)
    g = np.array([0.0, 0.0, -m.weight])
    Mg = np.cross(m.cog, g)
    N = -(F_l[2] + Fe[2] + g[2])
    M = M_l + Me + Mg  # moment of everything except the table, about origin
    # table force (0,0,N) at (cx, cy, 0): moment = (cy*N, -cx*N, 0) = -M
    if N <= 1e-9:
        return Support(N, np.array([math.nan, math.nan]), -math.inf)
    cop = np.array([M[1] / N, -M[0] / N])
    poly = convex_hull(m.feet if feet is None else feet)
    return Support(N, cop, polygon_margin(poly, cop))


# ------------------------------------------------------------ wrench capacity
def force_capacity(m: Machine, pose, n_dirs=24, rows=None):
    """Largest external planar force (N) the lines can resist in each
    direction while all tensions stay within [t_min, t_max] (LP)."""
    from scipy.optimize import linprog

    rows = default_rows(m) if rows is None else rows
    W = structure_matrix(m, pose)[rows]
    n = W.shape[1]
    caps = []
    for k in range(n_dirs):
        a = 2 * math.pi * k / n_dirs
        d = np.zeros(len(rows))
        d[0], d[1] = math.cos(a), math.sin(a)
        # variables [T (n), f]; maximise f s.t. W T = f d  (lines push back
        # against an external force -f d)
        c = np.zeros(n + 1)
        c[-1] = -1
        A_eq = np.hstack([W, -d[:, None]])
        b_eq = np.zeros(len(rows))
        bounds = [(m.t_min, m.t_max)] * n + [(0, None)]
        r = linprog(c, A_eq=A_eq, b_eq=b_eq, bounds=bounds, method="highs")
        caps.append(r.x[-1] if r.status == 0 else 0.0)
    return np.array(caps)
