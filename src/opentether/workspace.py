"""Workspace evaluation over a grid of bit positions."""
from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np
from scipy.optimize import linprog, minimize_scalar

from .config import Machine
from .kinematics import line_states, structure_matrix
from .statics import (commanded_unstretched, default_rows, planar_stiffness_from_L0,
                      support_reaction, tension_distribution)


def tension_margin(m: Machine, pose, rows=None, w_target=None):
    """Largest tau such that a distribution with t_min+tau <= T <= t_max-tau
    exists (LP). Negative -> infeasible. Also returns geometric validity."""
    st = line_states(m, pose)
    if not all(s.valid for s in st):
        return -math.inf, st
    rows = default_rows(m) if rows is None else rows
    W = structure_matrix(m, pose, st)[rows]
    scale = np.array([1.0 if r < 3 else 1e-2 for r in rows])
    W = W * scale[:, None]
    b = np.zeros(len(rows)) if w_target is None else np.asarray(w_target) * scale
    n = W.shape[1]
    # vars [T, tau]: max tau; T - tau >= t_min ; T + tau <= t_max
    c = np.zeros(n + 1)
    c[-1] = -1
    A_ub = np.vstack([np.hstack([-np.eye(n), np.ones((n, 1))]),
                      np.hstack([np.eye(n), np.ones((n, 1))])])
    b_ub = np.concatenate([-np.full(n, m.t_min), np.full(n, m.t_max)])
    A_eq = np.hstack([W, np.zeros((len(rows), 1))])
    r = linprog(c, A_ub=A_ub, b_ub=b_ub, A_eq=A_eq, b_eq=b,
                bounds=[(None, None)] * (n + 1), method="highs")
    if r.status != 0:
        return -math.inf, st
    return float(r.x[-1]), st


def best_yaw(m: Machine, xy, limit_deg=12.0):
    """Yaw that maximises the tension margin. The bit sits on the yaw axis, so
    yaw is a free (redundant) coordinate for cutting."""
    def neg(psi):
        tau, _ = tension_margin(m, (xy[0], xy[1], psi))
        return 1e3 if not math.isfinite(tau) else -tau

    lim = math.radians(limit_deg)
    # coarse scan then refine (margin is piecewise smooth, may be -inf)
    grid = np.linspace(-lim, lim, 13)
    vals = [neg(p) for p in grid]
    k = int(np.argmin(vals))
    lo, hi = grid[max(k - 1, 0)], grid[min(k + 1, len(grid) - 1)]
    if vals[k] >= 1e3:
        return 0.0, -math.inf
    r = minimize_scalar(neg, bounds=(lo, hi), method="bounded", options={"xatol": 1e-4})
    psi = float(r.x) if r.fun <= vals[k] else float(grid[k])
    return psi, -min(r.fun, vals[k])


@dataclass
class GridResult:
    xs: np.ndarray
    ys: np.ndarray
    margin: np.ndarray          # tension margin (N), -inf = infeasible
    yaw: np.ndarray             # chosen yaw (rad)
    k_min: np.ndarray           # min translational stiffness eigenvalue (N/mm)
    defl_friction: np.ndarray   # worst-direction friction deflection (mm)
    cop_margin: np.ndarray      # support margin (mm)
    t_max_used: np.ndarray      # highest planned tension (N)
    meta: dict = field(default_factory=dict)

    @property
    def feasible(self):
        return np.isfinite(self.margin) & (self.margin >= 0)


def evaluate_grid(m: Machine, xs, ys, optimize_yaw=False, friction=None):
    mu = m.friction if friction is None else friction
    shape = (len(ys), len(xs))
    out = {k: np.full(shape, np.nan) for k in ["margin", "yaw", "k_min", "defl", "cop", "tmax"]}
    for j, y in enumerate(ys):
        for i, x in enumerate(xs):
            if optimize_yaw:
                psi, tau = best_yaw(m, (x, y))
            else:
                psi = 0.0
                tau, _ = tension_margin(m, (x, y, 0.0))
            out["margin"][j, i] = tau
            out["yaw"][j, i] = psi
            if not math.isfinite(tau) or tau < 0:
                continue
            pose = (x, y, psi)
            L0, dist = commanded_unstretched(m, pose)
            Kp = planar_stiffness_from_L0(m, pose, L0)
            Kt = Kp[:2, :2] - np.outer(Kp[:2, 2], Kp[2, :2]) / Kp[2, 2]  # yaw condensed
            ev = np.linalg.eigvalsh(0.5 * (Kt + Kt.T))
            out["k_min"][j, i] = ev[0]
            # friction: mu*N opposing motion, worst direction -> largest compliance
            N = m.weight
            out["defl"][j, i] = mu * N / ev[0]
            sup = support_reaction(m, pose, dist.tension)
            out["cop"][j, i] = sup.margin
            out["tmax"][j, i] = dist.tension.max()
    return GridResult(np.asarray(xs), np.asarray(ys), out["margin"], out["yaw"], out["k_min"],
                      out["defl"], out["cop"], out["tmax"], {"machine": m.name, "mu": mu,
                                                              "optimize_yaw": optimize_yaw})


def sheet_grid(m: Machine, step=40.0, inset=0.0):
    x0, y0 = m.sheet_origin + inset
    x1, y1 = m.sheet_origin + m.sheet_size - inset
    xs = np.arange(x0, x1 + 1e-9, step)
    ys = np.arange(y0, y1 + 1e-9, step)
    return xs, ys


def coverage(gr: GridResult, mask=None):
    f = gr.feasible
    return float(f.mean()) if mask is None else float(f[mask].mean())
