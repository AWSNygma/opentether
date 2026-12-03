"""Self-calibration of anchor positions, line offsets and drum scales.

Data per calibration pose k and line i:
    q_ik   payout reported by the winch (mm, from step count via drum model)
    T_ik   measured tension (N, load cell)
Model:
    s_i * q_ik = (L_int + l_i(pose_k; anchors)) / (1 + T_ik / EA) - c_i
Unknowns: anchors (gauge: BL = (0,0), BR on the x axis), offsets c_i,
drum scales s_i (optional), poses (x, y, psi)_k. Optional priors: tape
measurements between posts (the GORDIX-style "4 sides + diagonal" entry),
psi ~ 0, s_i ~ 1.

Solver: Levenberg-Marquardt with analytic sparse Jacobian, numpy only (so it
can run on the Klipper host).
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np

from .config import CORNERS, Machine
from .kinematics import PLANAR, line_states, structure_matrix


@dataclass
class CalData:
    poses_guess: np.ndarray      # K x 3, what the machine believes
    q: np.ndarray                # K x N payouts
    T: np.ndarray                # K x N tensions
    tape: dict = field(default_factory=dict)  # {("bl","br"): mm, ...}
    pose_group: np.ndarray | None = None      # K ints: samples taken without moving share a pose


@dataclass
class CalOptions:
    fit_offsets: bool = True
    fit_scales: bool = True
    sigma_q: float = 0.05        # mm, payout noise
    sigma_tape: float = 1.0      # mm
    sigma_psi: float = math.radians(2.0)
    sigma_scale: float = 0.01
    huber: float = 3.0           # in sigmas
    max_iter: int = 60
    fit_EA: bool = False         # global line-stiffness factor (EA_true / EA_config);
                                 # needs data at two or more pretension levels
    sigma_EA: float = 0.3        # prior on ln(factor)
    fit_post: bool = False       # global post compliance (all posts alike)
    sigma_tie: float = 0.1       # mm: samples at one commanded pose (e.g. two
                                 # pretension levels) are tied to within this
    sigma_tie_psi: float = 0.002 # rad
    sigma_post: float = 10.0     # prior, in um/N (10 um/N = 100 N/mm)


@dataclass
class CalResult:
    anchors: dict
    offsets: np.ndarray
    scales: np.ndarray
    poses: np.ndarray
    rms_mm: float
    iterations: int
    anchor_sigma: dict
    converged: bool
    residuals: np.ndarray
    EA_factor: float = 1.0       # fitted EA / configured EA
    post_compliance: float = 0.0 # fitted, mm per N (1/stiffness)


ANCHOR_PARAMS = [("br", 0), ("tr", 0), ("tr", 1), ("tl", 0), ("tl", 1)]


def _unpack(m, x, K, opt):
    a = {"bl": np.zeros(2), "br": np.array([x[0], 0.0]), "tr": x[1:3].copy(), "tl": x[3:5].copy()}
    k = 5
    n = m.n
    c = x[k:k + n] if opt.fit_offsets else None
    k += n if opt.fit_offsets else 0
    s = x[k:k + n] if opt.fit_scales else np.ones(n)
    k += n if opt.fit_scales else 0
    e = float(np.exp(x[k])) if opt.fit_EA else 1.0
    k += 1 if opt.fit_EA else 0
    cp = x[k] if opt.fit_post else 0.0
    k += 1 if opt.fit_post else 0
    poses = x[k:].reshape(-1, 3)
    return a, c, s, poses, e, cp


def _n_glob(opt):
    return int(opt.fit_EA) + int(opt.fit_post)


def _anchor_list(m, a):
    out = []
    for t in m.tethers:
        z = m.stock_thickness + m.anchor_height_above_stock[t.level]
        out.append(np.array([a[t.corner][0], a[t.corner][1], z]))
    return out


def calibrate(m: Machine, data: CalData, opt: CalOptions = CalOptions(),
              anchors0: dict | None = None, offsets0=None) -> CalResult:
    K, n = data.q.shape
    a0 = anchors0 or m.anchors_xy
    # rotate/translate guess into the gauge frame (BL origin, BR on +x)
    x = [a0["br"][0] - a0["bl"][0], *(a0["tr"] - a0["bl"]), *(a0["tl"] - a0["bl"])]
    if opt.fit_offsets:
        if offsets0 is None:
            # initial offsets from the believed poses
            c0 = []
            for i in range(n):
                vals = []
                for k in range(K):
                    st = line_states(m.with_anchors(a0), data.poses_guess[k])[i]
                    vals.append((m.internal_length + st.length) / (1 + data.T[k, i] / m.EA) - data.q[k, i])
                c0.append(np.median(vals))
            x += c0
        else:
            x += list(offsets0)
    if opt.fit_scales:
        x += [1.0] * n
    if opt.fit_EA:
        x += [0.0]          # ln(EA factor)
    if opt.fit_post:
        x += [0.0]
    if data.pose_group is None:
        # samples recorded at the same commanded pose (e.g. two pretension
        # levels without moving) share one pose unknown
        _, grp = np.unique(np.round(np.asarray(data.poses_guess, float), 6), axis=0, return_inverse=True)
    else:
        grp = np.unique(np.asarray(data.pose_group), return_inverse=True)[1]
    grp = np.asarray(grp).ravel()
    G = int(grp.max()) + 1
    # one pose unknown per sample; samples of a group get soft tie residuals
    ties = [(a, b) for a in range(K) for b in range(a + 1, K) if grp[a] == grp[b]]
    pg = np.asarray(data.poses_guess, float).copy()
    pg[:, :2] -= a0["bl"]
    x += list(pg.ravel())
    x = np.array(x, float)
    fixed_c = None if opt.fit_offsets else np.asarray(offsets0, float)

    corner_idx = {c: CORNERS.index(c) for c in CORNERS}
    pairs = list(data.tape.items())

    def residuals_and_jac(x, want_jac=True):
        a, c, s, poses, e, cp = _unpack(m, x, K, opt)
        cc = c if opt.fit_offsets else fixed_c
        anchors = _anchor_list(m, a)
        nr = K * n + len(pairs) + K + 3 * len(ties) + (n if opt.fit_scales else 0) + _n_glob(opt)
        r = np.zeros(nr)
        J = np.zeros((nr, len(x))) if want_jac else None
        off_c = 5
        off_s = 5 + (n if opt.fit_offsets else 0)
        off_g = off_s + (n if opt.fit_scales else 0)
        off_p = off_g + _n_glob(opt)
        EA = m.EA * e
        row = 0
        for k in range(K):
            gk = k
            st = line_states(m, poses[gk], anchors)
            if opt.fit_post and cp != 0.0:
                # posts lean toward the pod by compliance * (measured line pulls)
                F = {}
                for t, sti, Ti in zip(m.tethers, st, data.T[k]):
                    F[t.corner] = F.get(t.corner, np.zeros(2)) - Ti * sti.u[:2]
                Ak = [np.array([A[0] + cp * 1e-3 * F[t.corner][0], A[1] + cp * 1e-3 * F[t.corner][1], A[2]])
                      for t, A in zip(m.tethers, anchors)]
                st = line_states(m, poses[gk], Ak)
            W = structure_matrix(m, poses[gk], st)
            for i, t in enumerate(m.tethers):
                f = 1.0 / (1.0 + data.T[k, i] / EA)
                model = (m.internal_length + st[i].length) * f - cc[i]
                r[row] = (model - s[i] * data.q[k, i]) / opt.sigma_q
                if want_jac:
                    g = 1.0 / opt.sigma_q
                    J[row, off_p + 3 * gk: off_p + 3 * gk + 3] = -W[PLANAR, i] * f * g
                    du = st[i].u[:2] * f * g          # d l / d anchor_xy
                    for p, (corner, comp) in enumerate(ANCHOR_PARAMS):
                        if corner == t.corner:
                            J[row, p] = du[comp]
                    if opt.fit_offsets:
                        J[row, off_c + i] = -g
                    if opt.fit_scales:
                        J[row, off_s + i] = -data.q[k, i] * g
                row += 1
        for (c1, c2), dist in pairs:
            d = a[c2] - a[c1]
            L = np.linalg.norm(d)
            r[row] = (L - dist) / opt.sigma_tape
            if want_jac:
                u = d / L / opt.sigma_tape
                for p, (corner, comp) in enumerate(ANCHOR_PARAMS):
                    if corner == c2:
                        J[row, p] += u[comp]
                    if corner == c1:
                        J[row, p] -= u[comp]
            row += 1
        for gk in range(K):
            r[row] = poses[gk, 2] / opt.sigma_psi
            if want_jac:
                J[row, off_p + 3 * gk + 2] = 1.0 / opt.sigma_psi
            row += 1
        for a_, b_ in ties:
            for j, sg in ((0, opt.sigma_tie), (1, opt.sigma_tie), (2, opt.sigma_tie_psi)):
                r[row] = (poses[a_, j] - poses[b_, j]) / sg
                if want_jac:
                    J[row, off_p + 3 * a_ + j] = 1.0 / sg
                    J[row, off_p + 3 * b_ + j] = -1.0 / sg
                row += 1
        if opt.fit_scales:
            for i in range(n):
                r[row] = (s[i] - 1.0) / opt.sigma_scale
                if want_jac:
                    J[row, off_s + i] = 1.0 / opt.sigma_scale
                row += 1
        if opt.fit_EA:
            r[row] = math.log(e) / opt.sigma_EA
            row += 1
        if opt.fit_post:
            r[row] = cp / opt.sigma_post
            row += 1
        if want_jac and _n_glob(opt):
            # global parameters: forward differences on the full residual
            for j in range(off_g, off_g + _n_glob(opt)):
                h = 1e-4 if (opt.fit_EA and j == off_g) else 1e-2
                xh = x.copy()
                xh[j] += h
                rh, _ = residuals_and_jac(xh, want_jac=False)
                J[:, j] = (rh - r) / h
        return r, J

    def robust_w(r):
        a = np.abs(r)
        w = np.ones_like(r)
        big = a > opt.huber
        w[big] = opt.huber / a[big]
        return np.sqrt(w)

    lam = 1e-3
    r, J = residuals_and_jac(x)
    w = robust_w(r)
    cost = float(np.sum((w * r) ** 2))
    converged = False
    it = 0
    for it in range(1, opt.max_iter + 1):
        Jw = J * w[:, None]
        rw = r * w
        H = Jw.T @ Jw
        g = Jw.T @ rw
        D = np.diag(np.diag(H)) + 1e-9 * np.eye(len(x))
        while True:
            try:
                dx = -np.linalg.solve(H + lam * D, g)
            except np.linalg.LinAlgError:
                lam *= 10
                continue
            x_new = x + dx
            r_new, _ = residuals_and_jac(x_new, want_jac=False)
            cost_new = float(np.sum((robust_w(r_new) * r_new) ** 2))
            if cost_new < cost:
                break
            lam *= 10
            if lam > 1e12:
                break
        if lam > 1e12:
            break
        rel = (cost - cost_new) / max(cost, 1e-12)
        x, cost = x_new, cost_new
        lam = max(lam / 5, 1e-9)
        r, J = residuals_and_jac(x)
        w = robust_w(r)
        if rel < 1e-10 or np.max(np.abs(dx[:5])) < 1e-6:
            converged = True
            break

    a, c, s, poses, e, cp = _unpack(m, x, K, opt)
    # covariance of the anchor parameters
    Jw = J * w[:, None]
    try:
        cov = np.linalg.inv(Jw.T @ Jw)
        sig = np.sqrt(np.clip(np.diag(cov)[:5], 0, None))
    except np.linalg.LinAlgError:
        sig = np.full(5, np.inf)
    asig = {"br": np.array([sig[0], 0.0]), "tr": sig[1:3], "tl": sig[3:5], "bl": np.zeros(2)}
    meas = r[:K * n] * opt.sigma_q
    # express in the user's original frame: BL at a0["bl"], axis along +x
    anchors = {k: v + a0["bl"] for k, v in a.items()}
    poses_out = poses.copy()
    poses_out[:, :2] += a0["bl"]
    return CalResult(anchors, (c if opt.fit_offsets else fixed_c).copy(), s.copy(), poses_out,
                     float(np.sqrt(np.mean(meas ** 2))), it, asig, converged, meas,
                     EA_factor=float(e), post_compliance=float(cp) * 1e-3)


# ----------------------------------------------------------- pose planning
def plan_poses(m: Machine, nx=5, ny=3, fraction=0.7):
    """Serpentine grid of calibration poses over the central part of the
    post rectangle."""
    a = np.array(list(m.anchors_xy.values()))
    lo, hi = a.min(0), a.max(0)
    c, half = (lo + hi) / 2, (hi - lo) / 2 * fraction
    xs = np.linspace(c[0] - half[0], c[0] + half[0], nx)
    ys = np.linspace(c[1] - half[1], c[1] + half[1], ny)
    out = []
    for j, y in enumerate(ys):
        row = xs if j % 2 == 0 else xs[::-1]
        out += [(x, y, 0.0) for x in row]
    return np.array(out)


def tape_from_anchors(anchors: dict, sigma=0.0, rng=None):
    """Simulated GORDIX-style tape entry: 4 sides + both diagonals."""
    rng = rng or np.random.default_rng()
    pairs = [("bl", "br"), ("br", "tr"), ("tr", "tl"), ("tl", "bl"), ("bl", "tr"), ("br", "tl")]
    return {p: float(np.linalg.norm(anchors[p[1]] - anchors[p[0]]) + rng.normal(0, sigma) if sigma else
                     np.linalg.norm(anchors[p[1]] - anchors[p[0]])) for p in pairs}


def anchors_from_tape(tape: dict) -> dict:
    """Closed-form post positions from side lengths and one diagonal
    (what the GORDIX app asks for). Gauge: BL = (0,0), BR on +x."""
    b = tape[("bl", "br")]
    d_bltr = tape[("bl", "tr")]
    brtr = tape[("br", "tr")]
    tl_bl = tape[("tl", "bl")]
    trtl = tape[("tr", "tl")]
    # TR from circles around BL (d_bltr) and BR (brtr)
    x = (d_bltr ** 2 - brtr ** 2 + b ** 2) / (2 * b)
    y = math.sqrt(max(d_bltr ** 2 - x ** 2, 0.0))
    tr = np.array([x, y])
    # TL from circles around BL (tl_bl) and TR (trtl), pick the upper-left one
    d = np.linalg.norm(tr)
    a_ = (tl_bl ** 2 - trtl ** 2 + d ** 2) / (2 * d)
    h = math.sqrt(max(tl_bl ** 2 - a_ ** 2, 0.0))
    ex = tr / d
    ey = np.array([-ex[1], ex[0]])
    tl = a_ * ex + h * ey
    return {"bl": np.zeros(2), "br": np.array([b, 0.0]), "tr": tr, "tl": tl}
