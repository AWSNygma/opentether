"""Synthetic calibration experiments: generate measurements from a "true"
machine, run the calibration, and map the resulting cutting error."""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from .calibration import CalData, CalOptions, calibrate, plan_poses, tape_from_anchors
from .config import CORNERS, Machine
from .kinematics import line_states
from .statics import commanded_unstretched, deflected_anchors, solve_pose, tension_distribution


@dataclass
class TruthModel:
    machine: Machine          # true anchors live here
    offsets: np.ndarray       # c_i
    scales: np.ndarray        # s_i (true unstretched payout per reported mm)


def perturbed_truth(nominal: Machine, rng, anchor_sigma=15.0, scale_sigma=0.004):
    a = {}
    for c in CORNERS:
        a[c] = nominal.anchors_xy[c] + rng.normal(0, anchor_sigma, 2)
    # re-gauge so BL=(0,0), BR on x axis (pure rigid motion, no loss)
    bl = a["bl"].copy()
    ang = np.arctan2(*(a["br"] - bl)[::-1])
    R = np.array([[np.cos(-ang), -np.sin(-ang)], [np.sin(-ang), np.cos(-ang)]])
    a = {c: R @ (v - bl) for c, v in a.items()}
    m = nominal.with_anchors(a)
    n = m.n
    offsets = rng.normal(m.internal_length + 40.0, 3.0, n)
    scales = 1.0 + rng.normal(0, scale_sigma, n)
    return TruthModel(m, offsets, scales)


def measure(truth: TruthModel, poses, rng, sigma_q=0.02, sigma_T=0.4, pose_jitter=8.0,
            anchors=None, bias_T=None, t_refs=None):
    """At each pose the controller settles with balanced tensions; return
    what the machine records (payouts from steps, load-cell tensions).

    anchors (n,3): true 3D anchor points (e.g. collar height errors; default
    from truth.machine). bias_T (n,): load-cell bias added to every reading."""
    m = truth.machine
    levels = [None] if t_refs is None else list(t_refs)
    poses = [p for p in poses for _ in levels]       # each pose at every level
    K, n = len(poses), m.n
    q = np.zeros((K, n))
    T = np.zeros((K, n))
    true_poses = []
    for k, p in enumerate(poses):
        lvl = levels[k % len(levels)]
        if k % len(levels) == 0:       # the pod does not move between levels
            jit = np.array([*rng.normal(0, pose_jitter, 2), rng.normal(0, 0.003)])
        tp = np.array(p, float) + jit
        st = line_states(m, tp, anchors)
        d = tension_distribution(m, tp, states=st, t_ref=lvl)
        if np.isfinite(m.anchor_stiffness):       # compliant posts lean in
            A0 = m.anchor_array() if anchors is None else np.asarray(anchors, float)
            for _ in range(4):
                st = line_states(m, tp, deflected_anchors(m, st, d.tension, A0))
                d = tension_distribution(m, tp, states=st, t_ref=lvl)
        L = np.array([s.length for s in st])
        L0 = (m.internal_length + L) / (1 + d.tension / m.EA)
        q[k] = (L0 - truth.offsets) / truth.scales + rng.normal(0, sigma_q, n)
        T[k] = d.tension + rng.normal(0, sigma_T, n)
        if bias_T is not None:
            T[k] += np.asarray(bias_T, float)
        true_poses.append(tp)
    return q, T, np.array(true_poses)


def cut_error_map(truth: TruthModel, est_m: Machine, est_offsets, est_scales, xs, ys):
    """Bit position error (mm) when the estimated model drives the true
    machine: |true settled position - target| on a grid."""
    err = np.full((len(ys), len(xs)), np.nan)
    tm = truth.machine
    for j, y in enumerate(ys):
        for i, x in enumerate(xs):
            target = np.array([x, y, 0.0])
            L0_cmd, dist = commanded_unstretched(est_m, target)
            if not dist.feasible:
                continue
            q_cmd = L0_cmd - est_offsets
            steps_mm = q_cmd / est_scales
            L0_true = steps_mm * truth.scales + truth.offsets
            p = solve_pose(tm, L0_true, guess=target)
            err[j, i] = np.linalg.norm(p[:2] - target[:2])
    return err


def cut_error_vectors(truth: TruthModel, est_m: Machine, est_offsets, est_scales, pts):
    """Settled bit positions for each target; NaN where the planned tension
    distribution is infeasible (outside the usable workspace)."""
    tm = truth.machine
    out = []
    for x, y in pts:
        target = np.array([x, y, 0.0])
        L0_cmd, dist = commanded_unstretched(est_m, target)
        if not dist.feasible:
            out.append([np.nan, np.nan])
            continue
        q_cmd = L0_cmd - est_offsets
        L0_true = q_cmd / est_scales * truth.scales + truth.offsets
        p = solve_pose(tm, L0_true, guess=target)
        out.append(p[:2])
    return np.array(out)


def shape_error(targets, actual):
    """Residual error after removing the best rigid motion (translation +
    rotation): what the user sees after zeroing on the stock. Also returns
    the best-fit scale error in ppm (a 1 m part comes out 1 m * (1+ppm/1e6))."""
    P = np.asarray(targets, float)
    Q = np.asarray(actual, float)
    ok = np.all(np.isfinite(Q), axis=1)
    P, Q = P[ok], Q[ok]
    pc, qc = P.mean(0), Q.mean(0)
    H = (P - pc).T @ (Q - qc)
    U, S, Vt = np.linalg.svd(H)
    d = np.sign(np.linalg.det(Vt.T @ U.T))
    R = Vt.T @ np.diag([1, d]) @ U.T
    fit = (P - pc) @ R.T + qc
    res = np.full(len(ok), np.nan)
    res[ok] = np.linalg.norm(Q - fit, axis=1)
    scale = S.sum() / np.sum((P - pc) ** 2)
    return res, (scale - 1) * 1e6


def estimated_machine(nominal: Machine, res) -> Machine:
    """Machine model the controller would use after calibration result res."""
    est = nominal.with_anchors(res.anchors)
    est.EA = nominal.EA * getattr(res, "EA_factor", 1.0)
    cp = getattr(res, "post_compliance", 0.0)
    est.anchor_stiffness = (1.0 / cp) if cp > 1e-9 else float("inf")
    return est


def run_experiment(nominal: Machine, seed=0, nx=5, ny=3, use_tape=True, tape_sigma=1.0,
                   sigma_q=0.02, sigma_T=0.3, fit_scales=True, grid_step=200.0, opt=None,
                   t_refs=(15.0, 45.0), ea_sigma=0.15):
    """v0.2 pipeline: each pose recorded at two pretension levels, EA fitted.
    The true line EA differs from the configured one by ea_sigma (relative)."""
    rng = np.random.default_rng(seed)
    truth = perturbed_truth(nominal, rng)
    truth.machine.EA = nominal.EA * float(np.exp(rng.normal(0, ea_sigma)))
    poses = plan_poses(nominal, nx, ny)
    q, T, true_poses = measure(truth, poses, rng, sigma_q, sigma_T, t_refs=t_refs)
    if t_refs:
        poses = np.repeat(poses, len(t_refs), axis=0)
    tape = tape_from_anchors(truth.machine.anchors_xy, tape_sigma, rng) if use_tape else {}
    opt = opt or CalOptions(fit_scales=fit_scales, sigma_q=max(sigma_q, 0.02),
                            sigma_tape=max(tape_sigma, 0.1), fit_EA=bool(t_refs), max_iter=200)
    res = calibrate(nominal, CalData(poses, q, T, tape), opt)
    est = estimated_machine(nominal, res)
    a_err = {c: float(np.linalg.norm(res.anchors[c] - truth.machine.anchors_xy[c])) for c in CORNERS}
    xs = np.arange(nominal.sheet_origin[0], nominal.sheet_origin[0] + nominal.sheet_size[0] + 1, grid_step)
    ys = np.arange(nominal.sheet_origin[1], nominal.sheet_origin[1] + nominal.sheet_size[1] + 1, grid_step)
    pts = np.array([(x, y) for y in ys for x in xs])
    act = cut_error_vectors(truth, est, res.offsets, res.scales, pts)
    abs_err = np.linalg.norm(act - pts, axis=1)
    shp, ppm = shape_error(pts, act)
    return {"result": res, "truth": truth, "anchor_err": a_err, "xs": xs, "ys": ys,
            "abs_err": abs_err.reshape(len(ys), len(xs)), "shape_err": shp.reshape(len(ys), len(xs)),
            "scale_ppm": ppm, "true_poses": true_poses}
