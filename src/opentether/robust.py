"""Monte Carlo robustness of cutting accuracy and sensitivity analysis.

One *sample* is one physical machine: a set of uncertain parameters (line
EA, post stiffness, friction, mass, cutting load, collar heights, stock
thickness, load-cell errors, internal length, drum-scale drift) plus a
calibration run on that machine (opentether.simcal machinery: true anchors
+-15 mm from nominal, noisy payouts and load cells, tape measurement,
Levenberg-Marquardt with the NOMINAL model). v0.2 calibration ('v02'):
every pose recorded at two pretension levels (15 / 45 N), global EA factor
and post compliance fitted, controller model from simcal.estimated_machine;
'v01' = one level, EA and posts not fitted (rigid). The recorded payouts
include the stepper rotor lag (the firmware does not pay it out). The
calibrated model then drives the true plant:

    G-code (200 mm square + 60 mm circle, work frame)
      -> post.post_process_ex(calibrated model, nominal friction / cut force)
      -> jobs.plan_program -> dynamics controller (calibrated model,
         microsteps) -> steps -> true payout (true drum scale / offset)
      -> true plant (true anchors incl. z, EA, mass, friction, cut load)

at nine places on the sheet. Outputs per run: contour error against the
original path, and what a user measures on the part: square size in x / y,
squareness, circle diameter and roundness, part placement.
"""
from __future__ import annotations

import math
import time
from dataclasses import dataclass

import numpy as np

from . import dynamics as D
from .calibration import CalData, CalOptions, calibrate, plan_poses, tape_from_anchors
from .config import CORNERS, Machine, load_machine
from .gcode import ParseOptions, parse
from .jobs import contour_error_segments, plan_program
from .post import MachineBundle, PostOptions, WorkFrame, cut_angle, post_process_ex
from .simcal import TruthModel, estimated_machine, measure, perturbed_truth

SQUARE = 200.0
RADIUS = 60.0


# ------------------------------------------------------------- the test job
def job_gcode(feed_mm_min=2000.0, doc=3.0, plunge_mm_min=300.0, size=SQUARE, radius=RADIUS):
    h = size / 2
    f, p = f"{feed_mm_min:g}", f"{plunge_mm_min:g}"
    return "\n".join([
        "G21 G90", "M3 S18000", "G0 Z5", f"G0 X{-h:g} Y{-h:g}", f"G1 Z{-doc:g} F{p}",
        f"G1 X{h:g} F{f}", f"G1 Y{h:g}", f"G1 X{-h:g}", f"G1 Y{-h:g}", "G0 Z5",
        f"G0 X{radius:g} Y0", f"G1 Z{-doc:g} F{p}", f"G3 X{radius:g} Y0 I{-radius:g} J0 F{f}",
        "G0 Z5", "M5", ""])


def locations(m: Machine, edge_inset=350.0, corner_inset=450.0):
    """Nine job centres (anchor frame): centre, four edge midpoints and four
    near-corner spots. Defaults: square edge 250 mm from the sheet edge and
    350-550 mm from the sheet corner (same places as the v0.1 campaign; with
    v0.1 posts 250 mm out this was where the Lite could still hold skid
    friction + 8 N, see sim/run_robustness.py, loaded workspace)."""
    o, S = m.sheet_origin, m.sheet_size
    c = o + S / 2
    e, k = edge_inset, corner_inset
    return {
        "centre": c,
        "left": np.array([o[0] + e, c[1]]), "right": np.array([o[0] + S[0] - e, c[1]]),
        "bottom": np.array([c[0], o[1] + e]), "top": np.array([c[0], o[1] + S[1] - e]),
        "bl": o + k, "br": np.array([o[0] + S[0] - k, o[1] + k]),
        "tr": o + S - k, "tl": np.array([o[0] + k, o[1] + S[1] - k]),
    }


# ---------------------------------------------------------- parameter space
@dataclass
class Param:
    name: str
    lo: float
    hi: float
    nominal: float
    unit: str
    what: str


PARAMS = [
    Param("EA_rel", -0.30, 0.30, 0.0, "-", "line axial stiffness EA, relative error"),
    Param("post_k", 300.0, 1000.0, 500.0, "N/mm", "post stiffness (config / nominal 500 N/mm)"),
    Param("mu_k", 0.10, 0.30, 0.18, "-", "kinetic friction of the feet (range per foot type, MU_RANGE)"),
    Param("mass_rel", -0.15, 0.15, 0.0, "-", "pod mass (and inertia), relative error"),
    Param("cut_force", 0.0, 20.0, 8.0, "N", "mean cutting force (post assumes 8 N)"),
    Param("cut_angle_off", -40.0, 40.0, 0.0, "deg", "cutting force direction vs the assumed (post) angle"),
    Param("router_torque", 0.0, 300.0, 60.0, "N*mm", "router reaction torque (post assumes 60 N*mm)"),
    Param("anchor_sigma", 0.0, 15.0, 15.0, "mm", "true post positions vs nominal before calibration"),
    Param("scale_drift", 0.0, 1e-3, 0.0, "-", "drum scale drift after calibration (per line, +-)"),
    Param("collar_err", 0.0, 2.0, 0.0, "mm", "collar height errors (per post and deck, +-)"),
    Param("stock_err", -0.5, 0.5, 0.0, "mm", "stock thickness error"),
    Param("lc_noise", 0.2, 1.0, 0.4, "N", "load-cell noise (1 sigma) during calibration"),
    Param("lc_bias", 0.0, 2.0, 0.0, "N", "load-cell bias (per line, +-) during calibration"),
    Param("internal_err", -20.0, 20.0, 0.0, "mm", "internal line length error"),
]
PNAMES = [p.name for p in PARAMS]
# kinetic friction range and the value the post-processor assumes, per foot type
MU_RANGE = {"skid": (0.10, 0.30, 0.18), "ball": (0.015, 0.06, 0.03)}


def params_for(feet="skid"):
    """PARAMS with the friction range of the foot type."""
    lo, hi, nom = MU_RANGE[feet]
    return [Param(p.name, lo, hi, nom, p.unit, p.what + f" [{feet}]") if p.name == "mu_k" else p
            for p in PARAMS]


def sample_params(rng, n, feet="skid"):
    ps = params_for(feet)
    return [{p.name: float(rng.uniform(p.lo, p.hi)) for p in ps} for _ in range(n)]


def nominal_params(feet="skid"):
    return {p.name: p.nominal for p in params_for(feet)}


# ------------------------------------------------------------ true machine
@dataclass
class Instance:
    truth: TruthModel            # true anchors (xy), offsets, scales
    plant: Machine               # true EA, mass, friction, stock, internal length
    anchors3: np.ndarray         # (n,3) true anchor points incl. collar errors
    drift: np.ndarray            # (n,) drum scale drift after calibration
    bundle: MachineBundle        # what the controller believes (calibrated)
    cal: dict
    lc_bias: np.ndarray | None = None   # (n,) load-cell bias (N)
    lc_noise: float = 0.0


def make_instance(nominal: Machine, prm: dict, seed: int, perfect_cal=False,
                  nx=7, ny=4, tape_sigma=1.0, sigma_q=0.02, feet=None, cal="v02",
                  t_refs=(15.0, 45.0)) -> Instance:
    """One true machine + its calibration. feet: 'ball' / 'skid' (default:
    nominal.foot_type); cal: 'v02' (two pretension levels, EA factor and
    post compliance fitted), 'v02ea' (two levels, EA factor only, posts
    rigid in the fit) or 'v01' (one level, rigid posts, config EA)."""
    rng = np.random.default_rng(seed)
    feet = nominal.foot_type if feet is None else feet
    nominal = nominal.copy(foot_type=feet)
    truth = perturbed_truth(nominal, rng, anchor_sigma=prm["anchor_sigma"])
    tm = truth.machine.copy()
    tm.EA = nominal.EA * (1 + prm["EA_rel"])
    tm.anchor_stiffness = float(prm.get("post_k", nominal.anchor_stiffness))
    tm.mass = nominal.mass * (1 + prm["mass_rel"])
    tm.inertia_z = nominal.inertia_z * (1 + prm["mass_rel"])
    tm.foot_type = feet
    if feet == "ball":
        tm.friction_ball = prm["mu_k"]
    else:
        tm.friction_skid = prm["mu_k"]
    tm.stock_thickness = nominal.stock_thickness + prm["stock_err"]
    tm.internal_length = nominal.internal_length + prm["internal_err"]
    # collars were set from the entered (nominal) stock thickness
    cerr = {(c, lv): rng.uniform(-1, 1) * prm["collar_err"] for c in CORNERS for lv in nominal.levels}
    A3 = []
    for t in tm.tethers:
        xy = tm.anchors_xy[t.corner]
        z = nominal.stock_thickness + nominal.anchor_height_above_stock[t.level] + cerr[(t.corner, t.level)]
        A3.append([xy[0], xy[1], z])
    A3 = np.array(A3)
    drift = rng.uniform(-1, 1, tm.n) * prm["scale_drift"]
    tm_truth = TruthModel(tm, truth.offsets, truth.scales)
    cal_info = {}
    bias = rng.uniform(-1, 1, tm.n) * prm["lc_bias"]
    if perfect_cal:
        est = nominal.with_anchors(truth.machine.anchors_xy)
        est.EA, est.anchor_stiffness = tm.EA, tm.anchor_stiffness
        bundle = MachineBundle(est, truth.offsets.copy(), truth.scales.copy(), None, "perfect")
    else:
        poses = plan_poses(nominal, nx, ny)
        levels = list(t_refs) if cal in ("v02", "v02ea") else None
        q, T, _ = measure(tm_truth, poses, rng, sigma_q=sigma_q, sigma_T=prm["lc_noise"],
                          anchors=A3, bias_T=bias, t_refs=levels)
        # the steps the firmware reports lag the drum by the stepper rotor lag
        Fs, d0, _, _ = D.stepper_params(tm)
        T_true = np.clip(T - bias, 0.0, None)
        q = q - d0 * np.arcsin(np.clip(T_true / Fs, 0, 1)) / truth.scales
        pg = np.repeat(poses, len(levels), axis=0) if levels else poses
        tape = tape_from_anchors(truth.machine.anchors_xy, tape_sigma, rng)
        opt = CalOptions(sigma_q=max(sigma_q, 0.02), sigma_tape=max(tape_sigma, 0.1),
                         fit_EA=cal in ("v02", "v02ea"), fit_post=cal == "v02")
        res = calibrate(nominal, CalData(pg, q, T, tape), opt)
        est = estimated_machine(nominal, res)
        bundle = MachineBundle(est, res.offsets, res.scales, None, f"calibrated {cal}")
        aerr = np.array([np.linalg.norm(res.anchors[c] - truth.machine.anchors_xy[c]) for c in CORNERS])
        cal_info = {"anchor_err_rms_mm": float(np.sqrt(np.mean(aerr ** 2))), "rms_mm": res.rms_mm,
                    "scale_err_ppm_rms": float(np.sqrt(np.mean(((res.scales / truth.scales) - 1) ** 2)) * 1e6),
                    "converged": bool(res.converged), "EA_factor": float(res.EA_factor),
                    "EA_err_rel": float(est.EA / tm.EA - 1),
                    "post_k_fit": (None if not math.isfinite(est.anchor_stiffness) else float(est.anchor_stiffness)),
                    "post_k_true": float(tm.anchor_stiffness), "cal": cal}
    return Instance(tm_truth, tm, A3, drift, bundle, cal_info, bias, prm["lc_noise"])


def tension_trim(inst: Instance, prm: dict, xy, rng=None, iters=2, n_avg=16):
    """Load-cell tension trim at rest at xy (not in firmware v0.1): read the
    tensions (bias + noise averaged over n_avg samples), lengthen lines that
    carry more than planned by (T_meas - T_plan) * (L0 / EA + 1 / k_post)
    (the model's series compliance of line and post), repeat. Returns the
    per-line length correction to add to every command of the job."""
    rng = rng or np.random.default_rng(0)
    m = inst.bundle.machine
    pose = np.array([[xy[0], xy[1], 0.0]])
    L0, Tp = D.command_lengths(m, pose)
    cfg = plant_config(inst, prm)
    P = D._Plant([inst.plant], [cfg])
    f = cfg.plant_L0_map
    comp = L0[0] / m.EA + (1.0 / m.anchor_stiffness if math.isfinite(m.anchor_stiffness) else 0.0)
    delta = np.zeros(m.n)
    for _ in range(iters):
        L0t = f(L0 + delta)
        p = D._equilibrium(P, L0t, pose.copy())
        T, _, _ = P.lines(p, np.zeros((1, 3)), L0t, iters=20)
        Tm = T[0] + (inst.lc_bias if inst.lc_bias is not None else 0.0) \
            + rng.normal(0, inst.lc_noise / math.sqrt(n_avg), m.n)
        delta = delta + (Tm - Tp[0]) * comp
    return delta


def payout_map(inst: Instance):
    """Commanded (model) unstretched lengths -> true unstretched lengths:
    the winch turns by the steps the model asks for; the true drum scale and
    offset turn them into line."""
    b = inst.bundle
    c_est = b.offsets if b.offsets is not None else 0.0
    s_est = b.scales if b.scales is not None else 1.0
    s_true = inst.truth.scales * (1 + inst.drift)
    c_true = inst.truth.offsets

    def f(L0):
        q = (L0 - c_est) / s_est
        return s_true * q + c_true
    return f


# --------------------------------------------------------------- the runs
def post_options(mu=None, cut_force=8.0, cut_angle=None, torque=60.0, feedforward=True, **kw):
    """Post-processor options for the studies (v0.2 defaults: yaw 'free',
    cut angle from the clockwise spindle, Klipper planner accel 100 /
    scv 0.5; no dwell, no header)."""
    return PostOptions(feedforward=feedforward, mu=mu, cut_force=cut_force, cut_angle_deg=cut_angle,
                       router_torque=torque, spinup_dwell=0.0, header=False, **kw)


def planned_job(bundle: MachineBundle, origin, gcode, popt: PostOptions):
    prog = parse(gcode, ParseOptions(chord_tol=popt.chord_tol, rapid_feed=popt.rapid_feed))
    frame = WorkFrame(origin, popt.rotation_deg)
    if popt.feedforward:
        pr = post_process_ex(prog, bundle, frame.origin, popt)
        prog2 = parse(pr.text, ParseOptions(chord_tol=popt.chord_tol, rapid_feed=popt.rapid_feed))
    else:
        prog2 = prog
    t, xy, v, c = plan_program(prog2.items, frame, popt.surface_z, popt.accel, corner_model=popt.corner_model,
                               square_corner_velocity=popt.square_corner_velocity)[:4]
    return t, xy, v, c


def plant_config(inst: Instance | None, prm: dict, dt=5e-4, assumed_angle=None, **kw):
    """Plant SimConfig: true friction / cutting load (angle = the post's
    assumed angle + cut_angle_off), true machine, anchors and payout."""
    base = cut_angle(PostOptions()) if assumed_angle is None else assumed_angle
    a = dict(dt=dt, mu=prm["mu_k"], cut_force=prm["cut_force"], cut_angle_deg=base + prm["cut_angle_off"],
             router_torque=prm["router_torque"])
    if inst is not None:
        a.update(true_machine=inst.plant, plant_anchors=inst.anchors3, plant_L0_map=payout_map(inst))
    a.update(kw)
    return D.SimConfig(**a)


def part_metrics(res: D.SimResult, centre, size=SQUARE, radius=RADIUS, zero_offset=None):
    """Contour error and the dimensions a user would measure on the part.

    contour_*: distance of the bit path to the programmed path (anchor
    frame, nothing removed). shape_*: the same after removing the part's own
    translation (what the part looks like, independent of where it sits).
    placement_*: part centre offset relative to the work zero, i.e. after
    subtracting zero_offset = static position error at the point where the
    user zeroed (jogged to the stock corner)."""
    h = size / 2
    c = np.asarray(centre, float)
    sel = res.cutting.astype(bool)
    Q = res.actual[sel] - c
    corners = np.array([[-h, -h], [h, -h], [h, h], [-h, h], [-h, -h]])
    nc = 144
    circ = radius * np.column_stack([np.cos(np.linspace(0, 2 * np.pi, nc + 1)),
                                     np.sin(np.linspace(0, 2 * np.pi, nc + 1))])
    RA = np.vstack([corners[:-1], circ[:-1]])
    RB = np.vstack([corners[1:], circ[1:]])
    err = contour_error_segments(RA, RB, Q)
    out = {"contour_p50": float(np.median(err)), "contour_p95": float(np.percentile(err, 95)),
           "contour_max": float(err.max()), "n": int(len(err))}
    T = res.tensions[sel]
    out.update({"T_min": float(T.min()), "T_max": float(T.max()),
                "stepper_slip_steps": res.info.get("stepper_slip_steps", 0),
                "foot_lift_steps": res.info.get("foot_lift_steps", 0)})
    zero = np.zeros(2) if zero_offset is None else np.asarray(zero_offset, float)
    # square sides (away from the corners)
    on_sq = np.maximum(np.abs(Q[:, 0]), np.abs(Q[:, 1])) > h - 3
    S = Q[on_sq]
    lines = {}
    for name, axis, val in (("bottom", 1, -h), ("top", 1, h), ("left", 0, -h), ("right", 0, h)):
        o = 1 - axis
        m = (np.abs(S[:, axis] - val) < 3) & (np.abs(S[:, o]) < h - 15)
        if m.sum() < 10:          # path more than 3 mm off: no dimensions (lost control)
            out["lost"] = True
            return out
        a, b = np.polyfit(S[m, o], S[m, axis], 1)        # axis = a * other + b
        lines[name] = (a, b)
    wx = lines["right"][1] - lines["left"][1]
    wy = lines["top"][1] - lines["bottom"][1]
    ang = math.degrees(math.atan(lines["bottom"][0]) - math.atan(-lines["left"][0]))
    out.update({"square_dx": float(wx - size), "square_dy": float(wy - size),
                "square_size_err": float(0.5 * (wx + wy) - size),
                "squareness_mm": float(size * math.tan(math.radians(ang))),
                "placement_x": float(0.5 * (lines["right"][1] + lines["left"][1]) - zero[0]),
                "placement_y": float(0.5 * (lines["top"][1] + lines["bottom"][1]) - zero[1])})
    off = np.array([0.5 * (lines["right"][1] + lines["left"][1]), 0.5 * (lines["top"][1] + lines["bottom"][1])])
    es = contour_error_segments(RA, RB, Q - off)
    out.update({"shape_p50": float(np.median(es)), "shape_p95": float(np.percentile(es, 95)),
                "shape_max": float(es.max())})
    on_c = np.abs(np.hypot(Q[:, 0], Q[:, 1]) - radius) < 3
    C = Q[on_c]
    if len(C) > 20:
        Am = np.column_stack([2 * C[:, 0], 2 * C[:, 1], np.ones(len(C))])
        bv = (C ** 2).sum(1)
        x0, y0, k = np.linalg.lstsq(Am, bv, rcond=None)[0]
        R = math.sqrt(k + x0 * x0 + y0 * y0)
        rr = np.hypot(C[:, 0] - x0, C[:, 1] - y0)
        out.update({"circle_dD": float(2 * R - 2 * radius), "roundness": float(rr.max() - rr.min())})
    return out


ZERO_INSET = 150.0     # mm: the user zeroes the work frame near the stock's BL corner


def zero_error(inst: Instance, prm: dict, xy):
    """Static bit position error (true - target, mm) at xy when the
    calibrated model drives the true machine (no friction / load)."""
    m = inst.bundle.machine
    L0, _ = D.command_lengths(m, np.array([[xy[0], xy[1], 0.0]]))
    cfg = plant_config(inst, prm)
    P = D._Plant([inst.plant], [cfg])
    p = D._equilibrium(P, cfg.plant_L0_map(L0), np.array([[xy[0], xy[1], 0.0]]))
    return p[0, :2] - np.asarray(xy, float)


def run_instance(variant: str, prm: dict, seed: int, locs=None, perfect_cal=False, dt=5e-4,
                 popt: PostOptions | None = None, gcode=None, cfg_kw=None, trim=False, feet=None,
                 cal="v02"):
    """Calibrate one machine and cut the test job at every location (one
    lock-step batch). Returns a dict with params, calibration stats and the
    metrics per location."""
    t0 = time.time()
    nominal = load_machine(variant)
    feet = nominal.foot_type if feet is None else feet
    inst = make_instance(nominal, prm, seed, perfect_cal=perfect_cal, feet=feet, cal=cal)
    L = locations(nominal)
    names = list(L) if locs is None else list(locs)
    popt = popt or post_options()
    gcode = gcode or job_gcode()
    ang = cut_angle(popt)
    runs, trims = [], {}
    for nm in names:
        t, xy, v, c = planned_job(inst.bundle, L[nm], gcode, popt)
        cfg = plant_config(inst, prm, dt, assumed_angle=ang, **(cfg_kw or {}))
        if trim:
            d = tension_trim(inst, prm, xy[0], np.random.default_rng(seed + 17))
            base_map = cfg.plant_L0_map
            cfg.plant_L0_map = (lambda f, dd: (lambda L0: f(L0 + dd)))(base_map, d)
            trims[nm] = float(np.abs(d).max())
        runs.append(D.Run(inst.bundle.machine, t, xy, v, c, cfg))
    res = D.simulate_batch(runs)
    z0 = zero_error(inst, prm, nominal.sheet_origin + ZERO_INSET)
    out = {"variant": variant, "feet": feet, "seed": seed, "params": prm,
           "cal": dict(inst.cal, zero_err=z0.tolist()), "loc": {}, "seconds": 0.0}
    for nm, r in zip(names, res):
        out["loc"][nm] = part_metrics(r, L[nm], zero_offset=z0)
        out["loc"][nm]["T_rest_min"] = float(r.tensions[0].min())
        out["loc"][nm]["T_rest_max"] = float(r.tensions[0].max())
        if trim:
            out["loc"][nm]["trim_max_mm"] = trims[nm]
    out["seconds"] = time.time() - t0
    return out


def _worker(args):
    variant, prm, seed, kw = args[:4]
    jid = args[4] if len(args) > 4 else None
    try:
        r = run_instance(variant, prm, seed, **kw)
    except Exception as e:     # keep the study running; report the failure
        r = {"variant": variant, "seed": seed, "params": prm, "error": repr(e)}
    r["jid"] = jid
    return r


def run_parallel(jobs, processes=None, log=None):
    import multiprocessing as mp

    ctx = mp.get_context("spawn")
    out = []
    with ctx.Pool(processes) as pool:
        for k, r in enumerate(pool.imap_unordered(_worker, jobs)):
            out.append(r)
            if log:
                log(f"  {k + 1}/{len(jobs)} {r['variant']} seed {r['seed']}"
                    + (f" ERROR {r['error']}" if "error" in r else f" {r['seconds']:.0f}s"))
    return out


# ------------------------------------------------------------ statistics
def collect(results, metric, agg="per_run"):
    """Values of a metric over all (sample, location) runs, or one value per
    sample (agg='median'/'max' over locations, abs applied first if
    agg startswith 'abs')."""
    vals = []
    for r in results:
        if "error" in r:
            continue
        v = np.array([d.get(metric, np.nan) for d in r["loc"].values()], float)
        if agg == "per_run":
            vals += list(v)
        elif agg == "abs_mean":
            vals.append(np.nanmean(np.abs(v)))
        elif agg == "abs_max":
            vals.append(np.nanmax(np.abs(v)))
        elif agg == "median":
            vals.append(np.nanmedian(v))
        elif agg == "max":
            vals.append(np.nanmax(v))
    return np.array(vals, float)


def dist_stats(v):
    v = np.asarray(v, float)
    v = v[np.isfinite(v)]
    if len(v) == 0:
        return {}
    a = np.abs(v)
    return {"n": int(len(v)), "median": float(np.median(v)), "p95": float(np.percentile(v, 95)),
            "worst": float(v[np.argmax(a)]), "abs_median": float(np.median(a)),
            "abs_p95": float(np.percentile(a, 95)), "abs_max": float(a.max()),
            "mean": float(v.mean()), "std": float(v.std())}


def sensitivity(X, y, names, bins=5):
    """Rank inputs by (a) Spearman rank correlation, (b) standardised
    regression coefficients of a linear fit on ranks (with R^2), (c) a
    first-order variance-based index S_i = Var(E[y | x_i]) / Var(y)
    estimated by quantile binning (bias-corrected for the bin noise)."""
    from scipy.stats import rankdata, spearmanr

    X = np.asarray(X, float)
    y = np.asarray(y, float)
    ok = np.isfinite(y) & np.all(np.isfinite(X), 1)
    X, y = X[ok], y[ok]
    n = len(y)
    out = {}
    R = np.column_stack([rankdata(X[:, j]) for j in range(X.shape[1])])
    ry = rankdata(y)
    Rz = (R - R.mean(0)) / R.std(0)
    yz = (ry - ry.mean()) / ry.std()
    beta, *_ = np.linalg.lstsq(np.column_stack([Rz, np.ones(n)]), yz, rcond=None)
    pred = np.column_stack([Rz, np.ones(n)]) @ beta
    r2 = 1 - np.sum((yz - pred) ** 2) / np.sum(yz ** 2)
    vy = y.var()
    for j, nm in enumerate(names):
        rho = float(spearmanr(X[:, j], y).statistic)
        edges = np.quantile(X[:, j], np.linspace(0, 1, bins + 1))
        idx = np.clip(np.searchsorted(edges, X[:, j], side="right") - 1, 0, bins - 1)
        means = np.array([y[idx == b].mean() for b in range(bins)])
        cnt = np.array([(idx == b).sum() for b in range(bins)])
        within = np.sum([y[idx == b].var() * cnt[b] for b in range(bins)]) / n
        s1 = (np.sum(cnt * (means - y.mean()) ** 2) / n - (bins - 1) * within / n) / vy
        out[nm] = {"spearman": rho, "src_rank": float(beta[j]), "S1": float(max(s1, 0.0))}
    return out, float(r2)
