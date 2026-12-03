"""Fault and edge-case simulations.

(a) line break / unhook mid-cut, with a model of the firmware watchdog
    (firmware/klipper/klippy/extras/opentether.py SafetyWatchdog: a line below
    safety_low_factor * t_min or above safety_high_factor * t_max for
    safety_time = 100 ms while moving; HX711 load cells at 80 SPS, Klipper
    delivers load-cell samples in batches);
(b) knot: force spike at the bit;
(c) a foot crossing a cut slot (ball transfer units vs skids): Z / tilt at
    the bit from a rigid plate on four compliant feet, plus the horizontal
    bump force while the ball rolls over the slot edges;
(d) overhang of the pod past the sheet edge: support margin of the
    centre of pressure, Lite (no moment control) vs Pro (leveling rows).
"""
from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np
from scipy.optimize import linprog

from . import dynamics as D
from .config import Machine
from .kinematics import line_states, structure_matrix
from .statics import commanded_unstretched, convex_hull, polygon_margin, support_reaction

HX711_RATE = 80.0         # samples/s (firmware/klipper/config/opentether-*.cfg)
BATCH_INTERVAL = 0.1      # s, Klipper bulk-sensor batch period (load_cell clients)


# ------------------------------------------------------------ (a) watchdog
def watchdog_trip(t, T, low, high, hold=0.1, rate=HX711_RATE, batch=BATCH_INTERVAL, t_from=0.0,
                  phase=0.0):
    """Replay of SafetyWatchdog.on_sample on simulated tensions. Each HX711
    reading is the mean tension over its conversion period (1/rate). Returns
    (t_condition, t_reported, line, kind) or None: t_condition = sample time
    at which persistence is satisfied, t_reported = when the batch with that
    sample reaches the host (the PAUSE is issued then)."""
    ts = np.arange(t_from + phase, t[-1], 1.0 / rate)
    bad_since = [None] * T.shape[1]
    for tk in ts:
        m = (t > tk - 1.0 / rate) & (t <= tk)
        if not m.any():
            continue
        r = T[m].mean(0)
        for i, v in enumerate(r):
            bad = v < low or v > high
            if not bad:
                bad_since[i] = None
                continue
            if bad_since[i] is None:
                bad_since[i] = tk
            elif tk - bad_since[i] >= hold - 1e-12:
                t_rep = (math.floor((tk + 1e-12) / batch) + 1) * batch
                return tk, t_rep, i, ("slack" if v < low else "overload")
    return None


def straight_cut(m: Machine, start, direction, length=200.0, feed=33.3):
    d = np.asarray(direction, float)
    d = d / np.linalg.norm(d)
    s = np.asarray(start, float)
    return D.plan([D.Segment(s, s + d * length, feed, True)])


def line_break(m: Machine, start, direction, line, t_break=2.0, window=0.5, cfg_kw=None,
               low_factor=0.5, high_factor=1.2):
    """Cut a straight line; `line` loses its tension at t_break. Returns the
    peak excursion over the next `window` s and the watchdog outcome."""
    t, xy, v, c = straight_cut(m, start, direction)
    kw = dict(cfg_kw or {})
    base = D.simulate(m, t, xy, v, c, D.SimConfig(**kw))
    r = D.simulate(m, t, xy, v, c, D.SimConfig(line_break={line: t_break}, **kw))
    sel = (r.t >= t_break) & (r.t <= t_break + window)
    dev = np.linalg.norm(r.actual[sel] - base.actual[sel], axis=1)
    vel = np.linalg.norm(r.info["vel"][sel][:, :2] - base.info["vel"][sel][:, :2], axis=1)
    others = np.delete(r.tensions[sel], line, axis=1)
    Fs = r.info["stepper_Fs"]
    wd = watchdog_trip(r.t, r.tensions, low_factor * m.t_min, high_factor * m.t_max, t_from=0.0)
    k = int(np.argmax(dev))
    return {
        "line": m.tethers[line].name,
        "peak_disp_mm": float(dev.max()), "t_peak_s": float(r.t[sel][k] - t_break),
        "disp_at_window_end_mm": float(dev[-1]),
        "peak_speed_mm_s": float(vel.max()),
        "yaw_change_deg": float(np.degrees(np.abs(r.yaw[sel] - base.yaw[sel]).max())),
        "other_T_max_N": float(others.max()), "other_T_min_N": float(others.min()),
        "lines_over_t_max": int(np.sum(others.max(0) > m.t_max)),
        "lines_slack_below_1N": int(np.sum(others.min(0) < 1.0)),
        "stepper_slip": bool(others.max() >= Fs - 1e-6), "stepper_Fs_N": Fs,
        "watchdog": None if wd is None else {"detect_after_break_s": float(wd[0] - t_break),
                                             "reported_after_break_s": float(wd[1] - t_break),
                                             "line": m.tethers[wd[2]].name, "kind": wd[3]},
        "foot_lift": bool(r.info["foot_lift_steps"] > 0),
    }, r, base


# --------------------------------------------------------------- (b) knot
def knot(m: Machine, start, direction, F=60.0, duration=0.05, t0=2.0, cfg_kw=None, angle_deg=0.0):
    """Force spike F (N) at the bit for `duration` s, opposing the feed
    (rotated by angle_deg)."""
    t, xy, v, c = straight_cut(m, start, direction)
    d = np.asarray(direction, float) / np.linalg.norm(direction)
    a = math.radians(angle_deg)
    fd = -np.array([math.cos(a) * d[0] - math.sin(a) * d[1], math.sin(a) * d[0] + math.cos(a) * d[1]])

    def spike(tt, pose, vel):
        on = 1.0 if t0 <= tt < t0 + duration else 0.0
        return np.array([[F * fd[0] * on, F * fd[1] * on, 0.0]])

    kw = dict(cfg_kw or {})
    base = D.simulate(m, t, xy, v, c, D.SimConfig(**kw))
    r = D.simulate(m, t, xy, v, c, D.SimConfig(extra_wrench=spike, **kw))
    sel = r.t >= t0
    dev = np.linalg.norm(r.actual[sel] - base.actual[sel], axis=1)
    tt = r.t[sel] - t0
    after = np.nonzero(dev > 0.05)[0]
    rec = float(tt[after[-1]]) if len(after) else 0.0
    return {"peak_dev_mm": float(dev.max()), "t_peak_s": float(tt[np.argmax(dev)]),
            "recovery_to_0.05mm_s": rec, "residual_dev_after_1s_mm": float(dev[np.searchsorted(tt, 1.0)]),
            "T_max_N": float(r.tensions[sel].max()), "T_min_N": float(r.tensions[sel].min()),
            "watchdog": watchdog_trip(r.t, r.tensions, 0.5 * m.t_min, 1.2 * m.t_max) is not None}, r, base


# --------------------------------------------------------- (c) slot crossing
def ball_dip(ball_d, slot_w):
    R = ball_d / 2
    h = slot_w / 2
    return R - math.sqrt(R * R - h * h) if h < R else R


def foot_profile(e, ball_d, slot_w):
    """Height change (<= 0) of a ball centre at signed distance e from the
    slot centre line, and its slope dh/de."""
    R, w = ball_d / 2, slot_w / 2
    e = np.asarray(e, float)
    h = np.zeros_like(e)
    s = np.zeros_like(e)
    m = np.abs(e) < w
    # contact on the nearer edge: centre height sqrt(R^2 - (w - |e|)^2) - sqrt(R^2 - 0) ... relative
    zc = np.sqrt(np.maximum(R * R - (w - np.abs(e[m])) ** 2, 0.0))
    h[m] = zc - R
    s[m] = np.sign(e[m]) * (w - np.abs(e[m])) / np.maximum(zc, 1e-9)
    return h, s


def plate_on_feet(feet, drops, W, cop=(0.0, 0.0), k_foot=300.0, iters=20):
    """Rigid plate on vertical springs k_foot (N/mm) at feet (F,2) whose
    supports are lowered by drops (F,) mm, carrying W (N) at cop. Unilateral
    contacts (active set). Returns (z0, tilt_x, tilt_y, loads): plate height
    z(x, y) = z0 + tx * x + ty * y relative to the undisturbed plane."""
    feet = np.asarray(feet, float)
    drops = np.asarray(drops, float)
    act = np.ones(len(feet), bool)
    for _ in range(iters):
        A = np.column_stack([np.ones(len(feet)), feet[:, 0], feet[:, 1]])
        # equilibrium: sum k (support - z_plate) = W ; moments about the origin
        Aa = A[act]
        H = k_foot * Aa.T @ Aa
        g = k_foot * Aa.T @ (-drops[act]) - np.array([W, W * cop[0], W * cop[1]])
        try:
            x = np.linalg.solve(H, g)
        except np.linalg.LinAlgError:
            x = np.linalg.lstsq(H, g, rcond=None)[0]
        zf = A @ x
        comp = (-drops) - zf
        loads = k_foot * comp
        new = loads > 0
        if np.array_equal(new, act):
            break
        act = new
    loads = np.where(act, np.maximum(loads, 0), 0.0)
    # report the height relative to the undisturbed plate (all feet on the
    # plane sink by W / (n k_foot) at a central CoP)
    A = np.column_stack([np.ones(len(feet)), feet[:, 0], feet[:, 1]])
    x_ref = np.linalg.solve(k_foot * A.T @ A, -np.array([W, W * cop[0], W * cop[1]]))
    return x[0] - x_ref[0], x[1] - x_ref[1], x[2] - x_ref[2], loads


def slot_static(m: Machine, ball_d=25.0, slot_w=6.35, k_foot=300.0, skid_d=40.0):
    """Bit Z change and tilt when one foot / two adjacent feet sit over a
    slot, ball feet vs skids (a skid wider than the slot bridges it)."""
    feet = np.asarray(m.feet, float)
    W = m.weight
    out = {}
    d_ball = ball_dip(ball_d, slot_w)
    for label, d in (("ball", d_ball), ("skid", 0.0 if skid_d > slot_w + 2 else ball_dip(skid_d, slot_w))):
        for case, mask in (("one foot", [1, 0, 0, 0]), ("two feet (slot parallel to a side)", [1, 1, 0, 0])):
            drops = d * np.array(mask, float)
            z0, tx, ty, loads = plate_on_feet(feet, drops, W, k_foot=k_foot)
            out[f"{label}: {case}"] = {"dip_mm": d, "bit_dz_mm": float(z0),
                                       "tilt_mrad": float(1e3 * math.hypot(tx, ty)),
                                       "foot_loads_N": loads.round(2).tolist()}
    return out


def slot_crossing(m: Machine, start, direction, slot_x_offset=150.0, slot_angle_deg=90.0, ball_d=25.0,
                  slot_w=6.35, k_foot=300.0, cfg_kw=None, length=400.0):
    """Ball feet cross a slot while cutting a straight line. The slot is a
    straight line through start + slot_x_offset * dir at slot_angle_deg to
    the feed. Each ball over the slot pushes the pod with -N_i dh/de along
    the slot normal (N_i from the plate model); returns the xy deviation vs
    the same cut without the slot and the bit Z history."""
    d = np.asarray(direction, float) / np.linalg.norm(direction)
    s0 = np.asarray(start, float) + d * slot_x_offset
    a = math.atan2(d[1], d[0]) + math.radians(slot_angle_deg)
    tdir = np.array([math.cos(a), math.sin(a)])         # along the slot
    nrm = np.array([-tdir[1], tdir[0]])                 # slot normal
    feet = np.asarray(m.feet, float)
    W = m.weight
    hist = []

    def bump(tt, pose, vel):
        x, y, psi = pose[0]
        c, s = math.cos(psi), math.sin(psi)
        fw = np.column_stack([x + c * feet[:, 0] - s * feet[:, 1], y + s * feet[:, 0] + c * feet[:, 1]])
        e = (fw - s0) @ nrm
        h, sl = foot_profile(e, ball_d, slot_w)
        z0, tx, ty, loads = plate_on_feet(feet, -h, W, k_foot=k_foot)
        hist.append((tt, z0, math.hypot(tx, ty)))
        f = -(loads * sl)[:, None] * nrm[None, :]
        Fx, Fy = f[:, 0].sum(), f[:, 1].sum()
        rx = fw[:, 0] - x
        ry = fw[:, 1] - y
        Mz = np.sum(rx * f[:, 1] - ry * f[:, 0])
        return np.array([[Fx, Fy, Mz]])

    t, xy, v, c = straight_cut(m, start, d, length=length)
    kw = dict(mu=m.friction_ball)
    kw.update(cfg_kw or {})
    base = D.simulate(m, t, xy, v, c, D.SimConfig(**kw))
    r = D.simulate(m, t, xy, v, c, D.SimConfig(extra_wrench=bump, **kw))
    dev = np.linalg.norm(r.actual - base.actual, axis=1)
    H = np.array(hist)
    return {"dip_mm": ball_dip(ball_d, slot_w), "peak_xy_dev_mm": float(dev.max()),
            "bit_dz_min_mm": float(H[:, 1].min()), "tilt_max_mrad": float(1e3 * H[:, 2].max()),
            "T_min_N": float(r.tensions.min()), "T_max_N": float(r.tensions.max())}, r, base, H


# ------------------------------------------------------------- (d) overhang
def support_points(m: Machine, pose, sheet_lo, sheet_hi, foot_type, pad_d=40.0, n=24, exclude=()):
    """Contact points (pod frame) that still rest on the sheet: ball feet =
    point contacts; skids = discs of pad_d sampled on the rim + centre.
    exclude: indices of feet over a hole / cut-out."""
    x, y, psi = pose
    c, s = math.cos(psi), math.sin(psi)
    pts = []
    for k, (fx, fy) in enumerate(np.asarray(m.feet, float)):
        if k in exclude:
            continue
        cand = [(fx, fy)]
        if foot_type == "skid":
            cand += [(fx + 0.5 * pad_d * math.cos(a), fy + 0.5 * pad_d * math.sin(a))
                     for a in np.linspace(0, 2 * math.pi, n, endpoint=False)]
        for px, py in cand:
            wx, wy = x + c * px - s * py, y + s * px + c * py
            if sheet_lo[0] <= wx <= sheet_hi[0] and sheet_lo[1] <= wy <= sheet_hi[1]:
                pts.append((px, py))
    return np.array(pts)


def _margin(pts, cop):
    if len(pts) == 0:
        return -math.inf
    hull = convex_hull(pts)
    if len(hull) < 3:      # point / segment support: never a positive margin
        if len(hull) == 1:
            return -float(np.linalg.norm(cop - hull[0]))
        a, b = hull[0], hull[1]
        ab = b - a
        tt = np.clip(np.dot(cop - a, ab) / np.dot(ab, ab), 0, 1)
        return -float(np.linalg.norm(cop - (a + tt * ab)))
    return polygon_margin(hull, cop)


def overhang_support(m: Machine, pose, sheet_lo, sheet_hi, foot_type, pad_d=40.0, F_ext=(0, 0, 0),
                     exclude=()):
    """Support margin (mm) of the centre of pressure inside the supported
    contact region. Lite: CoP from the planned tensions (no moment control).
    Pro: largest margin over tension distributions with Fx = Fy = Mz = 0 and
    t_min <= T <= t_max (leveling rows free; LP on the edge constraints)."""
    pts = support_points(m, pose, sheet_lo, sheet_hi, foot_type, pad_d, exclude=exclude)
    st = line_states(m, pose)
    L0, dist = commanded_unstretched(m, pose)
    sup = support_reaction(m, pose, dist.tension, st, F_ext=np.asarray(F_ext, float))
    lite_margin = _margin(pts, sup.cop)
    res = {"n_support_pts": int(len(pts)), "cop_planned": sup.cop.tolist(), "margin_planned": lite_margin}
    two_levels = len(set(t.level for t in m.tethers)) > 1
    if not two_levels or len(pts) == 0:
        res["margin_leveling"] = lite_margin
        return res
    W = structure_matrix(m, pose, st)
    n = m.n
    hull = convex_hull(pts)
    # CoP = (My_tot / N, -Mx_tot / N), N = weight - Fz_lines (lines ~horizontal)
    g = np.array([0, 0, -m.weight])
    Mg = np.cross(m.cog, g)
    if len(hull) >= 3:
        # maximise tau s.t. for each edge: n_out . (cop - a) <= -tau
        A_ub, b_ub = [], []
        Nn = m.weight
        for i in range(len(hull)):
            a, b = hull[i], hull[(i + 1) % len(hull)]
            e = b - a
            no = np.array([e[1], -e[0]]) / np.linalg.norm(e)
            # n_out . cop * N = no_x * (My_l + Mg_y) - no_y * (Mx_l + Mg_x)
            row = no[0] * W[4] - no[1] * W[3]
            const = no[0] * Mg[1] - no[1] * Mg[0]
            # n_out.cop*N - n_out.a*N + tau*N <= 0
            A_ub.append(np.r_[row, Nn])
            b_ub.append(float(no @ a) * Nn - const)
        A_eq = np.hstack([W[[0, 1, 5]], np.zeros((3, 1))])
        cobj = np.zeros(n + 1)
        cobj[-1] = -1
        r = linprog(cobj, A_ub=np.array(A_ub), b_ub=np.array(b_ub), A_eq=A_eq, b_eq=np.zeros(3),
                    bounds=[(m.t_min, m.t_max)] * n + [(None, None)], method="highs")
        res["margin_leveling"] = float(r.x[-1]) if r.status == 0 else -math.inf
    else:
        # degenerate support (two feet left): can the lines put the CoP on it?
        a, b = hull[0], hull[-1]
        e = b - a
        no = np.array([e[1], -e[0]]) / max(np.linalg.norm(e), 1e-9)
        row = no[0] * W[4] - no[1] * W[3]
        const = no[0] * Mg[1] - no[1] * Mg[0]
        best = []
        for sgn in (1, -1):
            r = linprog(sgn * row, A_eq=W[[0, 1, 5]], b_eq=np.zeros(3), bounds=[(m.t_min, m.t_max)] * n,
                        method="highs")
            best.append((row @ r.x + const) / m.weight - no @ a if r.status == 0 else math.nan)
        if not np.all(np.isfinite(best)):
            res["margin_leveling"] = -math.inf
            res["knife_edge"] = True
            return res
        lo, hi = min(best), max(best)
        res["margin_leveling"] = 0.0 if lo <= 0 <= hi else -min(abs(lo), abs(hi))
        res["knife_edge"] = True
    return res


def max_overhang(m: Machine, side, foot_type, pad_d=40.0, step=2.0, o_max=150.0, require=10.0,
                 along=None):
    """Largest overhang o (mm, pod footprint past the sheet edge) on `side`
    ('x+' or 'y+') for which the support margin stays >= require,
    with planned tensions (Lite-style) and with leveling (Pro)."""
    lo = m.sheet_origin
    hi = m.sheet_origin + m.sheet_size
    hx, hy = m.pod_size / 2
    c = m.sheet_center()
    rows = []
    for o in np.arange(0.0, o_max + 1e-9, step):
        if side == "x+":
            pose = (hi[0] - hx + o, c[1] if along is None else along, 0.0)
        elif side == "y+":
            pose = (c[0] if along is None else along, hi[1] - hy + o, 0.0)
        else:
            raise ValueError(side)
        r = overhang_support(m, pose, lo, hi, foot_type, pad_d)
        rows.append((o, r["margin_planned"], r["margin_leveling"]))
    rows = np.array(rows)

    def last_ok(col):
        ok = rows[:, col] >= require
        if not ok[0]:
            return 0.0
        k = np.argmin(ok) if not ok.all() else len(ok)
        return float(rows[k - 1, 0])
    return {"no_leveling_mm": last_ok(1), "leveling_mm": last_ok(2), "table": rows.tolist()}


def hole_under_foot(m: Machine, poses, foot_type="ball", foot=2, pad_d=40.0):
    """One foot over a cut-out (no support): margin of the CoP inside the
    remaining three-foot triangle, planned tensions vs leveling. With the
    CoP at the pod centre the triangle's hypotenuse passes through it, so
    without moment control the margin is ~0 (the pod rocks)."""
    lo = m.sheet_origin - 1e4
    hi = m.sheet_origin + m.sheet_size + 1e4
    out = []
    for p in poses:
        r = overhang_support(m, p, lo, hi, foot_type, pad_d, exclude=(foot,))
        out.append({"pose": [float(v) for v in p], "margin_planned": r["margin_planned"],
                    "margin_leveling": r["margin_leveling"]})
    return out


def leveling_shift(m: Machine, pose):
    """Largest CoP shift (mm) the lines can produce along +x and +y with
    Fx = Fy = Mz = 0 (same LP as sim/run_studies.leveling_capacity)."""
    st = line_states(m, pose)
    W = structure_matrix(m, pose, st)
    out = {}
    for axis, row, sgn in (("x", 4, 1), ("y", 3, -1)):
        r = linprog(-sgn * W[row], A_eq=W[[0, 1, 5]], b_eq=np.zeros(3), bounds=[(m.t_min, m.t_max)] * m.n,
                    method="highs")
        out[axis] = float(sgn * W[row] @ r.x / m.weight) if r.status == 0 else 0.0
    return out
