"""Job checks, reports and job-level simulation.

check_job():   bounding boxes (work + anchor frame), workspace feasibility
               of every point (tension margin >= 0 with the machine's yaw
               map) at zero load AND under the expected load in the actual
               motion direction (foot friction while the pod slides, plus
               cutting force and router torque below the surface: lines in
               [t_min, t_max] while resisting it, planar rows), out-of-bounds
               segments with line numbers, cut / rapid length, time estimate
               (Klipper-style junction model), tools, depth range, max feed,
               pod overhang beyond the sheet and loss of support (centre of
               gravity closer than support_margin to the edge of the feet
               still on the sheet: job NOT OK).
simulate_job(): runs dynamics.simulate on (part of) a job, raw and
               post-processed, and measures the contour error against the
               original path.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np

from . import dynamics as D
from .gcode import Move, ParseOptions, Program, parse
from .kinematics import PLANAR
from .post import (PostOptions, WorkFrame, cut_angle, junction_speeds, post_process_ex,
                   resolve_machine, trapezoid_times)
from .statics import convex_hull, polygon_margin
from .workspace import tension_margin


def _as_program(source, chord_tol=0.01, rapid_feed=50.0) -> Program:
    if isinstance(source, Program):
        return source
    return parse(source, ParseOptions(chord_tol=chord_tol, rapid_feed=rapid_feed))


# ------------------------------------------------------------ feasibility
class FeasibilityGrid:
    """Tension margin (N) over the anchor frame: LP (workspace.tension_margin)
    on a coarse grid, bilinear inside cells whose four nodes are all
    comfortably feasible, exact (cached, 1 mm) evaluation in cells that are
    near or across the boundary, infeasible where all four nodes are."""

    def __init__(self, m, lo, hi, step=50.0, yaw_map=None, band=3.0):
        self.m, self.yaw_map, self.band = m, yaw_map, band
        lo = np.asarray(lo, float) - step
        hi = np.asarray(hi, float) + step
        self.x0, self.y0, self.step = float(lo[0]), float(lo[1]), float(step)
        nx = max(int(math.ceil((hi[0] - lo[0]) / step)) + 1, 2)
        ny = max(int(math.ceil((hi[1] - lo[1]) / step)) + 1, 2)
        self.M = np.array([[self._exact(self.x0 + i * step, self.y0 + j * step)
                            for i in range(nx)] for j in range(ny)])
        self.cache = {}
        self.n_exact = 0

    def psi(self, x, y):
        return float(self.yaw_map(x, y)) if self.yaw_map is not None else 0.0

    def _exact(self, x, y):
        tau, _ = tension_margin(self.m, (x, y, self.psi(x, y)))
        return tau

    def exact_cached(self, x, y):
        key = (round(x), round(y))
        v = self.cache.get(key)
        if v is None:
            v = self._exact(float(key[0]), float(key[1]))
            self.cache[key] = v
            self.n_exact += 1
        return v

    def margin(self, axy):
        P = np.atleast_2d(np.asarray(axy, float))
        ny, nx = self.M.shape
        fx = np.clip((P[:, 0] - self.x0) / self.step, 0, nx - 1 - 1e-9)
        fy = np.clip((P[:, 1] - self.y0) / self.step, 0, ny - 1 - 1e-9)
        i, j = fx.astype(int), fy.astype(int)
        tx, ty = fx - i, fy - j
        c = np.stack([self.M[j, i], self.M[j, i + 1], self.M[j + 1, i], self.M[j + 1, i + 1]], 1)
        fin = np.isfinite(c)
        allf = fin.all(1)
        out = np.full(len(P), -np.inf)
        with np.errstate(invalid="ignore"):
            cc = np.where(fin, c, 0.0)
            interp = ((1 - ty) * ((1 - tx) * cc[:, 0] + tx * cc[:, 1])
                      + ty * ((1 - tx) * cc[:, 2] + tx * cc[:, 3]))
        safe = allf & (c.min(1) >= self.band)
        out[safe] = interp[safe]
        unsure = ~safe & fin.any(1)
        for k in np.nonzero(unsure)[0]:
            out[k] = self.exact_cached(P[k, 0], P[k, 1])
        return out


class LoadedGrid:
    """Tension margin (N, planar rows) while the lines resist the expected
    load for a motion direction: foot friction mu*W against the motion,
    plus (cutting) the cutting force rotated cut_angle from -feed and the
    router torque. Nodes every `step` mm x n_dir directions per load case,
    bilinear in xy and linear in direction; exact LP (cached: 1 mm, 2 deg)
    where any neighbouring node value is below `band`."""

    def __init__(self, m, lo, hi, step=100.0, yaw_map=None, mu=None, cut_force=8.0,
                 cut_angle_deg=-45.0, router_torque=60.0, n_dir=16, band=3.0):
        self.m, self.yaw_map, self.band, self.n_dir = m, yaw_map, band, n_dir
        self.mu = m.friction if mu is None else mu
        self.cut_force, self.router_torque = cut_force, router_torque
        a = math.radians(cut_angle_deg)
        self.rc, self.rs = math.cos(a), math.sin(a)
        lo = np.asarray(lo, float) - step
        hi = np.asarray(hi, float) + step
        self.x0, self.y0, self.step = float(lo[0]), float(lo[1]), float(step)
        nx = max(int(math.ceil((hi[0] - lo[0]) / step)) + 1, 2)
        ny = max(int(math.ceil((hi[1] - lo[1]) / step)) + 1, 2)
        th = 2 * math.pi * np.arange(n_dir) / n_dir
        self.M = np.array([[[[self._exact(self.x0 + i * step, self.y0 + j * step, t, cut) for t in th]
                             for i in range(nx)] for j in range(ny)] for cut in (False, True)])
        self.cache = {}
        self.n_exact = 0

    def wrench(self, theta, cutting):
        """Planar wrench the lines must deliver (Fx, Fy, Mz)."""
        d = np.array([math.cos(theta), math.sin(theta)])
        F = -self.mu * self.m.weight * d                       # friction on the pod
        Mz = 0.0
        if cutting:
            rd = np.array([self.rc * d[0] - self.rs * d[1], self.rs * d[0] + self.rc * d[1]])
            F = F - self.cut_force * rd
            Mz = self.router_torque
        return -np.array([F[0], F[1], Mz])

    def _exact(self, x, y, theta, cutting):
        psi = float(self.yaw_map(x, y)) if self.yaw_map is not None else 0.0
        tau, _ = tension_margin(self.m, (x, y, psi), rows=PLANAR, w_target=self.wrench(theta, cutting))
        return tau

    def exact_cached(self, x, y, theta, cutting):
        key = (round(x), round(y), int(round(math.degrees(theta) / 2.0)) % 180, bool(cutting))
        v = self.cache.get(key)
        if v is None:
            v = self._exact(float(key[0]), float(key[1]), math.radians(2.0 * key[2]), key[3])
            self.cache[key] = v
            self.n_exact += 1
        return v

    def margin(self, axy, theta, cutting):
        P = np.atleast_2d(np.asarray(axy, float))
        theta = np.asarray(theta, float)
        cutting = np.asarray(cutting, bool)
        _, ny, nx, nd = self.M.shape
        fx = np.clip((P[:, 0] - self.x0) / self.step, 0, nx - 1 - 1e-9)
        fy = np.clip((P[:, 1] - self.y0) / self.step, 0, ny - 1 - 1e-9)
        i, j = fx.astype(int), fy.astype(int)
        tx, ty = fx - i, fy - j
        ft = np.mod(theta, 2 * math.pi) / (2 * math.pi) * nd
        k0 = np.floor(ft).astype(int) % nd
        k1 = (k0 + 1) % nd
        tt = ft - np.floor(ft)
        c = cutting.astype(int)
        vals = []
        for jj, ii in ((j, i), (j, i + 1), (j + 1, i), (j + 1, i + 1)):
            vals.append(self.M[c, jj, ii, k0])
            vals.append(self.M[c, jj, ii, k1])
        V = np.stack(vals, 1)
        fin = np.isfinite(V).all(1)
        with np.errstate(invalid="ignore"):
            Vc = np.where(np.isfinite(V), V, 0.0)
            ang = [(1 - tt) * Vc[:, 2 * q] + tt * Vc[:, 2 * q + 1] for q in range(4)]
            interp = (1 - ty) * ((1 - tx) * ang[0] + tx * ang[1]) + ty * ((1 - tx) * ang[2] + tx * ang[3])
        out = np.full(len(P), -np.inf)
        safe = fin & (np.where(np.isfinite(V), V, -np.inf).min(1) >= self.band)
        out[safe] = interp[safe]
        for q in np.nonzero(~safe)[0]:
            out[q] = self.exact_cached(P[q, 0], P[q, 1], float(theta[q]), bool(cutting[q]))
        return out


def contact_points(m, foot_type=None, pad_d=40.0, n=16):
    """Foot contact points (pod frame) and the foot each belongs to: ball
    transfer units are points, skids are discs of pad_d (rim + centre)."""
    ft = m.foot_type if foot_type is None else foot_type
    pts, owner = [], []
    for k, (fx, fy) in enumerate(np.asarray(m.feet, float)):
        cand = [(fx, fy)]
        if ft != "ball":
            cand += [(fx + 0.5 * pad_d * math.cos(a), fy + 0.5 * pad_d * math.sin(a))
                     for a in np.linspace(0, 2 * math.pi, n, endpoint=False)]
        pts += cand
        owner += [k] * len(cand)
    return np.array(pts), np.array(owner)


def support_margin(pts, cop):
    """Signed distance (mm) of cop inside the convex hull of the supporting
    points (negative outside; a segment or point support is never > 0)."""
    if len(pts) == 0:
        return -math.inf
    hull = convex_hull(pts)
    if len(hull) >= 3:
        return polygon_margin(hull, np.asarray(cop, float))
    if len(hull) == 1:
        return -float(np.linalg.norm(cop - hull[0]))
    a, b = hull[0], hull[1]
    ab = b - a
    t = np.clip(np.dot(cop - a, ab) / np.dot(ab, ab), 0, 1)
    return -float(np.linalg.norm(cop - (a + t * ab)))


# ------------------------------------------------------------------ report
@dataclass
class JobOptions:
    surface_z: float = 0.0
    rotation_deg: float = 0.0
    sample_step: float = 10.0          # mm, spacing of the feasibility samples
    feas_step: float = 50.0            # mm, feasibility grid
    accel: float = 100.0               # mm/s^2 (planner model = Klipper max_accel, v0.2 cfg)
    junction_angle_deg: float = 8.0
    corner_model: str = "klipper"      # time estimate: 'klipper' junction deviation or 'plan'
    square_corner_velocity: float = 0.5
    rapid_feed: float = 50.0           # mm/s
    overhang_allow: float = 20.0       # mm beyond the sheet before a warning
    chord_tol: float = 0.01
    # loaded feasibility (expected load in the motion direction)
    loaded: bool = True
    mu: float | None = None            # foot friction (None -> machine: ball 0.03, skid 0.18)
    cut_force: float = 8.0             # N while below surface_z
    cut_angle_deg: float | None = None  # None -> from spindle_rotation (post.cut_angle)
    spindle_rotation: str = "cw"
    router_torque: float = 60.0        # N*mm while cutting
    load_step: float = 100.0           # mm, loaded-margin grid
    # support: the centre of gravity must stay this far inside the feet still on the sheet
    support_margin: float = 20.0       # mm
    support_extend: float = 0.0        # mm the supporting surface extends past the sheet
                                       # (boards of the same thickness around it)


@dataclass
class Range:
    line_from: int
    line_to: int
    value: float                       # worst margin (N) / overhang (mm)
    anchor_xy: tuple                   # where it is worst

    def __str__(self):
        ln = f"line {self.line_from}" if self.line_from == self.line_to else \
            f"lines {self.line_from}-{self.line_to}"
        return f"{ln}: {self.value:.1f} at anchor ({self.anchor_xy[0]:.0f}, {self.anchor_xy[1]:.0f})"


@dataclass
class JobReport:
    machine: str
    origin: tuple
    bbox_work: tuple | None
    bbox_anchor: tuple | None
    bbox_cut_work: tuple | None
    cut_length_mm: float
    air_feed_length_mm: float
    rapid_length_mm: float
    est_time_s: float
    dwell_s: float
    tools: list
    tool_changes: int
    spindle_rpm: list
    depth_min: float | None
    depth_levels: list
    z_max: float | None
    max_feed_mm_min: float
    max_cut_feed_mm_min: float
    min_margin_N: float
    out_of_bounds: list
    overhang_max_mm: float
    overhang_at: tuple | None
    overhang_ranges: list
    feet_off_sheet: list
    cut_outside_sheet: list
    rapid_below_surface: list
    warnings: list
    errors: list
    stats: dict = field(default_factory=dict)
    min_margin_zero_load_N: float = math.inf
    min_margin_loaded_N: float | None = None
    load_description: str = ""
    support_margin_min_mm: float = math.inf
    support_required_mm: float = 20.0
    support_lost: list = field(default_factory=list)

    @property
    def ok(self) -> bool:
        return not self.out_of_bounds and not self.errors and not self.support_lost

    def to_dict(self):
        def conv(v):
            if isinstance(v, Range):
                return {"lines": [v.line_from, v.line_to], "value": round(v.value, 3),
                        "anchor_xy": [round(float(a), 1) for a in v.anchor_xy]}
            if isinstance(v, (list, tuple)):
                return [conv(x) for x in v]
            if isinstance(v, np.ndarray):
                return conv(v.tolist())
            if isinstance(v, (np.floating, float)):
                return None if not math.isfinite(float(v)) else round(float(v), 4)
            if isinstance(v, np.integer):
                return int(v)
            if isinstance(v, dict):
                return {k: conv(x) for k, x in v.items()}
            return v
        return {k: conv(v) for k, v in self.__dict__.items()} | {"ok": self.ok}

    def to_text(self, max_items=10) -> str:
        def bb(b):
            if b is None:
                return "-"
            lo, hi = b
            return (f"X {lo[0]:.1f}..{hi[0]:.1f}  Y {lo[1]:.1f}..{hi[1]:.1f}"
                    + (f"  Z {lo[2]:.2f}..{hi[2]:.2f}" if len(lo) > 2 else ""))
        t = self.est_time_s + self.dwell_s
        L = [f"machine        {self.machine}",
             f"work origin    anchor ({self.origin[0]:.1f}, {self.origin[1]:.1f})",
             f"bbox work      {bb(self.bbox_work)}",
             f"bbox cut       {bb(self.bbox_cut_work)}",
             f"bbox anchor    {bb(self.bbox_anchor)}",
             f"cut length     {self.cut_length_mm / 1000:.2f} m   feed in air {self.air_feed_length_mm / 1000:.2f} m"
             f"   rapids {self.rapid_length_mm / 1000:.2f} m",
             f"est. time      {t / 60:.1f} min ({self.est_time_s / 60:.1f} motion + {self.dwell_s:.0f} s dwell,"
             f" {self.tool_changes} tool change(s) not included)",
             f"tools          {', '.join(f'T{x}' for x in self.tools) or '-'}"
             f"   spindle {', '.join(f'{r:g}' for r in self.spindle_rpm) or '-'} rpm",
             f"depth          {'-' if self.depth_min is None else f'deepest {self.depth_min:.2f} mm'}"
             f" (z max {'-' if self.z_max is None else f'{self.z_max:.2f}'}); cut levels: {_levels(self.depth_levels)}",
             f"max feed       {self.max_feed_mm_min:.0f} mm/min (cutting {self.max_cut_feed_mm_min:.0f})",
             f"workspace      min tension margin {self.min_margin_N:.1f} N, "
             + ("all points inside" if not self.out_of_bounds else f"{len(self.out_of_bounds)} OUT-OF-BOUNDS range(s)"),
             ]
        if self.min_margin_loaded_N is not None:
            L.append(f"  margin        zero load {self.min_margin_zero_load_N:.1f} N, loaded "
                     f"{self.min_margin_loaded_N:.1f} N ({self.load_description})")
        for r in self.out_of_bounds[:max_items]:
            L.append(f"  out of bounds  {r} N")
        if len(self.out_of_bounds) > max_items:
            L.append(f"  ... {len(self.out_of_bounds) - max_items} more")
        oa = "" if self.overhang_at is None else \
            f" at anchor ({self.overhang_at[0]:.0f}, {self.overhang_at[1]:.0f}), line {self.overhang_at[2]}"
        L.append(f"pod overhang   max {self.overhang_max_mm:.0f} mm beyond the sheet{oa}")
        for r in self.overhang_ranges[:max_items]:
            L.append(f"  overhang       {r} mm")
        if self.feet_off_sheet:
            L.append(f"  a foot leaves the sheet in {len(self.feet_off_sheet)} range(s), first {self.feet_off_sheet[0]} mm")
        sm = self.support_margin_min_mm
        L.append(f"support        min CoG margin {'-inf' if not math.isfinite(sm) else f'{sm:.0f}'} mm"
                 f" inside the feet on the sheet (need >= {self.support_required_mm:g})"
                 + ("" if not self.support_lost else f", SUPPORT LOST in {len(self.support_lost)} range(s)"))
        for r in self.support_lost[:max_items]:
            L.append(f"  SUPPORT LOST   {r} mm")
        for r in self.cut_outside_sheet[:max_items]:
            L.append(f"  CUT OUTSIDE SHEET {r} mm")
        for r in self.rapid_below_surface[:max_items]:
            L.append(f"  RAPID BELOW SURFACE {r} mm")
        for w in self.warnings:
            L.append(f"warning: {w}")
        for e in self.errors:
            L.append(f"ERROR: {e}")
        L.append("result         " + ("OK" if self.ok else "NOT OK"))
        return "\n".join(L)


def _levels(lv):
    if not lv:
        return "-"
    if len(lv) <= 8:
        return ", ".join(f"{z:g}" for z in lv)
    return f"{lv[0]:g}, {lv[1]:g}, ... {lv[-1]:g} ({len(lv)} levels)"


def _ranges(flags, move_lines, values, where, worst="min", gap=10):
    """Group flagged moves into Range objects (merging runs that are less
    than `gap` moves apart)."""
    out = []
    idx = np.nonzero(flags)[0]
    if len(idx) == 0:
        return out
    starts = [idx[0]]
    for a, b in zip(idx[:-1], idx[1:]):
        if b > a + gap:
            starts.append(b)
    bounds = list(zip(starts, [idx[np.searchsorted(idx, s2) - 1] for s2 in starts[1:]] + [idx[-1]]))
    for a, b in bounds:
        seg = idx[(idx >= a) & (idx <= b)]
        k = seg[np.argmin(values[seg])] if worst == "min" else seg[np.argmax(values[seg])]
        out.append(Range(int(move_lines[a]), int(move_lines[b]), float(values[k]),
                         (float(where[k][0]), float(where[k][1]))))
    return out


def _samples(moves, step):
    """Sample points along each move (start, end and every <= step mm)."""
    S = np.array([mv.start for mv in moves])
    E = np.array([mv.end for mv in moves])
    lxy = np.hypot(E[:, 0] - S[:, 0], E[:, 1] - S[:, 1])
    n = np.maximum(np.ceil(lxy / step), 1).astype(int) + 1
    owner = np.repeat(np.arange(len(moves)), n)
    first = np.concatenate([[0], np.cumsum(n)[:-1]])
    f = (np.arange(n.sum()) - np.repeat(first, n)) / np.repeat(n - 1, n)
    P = S[owner] + (E[owner] - S[owner]) * f[:, None]
    return P, owner


def plan_time(moves, accel=300.0, junction_angle_deg=8.0, stops=None, corner_model="plan",
              square_corner_velocity=5.0):
    """Motion time (s) of the moves with the dynamics.plan model in 3D
    (corner_model 'klipper': Klipper junction deviation instead)."""
    if not moves:
        return 0.0
    S = np.array([mv.start for mv in moves])
    E = np.array([mv.end for mv in moves])
    d = E - S
    L = np.linalg.norm(d, axis=1)
    keep = L > 1e-9
    dirs = np.where(keep[:, None], d / np.where(keep, L, 1)[:, None], 0.0)
    feed = np.array([mv.feed for mv in moves])
    st = None
    if stops is not None:
        st = np.zeros(len(moves) + 1, bool)
        st[np.asarray(stops, int)] = True
    # drop zero-length moves but keep their stop flags
    ki = np.nonzero(keep)[0]
    if st is not None:
        st2 = np.zeros(len(ki) + 1, bool)
        # vertex before kept move j corresponds to move-vertex ki[j]
        st2[:-1] = st[ki]
        st2[-1] = st[-1]
        st = st2
    vj = junction_speeds(dirs[ki], L[ki], feed[ki], accel, junction_angle_deg, st, corner_model,
                         square_corner_velocity)
    return float(trapezoid_times(L[ki], vj[:-1], vj[1:], feed[ki], accel).sum())


def check_job(source, machine, work_origin_anchor_xy, options: JobOptions | None = None,
              feas_grid: FeasibilityGrid | None = None) -> JobReport:
    opt = options or JobOptions()
    bundle = resolve_machine(machine)
    m = bundle.machine
    frame = WorkFrame(work_origin_anchor_xy, opt.rotation_deg)
    prog = _as_program(source, opt.chord_tol, opt.rapid_feed)
    moves = prog.moves
    warnings = list(prog.warning_summary())
    if bundle.yaw_map is None:
        warnings.append("machine has no yaw map: feasibility evaluated with yaw = 0 (conservative)")
    errors = [f"line {ln}: {msg}" for ln, msg in prog.errors]
    sz = opt.surface_z
    tools = sorted({a.params["tool"] for a in prog.actions if a.kind == "tool"} | set(prog.tools))
    n_tc = sum(1 for a in prog.actions if a.kind == "tool")
    rpms = sorted({a.params["rpm"] for a in prog.actions if a.kind == "spindle" and a.params["on"]
                   and a.params.get("rpm")})
    dwell = sum(a.params["seconds"] for a in prog.actions if a.kind == "dwell")
    if not moves:
        return JobReport(m.name, tuple(frame.origin), None, None, None, 0, 0, 0, 0, dwell, tools, n_tc,
                         rpms, None, [], None, 0, 0, math.inf, [], 0.0, None, [], [], [], [],
                         warnings + ["no motion in program"], errors)
    S = np.array([mv.start for mv in moves])
    E = np.array([mv.end for mv in moves])
    L3 = np.linalg.norm(E - S, axis=1)
    rapid = np.array([mv.rapid for mv in moves])
    zmin = np.minimum(S[:, 2], E[:, 2])
    cut = ~rapid & (zmin < sz - 1e-9)
    lines = np.array([mv.line for mv in moves])
    feeds = np.array([mv.feed for mv in moves]) * 60
    allp = np.vstack([S, E])
    bbw = (allp.min(0), allp.max(0))
    cp = np.vstack([S[cut], E[cut]]) if cut.any() else None
    bbc = (cp.min(0), cp.max(0)) if cp is not None else None

    # samples for workspace / overhang
    P, owner = _samples(moves, opt.sample_step)
    # before the program has set X and Y the position is the assumed start
    # (unknown): skip those moves; the first move from there is checked at its end
    xy_known = np.array([(mv.known & 3) == 3 for mv in moves])
    from_unknown = np.array([not mv.start_known for mv in moves])
    endpt = np.zeros(len(P), bool)
    endpt[np.r_[np.nonzero(np.diff(owner))[0], len(owner) - 1]] = True
    sel = xy_known[owner] & (~from_unknown[owner] | endpt)
    if not sel.any():
        sel[:] = True
    P, owner = P[sel], owner[sel]
    A = frame.to_anchor(P[:, :2])
    bba = (np.r_[A.min(0), bbw[0][2]], np.r_[A.max(0), bbw[1][2]])
    grid = feas_grid or FeasibilityGrid(m, A.min(0), A.max(0), opt.feas_step, bundle.yaw_map)
    marg0 = grid.margin(A)
    marg = marg0.copy()
    nm = len(moves)
    lxy_m = np.hypot(E[:, 0] - S[:, 0], E[:, 1] - S[:, 1])
    min_loaded, load_desc, lgrid = None, "", None
    mu = m.friction if opt.mu is None else opt.mu
    if opt.loaded:
        ang = cut_angle(opt)
        load_desc = (f"friction mu {mu:g} x {m.weight:.0f} N against the motion, cutting "
                     f"{opt.cut_force:g} N @ {ang:g} deg from -feed + {opt.router_torque:g} N*mm")
        da = frame.vec_to_anchor(E[:, :2] - S[:, :2])
        theta = np.arctan2(da[:, 1], da[:, 0])
        moving = (lxy_m > 1e-6)[owner]
        ml = np.full(len(A), np.inf)
        if moving.any():
            lgrid = LoadedGrid(m, A.min(0), A.max(0), opt.load_step, bundle.yaw_map, mu, opt.cut_force,
                               ang, opt.router_torque)
            ml[moving] = lgrid.margin(A[moving], theta[owner][moving], cut[owner][moving])
            min_loaded = float(ml[moving].min())
        else:
            min_loaded = math.inf
        only_loaded = (ml < 0) & (marg0 >= 0)
        if only_loaded.any():
            ln = sorted({int(moves[o].line) for o in owner[only_loaded]})
            warnings.append(f"{len(ln)} move(s) are feasible at rest but the lines cannot hold the expected "
                            f"load there ({load_desc}); first line {ln[0]}")
        marg = np.minimum(marg0, ml)
    mmin = np.full(nm, np.inf)
    np.minimum.at(mmin, owner, marg)
    worst_pt = np.zeros((nm, 2))
    order = np.lexsort((marg, owner))           # per owner, smallest margin first
    firsts = order[np.r_[True, owner[order][1:] != owner[order][:-1]]]
    worst_pt[owner[firsts]] = A[firsts]
    oob = _ranges(mmin < 0, lines, mmin, worst_pt)

    # overhang of the pod footprint beyond the sheet (anchor frame)
    sx0, sy0 = m.sheet_origin
    sx1, sy1 = m.sheet_origin + m.sheet_size
    hx, hy = m.pod_size / 2
    psi = np.array([grid.psi(x, y) for x, y in A]) if bundle.yaw_map is not None else np.zeros(len(A))
    c, s = np.cos(psi), np.sin(psi)
    ex = np.abs(c) * hx + np.abs(s) * hy        # half extents of the rotated footprint
    ey = np.abs(s) * hx + np.abs(c) * hy
    ov = np.maximum.reduce([np.zeros(len(A)), sx0 - (A[:, 0] - ex), (A[:, 0] + ex) - sx1,
                            sy0 - (A[:, 1] - ey), (A[:, 1] + ey) - sy1])
    ovm = np.zeros(nm)
    np.maximum.at(ovm, owner, ov)
    k = int(np.argmax(ov))
    ov_at = (float(A[k, 0]), float(A[k, 1]), int(moves[owner[k]].line)) if ov[k] > 0 else None
    ov_pt = np.zeros((nm, 2))
    order = np.lexsort((-ov, owner))
    firsts = order[np.r_[True, owner[order][1:] != owner[order][:-1]]]
    ov_pt[owner[firsts]] = A[firsts]
    ov_ranges = _ranges(ovm > opt.overhang_allow, lines, ovm, ov_pt, worst="max")
    feet = np.asarray(m.feet, float)
    foot_out = np.zeros(len(A))
    for fx_, fy_ in feet:
        X = A[:, 0] + c * fx_ - s * fy_
        Y = A[:, 1] + s * fx_ + c * fy_
        foot_out = np.maximum.reduce([foot_out, sx0 - X, X - sx1, sy0 - Y, Y - sy1])
    fom = np.zeros(nm)
    np.maximum.at(fom, owner, foot_out)
    feet_ranges = _ranges(fom > 0, lines, fom, ov_pt, worst="max")
    # support: centre of gravity inside the feet that are still on the sheet
    cpts, _ = contact_points(m)
    cog = np.asarray(m.cog[:2], float)
    sup_full = support_margin(cpts, cog)
    ext = opt.support_extend
    X = A[:, 0:1] + c[:, None] * cpts[None, :, 0] - s[:, None] * cpts[None, :, 1]
    Y = A[:, 1:2] + s[:, None] * cpts[None, :, 0] + c[:, None] * cpts[None, :, 1]
    on = (X >= sx0 - ext) & (X <= sx1 + ext) & (Y >= sy0 - ext) & (Y <= sy1 + ext)
    sm = np.full(len(A), sup_full)
    for q in np.nonzero(~on.all(1))[0]:
        sm[q] = support_margin(cpts[on[q]], cog)
    smm = np.full(nm, np.inf)
    np.minimum.at(smm, owner, sm)
    sm_pt = np.zeros((nm, 2))
    order = np.lexsort((sm, owner))
    firsts = order[np.r_[True, owner[order][1:] != owner[order][:-1]]]
    sm_pt[owner[firsts]] = A[firsts]
    sup_lost = _ranges(smm < opt.support_margin, lines, smm, sm_pt, worst="min")
    # bit outside the sheet while cutting
    bit_out = np.maximum.reduce([np.zeros(len(A)), sx0 - A[:, 0], A[:, 0] - sx1, sy0 - A[:, 1], A[:, 1] - sy1])
    bom = np.zeros(nm)
    np.maximum.at(bom, owner, bit_out)
    cut_out = _ranges(cut & (bom > 0), lines, bom, ov_pt, worst="max")
    lxy = np.hypot(E[:, 0] - S[:, 0], E[:, 1] - S[:, 1])
    rbs = rapid & (zmin < sz - 1e-9) & (lxy > 1e-6)
    rapid_low = _ranges(rbs, lines, sz - zmin, frame.to_anchor(E[:, :2]), worst="max")
    if rapid_low:
        warnings.append(f"{len(rapid_low)} rapid XY move range(s) below the stock surface")
    if cut_out:
        warnings.append("cutting moves outside the sheet: check the work origin")
    if ov_ranges:
        warnings.append(f"pod footprint overhangs the sheet by more than {opt.overhang_allow:g} mm "
                        f"(max {ov.max():.0f} mm)")

    # stops for the time estimate: vertices where actions occur
    idx = {id(mv): i for i, mv in enumerate(moves)}
    stops, mi = [], -1
    for it in prog.items:
        if isinstance(it, Move):
            mi = idx[id(it)]
        else:
            stops.append(mi + 1)
    t_est = plan_time(moves, opt.accel, opt.junction_angle_deg, stops, opt.corner_model,
                      opt.square_corner_velocity)
    z_cut = np.r_[S[cut, 2], E[cut, 2]] if cut.any() else None
    flat = cut & (np.abs(E[:, 2] - S[:, 2]) < 1e-6) & (lxy > 1e-6)
    levels = sorted({round(float(z), 2) for z in E[flat, 2]}, reverse=True)
    return JobReport(
        machine=f"{m.name} ({bundle.source})", origin=tuple(float(v) for v in frame.origin),
        bbox_work=bbw, bbox_anchor=bba, bbox_cut_work=bbc,
        cut_length_mm=float(L3[cut].sum()),
        air_feed_length_mm=float(L3[~rapid & ~cut].sum()),
        rapid_length_mm=float(L3[rapid].sum()),
        est_time_s=t_est, dwell_s=float(dwell), tools=tools, tool_changes=n_tc, spindle_rpm=rpms,
        depth_min=None if z_cut is None else float(z_cut.min()),
        depth_levels=levels,
        z_max=float(allp[:, 2].max()),
        max_feed_mm_min=float(feeds[~rapid].max()) if (~rapid).any() else 0.0,
        max_cut_feed_mm_min=float(feeds[cut].max()) if cut.any() else 0.0,
        min_margin_N=float(np.min(marg)),
        out_of_bounds=oob, overhang_max_mm=float(ov.max()), overhang_at=ov_at,
        overhang_ranges=ov_ranges, feet_off_sheet=feet_ranges, cut_outside_sheet=cut_out,
        rapid_below_surface=rapid_low, warnings=warnings, errors=errors,
        stats={"samples": int(len(A)), "exact_margin_evals": grid.n_exact,
               "grid_nodes": int(grid.M.size),
               "loaded_grid_lps": 0 if lgrid is None else int(lgrid.M.size),
               "loaded_exact_evals": 0 if lgrid is None else lgrid.n_exact},
        min_margin_zero_load_N=float(np.min(marg0)), min_margin_loaded_N=min_loaded,
        load_description=load_desc, support_margin_min_mm=float(sm.min()),
        support_required_mm=float(opt.support_margin), support_lost=sup_lost)


# --------------------------------------------------------------- simulation
def contour_error_segments(A, B, Q, h=0.5, return_nearest=False):
    """Exact distance from each query point Q (n,2) to the nearest of the
    segments A[k]-B[k] (KD-tree over points every <= h mm on the segments,
    then exact distances to all candidate segments). Same values as
    dynamics.contour_error but fast for long paths and disjoint pieces."""
    from scipy.spatial import cKDTree

    A, B, Q = np.asarray(A, float), np.asarray(B, float), np.atleast_2d(np.asarray(Q, float))
    AB = B - A
    L = np.hypot(AB[:, 0], AB[:, 1])
    n = np.maximum(np.ceil(L / h), 1).astype(int) + 1
    owner = np.repeat(np.arange(len(A)), n)
    first = np.concatenate([[0], np.cumsum(n)[:-1]])
    f = (np.arange(n.sum()) - np.repeat(first, n)) / np.repeat(n - 1, n)
    pts = A[owner] + AB[owner] * f[:, None]
    tree = cKDTree(pts)
    dn, _ = tree.query(Q)
    hs = (L / (n - 1)).max() / 2 + 1e-9
    cand = tree.query_ball_point(Q, dn + hs)
    qi = np.repeat(np.arange(len(Q)), [len(c) for c in cand])
    si = owner[np.concatenate([np.asarray(c, int) for c in cand])] if len(qi) else np.zeros(0, int)
    pair = np.unique(np.column_stack([qi, si]), axis=0)
    qi, si = pair[:, 0], pair[:, 1]
    L2 = np.maximum(L[si] ** 2, 1e-12)
    t = np.clip(np.sum((Q[qi] - A[si]) * AB[si], axis=1) / L2, 0, 1)
    proj = A[si] + AB[si] * t[:, None]
    d = np.hypot(*(proj - Q[qi]).T)
    out = np.full(len(Q), np.inf)
    np.minimum.at(out, qi, d)
    if not return_nearest:
        return out
    best = d <= out[qi] + 1e-15
    near = np.empty_like(Q)
    near[qi[best]] = proj[best]
    return out, near


def plan_program(items, frame: WorkFrame, surface_z=0.0, accel=300.0, max_seconds=None,
                 hold_max=2.0, corner_model="plan", square_corner_velocity=5.0):
    """Planner samples (t, xy anchor, v, cutting) for a program. The path is
    split into XY chains at Z-only moves and actions (the machine stops
    there); each chain is planned with dynamics.plan, and Z moves / dwells
    become holds of up to hold_max s. Returns also the number of items used
    (truncated at max_seconds). corner_model / square_corner_velocity as in
    dynamics.plan ('klipper' = Klipper junction deviation)."""
    T, P, Vv, C = [], [], [], []
    t0 = 0.0
    chain = []
    hold = 0.0
    used = 0

    def flush():
        nonlocal t0, chain, hold
        if not chain:
            return
        t, xy, v, c = D.plan(chain, accel=accel, corner_model=corner_model,
                             square_corner_velocity=square_corner_velocity)
        if T:
            t0 += max(hold, 0.002)
        T.append(t + t0)
        P.append(xy)
        Vv.append(v)
        C.append(c)
        t0 = T[-1][-1]
        chain, hold = [], 0.0

    for n, it in enumerate(items):
        if max_seconds is not None and T and t0 > max_seconds:
            break
        used = n + 1
        if isinstance(it, Move):
            if not it.start_known:
                flush()          # unknown start: the simulation begins at its end
                continue
            lxy = it.xy_length
            if lxy > 1e-9:
                a0 = frame.to_anchor(it.start[:2])
                a1 = frame.to_anchor(it.end[:2])
                cutting = (not it.rapid) and min(it.start[2], it.end[2]) < surface_z - 1e-9
                chain.append(D.Segment(a0, a1, it.feed * lxy / it.length, bool(cutting)))
            else:
                flush()
                hold += min(it.length / it.feed, hold_max)
        else:
            flush()
            if it.kind == "dwell":
                hold += min(it.params["seconds"], hold_max)
            else:
                hold += 0.05
    flush()
    if not T:
        return np.zeros(1), np.zeros((1, 2)), np.zeros((1, 2)), np.zeros(1, bool), used
    return np.concatenate(T), np.vstack(P), np.vstack(Vv), np.concatenate(C), used


@dataclass
class SimCase:
    name: str
    result: object                     # dynamics.SimResult
    err: np.ndarray                    # contour error of cutting samples (mm)
    stats: dict


@dataclass
class SimReport:
    cases: dict
    reference: tuple                   # (A, B) original cutting segments, anchor frame
    seconds_simulated: float
    items_used: int
    post_stats: dict | None = None

    def table(self) -> str:
        L = [f"{'case':10s} {'mean':>8s} {'p95':>8s} {'max':>8s}  (contour error, mm, cutting samples)"]
        for c in self.cases.values():
            s = c.stats
            L.append(f"{c.name:10s} {s['mean']:8.4f} {s['p95']:8.4f} {s['max']:8.4f}")
        if "raw" in self.cases and "post" in self.cases:
            r, p = self.cases["raw"].stats, self.cases["post"].stats
            L.append(f"reduction  mean {100 * (1 - p['mean'] / r['mean']):.0f} %, "
                     f"p95 {100 * (1 - p['p95'] / r['p95']):.0f} %")
        return "\n".join(L)


def _err_stats(e):
    if len(e) == 0:
        return {"mean": float("nan"), "p95": float("nan"), "max": float("nan"), "rms": float("nan"), "n": 0}
    return {"mean": float(e.mean()), "p95": float(np.percentile(e, 95)), "max": float(e.max()),
            "rms": float(np.sqrt(np.mean(e ** 2))), "n": int(len(e))}


def simulate_job(source, machine, work_origin_anchor_xy, post_options: PostOptions | None = None,
                 cases=("raw", "post"), max_seconds=60.0, line_range=None,
                 plant_mu=None, plant_cut_force=None, sim_dt=5e-4, quantize=True) -> SimReport:
    """Simulate (part of) a job on the machine model.

    cases: 'raw' = original path, no feed-forward; 'post' = post-processed
    G-code (re-parsed) without wrench feed-forward; 'ideal' = original path
    with dynamics' wrench-level feed-forward. Contour error is always
    measured against the ORIGINAL cutting path. The plant uses the
    post-processor's friction/cut-force unless plant_mu / plant_cut_force
    are given (model mismatch study)."""
    popt = post_options or PostOptions()
    bundle = resolve_machine(machine)
    m = bundle.machine
    frame = WorkFrame(work_origin_anchor_xy, popt.rotation_deg)
    prog = _as_program(source, popt.chord_tol, popt.rapid_feed)
    items = prog.items
    if line_range is not None:
        a, b = line_range
        items = [it for it in items if a <= it.line <= b]
    # truncate by time on the raw plan
    pk = dict(corner_model=popt.corner_model, square_corner_velocity=popt.square_corner_velocity)
    _, _, _, _, used = plan_program(items, frame, popt.surface_z, popt.accel, max_seconds, **pk)
    items = items[:used]
    sub = Program(items, [], [], [], prog.units, prog.work_offsets, prog.n_lines)
    moves = sub.moves
    cutm = [mv for mv in moves if not mv.rapid and mv.xy_length > 1e-9
            and min(mv.start[2], mv.end[2]) < popt.surface_z - 1e-9]
    if not cutm:
        raise ValueError("no cutting moves in the simulated part of the job "
                         "(check surface_z / line range)")
    RA = frame.to_anchor(np.array([mv.start[:2] for mv in cutm]))
    RB = frame.to_anchor(np.array([mv.end[:2] for mv in cutm]))
    mu = m.friction if popt.mu is None else popt.mu
    cfg_kw = dict(dt=sim_dt, mu=mu if plant_mu is None else plant_mu,
                  cut_force=popt.cut_force if plant_cut_force is None else plant_cut_force,
                  cut_angle_deg=cut_angle(popt), router_torque=popt.router_torque,
                  yaw_map=bundle.yaw_map, quantize=quantize)
    out = {}
    post_stats = None
    raw_plan = None
    for case in cases:
        if case in ("raw", "ideal"):
            if raw_plan is None:
                raw_plan = plan_program(items, frame, popt.surface_z, popt.accel, **pk)[:4]
            t, xy, v, c = raw_plan
            cfg = D.SimConfig(feedforward=(case == "ideal"), ff_mu=mu, ff_cut=popt.cut_force, **cfg_kw)
        elif case == "post":
            pr = post_process_ex(sub, bundle, frame.origin, popt)
            post_stats = pr.stats
            prog2 = parse(pr.text, ParseOptions(chord_tol=popt.chord_tol, rapid_feed=popt.rapid_feed))
            f2 = frame if popt.output_frame == "work" else WorkFrame((0.0, 0.0), 0.0)
            t, xy, v, c = plan_program(prog2.items, f2, popt.surface_z, popt.accel, **pk)[:4]
            cfg = D.SimConfig(feedforward=False, **cfg_kw)
        else:
            raise ValueError(f"unknown case {case!r}")
        res = D.simulate(m, t, xy, v, c, cfg)
        sel = res.cutting.astype(bool)
        e = contour_error_segments(RA, RB, res.actual[sel]) if sel.any() else np.zeros(0)
        out[case] = SimCase(case, res, e, _err_stats(e))
    return SimReport(out, (RA, RB), float(raw_plan[0][-1]) if raw_plan is not None else float("nan"),
                     used, post_stats)


def plot_simulation(rep: SimReport, path, magnify=100.0, title=""):
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    RA, RB = rep.reference
    fig, axs = plt.subplots(1, 2, figsize=(14, 6))
    ax = axs[0]
    for a, b in zip(RA, RB):
        ax.plot([a[0], b[0]], [a[1], b[1]], color="0.6", lw=0.8)
    colors = {"raw": "tab:red", "post": "tab:blue", "ideal": "tab:green"}
    for name, case in rep.cases.items():
        r = case.result
        sel = r.cutting.astype(bool)
        act = r.actual[sel]
        _, near = contour_error_segments(RA, RB, act, return_nearest=True)
        exag = near + (act - near) * magnify
        # break the line between separate cuts (rapids are not drawn)
        jump = np.r_[False, np.hypot(*np.diff(near, axis=0).T) > 3.0]
        exag = np.insert(exag, np.nonzero(jump)[0], np.nan, axis=0)
        ax.plot(exag[:, 0], exag[:, 1], lw=0.8, color=colors.get(name),
                label=f"{name} actual (error x{magnify:g})")
    ax.set_aspect("equal")
    ax.legend(fontsize=8)
    ax.set_title(title or "actual vs target (anchor frame)")
    ax = axs[1]
    for name, case in rep.cases.items():
        r = case.result
        sel = r.cutting.astype(bool)
        ax.plot(r.t[sel], case.err, ".", ms=1.5, color=colors.get(name),
                label=f"{name}: p95 {case.stats['p95']:.3f} mm, max {case.stats['max']:.3f}")
    ax.set_xlabel("t (s)")
    ax.set_ylabel("contour error (mm)")
    ax.legend(fontsize=8)
    ax.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(path, dpi=130)
    plt.close(fig)
