"""G-code post-processor: CAM output -> Klipper-ready G-code for OpenTether.

What it does (see docs/toolchain.md):

* parses the CAM program (opentether.gcode), converts to mm / absolute,
  linearises arcs, maps router commands to the OpenTether Klipper macros
  (M3 S.., M5, M6 T.., M8/M9, PAUSE) and drops what Klipper must not see
  (G54, G28, G20/G21, G17, ...);
* bakes the load feed-forward into the XY coordinates. The pod is held by
  elastic lines and slides on its feet, so under a planar load F (friction
  + cutting force + router torque) it settles at p_cmd + K^-1 F, with K the
  planar stiffness of the line set. Each output point is therefore shifted
  by delta = -K(x, y)^-1 F_expected(direction, speed, cutting), where

    - the direction is the path tangent blended over +-window mm of arc
      length (the chord of the path across the window), so the shifted path
      stays continuous through junctions that are taken at speed;
    - the load is scaled by tanh(v / v0) with v the planned speed at that
      point (same look-ahead trapezoid model as dynamics.plan), so the load
      part of the shift fades out where the machine stops (corners, plunges,
      actions); extra points are placed in those speed ramps;
    - the pod yaw (which couples into x/y through K) takes its settled
      value (yaw_model 'free', default since v0.2: with per-foot friction
      the yaw settles in milliseconds while the pod slides; 'lag' with
      tau and 'held' are kept for comparison);
    - the cutting force (and router torque) applies where z < surface_z,
      blended over the same window. Its direction depends on the spindle
      rotation: a clockwise router (Makita RT0701C, seen from above)
      slotting pushes the pod back and to the LEFT of the feed, about
      45 deg (opentether.cutting chip-load model). spindle_rotation 'cw'
      (default) gives cut_angle_deg = -45, 'ccw' +45; cut_angle_deg
      overrides it. The sign has not been measured yet: verify it on the
      machine (docs/simulation.md, "What the builder must measure");
    - |delta| is capped at max_deviation (warning if the cap is hit).

  K is precomputed on a coarse anchor-frame grid (default 100 mm, using
  the machine's yaw map when present) and interpolated bilinearly. Long
  segments are resampled (<= resample mm) so the shift can vary along them,
  then the extra points that are not needed are removed again
  (Douglas-Peucker with simplify_tol on the shifted path).
"""
from __future__ import annotations

import math
import time
from dataclasses import asdict, dataclass, field
from pathlib import Path

import numpy as np

from .config import Machine, load_machine
from .gcode import Move, ParseOptions, Program, parse
from .statics import commanded_unstretched, planar_stiffness_from_L0

VERSION = "0.2.0"

# Cutting-force direction for slotting, degrees from -feed (CCW positive):
# opentether.cutting.slot_load gives -44.6 deg at 17k rpm / 2000 mm/min and
# -48 deg at 10k rpm for a clockwise router; 45 deg is used as the default.
CUT_ANGLE_SLOT_DEG = 45.0


# ------------------------------------------------------------ machine input
@dataclass
class MachineBundle:
    machine: Machine
    offsets: np.ndarray | None = None
    scales: np.ndarray | None = None
    yaw_map: object = None
    source: str = ""


def resolve_machine(spec) -> MachineBundle:
    """Machine from a Machine object, a MachineBundle, 'pro' / 'lite', a
    TOML file or a machine JSON (*.json, incl. calibration and yaw map)."""
    if isinstance(spec, MachineBundle):
        return spec
    if isinstance(spec, Machine):
        return MachineBundle(spec, source=spec.source or spec.name)
    p = Path(str(spec))
    if p.suffix.lower() == ".json":
        import json

        from .export import load_machine_json

        m, off, sc, ym = load_machine_json(p)
        # export v1 does not store the foot type (machine_from_json assumes
        # skids): take pod.foot_type when present, else infer it from the
        # stored friction (ball transfer units ~0.03, skids ~0.18)
        try:
            pod = json.loads(p.read_text()).get("pod", {})
        except (OSError, ValueError):
            pod = {}
        ft = pod.get("foot_type")
        if ft not in ("ball", "skid"):
            ft = "ball" if m.friction <= 0.08 else "skid"
        m.foot_type = ft
        return MachineBundle(m, off, sc, ym, str(p))
    m = load_machine(spec)
    return MachineBundle(m, source=m.source)


class WorkFrame:
    """Work frame (G-code XY) -> anchor frame: a = R(rotation) w + origin."""

    def __init__(self, origin_xy, rotation_deg=0.0):
        self.origin = np.asarray(origin_xy, float).reshape(2)
        self.rotation_deg = float(rotation_deg)
        a = math.radians(rotation_deg)
        self.R = np.array([[math.cos(a), -math.sin(a)], [math.sin(a), math.cos(a)]])

    def to_anchor(self, xy):
        return np.asarray(xy, float) @ self.R.T + self.origin

    def to_work(self, axy):
        return (np.asarray(axy, float) - self.origin) @ self.R

    def vec_to_anchor(self, v):
        return np.asarray(v, float) @ self.R.T

    def vec_to_work(self, v):
        return np.asarray(v, float) @ self.R


# ------------------------------------------------------------ stiffness grid
class ComplianceGrid:
    """Planar stiffness K (3x3: x, y, yaw; N/mm, N*mm/rad) of the commanded
    pose on a regular anchor-frame grid (yaw from the yaw map, else 0),
    bilinear interpolation, clamped at the edges. Nodes where the lines do
    not hold the pod (k_min < 1 N/mm) take the nearest valid node.

    grid(axy) returns the free-yaw compliance rows (K^-1)[:2] (yaw condensed
    out, as workspace.evaluate_grid does); grid.K(axy) the stiffness."""

    def __init__(self, m: Machine, lo, hi, step=100.0, yaw_map=None):
        lo = np.asarray(lo, float) - step
        hi = np.asarray(hi, float) + step
        self.x0, self.y0, self.step = float(lo[0]), float(lo[1]), float(step)
        nx = max(int(math.ceil((hi[0] - lo[0]) / step)) + 1, 2)
        ny = max(int(math.ceil((hi[1] - lo[1]) / step)) + 1, 2)
        Kg = np.full((ny, nx, 3, 3), np.nan)
        for j in range(ny):
            for i in range(nx):
                Kg[j, i] = self._node(m, self.x0 + i * step, self.y0 + j * step, yaw_map)
        ok = np.all(np.isfinite(Kg), axis=(2, 3))
        if not ok.any():
            raise ValueError("stiffness undefined everywhere on the job area")
        if not ok.all():  # nearest valid node
            jj, ii = np.nonzero(ok)
            for j, i in zip(*np.nonzero(~ok)):
                k = np.argmin((jj - j) ** 2 + (ii - i) ** 2)
                Kg[j, i] = Kg[jj[k], ii[k]]
        self.Kg = Kg
        self.valid = ok

    @staticmethod
    def _node(m, x, y, yaw_map):
        psi = float(yaw_map(x, y)) if yaw_map is not None else 0.0
        pose = np.array([x, y, psi])
        try:
            L0, _ = commanded_unstretched(m, pose)
            K = planar_stiffness_from_L0(m, pose, L0)
            if not np.all(np.isfinite(K)) or K[2, 2] <= 0:
                return np.nan
            Kt = K[:2, :2] - np.outer(K[:2, 2], K[2, :2]) / K[2, 2]
            if np.linalg.eigvalsh(0.5 * (Kt + Kt.T))[0] < 1.0:   # < 1 N/mm: not held
                return np.nan
            return K
        except (np.linalg.LinAlgError, ValueError, ZeroDivisionError):
            return np.nan

    def K(self, axy):
        P = np.atleast_2d(np.asarray(axy, float))
        ny, nx = self.Kg.shape[:2]
        fx = np.clip((P[:, 0] - self.x0) / self.step, 0, nx - 1 - 1e-9)
        fy = np.clip((P[:, 1] - self.y0) / self.step, 0, ny - 1 - 1e-9)
        i, j = fx.astype(int), fy.astype(int)
        tx, ty = (fx - i)[:, None, None], (fy - j)[:, None, None]
        G = self.Kg
        return ((1 - ty) * ((1 - tx) * G[j, i] + tx * G[j, i + 1])
                + ty * ((1 - tx) * G[j + 1, i] + tx * G[j + 1, i + 1]))

    def __call__(self, axy):
        return np.linalg.inv(self.K(axy))[:, :2, :]


def yaw_shift(K, F, yaw_model="lag", dt=None, tau=1.5, dpsi0=0.0):
    """Command shift delta (n,2) that puts the pod on target under the
    external planar loads F (n,3: Fx, Fy, Mz on the pod) for stiffness K
    (n,3,3), plus the pod yaw deviation from the commanded yaw (n,).

    The line wrench is K [delta; -dpsi]. In x/y it must cancel F. In yaw
    the moment imbalance I = I0 - k_c dpsi (k_c = condensed yaw stiffness)
    is what turns the pod; the foot friction slows that down:
      'free'  dpsi = I0 / k_c, the settled yaw (same as the rows of K^-1,
              i.e. yaw condensed out as in workspace.evaluate_grid)
      'held'  dpsi = 0, the yaw never slips
      'lag'   dpsi follows the settled value with a first-order lag of time
              constant tau (s) along the path; dt (n,) = planned time from the
              previous point. tau -> 0 is 'free', tau -> inf is 'held'.
    """
    Kxx = K[:, :2, :2]
    kxp = K[:, :2, 2]
    kpx = K[:, 2, :2]
    kpp = K[:, 2, 2]
    Ainv = np.linalg.inv(Kxx)
    a = np.einsum("nij,nj->ni", Ainv, kxp)            # Kxx^-1 Kx_psi
    b = np.einsum("nij,nj->ni", Ainv, F[:, :2])       # Kxx^-1 F_xy
    kc = kpp - np.einsum("ni,ni->n", kpx, a)
    I0 = F[:, 2] - np.einsum("ni,ni->n", kpx, b)
    if yaw_model == "free":
        dpsi = I0 / kc
    elif yaw_model == "held":
        dpsi = np.zeros(len(F))
    elif yaw_model == "lag":
        target = (I0 / kc).tolist()
        dpsi = np.empty(len(F))
        d = float(dpsi0)
        al = np.exp(-np.asarray(dt, float) / max(tau, 1e-9)).tolist() if tau > 0 else [0.0] * len(F)
        for n in range(len(F)):
            d = target[n] + (d - target[n]) * al[n]
            dpsi[n] = d
    else:
        raise ValueError(f"unknown yaw_model {yaw_model!r}")
    delta = a * dpsi[:, None] - b
    return delta, dpsi


# ----------------------------------------------------------- speed planning
def junction_speeds(seg_dirs, seg_len, seg_vmax, accel, junction_angle_deg=8.0,
                    stop=None, corner_model="plan", square_corner_velocity=5.0):
    """Vertex speeds of a look-ahead trapezoidal planner (M segments, M+1
    vertices). corner_model 'plan' = dynamics.plan (full speed through
    junctions <= junction_angle_deg, stop otherwise); 'klipper' = Klipper's
    junction deviation from square_corner_velocity. stop[k] forces v=0 at
    vertex k. Zero-length segments force a stop on both ends."""
    D = np.asarray(seg_dirs, float)
    L = np.asarray(seg_len, float)
    vm = np.asarray(seg_vmax, float)
    M = len(L)
    vj = np.zeros(M + 1)
    if M == 0:
        return vj
    good = L > 1e-9
    if M > 1:
        cosang = np.clip(np.sum(D[:-1] * D[1:], axis=1), -1, 1)
        both = good[:-1] & good[1:]
        vlim = np.minimum(vm[:-1], vm[1:])
        if corner_model == "klipper":
            jd = square_corner_velocity ** 2 * (math.sqrt(2) - 1) / accel
            sin_d2 = np.sqrt(np.clip(0.5 * (1 + cosang), 0, 1))   # theta = pi - turn angle
            with np.errstate(divide="ignore"):
                r = np.where(sin_d2 < 0.999999, sin_d2 / (1 - sin_d2), np.inf)
            vc = np.sqrt(np.minimum(r * jd * accel, 1e30))
            inner = np.minimum(vc, vlim)
        else:
            ok = np.degrees(np.arccos(cosang)) <= junction_angle_deg
            inner = np.where(ok, vlim, 0.0)
        vj[1:M] = np.where(both, inner, 0.0)
    if stop is not None:
        vj[np.asarray(stop, bool)] = 0.0
    vj[0] = vj[M] = 0.0
    two_a_L = (2 * accel * L).tolist()
    v = vj.tolist()
    for k in range(M):
        lim = math.sqrt(v[k] * v[k] + two_a_L[k])
        if v[k + 1] > lim:
            v[k + 1] = lim
    for k in range(M - 1, -1, -1):
        lim = math.sqrt(v[k + 1] * v[k + 1] + two_a_L[k])
        if v[k] > lim:
            v[k] = lim
    return np.array(v)


def trapezoid_times(seg_len, v0, v1, vmax, accel):
    """Duration of each segment for the trapezoid used by dynamics.plan."""
    L = np.asarray(seg_len, float)
    v0, v1, vm = np.asarray(v0, float), np.asarray(v1, float), np.asarray(vmax, float)
    vp = np.minimum(vm, np.sqrt(np.maximum((2 * accel * L + v0 ** 2 + v1 ** 2) / 2, 0)))
    da = (vp ** 2 - v0 ** 2) / (2 * accel)
    dd = (vp ** 2 - v1 ** 2) / (2 * accel)
    dc = np.maximum(L - da - dd, 0.0)
    with np.errstate(divide="ignore", invalid="ignore"):
        tc = np.where(vp > 0, dc / np.where(vp > 0, vp, 1), 0.0)
    return np.where(L > 1e-9, (vp - v0) / accel + tc + (vp - v1) / accel, 0.0)


# ------------------------------------------------------------------ options
@dataclass
class PostOptions:
    feedforward: bool = True
    mu: float | None = None            # None -> machine friction (skid/ball)
    cut_force: float = 8.0             # N while the bit is below surface_z
    cut_angle_deg: float | None = None  # rotation of the cutting force from -feed (CCW +);
                                        # None -> from spindle_rotation
    spindle_rotation: str = "cw"       # 'cw' (Makita RT0701C, seen from above): force left of
                                       # the feed (-45 deg); 'ccw': +45 deg. VERIFY ON HARDWARE.
    router_torque: float = 60.0        # N*mm reaction torque while cutting
    surface_z: float = 0.0             # work z of the stock top
    window: float = 1.5                # mm, half-width of the direction blend
    v0: float = 3.0                    # mm/s, speed ramp tanh(v / v0)
    resample: float = 1.0              # mm, max segment length while shifting (<= 2)
    ramp_points: int = 8               # extra points next to each stop (speed ramp)
    simplify_tol: float = 0.002        # mm, drop resampling points within this
    min_segment: float = 0.005         # mm, skip output points closer than this
    max_deviation: float = 2.0         # mm, cap of |shift|
    accel: float = 100.0               # mm/s^2, planner model = Klipper max_accel (v0.2 cfg)
    junction_angle_deg: float = 8.0
    corner_model: str = "klipper"      # 'klipper' (junction deviation) or 'plan' (dynamics.plan)
    square_corner_velocity: float = 0.5   # Klipper square_corner_velocity (v0.2 cfg)
    rapid_feed: float = 50.0           # mm/s for G0 (Klipper G0 uses F; max_velocity 50)
    rotation_deg: float = 0.0          # work frame rotation in the anchor frame
    output_frame: str = "work"         # 'work' or 'anchor'
    grid_step: float = 100.0           # mm, compliance grid
    yaw_model: str = "free"            # 'free' (yaw condensed out) | 'lag' | 'held'
    yaw_tau: float = 1.5               # s, yaw settling time constant of the 'lag' model
    chord_tol: float = 0.01            # mm, arc linearisation
    spinup_dwell: float = 2.0          # s, G4 after the spindle turns on (0 = off)
    pause_macro: str = "PAUSE"
    decimals: int = 3
    header: bool = True
    dwell_units: str = "s"


def cut_angle(opt) -> float:
    """Cutting-force rotation from -feed (deg, CCW positive) for these
    options: cut_angle_deg if set, else from the spindle rotation (a
    clockwise spindle pushes the pod to the left of the feed)."""
    if opt.cut_angle_deg is not None:
        return float(opt.cut_angle_deg)
    rot = opt.spindle_rotation.lower()
    if rot not in ("cw", "ccw"):
        raise ValueError(f"spindle_rotation must be 'cw' or 'ccw', not {opt.spindle_rotation!r}")
    return -CUT_ANGLE_SLOT_DEG if rot == "cw" else CUT_ANGLE_SLOT_DEG


@dataclass
class PostResult:
    text: str
    stats: dict
    warnings: list
    program: Program
    vertices: np.ndarray = field(repr=False, default=None)   # (V,3) original, work
    shift: np.ndarray = field(repr=False, default=None)      # (V,2) work-frame shift
    speed: np.ndarray = field(repr=False, default=None)      # (V,) planned speed


def _fmt(v, d):
    s = f"{v:.{d}f}"
    if "." in s:
        s = s.rstrip("0").rstrip(".")
    return "0" if s in ("-0", "") else s


def _dp_keep(P, tol):
    """Douglas-Peucker on polyline P (n,2): boolean keep mask."""
    n = len(P)
    keep = np.zeros(n, bool)
    keep[0] = keep[-1] = True
    stack = [(0, n - 1)]
    while stack:
        a, b = stack.pop()
        if b - a < 2:
            continue
        A, B = P[a], P[b]
        AB = B - A
        L2 = float(AB @ AB)
        Q = P[a + 1:b] - A
        if L2 < 1e-18:
            d = np.hypot(Q[:, 0], Q[:, 1])
        else:
            d = np.abs(Q[:, 0] * AB[1] - Q[:, 1] * AB[0]) / math.sqrt(L2)
        k = int(np.argmax(d))
        if d[k] > tol:
            m = a + 1 + k
            keep[m] = True
            stack.append((a, m))
            stack.append((m, b))
    return keep


# --------------------------------------------------------------- geometry
@dataclass
class _Path:
    V: np.ndarray          # (n+1, 3) vertices (work)
    seg_move: np.ndarray   # (n,) index into moves
    orig_end: np.ndarray   # (n,) True if the segment ends on an original vertex
    move_last_seg: np.ndarray  # (len(moves),) index of the last segment of each move
    stop: np.ndarray       # (n+1,) forced stop at vertex


def _build_path(items, moves, opt: PostOptions):
    """Vertices of the program path. Segments longer than opt.resample are
    split; next to every stop (zero planned speed: actions, Z-only moves,
    sharp junctions) extra points are placed where the speed ramp
    tanh(v / v0) changes (distances d_r (k/n)^2, d_r = (3 v0)^2 / 2a)."""
    nm = len(moves)
    if nm == 0:
        return None
    S = np.array([mv.start for mv in moves])
    E = np.array([mv.end for mv in moves])
    d = E - S
    lxy = np.hypot(d[:, 0], d[:, 1])
    l3 = np.linalg.norm(d, axis=1)
    idx = {id(mv): k for k, mv in enumerate(moves)}
    # original vertices: 0 = start of move 0, k+1 = end of move k
    vstop = np.zeros(nm + 1, bool)
    mi = -1
    for it in items:
        if isinstance(it, Move):
            mi = idx[id(it)]
        else:
            vstop[mi + 1] = True
    # moves that start from the assumed (unprogrammed) position: no resampling,
    # no feed-forward, the machine is at rest at both ends
    unk = np.array([not mv.start_known for mv in moves])
    vstop[np.nonzero(unk)[0]] = True
    vstop[np.nonzero(unk)[0] + 1] = True
    resample = opt.resample
    nsub = np.where((lxy > resample) & ~unk, np.ceil(lxy / resample - 1e-9), 1).astype(int)
    fr_list = None
    if opt.feedforward and opt.ramp_points > 0:
        with np.errstate(invalid="ignore", divide="ignore"):
            dirs = np.where(lxy[:, None] > 1e-9, d[:, :2] / lxy[:, None], 0.0)
            vmax = np.array([mv.feed for mv in moves]) * np.where(l3 > 1e-12, lxy / np.where(l3 > 1e-12, l3, 1), 0)
        v = junction_speeds(dirs, lxy, vmax, opt.accel, opt.junction_angle_deg, vstop,
                            opt.corner_model, opt.square_corner_velocity)
        zero = v <= 1e-12
        d_r = (3 * opt.v0) ** 2 / (2 * opt.accel)
        n = opt.ramp_points
        dk = d_r * (np.arange(1, n + 1) / n) ** 2
        need = (lxy > 1e-9) & (zero[:-1] | zero[1:]) & (lxy > dk[0]) & ~unk
        if need.any():
            fr_list = {}
            for k in np.nonzero(need)[0]:
                L = lxy[k]
                parts = [np.arange(1, nsub[k] + 1) / nsub[k]]
                if zero[k]:
                    parts.append(dk[dk < L] / L)
                if zero[k + 1]:
                    parts.append(1 - dk[dk < L] / L)
                f = np.unique(np.concatenate(parts))
                f = f[(f > 1e-9)]
                # merge points closer than 1 um
                keep = np.r_[np.diff(f) * L > 1e-3, True]
                f = f[keep]
                f[-1] = 1.0
                fr_list[k] = f
                nsub[k] = len(f)
    total = int(nsub.sum())
    seg_move = np.repeat(np.arange(nm), nsub)
    first = np.concatenate([[0], np.cumsum(nsub)[:-1]])
    j = np.arange(total) - np.repeat(first, nsub) + 1
    f = j / np.repeat(nsub, nsub)
    if fr_list:
        for k, fk in fr_list.items():
            f[first[k]:first[k] + nsub[k]] = fk
    ends = S[seg_move] + (E[seg_move] - S[seg_move]) * f[:, None]
    last = np.cumsum(nsub) - 1
    ends[last] = E
    V = np.vstack([S[:1], ends])
    orig_end = np.zeros(total, bool)
    orig_end[last] = True
    stop = np.zeros(total + 1, bool)
    stop[0] = vstop[0]
    stop[last + 1] = vstop[1:]
    return _Path(V, seg_move, orig_end, last, stop)


def compute_shift(path: _Path, moves, frame: WorkFrame, bundle: MachineBundle,
                  opt: PostOptions, grid: ComplianceGrid | None = None):
    """Per-vertex work-frame shift (V,2), planned speed (V,), n capped."""
    m = bundle.machine
    V = path.V
    d = np.diff(V, axis=0)
    lxy = np.hypot(d[:, 0], d[:, 1])
    l3 = np.linalg.norm(d, axis=1)
    with np.errstate(invalid="ignore", divide="ignore"):
        dirs = np.where(lxy[:, None] > 1e-9, d[:, :2] / lxy[:, None], 0.0)
        xyfrac = np.where(l3 > 1e-12, lxy / np.where(l3 > 1e-12, l3, 1), 0.0)
    feed = np.array([mv.feed for mv in moves])[path.seg_move]
    vmax = feed * xyfrac
    v = junction_speeds(dirs, lxy, vmax, opt.accel, opt.junction_angle_deg, path.stop,
                        opt.corner_model, opt.square_corner_velocity)
    nV = len(V)
    shift = np.zeros((nV, 2))
    if not opt.feedforward:
        return shift, v, 0, grid
    nV = len(V)
    zmin = np.minimum(V[:-1, 2], V[1:, 2])
    cutting = (zmin < opt.surface_z - 1e-9).astype(float)
    # chains: maximal runs of XY-moving segments between zero-speed vertices
    brk = (v <= 1e-12)
    brk[0] = brk[-1] = True
    w = opt.window
    D = np.zeros((nV, 2))
    cf = np.zeros(nV)
    seg_good = lxy > 1e-9
    k = 0
    M = len(lxy)
    while k < M:
        if not seg_good[k]:
            k += 1
            continue
        e = k
        while e + 1 < M and seg_good[e + 1] and not brk[e + 1]:
            e += 1
        # segments k..e, vertices k..e+1
        L = lxy[k:e + 1]
        s = np.concatenate([[0.0], np.cumsum(L)])
        Cd = np.vstack([np.zeros(2), np.cumsum(dirs[k:e + 1] * L[:, None], axis=0)])
        Cc = np.concatenate([[0.0], np.cumsum(cutting[k:e + 1] * L)])
        lo = np.maximum(s - w, 0.0)
        hi = np.minimum(s + w, s[-1])
        span = np.maximum(hi - lo, 1e-12)
        dx = (np.interp(hi, s, Cd[:, 0]) - np.interp(lo, s, Cd[:, 0])) / span
        dy = (np.interp(hi, s, Cd[:, 1]) - np.interp(lo, s, Cd[:, 1])) / span
        cc = (np.interp(hi, s, Cc) - np.interp(lo, s, Cc)) / span
        D[k:e + 2] = np.column_stack([dx, dy])
        cf[k:e + 2] = cc
        k = e + 1
    fac = np.tanh(v / opt.v0)
    A = frame.to_anchor(V[:, :2])
    if grid is None:
        grid = ComplianceGrid(m, A.min(0), A.max(0), opt.grid_step, bundle.yaw_map)
    mu = m.friction if opt.mu is None else opt.mu
    N = m.weight
    Da = frame.vec_to_anchor(D)
    ca = cf * fac
    a = math.radians(cut_angle(opt))
    c, s_ = math.cos(a), math.sin(a)
    rot_d = np.column_stack([c * Da[:, 0] - s_ * Da[:, 1], s_ * Da[:, 0] + c * Da[:, 1]])
    F = np.zeros((nV, 3))
    F[:, :2] = -mu * N * Da * fac[:, None] - opt.cut_force * rot_d * ca[:, None]
    F[:, 2] = opt.router_torque * ca
    dt = None
    if opt.yaw_model == "lag":
        # the yaw only settles while the pod slides (XY motion); Z-only moves and
        # stops keep it, so plunges stay vertical
        dt = np.r_[0.0, trapezoid_times(lxy, v[:-1], v[1:], vmax, opt.accel)]
    delta_a, _ = yaw_shift(grid.K(A), F, opt.yaw_model, dt=dt, tau=opt.yaw_tau)
    shift = frame.vec_to_work(delta_a)
    mag = np.hypot(shift[:, 0], shift[:, 1])
    over = mag > opt.max_deviation
    if over.any():
        shift[over] *= (opt.max_deviation / mag[over])[:, None]
    return shift, v, int(over.sum()), grid


# ------------------------------------------------------------------ main API
def post_process(lines, machine, work_origin_anchor_xy, options: PostOptions | None = None,
                 source_name="") -> str:
    """CAM G-code (text, list of lines or a parsed Program) -> Klipper G-code
    text. machine: Machine, MachineBundle, 'pro'/'lite', TOML or machine
    JSON path. work_origin_anchor_xy: anchor-frame position of work X0 Y0."""
    return post_process_ex(lines, machine, work_origin_anchor_xy, options, source_name).text


def post_process_ex(lines, machine, work_origin_anchor_xy, options: PostOptions | None = None,
                    source_name="", grid: ComplianceGrid | None = None) -> PostResult:
    t_start = time.perf_counter()
    opt = options or PostOptions()
    if opt.resample > 2.0 or opt.resample <= 0:
        raise ValueError("resample must be in (0, 2] mm")
    bundle = resolve_machine(machine)
    m = bundle.machine
    frame = WorkFrame(work_origin_anchor_xy, opt.rotation_deg)
    if isinstance(lines, Program):
        prog = lines
    else:
        prog = parse(lines, ParseOptions(chord_tol=opt.chord_tol, rapid_feed=opt.rapid_feed,
                                         dwell_units=opt.dwell_units))
    items = prog.items
    moves = [it for it in items if isinstance(it, Move)]
    warnings = list(prog.warning_summary())
    path = _build_path(items, moves, opt)
    d = opt.decimals
    stats = {"input_lines": prog.n_lines, "moves": len(moves)}
    body = []
    if path is not None:
        shift, v, n_cap, grid = compute_shift(path, moves, frame, bundle, opt, grid)
        if n_cap:
            warnings.append(f"shift capped at {opt.max_deviation:g} mm on {n_cap} points "
                            f"(check friction/cut-force settings and stiffness there)")
        # drop resampling points the shifted path does not need
        nseg = len(path.seg_move)
        keep_v = np.ones(nseg + 1, bool)
        inserted = ~path.orig_end
        if inserted.any():
            Pw = path.V[:, :2] + shift
            k = 0
            while k < nseg:
                if not inserted[k]:
                    k += 1
                    continue
                e = k
                while e + 1 < nseg and inserted[e + 1]:
                    e += 1
                # inserted vertices are k+1 .. e+1, bounded by vertices k and e+2
                a, b = k, e + 2
                keep_v[a:b + 1] = _dp_keep(Pw[a:b + 1], opt.simplify_tol)
                k = e + 1
        out_xy = path.V[:, :2] + shift
        if opt.output_frame == "anchor":
            out_xy = frame.to_anchor(out_xy)
        out_z = path.V[:, 2]
        pinned = path.stop.copy()
        pinned[v <= 1e-12] = True
    else:
        shift = np.zeros((0, 2))
        v = np.zeros(0)

    # ------------------------------------------------------------- emit body
    mi = -1
    idx = {id(mv): k for k, mv in enumerate(moves)}
    last = [None, None, None]
    last_f = None
    last_g = None
    spindle_on = False
    rpm = 0.0
    n_skipped = 0
    for it in items:
        if isinstance(it, Move):
            mi = idx[id(it)]
            s0 = 0 if mi == 0 else path.move_last_seg[mi - 1] + 1
            s1 = path.move_last_seg[mi]
            g = "G0" if it.rapid else "G1"
            fval = it.feed * 60.0
            kn = it.known
            for sk in range(s0, s1 + 1):
                vi = sk + 1
                if not keep_v[vi]:
                    continue
                x, y, z = out_xy[vi, 0], out_xy[vi, 1], out_z[vi]
                if None not in last and not pinned[vi]:
                    if math.sqrt((x - last[0]) ** 2 + (y - last[1]) ** 2 + (z - last[2]) ** 2) < opt.min_segment:
                        n_skipped += 1
                        continue
                parts = [g]
                for bit, name, val, lv in ((1, "X", x, last[0]), (2, "Y", y, last[1]), (4, "Z", z, last[2])):
                    if not kn & bit:
                        continue
                    sv = _fmt(val, d)
                    if lv is None or sv != _fmt(lv, d):
                        parts.append(name + sv)
                if len(parts) == 1:
                    continue
                if fval != last_f or g != last_g:
                    parts.append("F" + _fmt(fval, 1))
                    last_f, last_g = fval, g
                body.append(" ".join(parts))
                last = [x if kn & 1 else None, y if kn & 2 else None, z if kn & 4 else None]
            continue
        a = it
        if a.kind == "spindle":
            if a.params["on"]:
                r = a.params.get("rpm", 0.0)
                body.append(f"M3 S{_fmt(r, 0)}" if r else "M3")
                if not spindle_on and opt.spinup_dwell > 0:
                    body.append(f"G4 P{int(round(opt.spinup_dwell * 1000))}")
                spindle_on, rpm = True, r
            else:
                body.append("M5")
                spindle_on = False
        elif a.kind == "tool":
            body.append(f"M6 T{a.params['tool']}")
        elif a.kind == "coolant":
            mode = a.params["mode"]
            body.append("M9" if mode == "off" else "M8")
        elif a.kind == "dwell":
            body.append(f"G4 P{int(round(a.params['seconds'] * 1000))}")
        elif a.kind == "pause":
            body.append(f"{opt.pause_macro} ; M{'1' if a.params.get('optional') else '0'} from line {a.line}")
        elif a.kind == "end":
            if spindle_on:
                body.append("M5")
                spindle_on = False
            body.append(f"; end of program ({a.params['code']}, line {a.line})")
    if spindle_on:
        body.append("M5")
        warnings.append("program ends with the spindle on; M5 appended")

    # ------------------------------------------------------------- stats
    mags = np.hypot(shift[:, 0], shift[:, 1]) if len(shift) else np.zeros(1)
    dt = time.perf_counter() - t_start
    stats.update({
        "output_lines": len(body),
        "vertices": int(len(v)),
        "points_skipped": n_skipped,
        "shift_max_mm": float(mags.max()) if len(mags) else 0.0,
        "shift_mean_mm": float(mags[mags > 0].mean()) if np.any(mags > 0) else 0.0,
        "shift_capped": int(np.sum(mags >= opt.max_deviation - 1e-12)) if opt.feedforward else 0,
        "seconds": dt,
        "lines_per_s": prog.n_lines / dt if dt > 0 else float("inf"),
    })
    if prog.units == {"inch"} or "inch" in prog.units:
        stats["source_units"] = "inch" if "mm" not in prog.units else "mixed"
    else:
        stats["source_units"] = "mm"
    header = []
    if opt.header:
        mu = m.friction if opt.mu is None else opt.mu
        bb = prog.bounds()
        header += [
            f"; OpenTether post-processor {VERSION}",
            f"; source: {source_name or '-'} ({prog.n_lines} lines, units {stats['source_units']})",
            f"; generated: {time.strftime('%Y-%m-%d %H:%M:%S')}",
            f"; machine: {m.name} ({m.variant}, {len(m.tethers)} lines), {bundle.source}",
            f"; work origin in anchor frame: X{_fmt(frame.origin[0], 3)} Y{_fmt(frame.origin[1], 3)}"
            f" rotation {frame.rotation_deg:g} deg; output frame: {opt.output_frame}",
            "; -> jog the bit to the work origin and G92 X0 Y0 Z0 on the stock top"
            if opt.output_frame == "work" else "; -> coordinates are anchor frame (no G92 offset)",
        ]
        if opt.feedforward:
            header += [
                f"; feed-forward: on, mu={mu:g}, cut {opt.cut_force:g} N @ {cut_angle(opt):g} deg"
                f" ({'spindle ' + opt.spindle_rotation if opt.cut_angle_deg is None else 'set'}),"
                f" torque {opt.router_torque:g} N*mm, surface z={opt.surface_z:g}, window +-{opt.window:g} mm,"
                f" v0 {opt.v0:g} mm/s, yaw {opt.yaw_model}, planner accel {opt.accel:g} mm/s^2"
                f" corner model {opt.corner_model}"
                + (f" scv {opt.square_corner_velocity:g} mm/s" if opt.corner_model == "klipper" else ""),
                "; cutting-force direction assumes the spindle rotation above (not yet measured on"
                " hardware; see docs/toolchain.md)",
                f"; shift: max {stats['shift_max_mm']:.3f} mm, mean {stats['shift_mean_mm']:.3f} mm,"
                f" capped {stats['shift_capped']} points (cap {opt.max_deviation:g} mm)",
            ]
        else:
            header.append("; feed-forward: off")
        if bb is not None:
            lo, hi = bb
            header.append(f"; bounds (work, mm): X {lo[0]:.2f}..{hi[0]:.2f} Y {lo[1]:.2f}..{hi[1]:.2f}"
                          f" Z {lo[2]:.2f}..{hi[2]:.2f}")
        tools = sorted({a.params["tool"] for a in prog.actions if a.kind == "tool"})
        if tools:
            header.append("; tools: " + ", ".join(f"T{t}" for t in tools))
        for wmsg in warnings:
            header.append("; warning: " + wmsg)
        header.append("G90")
    text = "\n".join(header + body) + "\n"
    stats["seconds"] = time.perf_counter() - t_start
    stats["lines_per_s"] = prog.n_lines / stats["seconds"]
    return PostResult(text, stats, warnings, prog,
                      None if path is None else path.V, shift, v)


def options_dict(opt: PostOptions) -> dict:
    return asdict(opt)
