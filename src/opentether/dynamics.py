"""Time-domain simulation of the pod: planar rigid body (x, y, psi) on the
stock, elastic lines driven by position-controlled winches, friction at the
four feet, cutting force at the bit and router reaction torque.

Plant model (docs/simulation.md has the derivation and the assumptions):

* **Lines**: elastic, T = EA * (stretched - unstretched) / unstretched, plus
  a small viscous term, never compressive. Geometry is the exact pulley
  model of docs/kinematics.md (vectorised).
* **Winch compliance** (optional, on by default): each line is in series
  with the stepper's torque-angle spring, T = F_s sin(delta / d0) with
  F_s = T_hold * gear / r_drum (line force at which the motor slips) and
  slope k_s = F_s / d0 = T_hold * (pi/2) / step_angle reflected through the
  gear and drum. The rotor is massless (its reflected mass, ~0.5 kg per
  line, puts the rotor mode near 300 Hz, far above the pod modes). If a
  line asks for more than F_s the motor slips: the tension is capped at F_s
  and the event is counted.
* **Post compliance** (v0.2): every post moves in xy by (sum of the pulls
  of its lines) / Machine.anchor_stiffness, the same model as
  statics.deflected_anchors. Posts are massless; the deflection is a state
  that is updated by a few fixed-point passes per time step (warm start,
  linearised path-length change u . d_delta), so the plant and the
  controller (command_lengths) agree exactly at rest.
* **Microstep quantisation**: commanded unstretched lengths are rounded to
  one microstep of payout; optional periodic microstep position error.
* **Feet**: the table reaction (total normal force and centre of pressure,
  same statics as statics.support_reaction incl. line z forces and moments)
  is split over the feet with the least-norm solution of the rigid-plate
  problem (= four equal vertical springs). Each foot carries an
  elasto-plastic bristle (2D, world frame): stiffness sigma0 = mu_s N_i /
  z_break, return-mapping update (implicit, unconditionally stable for the
  friction part). Sticking feet hold up to mu_s N_i; sliding feet carry
  N_i (mu_k + (mu_s - mu_k) exp(-(v_i / v_s)^2)) opposite their own sliding
  velocity v + omega x r_i. Stuck bristles get a damper (implicit).
  Constant loads below breakaway therefore give zero creep.
* **Cutting**: force of magnitude cut_force at the bit, rotated by
  cut_angle from the direction opposite to the bit's velocity, faded in
  with |v| / sqrt(|v|^2 + v_c^2); router reaction torque while cutting.

The controller side mirrors the firmware: for each planner sample it computes
flex-compensated unstretched lengths (optionally with a friction/cutting
feed-forward wrench) and quantises them to winch microsteps.

The integrator is batched: simulate_batch() runs many plants in lock-step
(numpy over runs and lines), simulate() is the single-run front end.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np

from .config import Machine
from .statics import commanded_unstretched, default_rows

G = 9.81
STEPPER_RATED_NM = 0.59         # NEMA17 17HS19-2004S1 class, holding torque at 2.0 A
STEPPER_RATED_A = 2.0
STEPPER_RUN_A = 1.5             # v0.2 run current (config/machines/*.toml t_max note)
GEAR_EFFICIENCY = 0.9           # GT2 belt stage (conservative), applied to the holding torque
# Effective holding torque seen through the gear: 0.59 * 1.5 / 2.0 * 0.9 = 0.398 N*m;
# at 6:1 and r = 20.75 mm that is F_s = 115 N of line force (pro.toml t_max note).
STEPPER_HOLD_NM = STEPPER_RATED_NM * STEPPER_RUN_A / STEPPER_RATED_A * GEAR_EFFICIENCY


# ----------------------------------------------------------- vectorised lines
class LineModel:
    """Line geometry for one machine (kept for backwards compatibility; the
    integrator uses the batched _geom below)."""

    def __init__(self, m: Machine, anchors=None):
        self.m = m
        self.E = np.array([t.exit_xy for t in m.tethers])
        self.ez = np.array([t.exit_z for t in m.tethers]) + m.stock_thickness
        self.s = np.array([t.wrap for t in m.tethers], float)
        self.arr = np.array([t.arrival for t in m.tethers])
        self.A = m.anchor_array() if anchors is None else np.asarray(anchors, float)
        self.r = m.exit_radius

    def geometry(self, pose):
        L, ux, uy, uz, lx, ly, lz = _geom_arrays(
            self.E[None], self.ez[None], self.s[None], self.arr[None], self.A[None], self.r,
            self.m.stock_thickness, np.asarray(pose, float)[None])
        u = np.stack([ux[0], uy[0], uz[0]], 1)
        mz = lx[0] * uy[0] - ly[0] * ux[0]
        return L[0], u, mz

    def planar_wrench(self, pose, vel, L0, damping):
        L, u, mz = self.geometry(pose)
        Ltot = self.m.internal_length + L
        stretch = Ltot - L0
        Ldot = -(u[:, 0] * vel[0] + u[:, 1] * vel[1] + mz * vel[2])
        T = self.m.EA * stretch / L0 + damping * Ldot
        T = np.maximum(T, 0.0)
        F = np.array([np.dot(T, u[:, 0]), np.dot(T, u[:, 1]), np.dot(T, mz)])
        return F, T


def _geom_arrays(E, ez, sg, arr, A, r, stock, pose):
    """Batched line geometry. E (B,n,2), ez/sg/arr (B,n), A (B,n,3), r and
    stock scalars or (B,1), pose (B,3). Returns path length L and the unit
    force direction u and lever (departure point - pod origin), (B,n) each."""
    x = pose[:, 0:1]
    y = pose[:, 1:2]
    psi = pose[:, 2:3]
    c, s = np.cos(psi), np.sin(psi)
    Ex, Ey = E[..., 0], E[..., 1]
    Cx = x + c * Ex - s * Ey
    Cy = y + s * Ex + c * Ey
    vx = A[..., 0] - Cx
    vy = A[..., 1] - Cy
    txy = np.sqrt(np.maximum(vx * vx + vy * vy - r * r, 1e-9))
    at = np.arctan2(vy, vx) - sg * np.arctan2(txy, r)
    phi = np.mod(sg * (at - (arr + psi)) + math.pi, 2 * math.pi) - math.pi
    Px = Cx + r * np.cos(at)
    Py = Cy + r * np.sin(at)
    Dx = A[..., 0] - Px
    Dy = A[..., 1] - Py
    Dz = A[..., 2] - ez
    free = np.sqrt(Dx * Dx + Dy * Dy + Dz * Dz)
    inv = 1.0 / free
    return (r * phi + free, Dx * inv, Dy * inv, Dz * inv, Px - x, Py - y, ez - stock)


# ----------------------------------------------------------------- planner
@dataclass
class Segment:
    p0: np.ndarray
    p1: np.ndarray
    feed: float          # mm/s
    cutting: bool


def plan(segments, accel=300.0, junction_angle_deg=8.0, dt=0.002, corner_model="plan",
         square_corner_velocity=5.0):
    """Simple look-ahead trapezoidal planner. Returns t, xy, v_xy, cutting.

    corner_model 'plan': full speed through junctions <= junction_angle_deg,
    stop at sharper ones; 'klipper': Klipper's junction deviation from
    square_corner_velocity (same formula as post.junction_speeds)."""
    segs = [s for s in segments if np.linalg.norm(s.p1 - s.p0) > 1e-9]
    n = len(segs)
    if n == 0:
        return np.zeros(1), np.zeros((1, 2)), np.zeros((1, 2)), np.zeros(1, bool)
    L = np.array([np.linalg.norm(s.p1 - s.p0) for s in segs])
    dirs = [(s.p1 - s.p0) / l for s, l in zip(segs, L)]
    vmax = np.array([s.feed for s in segs])
    vj = np.zeros(n + 1)
    jd = square_corner_velocity ** 2 * (math.sqrt(2) - 1) / accel
    for k in range(1, n):
        cosang = float(np.clip(np.dot(dirs[k - 1], dirs[k]), -1, 1))
        if corner_model == "klipper":
            sin_d2 = math.sqrt(max(0.5 * (1 + cosang), 0.0))
            vc = math.sqrt(sin_d2 / (1 - sin_d2) * jd * accel) if sin_d2 < 0.999999 else math.inf
            vj[k] = min(vmax[k - 1], vmax[k], vc)
        elif math.degrees(math.acos(cosang)) <= junction_angle_deg:
            vj[k] = min(vmax[k - 1], vmax[k])
    for k in range(n):  # forward
        vj[k + 1] = min(vj[k + 1], math.sqrt(vj[k] ** 2 + 2 * accel * L[k]))
    for k in range(n - 1, -1, -1):  # backward
        vj[k] = min(vj[k], math.sqrt(vj[k + 1] ** 2 + 2 * accel * L[k]))
    ts, ps, vs, cs = [], [], [], []
    t0 = 0.0
    for k, s in enumerate(segs):
        v0, v1, vm, l = vj[k], vj[k + 1], vmax[k], L[k]
        vp = min(vm, math.sqrt((2 * accel * l + v0 ** 2 + v1 ** 2) / 2))
        da = (vp ** 2 - v0 ** 2) / (2 * accel)
        dd = (vp ** 2 - v1 ** 2) / (2 * accel)
        dc = max(l - da - dd, 0.0)
        ta, tc, td = (vp - v0) / accel, dc / vp if vp > 0 else 0.0, (vp - v1) / accel
        T = ta + tc + td
        nsteps = max(int(math.ceil(T / dt)), 1)
        for i in range(nsteps):
            t = i * T / nsteps
            if t < ta:
                d, v = v0 * t + 0.5 * accel * t * t, v0 + accel * t
            elif t < ta + tc:
                d, v = da + vp * (t - ta), vp
            else:
                tt = t - ta - tc
                d, v = da + dc + vp * tt - 0.5 * accel * tt * tt, vp - accel * tt
            ts.append(t0 + t)
            ps.append(s.p0 + dirs[k] * d)
            vs.append(dirs[k] * v)
            cs.append(s.cutting)
        t0 += T
    ts.append(t0)
    ps.append(segs[-1].p1)
    vs.append(np.zeros(2))
    cs.append(segs[-1].cutting)
    return np.array(ts), np.array(ps), np.array(vs), np.array(cs)


# --------------------------------------------------------------- simulation
@dataclass
class SimConfig:
    dt: float = 5e-4
    mu: float | None = None          # kinetic friction; None -> machine default
    v_eps: float = 0.5               # mm/s, regularisation of the legacy model only
    cut_force: float = 8.0           # N, mean force at the bit while cutting
    cut_angle_deg: float = 25.0      # rotation of the cutting force from -feed
    router_torque: float = 60.0      # N*mm reaction torque about z while on
    quantize: bool = True
    feedforward: bool = False        # friction + cutting feed-forward (post-processor)
    ff_mu: float | None = None       # model friction used by feed-forward
    ff_cut: float | None = None
    ff_v0: float = 3.0               # mm/s, blend speed for feed-forward
    yaw_map: object = None
    true_machine: Machine | None = None   # plant (defaults to model machine)
    plant_offsets_err: np.ndarray | None = None
    # ---- plant physics (new in v0.2)
    friction_model: str = "feet"     # 'feet' (per-foot elasto-plastic) | 'legacy'
    mu_static_ratio: float = 1.2     # mu_s / mu_k
    v_stribeck: float = 1.0          # mm/s, Stribeck velocity
    z_break: float = 0.02            # mm, presliding displacement at breakaway
    bristle_zeta: float = 0.7        # damping ratio of a stuck foot's bristle mode
    stepper: bool = True             # series stepper torque-angle compliance
    stepper_torque: float = STEPPER_HOLD_NM   # N*m holding torque at the run current
    stepper_comp: bool = False       # controller pays out T/k_s (not in firmware v0.1)
    microstep_error: float = 0.0     # amplitude, fraction of a full step (periodic)
    cut_v_ref: float = 2.0           # mm/s, cutting force fades in with speed
    cut_z: float = -3.0              # mm, z of the cutting-force resultant (pod frame)
    plant_anchors: np.ndarray | None = None   # (n,3) true anchor points (collar errors)
    plant_L0_map: object = None      # callable(L0_cmd (K,n)) -> L0_true (K,n)
    plant_EA: np.ndarray | float | None = None   # true EA (scalar or per line)
    line_break: dict | None = None   # {line index: time s}: tension -> 0 from then on
    extra_wrench: object = None      # callable(t, pose (B,3), vel (B,3)) -> (B,3) planar wrench
    t_tail: float = 0.5              # s simulated after the last command
    record_dt: float = 0.002


@dataclass
class SimResult:
    t: np.ndarray
    target: np.ndarray
    actual: np.ndarray
    yaw: np.ndarray
    tensions: np.ndarray
    cutting: np.ndarray
    info: dict = field(default_factory=dict)


def _external(cfg, m, v_dir_xy, cutting, mu, cut):
    """Expected cutting wrench for a feed direction (used by feed-forward)."""
    F = np.zeros(3)
    if cutting:
        a = math.radians(cfg.cut_angle_deg)
        c, s = math.cos(a), math.sin(a)
        fd = -np.array([c * v_dir_xy[0] - s * v_dir_xy[1], s * v_dir_xy[0] + c * v_dir_xy[1]])
        F[:2] += cut * fd
        F[2] += cfg.router_torque
    return F


def stepper_params(m: Machine, hold_torque=STEPPER_HOLD_NM):
    """(F_s [N], d0 [mm], k_s [N/mm], full step of line [mm]) of the winch
    torque-angle spring seen at the line. hold_torque = effective holding
    torque at the run current after the gear losses (default 0.398 N*m:
    0.59 N*m rated at 2 A, run at 1.5 A, 90 % gear efficiency)."""
    w = m.winch
    r_m = w.drum_radius * 1e-3
    Fs = hold_torque * w.gear_ratio / r_m
    fullstep = 2 * math.pi * w.drum_radius / (w.gear_ratio * w.full_steps)
    d0 = fullstep * 2 / math.pi
    return Fs, d0, Fs / d0, fullstep


# ------------------------------------------------------------- controller
def _model_line_arrays(m: Machine, anchors=None):
    E = np.array([t.exit_xy for t in m.tethers])
    ez = np.array([t.exit_z for t in m.tethers]) + m.stock_thickness
    sg = np.array([t.wrap for t in m.tethers], float)
    arr = np.array([t.arrival for t in m.tethers])
    A = m.anchor_array() if anchors is None else np.asarray(anchors, float)
    return E, ez, sg, arr, A


def structure_rows(m: Machine, poses, anchors=None):
    """Batched structure matrix (K, 6, n) and path lengths (K, n). anchors:
    (n,3) for all poses or (K,n,3) per pose (default: the machine's)."""
    poses = np.atleast_2d(np.asarray(poses, float))
    E, ez, sg, arr, A = _model_line_arrays(m, anchors if anchors is None or np.ndim(anchors) == 2 else None)
    if anchors is not None and np.ndim(anchors) == 3:
        A = np.asarray(anchors, float)
    else:
        A = A[None]
    L, ux, uy, uz, lx, ly, lz = _geom_arrays(E[None], ez[None], sg[None], arr[None], A,
                                             m.exit_radius, m.stock_thickness, poses)
    W = np.stack([ux, uy, uz, ly * uz - lz * uy, lz * ux - lx * uz, lx * uy - ly * ux], axis=1)
    return W, L


def corner_matrix(m: Machine) -> np.ndarray:
    """(n, n) 1 where two lines end on the same post."""
    c = [t.corner for t in m.tethers]
    return np.array([[1.0 if a == b else 0.0 for b in c] for a in c])


def post_deflection(m: Machine, T, ux, uy, G=None):
    """xy deflection (..., n, 2) of each line's anchor: (sum of the pulls
    -T u of the lines on that post) / anchor_stiffness (statics model)."""
    k = m.anchor_stiffness
    if not math.isfinite(k):
        return np.zeros(np.shape(T) + (2,))
    G = corner_matrix(m) if G is None else G
    Fx = -np.einsum("ij,...j->...i", G, T * ux)
    Fy = -np.einsum("ij,...j->...i", G, T * uy)
    return np.stack([Fx, Fy], -1) / k


def command_lengths(m: Machine, poses, w_target=None, rows=None):
    """Flex-compensated unstretched lengths for many poses at once: same
    result as statics.commanded_unstretched (closed form, batched, incl. the
    post-compliance iteration; poses where a bound becomes active fall back
    to the scalar active-set solver). Returns L0 (K,n) and planned tensions
    (K,n)."""
    poses = np.atleast_2d(np.asarray(poses, float))
    rows = default_rows(m) if rows is None else rows
    K = len(poses)
    n = m.n
    scale = np.array([1.0 if r < 3 else 1e-2 for r in rows])
    w = np.zeros((K, len(rows))) if w_target is None else np.asarray(w_target, float) * scale
    t_ref = float(m.t_ref)
    T0 = np.full((K, n), t_ref)

    def closed_form(W6):
        W = W6[:, rows, :] * scale[None, :, None]
        pinv = np.linalg.pinv(W)
        rhs = w - np.einsum("krn,kn->kr", W, T0)
        return T0 + np.einsum("knr,kr->kn", pinv, rhs)

    W6, L = structure_rows(m, poses)
    T = closed_form(W6)
    bad = np.any((T < m.t_min - 1e-9) | (T > m.t_max + 1e-9), axis=1)
    if math.isfinite(m.anchor_stiffness):
        A0 = m.anchor_array()
        G = corner_matrix(m)
        for _ in range(4):
            d = post_deflection(m, T, W6[:, 0, :], W6[:, 1, :], G)
            A = np.broadcast_to(A0, (K,) + A0.shape).copy()
            A[..., :2] += d
            W6, L = structure_rows(m, poses, A)
            T = closed_form(W6)
            bad |= np.any((T < m.t_min - 1e-9) | (T > m.t_max + 1e-9), axis=1)
    L0 = (m.internal_length + L) / (1.0 + T / m.EA)
    for k in np.nonzero(bad)[0]:
        wt = None if w_target is None else np.asarray(w_target, float)[k]
        L0[k], dist = commanded_unstretched(m, poses[k], rows=rows, w_target=wt)
        T[k] = dist.tension
    return L0, T


def controller_commands(m: Machine, t, xy, vxy, cutting, cfg: SimConfig):
    """Commanded unstretched lengths at the planner samples (what the
    firmware's step generator produces), incl. optional wrench feed-forward,
    stepper compensation and microstep quantisation."""
    xy = np.asarray(xy, float)
    vxy = np.asarray(vxy, float)
    K = len(t)
    psi = np.array([cfg.yaw_map(*p) for p in xy]) if cfg.yaw_map is not None else np.zeros(K)
    poses = np.column_stack([xy, psi])
    rows = default_rows(m)
    w_t = None
    if cfg.feedforward:
        mu = (cfg.true_machine or m).friction if cfg.mu is None else cfg.mu
        ffmu = mu if cfg.ff_mu is None else cfg.ff_mu
        ffcut = cfg.cut_force if cfg.ff_cut is None else cfg.ff_cut
        sp = np.hypot(vxy[:, 0], vxy[:, 1])
        vd = np.where(sp[:, None] > 1e-9, vxy / np.maximum(sp, 1e-12)[:, None], 0.0)
        blend = np.tanh(sp / cfg.ff_v0)
        a = math.radians(cfg.cut_angle_deg)
        c, s = math.cos(a), math.sin(a)
        rd = np.column_stack([c * vd[:, 0] - s * vd[:, 1], s * vd[:, 0] + c * vd[:, 1]])
        cut = np.asarray(cutting, bool).astype(float) * blend
        Fx = -ffmu * m.weight * vd[:, 0] * blend - ffcut * rd[:, 0] * cut
        Fy = -ffmu * m.weight * vd[:, 1] * blend - ffcut * rd[:, 1] * cut
        Mz = cfg.router_torque * cut
        w_t = np.zeros((K, len(rows)))
        w_t[:, 0], w_t[:, 1], w_t[:, 2] = -Fx, -Fy, -Mz
    L0, T = command_lengths(m, poses, w_t, rows)
    if cfg.stepper and cfg.stepper_comp:
        Fs, d0, ks, _ = stepper_params(m, cfg.stepper_torque)
        # rotor lag delta = d0 asin(T/F_s) at the planned tension; pay it in
        # so that EA (L_tot - L0' - delta) / L0' = T
        L0 = L0 - d0 * np.arcsin(np.clip(T / Fs, -1, 1)) / (1.0 + T / m.EA)
    if cfg.quantize:
        step = m.winch.mm_per_microstep
        L0 = np.round(L0 / step) * step
    if cfg.microstep_error:
        _, _, _, fs = stepper_params(m, cfg.stepper_torque)
        L0 = L0 + cfg.microstep_error * fs * np.sin(2 * math.pi * L0 / fs)
    if cfg.plant_offsets_err is not None:
        L0 = L0 + cfg.plant_offsets_err
    if cfg.plant_L0_map is not None:
        L0 = cfg.plant_L0_map(L0)
    return L0, T, psi


# ------------------------------------------------------------------ plant
class _Plant:
    """Arrays of B plants (one per run) for the lock-step integrator."""

    def __init__(self, machines, cfgs):
        B = len(machines)
        self.B = B
        n = machines[0].n
        assert all(mm.n == n for mm in machines), "all runs of a batch need the same line count"
        self.n = n
        E, ez, sg, arr, A = zip(*[_model_line_arrays(mm, c.plant_anchors) for mm, c in zip(machines, cfgs)])
        self.E, self.ez, self.sg, self.arr, self.A = map(np.array, (E, ez, sg, arr, A))
        self.r = np.array([mm.exit_radius for mm in machines])[:, None]
        self.stock = np.array([mm.stock_thickness for mm in machines])[:, None]
        self.Lint = np.array([mm.internal_length for mm in machines])[:, None]
        EA = []
        for mm, c in zip(machines, cfgs):
            e = mm.EA if c.plant_EA is None else c.plant_EA
            EA.append(np.broadcast_to(np.asarray(e, float), (n,)))
        self.EA = np.array(EA)
        self.mass = np.array([mm.mass for mm in machines])
        self.Iz = np.array([mm.inertia_z * 1e6 for mm in machines])   # kg*mm^2
        self.W = self.mass * G
        self.cog = np.array([mm.cog for mm in machines])
        k_nom = np.array([mm.EA / (mm.internal_length + 1200.0) for mm in machines])
        zeta = np.array([mm.damping_ratio for mm in machines])
        self.damp = (2 * zeta * np.sqrt(k_nom * 1e3 * self.mass) / 1e3)[:, None]   # N/(mm/s)
        self.mu_k = np.array([mm.friction if c.mu is None else c.mu for mm, c in zip(machines, cfgs)])
        self.mu_s = self.mu_k * np.array([c.mu_static_ratio for c in cfgs])
        self.v_s = np.array([c.v_stribeck for c in cfgs])[:, None]
        self.z_break = np.array([c.z_break for c in cfgs])[:, None]
        self.zeta_b = np.array([c.bristle_zeta for c in cfgs])[:, None]
        self.legacy = np.array([c.friction_model == "legacy" for c in cfgs])
        self.v_eps = np.array([c.v_eps for c in cfgs])
        sp = [stepper_params(mm, c.stepper_torque) for mm, c in zip(machines, cfgs)]
        self.stepper = np.array([c.stepper for c in cfgs])[:, None]
        self.Fs = np.array([p[0] for p in sp])[:, None]
        self.d0 = np.array([p[1] for p in sp])[:, None]
        self.cut_force = np.array([c.cut_force for c in cfgs])
        ang = np.radians([c.cut_angle_deg for c in cfgs])
        self.cca, self.csa = np.cos(ang), np.sin(ang)
        self.torque = np.array([c.router_torque for c in cfgs])
        self.cut_v = np.array([c.cut_v_ref for c in cfgs])
        self.cut_z = np.array([c.cut_z for c in cfgs])
        feet = [np.asarray(mm.feet, float) for mm in machines]
        nf = len(feet[0])
        self.nf = nf
        self.feet = np.array(feet)                                    # (B,F,2) pod frame
        Pf = []
        for f in feet:   # least-norm split: N_i = P @ [N, N cx, N cy]
            Am = np.vstack([np.ones(nf), f[:, 0], f[:, 1]])
            Pf.append(Am.T @ np.linalg.inv(Am @ Am.T))
        self.Pf = np.array(Pf)                                        # (B,F,3)
        self.alive = np.ones((B, n))
        # post compliance (massless posts, deflection state per line)
        kp = np.array([mm.anchor_stiffness for mm in machines], float)
        self.has_post = bool(np.isfinite(kp).any())
        self.inv_kp = np.where(np.isfinite(kp), 1.0 / np.where(np.isfinite(kp), kp, 1.0), 0.0)[:, None]
        self.G = np.array([corner_matrix(mm) for mm in machines])          # (B,n,n)
        self.defl = np.zeros((B, n, 2))
        self.post_iters = 2
        self.break_t = np.full((B, n), np.inf)
        for b, c in enumerate(cfgs):
            for i, tb in (c.line_break or {}).items():
                self.break_t[b, i] = tb
        groups = {}
        for b, c in enumerate(cfgs):
            if c.extra_wrench is not None:
                groups.setdefault(id(c.extra_wrench), [c.extra_wrench, np.zeros((B, 1))])[1][b] = 1.0
        self.extra_groups = [tuple(v) for v in groups.values()]

    # static line tension (B,n) for a stretch e (incl. the stepper spring)
    def _tension(self, e, kl):
        ep = np.maximum(e, 0.0)
        Tl = kl * ep
        slip = np.zeros(e.shape, bool)
        if self.stepper.any():
            Fs, d0 = self.Fs, self.d0
            ks = Fs / d0
            dmax = 0.5 * math.pi * d0
            dl = kl * ep / (kl + ks)
            for _ in range(3):
                sn, cs = np.sin(dl / d0), np.cos(dl / d0)
                f = kl * (ep - dl) - Fs * sn
                dl = np.clip(dl + f / (kl + ks * cs), 0.0, dmax)
            Ts = kl * (ep - dl)
            slip = kl * (ep - dmax) > Fs
            Ts = np.where(slip, Fs, Ts)
            Tl = np.where(self.stepper, Ts, Tl)
            slip &= self.stepper
        return Tl * self.alive, slip

    # line tensions (B,n) and geometry
    def lines(self, pose, vel, L0, iters=None):
        """Tensions, geometry and slip flags. With compliant posts the
        anchors sit at A + defl (state, warm start); `iters` fixed-point
        passes update defl with the path change linearised about the
        evaluated geometry (exact once converged)."""
        A = self.A
        if self.has_post:
            A = self.A.copy()
            A[..., :2] += self.defl
        L, ux, uy, uz, lx, ly, lz = _geom_arrays(self.E, self.ez, self.sg, self.arr, A,
                                                 self.r, self.stock, pose)
        e = self.Lint + L - L0
        kl = self.EA / L0
        Tl, slip = self._tension(e, kl)
        if self.has_post:
            d_prev = d = self.defl
            for _ in range(self.post_iters if iters is None else iters):
                Fx = -np.einsum("bij,bj->bi", self.G, Tl * ux)
                Fy = -np.einsum("bij,bj->bi", self.G, Tl * uy)
                d = np.stack([Fx, Fy], -1) * self.inv_kp[..., None]
                de = ux * (d[..., 0] - d_prev[..., 0]) + uy * (d[..., 1] - d_prev[..., 1])
                Tl, slip = self._tension(e + de, kl)
            self.defl = d
        mz = lx * uy - ly * ux
        Ldot = -(ux * vel[:, 0:1] + uy * vel[:, 1:2] + mz * vel[:, 2:3])
        T = np.maximum(Tl + self.damp * Ldot, 0.0) * self.alive
        return T, (ux, uy, uz, lx, ly, lz, mz), slip


def _cmd_grid(t, L0, xy, vxy, cutting, dtc, Kc):
    """Resample a run's command onto the uniform control grid (Kc samples),
    holding the last value after the end."""
    tg = np.arange(Kc) * dtc
    Lg = np.column_stack([np.interp(tg, t, L0[:, i]) for i in range(L0.shape[1])])
    xg = np.column_stack([np.interp(tg, t, xy[:, 0]), np.interp(tg, t, xy[:, 1])])
    # piecewise-constant flags / velocities (sample-and-hold like the planner)
    idx = np.clip(np.searchsorted(t, tg, side="right") - 1, 0, len(t) - 1)
    vg = np.asarray(vxy)[idx]
    cg = np.asarray(cutting, bool)[idx]
    after = tg > t[-1]
    vg[after] = 0.0
    return Lg, xg, vg, cg


def _equilibrium(P: _Plant, L0, guess, iters=30):
    """Frictionless static pose of the plant for commanded L0 (B,n)."""
    p = guess.copy()
    z = np.zeros_like(p)
    steps = np.array([1e-4, 1e-4, 1e-7])
    settle_posts(P, p, L0)
    for _ in range(iters):
        f = _planar(P, p, z, L0, iters=8)
        J = np.zeros((P.B, 3, 3))
        for j in range(3):
            dp = np.zeros(3)
            dp[j] = steps[j]
            J[:, :, j] = (_planar(P, p + dp, z, L0, iters=8) - _planar(P, p - dp, z, L0, iters=8)) / (2 * steps[j])
        # damped Newton: robust when lines are slack (J rank deficient)
        lam = 1e-6 * np.maximum(np.abs(J).max(axis=(1, 2)), 1e-9)[:, None, None]
        Jt = np.transpose(J, (0, 2, 1))
        dp = -np.linalg.solve(Jt @ J + lam * np.eye(3)[None], (Jt @ f[..., None]))[..., 0]
        dp[:, :2] = np.clip(dp[:, :2], -5.0, 5.0)
        dp[:, 2] = np.clip(dp[:, 2], -0.02, 0.02)
        p = p + dp
        if np.max(np.abs(dp[:, :2])) < 1e-10:
            break
    settle_posts(P, p, L0)
    return p


def settle_posts(P: _Plant, pose, L0, iters=40):
    """Converge the post deflection state at a fixed pose (static use)."""
    if P.has_post:
        P.lines(pose, np.zeros_like(pose), L0, iters=iters)


def _planar(P, pose, vel, L0, iters=None):
    T, (ux, uy, uz, lx, ly, lz, mz), _ = P.lines(pose, vel, L0, iters)
    return np.stack([np.sum(T * ux, 1), np.sum(T * uy, 1), np.sum(T * mz, 1)], 1)


def foot_loads(P: _Plant, pose, T, geo, F_ext):
    """Normal force per foot (B,F) and the total (B,): table reaction of the
    rigid pod split over the feet with the least-norm (equal-spring) rule.
    F_ext (B,3) = (Fx, Fy) cutting force at z = cut_z on the spindle axis
    (moments), feet with negative load are lifted (clipped, renormalised)."""
    ux, uy, uz, lx, ly, lz, mz = geo
    Fz = np.sum(T * uz, 1)
    Mx = np.sum(T * (ly * uz - lz * uy), 1) - P.cut_z * F_ext[:, 1]
    My = np.sum(T * (lz * ux - lx * uz), 1) + P.cut_z * F_ext[:, 0]
    psi = pose[:, 2]
    c, s = np.cos(psi), np.sin(psi)
    gx = c * P.cog[:, 0] - s * P.cog[:, 1]
    gy = s * P.cog[:, 0] + c * P.cog[:, 1]
    Mx = Mx + gy * (-P.W)
    My = My - gx * (-P.W)
    N = P.W - Fz
    # CoP in world axes about the pod origin, then into the pod frame
    cxw = My / np.maximum(N, 1e-9)
    cyw = -Mx / np.maximum(N, 1e-9)
    cx = c * cxw + s * cyw
    cy = -s * cxw + c * cyw
    rhs = np.stack([N, N * cx, N * cy], 1)
    Ni = np.einsum("bfk,bk->bf", P.Pf, rhs)
    lift = Ni < 0
    if lift.any():
        Ni = np.maximum(Ni, 0.0)
        tot = Ni.sum(1, keepdims=True)
        Ni = Ni * (np.maximum(N, 0)[:, None] / np.maximum(tot, 1e-12))
    return Ni, N, lift


def _integrate(P: _Plant, Lg, xg, vg, cg, dtc, dt, t_end, pose0, rec_dt):
    B, n = P.B, P.n
    Kc = Lg.shape[1]
    nst = int(round(t_end / dt))
    rec_every = max(int(round(rec_dt / dt)), 1)
    pose = pose0.copy()
    vel = np.zeros((B, 3))
    F = P.nf
    z = np.zeros((B, F, 2))
    stuck = np.ones((B, F), bool)
    mass, Iz = P.mass, P.Iz
    out = {k: [] for k in ("t", "pose", "T", "tgt", "cut", "Nmin", "stuck", "slip", "vel")}
    n_slip = np.zeros(B, int)
    n_lift = np.zeros(B, int)
    feet = P.feet
    br = np.isfinite(P.break_t).any()
    bidx = np.arange(B)
    for st in range(nst):
        t = st * dt
        u = t / dtc
        k = min(int(u), Kc - 2)
        a = min(u - k, 1.0)
        L0 = Lg[:, k] * (1 - a) + Lg[:, k + 1] * a
        cut = cg[:, k]
        if br:
            P.alive = (t < P.break_t).astype(float)
        T, geo, slip = P.lines(pose, vel, L0)
        ux, uy, uz, lx, ly, lz, mz = geo
        Fl = np.stack([np.sum(T * ux, 1), np.sum(T * uy, 1), np.sum(T * mz, 1)], 1)
        # cutting force from the bit's own velocity
        sp = np.sqrt(vel[:, 0] ** 2 + vel[:, 1] ** 2)
        g = P.cut_force * cut / np.sqrt(sp * sp + P.cut_v ** 2)
        Fc = np.zeros((B, 3))
        Fc[:, 0] = -g * (P.cca * vel[:, 0] - P.csa * vel[:, 1])
        Fc[:, 1] = -g * (P.csa * vel[:, 0] + P.cca * vel[:, 1])
        Fc[:, 2] = P.torque * cut
        Ftot = Fl + Fc
        for ex, mask in P.extra_groups:
            Ftot = Ftot + ex(t, pose, vel) * mask
        # feet
        Ni, Ntot, lift = foot_loads(P, pose, T, geo, Fc)
        n_lift += lift.any(1)
        c, s = np.cos(pose[:, 2]), np.sin(pose[:, 2])
        rx = c[:, None] * feet[..., 0] - s[:, None] * feet[..., 1]
        ry = s[:, None] * feet[..., 0] + c[:, None] * feet[..., 1]
        sig0 = P.mu_s[:, None] * Ni / P.z_break                     # N/mm
        Fb = -sig0[..., None] * z
        cb = np.where(stuck, 2 * P.zeta_b * np.sqrt(sig0 * 1e3 * mass[:, None] / F) / 1e3, 0.0)
        Ff = np.stack([Fb[..., 0].sum(1), Fb[..., 1].sum(1),
                       (rx * Fb[..., 1] - ry * Fb[..., 0]).sum(1)], 1)
        leg = P.legacy
        if leg.any():
            Ff[leg] = 0.0
            cb[leg] = 0.0
        Ftot = Ftot + Ff
        # implicit damping (stuck bristles) / legacy Coulomb
        C = np.zeros((B, 3, 3))
        C[:, 0, 0] = C[:, 1, 1] = cb.sum(1)
        C[:, 0, 2] = C[:, 2, 0] = -(cb * ry).sum(1)
        C[:, 1, 2] = C[:, 2, 1] = (cb * rx).sum(1)
        C[:, 2, 2] = (cb * (rx * rx + ry * ry)).sum(1)
        if leg.any():
            cf = P.mu_k * P.W / np.maximum(sp, P.v_eps)
            cy = P.mu_k * P.W * 100.0 / np.maximum(np.abs(vel[:, 2]), 1e-3)
            C[leg, 0, 0] = cf[leg]
            C[leg, 1, 1] = cf[leg]
            C[leg, 2, 2] = cy[leg]
        Minv = np.stack([1e3 / mass, 1e3 / mass, 1e3 / Iz], 1)
        Amat = np.eye(3)[None] + dt * Minv[:, :, None] * C
        rhs = vel + dt * Minv * Ftot
        vel = np.linalg.solve(Amat, rhs[..., None])[..., 0]
        pose = pose + dt * vel
        # bristle return mapping with the new velocity
        vix = vel[:, 0:1] - vel[:, 2:3] * ry
        viy = vel[:, 1:2] + vel[:, 2:3] * rx
        zt = z + dt * np.stack([vix, viy], -1)
        vabs = np.sqrt(vix * vix + viy * viy)
        mu_slip = P.mu_k[:, None] + (P.mu_s - P.mu_k)[:, None] * np.exp(-(vabs / P.v_s) ** 2)
        lim = Ni * np.where(stuck, P.mu_s[:, None], mu_slip)
        zn = np.sqrt(zt[..., 0] ** 2 + zt[..., 1] ** 2)
        fz = sig0 * zn
        over = fz > lim
        scale = np.where(over, lim / np.maximum(fz, 1e-300), 1.0)
        z = zt * scale[..., None]
        z[Ni <= 0] = 0.0
        stuck = ~over
        n_slip += slip.any(1)
        if st % rec_every == 0:
            out["t"].append(t)
            out["pose"].append(pose.copy())
            out["T"].append(T.copy())
            out["tgt"].append(xg[:, k] * (1 - a) + xg[:, k + 1] * a)
            out["cut"].append(cut.copy())
            out["Nmin"].append(Ni.min(1))
            out["stuck"].append(stuck.sum(1))
            out["slip"].append(slip.any(1))
            out["vel"].append(vel.copy())
    res = {k: np.array(v) for k, v in out.items()}
    res["n_slip"] = n_slip
    res["n_lift"] = n_lift
    return res


@dataclass
class Run:
    """One run of a batch: model machine + planner samples + config."""
    m: Machine
    t: np.ndarray
    xy: np.ndarray
    vxy: np.ndarray
    cutting: np.ndarray
    cfg: SimConfig = field(default_factory=SimConfig)


def simulate_batch(runs, dtc=0.002):
    """Simulate several runs in lock-step (same dt; the batch runs until the
    longest command ends + t_tail). Returns a list of SimResult (each
    trimmed to its own end time)."""
    cfgs = [r.cfg for r in runs]
    dt = cfgs[0].dt
    assert all(abs(c.dt - dt) < 1e-15 for c in cfgs), "one dt per batch"
    plants = [c.true_machine or r.m for r, c in zip(runs, cfgs)]
    P = _Plant(plants, cfgs)
    t_ends = np.array([r.t[-1] + c.t_tail for r, c in zip(runs, cfgs)])
    t_end = float(t_ends.max())
    Kc = int(math.ceil(t_end / dtc)) + 2
    grids = []
    for r in runs:
        L0, _, _ = controller_commands(r.m, r.t, r.xy, r.vxy, r.cutting, r.cfg)
        grids.append(_cmd_grid(np.asarray(r.t, float), L0, np.asarray(r.xy, float), r.vxy, r.cutting, dtc, Kc))
    Lg = np.array([g[0] for g in grids])
    xg = np.array([g[1] for g in grids])
    vg = np.array([g[2] for g in grids])
    cg = np.array([g[3] for g in grids])
    guess = np.array([[r.xy[0][0], r.xy[0][1], (r.cfg.yaw_map(*r.xy[0]) if r.cfg.yaw_map else 0.0)]
                      for r in runs])
    pose0 = _equilibrium(P, Lg[:, 0], guess)
    res = _integrate(P, Lg, xg, vg, cg, dtc, dt, t_end, pose0, cfgs[0].record_dt)
    out = []
    for b, r in enumerate(runs):
        sel = res["t"] <= t_ends[b] + 1e-12
        info = {"mu": float(P.mu_k[b]), "mu_s": float(P.mu_s[b]), "damping": float(P.damp[b, 0]),
                "friction_model": r.cfg.friction_model, "stepper_slip_steps": int(res["n_slip"][b]),
                "foot_lift_steps": int(res["n_lift"][b]), "N_min": res["Nmin"][sel, b],
                "feet_stuck": res["stuck"][sel, b], "vel": res["vel"][sel, b],
                "stepper_Fs": float(P.Fs[b, 0])}
        out.append(SimResult(res["t"][sel], res["tgt"][sel, b], res["pose"][sel, b, :2],
                             res["pose"][sel, b, 2], res["T"][sel, b], res["cut"][sel, b].astype(bool), info))
    return out


def simulate(m: Machine, t, xy, vxy, cutting, cfg: SimConfig = SimConfig()):
    """Single run: controller (model machine m) drives the plant
    (cfg.true_machine or m)."""
    return simulate_batch([Run(m, np.asarray(t, float), np.asarray(xy, float), np.asarray(vxy, float),
                               np.asarray(cutting), cfg)])[0]


def contour_error(path_xy, actual_xy):
    """Distance from each actual point to the nearest point of the target
    polyline (what the cut edge sees)."""
    P = np.asarray(path_xy)
    A = P[:-1]
    B = P[1:]
    AB = B - A
    L2 = np.maximum(np.sum(AB * AB, axis=1), 1e-12)
    out = np.empty(len(actual_xy))
    for k, q in enumerate(actual_xy):
        tt = np.clip(np.sum((q - A) * AB, axis=1) / L2, 0, 1)
        proj = A + AB * tt[:, None]
        out[k] = np.min(np.linalg.norm(proj - q, axis=1))
    return out
