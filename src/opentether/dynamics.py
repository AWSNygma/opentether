"""Time-domain simulation of the pod: planar rigid body (x, y, psi) on the
stock, elastic lines driven by position-controlled winches, Coulomb friction
at the feet, cutting force at the bit and router reaction torque.

The controller side mirrors the firmware: for each planner sample it computes
flex-compensated unstretched lengths (optionally with a friction/cutting
feed-forward wrench) and quantises them to winch microsteps.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np

from .config import Machine
from .kinematics import line_states
from .statics import commanded_unstretched, default_rows


# ----------------------------------------------------------- vectorised lines
class LineModel:
    def __init__(self, m: Machine, anchors=None):
        self.m = m
        self.E = np.array([t.exit_xy for t in m.tethers])
        self.ez = np.array([t.exit_z for t in m.tethers]) + m.stock_thickness
        self.s = np.array([t.wrap for t in m.tethers], float)
        self.arr = np.array([t.arrival for t in m.tethers])
        self.A = m.anchor_array() if anchors is None else np.asarray(anchors, float)
        self.r = m.exit_radius

    def geometry(self, pose):
        x, y, psi = pose
        c, s_ = math.cos(psi), math.sin(psi)
        C = np.column_stack([x + c * self.E[:, 0] - s_ * self.E[:, 1],
                             y + s_ * self.E[:, 0] + c * self.E[:, 1]])
        v = self.A[:, :2] - C
        d = np.hypot(v[:, 0], v[:, 1])
        txy = np.sqrt(np.maximum(d * d - self.r * self.r, 1e-9))
        beta = np.arctan2(v[:, 1], v[:, 0])
        at = beta - self.s * np.arctan2(txy, self.r)
        phi = (self.s * (at - (self.arr + psi)) + math.pi) % (2 * math.pi) - math.pi
        P = np.column_stack([C[:, 0] + self.r * np.cos(at), C[:, 1] + self.r * np.sin(at), self.ez])
        D = self.A - P
        free = np.linalg.norm(D, axis=1)
        u = D / free[:, None]
        lever = P - np.array([x, y, self.m.stock_thickness])
        L = self.r * phi + free
        mz = lever[:, 0] * u[:, 1] - lever[:, 1] * u[:, 0]
        return L, u, mz

    def planar_wrench(self, pose, vel, L0, damping):
        L, u, mz = self.geometry(pose)
        Ltot = self.m.internal_length + L
        stretch = Ltot - L0
        # line elongation rate from pod velocity: dL/dt = -(u . v + mz * w)
        Ldot = -(u[:, 0] * vel[0] + u[:, 1] * vel[1] + mz * vel[2])
        T = self.m.EA * stretch / L0 + damping * Ldot
        T = np.maximum(T, 0.0)
        F = np.array([np.dot(T, u[:, 0]), np.dot(T, u[:, 1]), np.dot(T, mz)])
        return F, T


# ----------------------------------------------------------------- planner
@dataclass
class Segment:
    p0: np.ndarray
    p1: np.ndarray
    feed: float          # mm/s
    cutting: bool


def plan(segments, accel=300.0, junction_angle_deg=8.0, dt=0.002):
    """Simple look-ahead trapezoidal planner. Returns t, xy, v_xy, cutting."""
    segs = [s for s in segments if np.linalg.norm(s.p1 - s.p0) > 1e-9]
    n = len(segs)
    if n == 0:
        return np.zeros(1), np.zeros((1, 2)), np.zeros((1, 2)), np.zeros(1, bool)
    L = np.array([np.linalg.norm(s.p1 - s.p0) for s in segs])
    dirs = [(s.p1 - s.p0) / l for s, l in zip(segs, L)]
    vmax = np.array([s.feed for s in segs])
    vj = np.zeros(n + 1)
    for k in range(1, n):
        cosang = float(np.clip(np.dot(dirs[k - 1], dirs[k]), -1, 1))
        if math.degrees(math.acos(cosang)) <= junction_angle_deg:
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
    mu: float | None = None          # None -> machine default
    v_eps: float = 0.5               # mm/s friction regularisation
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
    F = np.zeros(3)
    if cutting:
        a = math.radians(cfg.cut_angle_deg)
        c, s = math.cos(a), math.sin(a)
        fd = -np.array([c * v_dir_xy[0] - s * v_dir_xy[1], s * v_dir_xy[0] + c * v_dir_xy[1]])
        F[:2] += cut * fd
        F[2] += cfg.router_torque
    return F


def simulate(m: Machine, t, xy, vxy, cutting, cfg: SimConfig = SimConfig()):
    plant_m = cfg.true_machine or m
    lm = LineModel(plant_m)
    mu = plant_m.friction if cfg.mu is None else cfg.mu
    N = plant_m.weight
    mass = plant_m.mass
    Iz = plant_m.inertia_z * 1e6  # kg*mm^2
    k_nom = plant_m.EA / (plant_m.internal_length + 1200.0)
    damping = 2 * plant_m.damping_ratio * math.sqrt(k_nom * 1e3 * mass) / 1e3  # N/(mm/s)
    step = m.winch.mm_per_microstep
    rows = default_rows(m)
    ffmu = mu if cfg.ff_mu is None else cfg.ff_mu
    ffcut = cfg.cut_force if cfg.ff_cut is None else cfg.ff_cut

    # controller: commanded unstretched lengths at planner samples
    L0s = []
    for k in range(len(t)):
        psi = cfg.yaw_map(*xy[k]) if cfg.yaw_map is not None else 0.0
        pose = np.array([xy[k][0], xy[k][1], psi])
        w_t = None
        if cfg.feedforward:
            sp = np.linalg.norm(vxy[k])
            vd = vxy[k] / sp if sp > 1e-9 else np.zeros(2)
            blend = math.tanh(sp / cfg.ff_v0)
            Fext = np.zeros(3)
            Fext[:2] = -ffmu * N * vd * blend          # friction on the pod
            Fext += _external(cfg, m, vd, bool(cutting[k]), ffmu, ffcut) * (blend if cutting[k] else 0)
            # lines must deliver -Fext
            w_t = np.zeros(len(rows))
            w_t[0], w_t[1], w_t[2] = -Fext[0], -Fext[1], -Fext[2]
        L0, dist = commanded_unstretched(m, pose, rows=rows, w_target=w_t)
        if cfg.quantize:
            L0 = np.round(L0 / step) * step
        if cfg.plant_offsets_err is not None:
            L0 = L0 + cfg.plant_offsets_err
        L0s.append(L0)
    L0s = np.array(L0s)

    # integrate plant (semi-implicit; friction treated implicitly)
    T_end = t[-1] + 0.5
    nst = int(T_end / cfg.dt)
    pose = np.array([xy[0][0], xy[0][1], 0.0])
    # start from static equilibrium of the first command
    from .statics import solve_pose
    pose = solve_pose(plant_m, L0s[0], guess=pose)
    vel = np.zeros(3)
    out_t, out_p, out_T, out_tgt, out_cut = [], [], [], [], []
    ki = 0
    rec_every = max(int(0.002 / cfg.dt), 1)
    for s in range(nst):
        tt = s * cfg.dt
        while ki + 1 < len(t) and t[ki + 1] <= tt:
            ki += 1
        if ki + 1 < len(t):
            a = (tt - t[ki]) / (t[ki + 1] - t[ki])
            L0 = L0s[ki] * (1 - a) + L0s[ki + 1] * a
            tgt = xy[ki] * (1 - a) + xy[ki + 1] * a
            vcmd = vxy[ki]
        else:
            L0, tgt, vcmd = L0s[-1], xy[-1], np.zeros(2)
        cut = bool(cutting[min(ki, len(cutting) - 1)])
        F, T = lm.planar_wrench(pose, vel, L0, damping)
        sp = np.linalg.norm(vel[:2])
        vd = vel[:2] / sp if sp > 1e-6 else (vcmd / np.linalg.norm(vcmd) if np.linalg.norm(vcmd) > 1e-9 else np.zeros(2))
        Fe = _external(cfg, m, vd, cut, mu, cfg.cut_force)
        acc = np.array([(F[0] + Fe[0]) / mass * 1e3, (F[1] + Fe[1]) / mass * 1e3, (F[2] + Fe[2]) / Iz * 1e3])
        # implicit Coulomb friction (translational) + small yaw friction
        cf = mu * N / max(sp, cfg.v_eps)  # N/(mm/s)
        vel[:2] = (vel[:2] + cfg.dt * acc[:2]) / (1 + cfg.dt * cf / mass * 1e3)
        cyaw = mu * N * 100.0 / max(abs(vel[2]), 1e-3)  # friction torque ~ mu N * 100 mm
        vel[2] = (vel[2] + cfg.dt * acc[2]) / (1 + cfg.dt * cyaw / Iz * 1e3)
        pose = pose + cfg.dt * vel
        if s % rec_every == 0:
            out_t.append(tt)
            out_p.append(pose.copy())
            out_T.append(T.copy())
            out_tgt.append(np.array(tgt, float))
            out_cut.append(cut)
    P = np.array(out_p)
    return SimResult(np.array(out_t), np.array(out_tgt), P[:, :2], P[:, 2], np.array(out_T),
                     np.array(out_cut), {"mu": mu, "damping": damping})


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
