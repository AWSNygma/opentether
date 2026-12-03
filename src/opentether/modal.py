"""Planar modal analysis of the tethered pod and input-shaper sizing.

The pod on its lines is a 3-DOF (x, y, psi) mass-spring system while it
slides (friction then only dissipates). Stiffness K comes from the plant
model of opentether.dynamics (elastic lines in series with the stepper
torque-angle springs and the compliant posts, geometric/tension stiffness
included) by central differences at the commanded unstretched lengths;
M = diag(m, m, I_z).

    K phi = omega^2 M phi,  units: K in N/mm and N*mm/rad, M in kg and
    kg*mm^2 -> omega^2 = 1000 * eig(K, M)  [1/s^2]

Input shapers use Klipper's definitions (klippy/extras/shaper_defs.py,
GPLv3; re-implemented here) for the residual-vibration and smoothing
estimates (same formulas as klippy/extras/shaper_calibrate.py).
"""
from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from . import dynamics as D
from .config import Machine

SHAPER_VIBRATION_REDUCTION = 20.0


# ----------------------------------------------------------- stiffness
def plant_stiffness(m: Machine, poses, cfg: D.SimConfig | None = None, h=(1e-4, 1e-4, 1e-7)):
    """Planar stiffness (K, 3, 3) of the plant at many poses (lines with the
    planned tensions, stepper compliance per cfg). NaN where the planned
    tension distribution is infeasible."""
    cfg = cfg or D.SimConfig(quantize=False)
    poses = np.atleast_2d(np.asarray(poses, float))
    L0, T = D.command_lengths(m, poses)
    P = D._Plant([m] * len(poses), [cfg] * len(poses))
    z = np.zeros_like(poses)
    K = np.zeros((len(poses), 3, 3))
    D.settle_posts(P, poses, L0)
    for j in range(3):
        dp = np.zeros(3)
        dp[j] = h[j]
        K[:, :, j] = -(D._planar(P, poses + dp, z, L0, iters=12)
                       - D._planar(P, poses - dp, z, L0, iters=12)) / (2 * h[j])
    bad = np.any((T < m.t_min - 1e-6) | (T > m.t_max + 1e-6), axis=1)
    K[bad] = np.nan
    return K


def mass_matrix(m: Machine):
    return np.diag([m.mass, m.mass, m.inertia_z * 1e6])


@dataclass
class Modes:
    freq_hz: np.ndarray       # (3,) ascending
    shapes: np.ndarray        # (3, 3) columns = modes (x mm, y mm, psi rad), mass-normalised
    K: np.ndarray


def modes(m: Machine, K):
    """Natural frequencies and mode shapes for one 3x3 stiffness."""
    from scipy.linalg import eigh

    Ks = 0.5 * (K + K.T)
    w2, V = eigh(Ks, mass_matrix(m))
    w2 = np.maximum(w2 * 1e3, 0.0)
    return Modes(np.sqrt(w2) / (2 * math.pi), V, K)


def modal_grid(m: Machine, xs, ys, cfg=None):
    """Frequencies (ny, nx, 3), translational k_min (ny, nx) and the yaw
    participation of the lowest mode (ny, nx) on a grid (yaw 0)."""
    P = np.array([(x, y, 0.0) for y in ys for x in xs])
    K = plant_stiffness(m, P, cfg)
    f = np.full((len(P), 3), np.nan)
    kmin = np.full(len(P), np.nan)
    yawp = np.full(len(P), np.nan)
    Mm = mass_matrix(m)
    for k in range(len(P)):
        if not np.all(np.isfinite(K[k])):
            continue
        md = modes(m, K[k])
        f[k] = md.freq_hz
        v = md.shapes[:, 0]
        ke = np.array([Mm[i, i] * v[i] ** 2 for i in range(3)])
        yawp[k] = ke[2] / ke.sum()
        Kk = 0.5 * (K[k] + K[k].T)
        Kt = Kk[:2, :2] - np.outer(Kk[:2, 2], Kk[2, :2]) / Kk[2, 2]
        kmin[k] = np.linalg.eigvalsh(Kt)[0]
    sh = (len(ys), len(xs))
    return f.reshape(*sh, 3), kmin.reshape(sh), yawp.reshape(sh), K.reshape(*sh, 3, 3)


def accel_for_lag(m: Machine, k_min, lag=0.05):
    """Largest acceleration (mm/s^2) whose quasi-static inertial lag
    m*a/k_min (worst direction, yaw condensed) stays below `lag` mm."""
    return lag * np.asarray(k_min) / m.mass * 1e3


# ------------------------------------------------------------- shapers
def shaper(name, freq, damping=0.1):
    """Klipper input shaper impulses (A, T) for a design frequency."""
    v_tol = 1.0 / SHAPER_VIBRATION_REDUCTION
    df = math.sqrt(1.0 - damping ** 2)
    K = math.exp(-damping * math.pi / df)
    t_d = 1.0 / (freq * df)
    if name == "zv":
        A, T = [1.0, K], [0.0, 0.5 * t_d]
    elif name == "mzv":
        K = math.exp(-0.75 * damping * math.pi / df)
        a1 = 1.0 - 1.0 / math.sqrt(2.0)
        A = [a1, (math.sqrt(2.0) - 1.0) * K, a1 * K * K]
        T = [0.0, 0.375 * t_d, 0.75 * t_d]
    elif name == "ei":
        a1 = 0.25 * (1.0 + v_tol)
        A = [a1, 0.5 * (1.0 - v_tol) * K, a1 * K * K]
        T = [0.0, 0.5 * t_d, t_d]
    elif name == "2hump_ei":
        V2 = v_tol ** 2
        X = pow(V2 * (math.sqrt(1.0 - V2) + 1.0), 1.0 / 3.0)
        a1 = (3.0 * X * X + 2.0 * X + 3.0 * V2) / (16.0 * X)
        a2 = (0.5 - a1) * K
        A = [a1, a2, a2 * K, a1 * K ** 3]
        T = [0.0, 0.5 * t_d, t_d, 1.5 * t_d]
    elif name == "3hump_ei":
        K2 = K * K
        a1 = 0.0625 * (1.0 + 3.0 * v_tol + 2.0 * math.sqrt(2.0 * (v_tol + 1.0) * v_tol))
        a2 = 0.25 * (1.0 - v_tol) * K
        a3 = (0.5 * (1.0 + v_tol) - 2.0 * a1) * K2
        A = [a1, a2, a3, a2 * K2, a1 * K2 * K2]
        T = [0.0, 0.5 * t_d, t_d, 1.5 * t_d, 2.0 * t_d]
    else:
        raise ValueError(name)
    return np.array(A), np.array(T)


SHAPERS = ("zv", "mzv", "ei", "2hump_ei", "3hump_ei")


def residual_vibration(A, T, freqs, damping=0.03):
    """Residual vibration ratio of a damped oscillator after the shaped
    impulse train (1 = unshaped)."""
    A = np.asarray(A) / np.sum(A)
    freqs = np.atleast_1d(freqs)
    om = 2 * math.pi * freqs[:, None]
    dfac = math.sqrt(1 - damping ** 2)
    W = A[None] * np.exp(-damping * om * (T[-1] - T[None]))
    S = np.sum(W * np.sin(om * dfac * T[None]), 1)
    C = np.sum(W * np.cos(om * dfac * T[None]), 1)
    return np.sqrt(S * S + C * C)


def shaper_smoothing(A, T, accel, scv=2.0):
    """Klipper's smoothing estimate (mm) of a shaper at an acceleration."""
    half_accel = accel * 0.5
    inv_D = 1.0 / np.sum(A)
    ts = np.sum(A * T) * inv_D
    off90 = off180 = 0.0
    for a, t in zip(A, T):
        if t >= ts:
            off90 += a * (scv + half_accel * (t - ts)) * (t - ts)
        off180 += a * half_accel * (t - ts) ** 2
    return max(off90 * inv_D * math.sqrt(2.0), off180 * inv_D)


def max_accel_for_smoothing(A, T, target=0.05, scv=2.0):
    lo, hi = 1.0, 1e5
    if shaper_smoothing(A, T, lo, scv) > target:
        return 0.0
    for _ in range(60):
        mid = math.sqrt(lo * hi)
        if shaper_smoothing(A, T, mid, scv) <= target:
            lo = mid
        else:
            hi = mid
    return lo


def recommend_shaper(f_lo, f_hi, damping_plant=0.03, damping_design=0.1, vib_target=0.05,
                     smoothing_target=0.05, scv=0.0):
    """For each Klipper shaper find the design frequency minimising the worst
    residual vibration over [f_lo, f_hi]; return a table and the choice
    (lowest smoothing among those with worst vibration <= vib_target, else
    the best vibration)."""
    fr = np.linspace(f_lo, f_hi, 60)
    rows = []
    for name in SHAPERS:
        best = None
        for fd in np.linspace(0.6 * f_lo, 1.4 * f_hi, 200):
            A, T = shaper(name, fd, damping_design)
            v = float(residual_vibration(A, T, fr, damping_plant).max())
            if best is None or v < best[1] - 1e-12:
                best = (fd, v, A, T)
        fd, v, A, T = best
        rows.append({"shaper": name, "freq_hz": float(fd), "worst_vibration": v,
                     "duration_s": float(T[-1]),
                     "max_accel_smoothing": float(max_accel_for_smoothing(A, T, smoothing_target, scv)),
                     "smoothing_at_scv2_accel100_mm": float(shaper_smoothing(A, T, 100.0, 2.0))})
    ok = [r for r in rows if r["worst_vibration"] <= vib_target]
    choice = max(ok, key=lambda r: r["max_accel_smoothing"]) if ok else min(rows, key=lambda r: r["worst_vibration"])
    return rows, choice


def apply_shaper(t, xy, A, T):
    """Shape a sampled trajectory (what Klipper does to the commanded
    position): xy_s(t) = sum_i A_i xy(t - T_i), held at the ends."""
    A = np.asarray(A) / np.sum(A)
    out = np.zeros_like(xy)
    for a, ti in zip(A, T):
        out += a * np.column_stack([np.interp(t - ti, t, xy[:, k]) for k in range(xy.shape[1])])
    return out


# ------------------------------------------------- time-domain verification
def step_response_freqs(m: Machine, pose, amp=0.3, seconds=4.0, dt=2.5e-4, cfg_kw=None):
    """Frictionless plant: step of the commanded pose by amp mm (x and y)
    plus a short force/torque pulse (excites the yaw-dominated modes too);
    returns the five largest spectral peaks (Hz, > 1 Hz) of the velocities
    and the record."""
    kw = dict(mu=0.0, quantize=False, dt=dt, record_dt=dt, t_tail=0.0)
    kw.update(cfg_kw or {})
    t = np.arange(0, seconds, 0.002)
    xy = np.tile(np.asarray(pose[:2], float), (len(t), 1))
    xy[t >= 0.01] += [amp, 0.7 * amp]

    def pulse(tt, p, v):
        on = 1.0 if 0.01 <= tt < 0.015 else 0.0
        return np.array([[20.0 * on, -12.0 * on, 4000.0 * on]])

    kw.setdefault("extra_wrench", pulse)
    r = D.simulate(m, t, xy, np.zeros_like(xy), np.zeros(len(t), bool), D.SimConfig(**kw))
    sel = r.t > 0.02
    v = r.info["vel"][sel]                    # velocities: no step / DC leakage
    sig = np.column_stack([v[:, 0], v[:, 1], v[:, 2] * 100.0])
    n = len(sig)
    win = np.hanning(n)[:, None]
    nfft = 1 << (int(math.log2(n)) + 4)
    Sp = np.abs(np.fft.rfft(sig * win, nfft, axis=0))
    Sp = (Sp / Sp.max(0, keepdims=True)).sum(1)      # each signal weighted equally
    f = np.fft.rfftfreq(nfft, dt)
    peaks = [k for k in range(1, len(Sp) - 1) if Sp[k] > Sp[k - 1] and Sp[k] >= Sp[k + 1] and 1.0 < f[k] < 200]
    peaks = sorted(peaks, key=lambda k: -Sp[k])[:5]
    return np.sort(f[peaks]), r
