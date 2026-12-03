"""Tether geometry: inverse/forward kinematics, structure matrix, winch model.

Model per line i (see docs/kinematics.md for the derivation):

* The line arrives at the exit pulley (vertical axis, radius r) travelling
  parallel to the pod x axis and first touches it at polar angle ``arrival``.
* It wraps the pulley in direction ``wrap`` through angle phi and leaves it
  tangentially at polar angle alpha_t toward the anchor A.
* path length  l = r * phi + |A - P|   (P = departure point, 3D)

Everything that is constant in the pod frame (drum -> sense pulley -> arrival
point) is lumped into ``internal_length`` and the per-line offset c_i.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from .config import Machine, Tether

TAU = 2 * math.pi


def rot(psi: float) -> np.ndarray:
    c, s = math.cos(psi), math.sin(psi)
    return np.array([[c, -s], [s, c]])


def wrap_pi(a: float) -> float:
    return (a + math.pi) % TAU - math.pi


@dataclass
class LineState:
    length: float            # path length l (wrap arc + free span)
    free: float              # free span |A - P|
    wrap: float              # wrap angle on the exit pulley (rad)
    depart: np.ndarray       # departure point P (3,) anchor frame
    u: np.ndarray            # unit vector P -> A (3,)
    lever: np.ndarray        # P - pod origin (3,)
    valid: bool


def line_state(m: Machine, pose, t: Tether, anchor=None) -> LineState:
    x, y, psi = pose
    R = rot(psi)
    zb = m.stock_thickness
    c_xy = np.array([x, y]) + R @ t.exit_xy
    c_z = zb + t.exit_z
    A = m.anchor_point(t) if anchor is None else np.asarray(anchor, dtype=float)
    r = m.exit_radius
    v = A[:2] - c_xy
    d = math.hypot(v[0], v[1])
    if d <= r * 1.0001:
        nan3 = np.full(3, np.nan)
        return LineState(math.nan, math.nan, math.nan, nan3, nan3, nan3, False)
    t_xy = math.sqrt(d * d - r * r)
    beta = math.atan2(v[1], v[0])
    s = t.wrap
    alpha_t = beta - s * math.atan2(t_xy, r)
    phi = wrap_pi(s * (alpha_t - (t.arrival + psi)))
    P = np.array([c_xy[0] + r * math.cos(alpha_t), c_xy[1] + r * math.sin(alpha_t), c_z])
    dz = A[2] - c_z
    free = math.sqrt(t_xy * t_xy + dz * dz)
    u = (A - P) / free
    lever = P - np.array([x, y, zb])
    valid = m.wrap_min <= phi <= m.wrap_max
    return LineState(r * phi + free, free, phi, P, u, lever, valid)


def line_states(m: Machine, pose, anchors=None):
    if anchors is None:
        return [line_state(m, pose, t) for t in m.tethers]
    return [line_state(m, pose, t, anchors[i]) for i, t in enumerate(m.tethers)]


def path_lengths(m: Machine, pose, anchors=None) -> np.ndarray:
    return np.array([s.length for s in line_states(m, pose, anchors)])


def structure_matrix(m: Machine, pose, states=None) -> np.ndarray:
    """6 x N matrix W: wrench on the pod (about its origin on the foot plane)
    per newton of tension. Rows: Fx Fy Fz Mx My Mz. Moments in N*mm."""
    states = states or line_states(m, pose)
    W = np.zeros((6, len(states)))
    for i, s in enumerate(states):
        W[:3, i] = s.u
        W[3:, i] = np.cross(s.lever, s.u)
    return W


PLANAR = [0, 1, 5]          # Fx, Fy, Mz
LEVELING = [0, 1, 5, 3, 4]  # + Mx, My (needs two decks)


def length_jacobian(m: Machine, pose, states=None) -> np.ndarray:
    """d l / d(x, y, psi), shape N x 3. Equals -W[PLANAR].T (virtual work)."""
    W = structure_matrix(m, pose, states)
    return -W[PLANAR].T


def forward_kinematics(m: Machine, lengths, guess=None, anchors=None, iters=30, tol=1e-9):
    """Least-squares pose (x, y, psi) that reproduces the given path lengths."""
    p = np.array(guess if guess is not None else [*m.sheet_center(), 0.0], dtype=float)
    lengths = np.asarray(lengths, dtype=float)
    for _ in range(iters):
        st = line_states(m, p, anchors)
        r = np.array([s.length for s in st]) - lengths
        J = -structure_matrix(m, p, st)[PLANAR].T
        J[:, 2] *= 1.0  # psi in rad, lengths in mm: scaled fine for GN
        dp, *_ = np.linalg.lstsq(J, -r, rcond=None)
        dp[2] = max(-0.2, min(0.2, dp[2]))        # yaw steps stay small
        p += dp
        p[2] = wrap_pi(p[2])
        if np.max(np.abs(dp[:2])) < tol and abs(dp[2]) < tol * 1e-3:
            break
    return p


# --------------------------------------------------------------------- winch
def helix_factor(m: Machine) -> float:
    """Line length per radian of drum rotation divided by drum radius: the
    line lies on a helix of pitch groove_pitch."""
    w = m.winch
    return math.sqrt(1.0 + (w.groove_pitch / (TAU * w.drum_radius)) ** 2)


def drum_payout(m: Machine, theta) -> np.ndarray:
    """External payout (mm of unstretched line) for drum angle theta (rad,
    0 = fully retracted).

    Reference winch = self-traversing drum (drum screws along a fixed lead
    screw with lead == groove pitch), so the departure point is fixed and
    payout is linear. For a fixed drum (fleet_distance > 0) the path change
    between drum and sense pulley is included."""
    w = m.winch
    theta = np.asarray(theta, dtype=float)
    q = w.drum_radius * helix_factor(m) * theta
    if w.fleet_distance > 0:
        s = w.groove_pitch * (theta / TAU - w.fleet_center_turns)
        s0 = w.groove_pitch * (-w.fleet_center_turns)
        D = w.fleet_distance
        q = q - (np.sqrt(D * D + s * s) - math.sqrt(D * D + s0 * s0))
    return q


def drum_angle(m: Machine, payout: float, theta0=None) -> float:
    """Inverse of drum_payout (Newton; monotonic for realistic geometry)."""
    w = m.winch
    k = w.drum_radius * helix_factor(m)
    th = payout / k if theta0 is None else theta0
    if w.fleet_distance <= 0:
        return float(th)
    D = w.fleet_distance
    for _ in range(20):
        s = w.groove_pitch * (th / TAU - w.fleet_center_turns)
        f = drum_payout(m, th) - payout
        df = k - s / math.sqrt(D * D + s * s) * w.groove_pitch / TAU
        step = f / df
        th -= step
        if abs(step) < 1e-12:
            break
    return float(th)


# ----------------------------------------------------- elastic line lengths
def unstretched(m: Machine, path_len, tension) -> np.ndarray:
    """Unstretched length of line between the drum tangent point and the
    anchor that has the given path length under the given tension."""
    return (m.internal_length + np.asarray(path_len)) / (1.0 + np.asarray(tension) / m.EA)


def stretched_path(m: Machine, unstretched_len, tension) -> np.ndarray:
    return np.asarray(unstretched_len) * (1.0 + np.asarray(tension) / m.EA) - m.internal_length


def line_stiffness(m: Machine, path_len) -> np.ndarray:
    """Axial stiffness (N/mm) of each line incl. the internal run."""
    return m.EA / (m.internal_length + np.asarray(path_len))
