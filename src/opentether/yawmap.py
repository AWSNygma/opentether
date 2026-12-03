"""Yaw redundancy map.

The bit sits on the pod's yaw axis, so the pod may rotate without moving the
cut. Near the corners a small yaw keeps every line inside [t_min, t_max]
where yaw = 0 would not. We precompute psi(x, y) on a coarse grid (anchor
frame), smooth it, and the firmware interpolates it bilinearly.
"""
from __future__ import annotations

import json
import math
from dataclasses import dataclass

import numpy as np

from .config import Machine

# workspace (scipy LP) is imported inside build_yaw_map: loading and
# evaluating a yaw map must work on the numpy-only Klipper host.


@dataclass
class YawMap:
    x0: float
    y0: float
    dx: float
    dy: float
    psi: np.ndarray  # [ny, nx] radians

    def __call__(self, x, y):
        ny, nx = self.psi.shape
        fx = np.clip((x - self.x0) / self.dx, 0, nx - 1 - 1e-9)
        fy = np.clip((y - self.y0) / self.dy, 0, ny - 1 - 1e-9)
        i, j = int(fx), int(fy)
        tx, ty = fx - i, fy - j
        p = self.psi
        return float((1 - ty) * ((1 - tx) * p[j, i] + tx * p[j, i + 1])
                     + ty * ((1 - tx) * p[j + 1, i] + tx * p[j + 1, i + 1]))

    def to_json(self):
        return {"x0": self.x0, "y0": self.y0, "dx": self.dx, "dy": self.dy,
                "nx": self.psi.shape[1], "ny": self.psi.shape[0],
                "psi_rad": [round(float(v), 7) for v in self.psi.ravel()]}

    @classmethod
    def from_json(cls, d):
        return cls(d["x0"], d["y0"], d["dx"], d["dy"],
                   np.array(d["psi_rad"], float).reshape(d["ny"], d["nx"]))

    def save(self, path):
        with open(path, "w") as fh:
            json.dump(self.to_json(), fh)


def zero_map(m: Machine, step=100.0):
    xs, ys = _grid(m, step)
    return YawMap(xs[0], ys[0], step, step, np.zeros((len(ys), len(xs))))


def _grid(m: Machine, step):
    a = np.array(list(m.anchors_xy.values()))
    lo, hi = a.min(0), a.max(0)
    xs = np.arange(lo[0], hi[0] + step / 2, step)
    ys = np.arange(lo[1], hi[1] + step / 2, step)
    return xs, ys


def build_yaw_map(m: Machine, step=100.0, tau_req=6.0, limit_deg=12.0, res_deg=0.25,
                  smooth=1.0):
    """Smallest |psi| giving tension margin >= tau_req at each node (else the
    psi with the best margin), then Gaussian smoothing of `smooth` cells.
    Needs scipy (LP)."""
    from .workspace import tension_margin

    xs, ys = _grid(m, step)
    cands = np.radians(np.arange(-limit_deg, limit_deg + 1e-9, res_deg))
    order = np.argsort(np.abs(cands), kind="stable")
    psi = np.zeros((len(ys), len(xs)))
    for j, y in enumerate(ys):
        for i, x in enumerate(xs):
            best, best_tau = 0.0, -math.inf
            for k in order:
                tau, _ = tension_margin(m, (x, y, cands[k]))
                if tau >= tau_req:
                    best = cands[k]
                    best_tau = tau
                    break
                if tau > best_tau:
                    best, best_tau = cands[k], tau
            psi[j, i] = best if math.isfinite(best_tau) else 0.0
    if smooth > 0:
        psi = _gauss(psi, smooth)
    return YawMap(xs[0], ys[0], step, step, psi)


def _gauss(a, sigma):
    r = int(math.ceil(3 * sigma))
    k = np.exp(-0.5 * (np.arange(-r, r + 1) / sigma) ** 2)
    k /= k.sum()
    pad = np.pad(a, r, mode="edge")
    tmp = np.apply_along_axis(lambda v: np.convolve(v, k, mode="valid"), 1, pad)
    return np.apply_along_axis(lambda v: np.convolve(v, k, mode="valid"), 0, tmp)
