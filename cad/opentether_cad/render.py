"""Simple shaded renders (painter's algorithm on tessellated meshes) with
matplotlib, plus 2D layout drawings."""
from __future__ import annotations

import math

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.collections import PolyCollection
import numpy as np

from . import params as P
from .common import tessellate

GROUP_COLORS = {"pod": (0.90, 0.50, 0.15), "winch": (0.20, 0.50, 0.90), "zaxis": (0.25, 0.70, 0.35),
                "hardware": (0.62, 0.62, 0.66), "posts": (0.85, 0.35, 0.35), "tools": (0.6, 0.4, 0.8)}


def view_matrix(azim_deg, elev_deg):
    a, e = math.radians(azim_deg), math.radians(elev_deg)
    # camera looks along -d
    d = np.array([math.cos(e) * math.cos(a), math.cos(e) * math.sin(a), math.sin(e)])
    up = np.array([0, 0, 1.0])
    right = np.cross(up, d)
    if np.linalg.norm(right) < 1e-6:
        right = np.array([1.0, 0, 0])
    right /= np.linalg.norm(right)
    upv = np.cross(d, right)
    return np.vstack([right, upv, d])


def mesh_items(items, tol=0.6):
    """items: list of (Workplane, rgb) -> list of (tris (n,3,3), rgb)."""
    out = []
    for w, c in items:
        v, t = tessellate(w, tol, 0.6)
        if len(t):
            out.append((v[t], c))
    return out


def render(meshes, path, azim=-60, elev=28, title=None, size=(10, 8), lines=None, xlim=None, ylim=None,
           light=(0.3, -0.5, 0.8), dpi=130, ax=None, alpha=1.0):
    M = view_matrix(azim, elev)
    polys, cols, depth = [], [], []
    L = np.array(light, float)
    L /= np.linalg.norm(L)
    for tris, c in meshes:
        n = np.cross(tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0])
        nn = np.linalg.norm(n, axis=1)
        ok = nn > 1e-12
        tris, n, nn = tris[ok], n[ok], nn[ok]
        n = n / nn[:, None]
        facing = n @ M[2]
        keep = facing > -1e-3 if elev != 90 else np.ones(len(n), bool)
        tris, n = tris[keep], n[keep]
        shade = 0.35 + 0.65 * np.clip(np.abs(n @ L), 0, 1)
        proj = tris @ M.T
        polys.append(proj[:, :, :2])
        depth.append(proj[:, :, 2].mean(axis=1))
        cols.append(np.clip(np.array(c)[None, :] * shade[:, None], 0, 1))
    polys = np.concatenate(polys)
    depth = np.concatenate(depth)
    cols = np.concatenate(cols)
    order = np.argsort(depth)
    own = ax is None
    if own:
        fig, ax = plt.subplots(figsize=size)
    pc = PolyCollection(polys[order], facecolors=cols[order], edgecolors=cols[order], linewidths=0.25, alpha=alpha)
    ax.add_collection(pc)
    if lines:
        for pts, style in lines:
            pr = np.asarray(pts) @ M.T
            ax.plot(pr[:, 0], pr[:, 1], **style)
    ax.set_aspect("equal")
    if xlim:
        ax.set_xlim(*xlim)
        ax.set_ylim(*ylim)
    else:
        ax.autoscale_view()
    ax.axis("off")
    if title:
        ax.set_title(title)
    if own:
        ax.figure.tight_layout()
        if path is not None:
            ax.figure.savefig(path, dpi=dpi)
            plt.close(ax.figure)
    return ax
