"""Render the assembled machine in use: pod on a 4 x 8 sheet, corner posts,
lines. Uses cad/build/assembly_<variant>.step (run cad/build.py first).

    .venv/bin/python cad/render_scene.py [--variant pro]

Writes docs/images/scene_<variant>_wide.png and scene_<variant>_closeup.png.
"""
import argparse
import math
import sys
from pathlib import Path

import cadquery as cq
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))
sys.path.insert(0, str(ROOT / "cad"))

from opentether import kinematics as K  # noqa: E402
from opentether.config import load_machine  # noqa: E402
from opentether_cad import render as Rn  # noqa: E402
from opentether_cad.common import tessellate  # noqa: E402

WOOD = (0.86, 0.72, 0.50)
SPOIL = (0.55, 0.45, 0.35)
STEEL = (0.70, 0.70, 0.74)
ALU = (0.80, 0.80, 0.84)
POST = (0.85, 0.35, 0.35)


def mesh(shape, color, tol=0.8):
    v, t = tessellate(shape, tol, 0.6)
    return (v[t], color)


def box(x0, y0, z0, x1, y1, z1, color, n=24):
    """Box as a fine grid of triangles so the painter's sort works against
    the pod sitting on it."""
    xs, ys = np.linspace(x0, x1, n + 1), np.linspace(y0, y1, max(int(n * (y1 - y0) / (x1 - x0)), 2) + 1)
    tris = []
    for i in range(len(xs) - 1):
        for j in range(len(ys) - 1):
            a, b, c, d = [(xs[i], ys[j]), (xs[i + 1], ys[j]), (xs[i + 1], ys[j + 1]), (xs[i], ys[j + 1])]
            for z in (z1,):
                tris += [[(*a, z), (*b, z), (*c, z)], [(*a, z), (*c, z), (*d, z)]]
    for (p, q) in [((x0, y0), (x1, y0)), ((x1, y0), (x1, y1)), ((x1, y1), (x0, y1)), ((x0, y1), (x0, y0))]:
        tris += [[(*p, z0), (*q, z0), (*q, z1)], [(*p, z0), (*q, z1), (*p, z1)]]
    return (np.array(tris, float), color)


def cyl(x, y, z0, h, r, color):
    return mesh(cq.Workplane("XY").circle(r).extrude(h).translate((x, y, z0)), color, tol=0.5)


def bar(p0, p1, s, color):
    """Square bar of side s from p0 to p1 (xy plane, z from p0)."""
    p0, p1 = np.asarray(p0, float), np.asarray(p1, float)
    d = p1 - p0
    L = np.linalg.norm(d[:2])
    ang = np.degrees(np.arctan2(d[1], d[0]))
    w = (cq.Workplane("XY").box(L, s, s, centered=(False, True, False))
         .rotate((0, 0, 0), (0, 0, 1), ang).translate(tuple(p0)))
    return mesh(w, color, tol=2)


def pod_meshes(step_path, xy, z):
    shp = cq.importers.importStep(str(step_path))
    out = []
    # colour each solid by rough role using its bounding box
    for s in shp.solids().vals():
        bb = s.BoundingBox()
        c = (0.90, 0.50, 0.15)
        if bb.zlen > 150 and bb.xlen < 80 and bb.ylen < 80:
            c = (0.15, 0.35, 0.65)      # router body
        elif abs(bb.xlen - 42.3) < 1 or abs(bb.ylen - 42.3) < 1 or abs(bb.zlen - 42.3) < 1:
            c = (0.35, 0.35, 0.38)      # motors
        elif max(bb.xlen, bb.ylen, bb.zlen) < 25:
            c = (0.65, 0.65, 0.70)      # bearings, small hardware
        w = cq.Workplane("XY").add(s).translate((xy[0], xy[1], z))
        out.append(mesh(w, c, tol=1.0))
    return out


def scene(variant, pose_xy):
    m = load_machine(variant)
    t = m.stock_thickness
    so, ss = m.sheet_origin, m.sheet_size
    bg = [[box(so[0] - 60, so[1] - 60, -18, so[0] + ss[0] + 60, so[1] + ss[1] + 60, 0, SPOIL)],
          [box(so[0], so[1], 0, so[0] + ss[0], so[1] + ss[1], t, WOOD)]]
    posts = []
    corners = {"bl": so, "br": so + [ss[0], 0], "tr": so + ss, "tl": so + [0, ss[1]]}
    foot_r = 170.0
    mast_top = 175.0
    for c, a in m.anchors_xy.items():
        # 25 mm steel tube mast at the anchor
        posts.append(cyl(a[0], a[1], 0, mast_top, 12.5, STEEL))
        # three 2020 struts splaying down to feet on the table at 120 deg
        for k in range(3):
            ang = math.radians(90 + 120 * k)
            fx, fy = a[0] + foot_r * math.cos(ang), a[1] + foot_r * math.sin(ang)
            posts.append(bar((fx, fy, 0), (a[0], a[1], mast_top), 20, ALU))
        for lvl in m.anchor_height_above_stock.values():
            posts.append(cyl(a[0], a[1], t + lvl - 8, 16, 14, POST))
    pose = (pose_xy[0], pose_xy[1], 0.0)
    lines = []
    for s in K.line_states(m, pose):
        a = m.anchor_point(m.tethers[len(lines)])
        lines.append((np.array([s.depart, a]), dict(color=(0.95, 0.85, 0.1), lw=1.6)))
    pod = pod_meshes(ROOT / "cad" / "build" / f"assembly_{variant}.step", pose_xy, t)
    return m, bg, posts, pod, lines


def draw(layers, lines, path, azim, elev, size, title, xlim=None, ylim=None, pod_centre=None):
    """layers: drawn in order; the last layer is the pod. Lines that leave
    from the far side of the pod are drawn before it, the rest after."""
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(figsize=size)
    fig.patch.set_facecolor("white")
    M = Rn.view_matrix(azim, elev)
    cdepth = (np.asarray(pod_centre) @ M.T)[2]
    far = [ln for ln in lines if (ln[0][0] @ M.T)[2] < cdepth]
    near = [ln for ln in lines if (ln[0][0] @ M.T)[2] >= cdepth]

    z = [0]

    def plot(ls):
        z[0] += 1
        for pts, style in ls:
            pr = pts @ M.T
            ax.plot(pr[:, 0], pr[:, 1], zorder=z[0], **style)

    def layer(meshes):
        z[0] += 1
        Rn.render(meshes, None, azim=azim, elev=elev, ax=ax)
        ax.collections[-1].set_zorder(z[0])

    for lay in layers[:-1]:
        layer(lay)
    plot(far)
    layer(layers[-1])
    plot(near)
    if xlim:
        ax.set_xlim(*xlim)
        ax.set_ylim(*ylim)
    ax.set_title(title, fontsize=13)
    fig.tight_layout()
    fig.savefig(path, dpi=140)
    plt.close(fig)
    print("wrote", path)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--variant", default="pro")
    a = ap.parse_args()
    out = ROOT / "docs" / "images"
    m, bg, posts, pod, lines = scene(a.variant, (1250.0, 760.0))
    name = m.name
    pc = (1250.0, 760.0, 100.0)
    draw([*bg, posts, pod], lines, out / f"scene_{a.variant}_wide.png", azim=-62, elev=30, size=(16, 9),
         title=f"{name} set up on a 2440 x 1220 mm sheet (posts clamped to the spoilboard corners)",
         pod_centre=pc)
    # close-up: crop around the pod in projected coordinates
    M = Rn.view_matrix(-50, 22)
    c = np.array([1250.0, 760.0, 100.0]) @ M.T
    draw([*bg, posts, pod], lines, out / f"scene_{a.variant}_closeup.png", azim=-50, elev=22, size=(14, 9),
         title=f"{name}: pod on the stock, lines to the corner posts",
         xlim=(c[0] - 520, c[0] + 520), ylim=(c[1] - 300, c[1] + 370), pod_centre=pc)


if __name__ == "__main__":
    main()
