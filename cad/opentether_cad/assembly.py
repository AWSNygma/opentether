"""Assembled pod: part instances, hardware placeholders, line paths and
as-modeled geometry."""
from __future__ import annotations

import math
from dataclasses import dataclass

import cadquery as cq
import numpy as np

from . import params as P
from . import parts as R, winch as W, zaxis as Z, covers as C
from .common import place_corner, CORNER_SIGN, solid_of


@dataclass
class Inst:
    name: str
    group: str
    wp: cq.Workplane
    printed: bool
    mass: float = 0.0          # kg (hardware); printed mass computed from volume
    moving: bool = False


def build_parts(p, fast=False, names=None, log=print):
    out = {}
    for part in R.registry(p):
        if names and part.name not in names:
            continue
        out[part.name] = (part, part.build(p, fast))
    return out


def instances(p, built, stroke=0.0, hardware=True, include_moving=True):
    """All pod instances. `built` from build_parts (must include placed parts)."""
    inst = []
    for name, (part, wp) in built.items():
        if part.place is None or part.group in ("posts", "tools", "alt"):
            continue
        if part.qty(p) == 0:
            continue
        moving = name in ("z_carriage", "crossline_holder")
        placed = part.place(p, wp)
        for w in placed:
            if moving:
                w = w.translate((0, 0, stroke))
                if not include_moving:
                    continue
            inst.append(Inst(name, part.group, w, True, 0.0, moving))
    if hardware:
        for name, s, m in R.winch_hardware_instances(p):
            inst.append(Inst(name, "hardware", s, False, m))
        for name, s, m in Z.hardware(p, stroke):
            mv = name in ("lm8uu", "t8_nut", "router")
            if mv and not include_moving:
                continue
            inst.append(Inst(name, "hardware", s, False, m, mv))
    return inst


# ---------------------------------------------------------------- line geometry
def tangent_dir(a, ra, sa, b, rb, sb):
    """Unit direction of the string segment from circle a to circle b in 2D.
    s = +1: circle on the left of travel, -1: on the right, ra = 0 for a point."""
    d = np.asarray(b, float) - np.asarray(a, float)
    D = np.linalg.norm(d)
    k = sb * rb - sa * ra
    phi = math.atan2(d[1], d[0])
    th = phi - math.asin(max(-1.0, min(1.0, k / D)))
    return np.array([math.cos(th), math.sin(th)])


def string_path(nodes):
    """nodes: list of (centre(2,), r, side). Returns (length, polyline points)."""
    segs = []
    for (a, ra, sa), (b, rb, sb) in zip(nodes[:-1], nodes[1:]):
        u = tangent_dir(a, ra, sa, b, rb, sb)
        n = np.array([-u[1], u[0]])
        pa = np.asarray(a) - sa * ra * n
        pb = np.asarray(b) - sb * rb * n
        segs.append((pa, pb, u))
    total = 0.0
    pts = [segs[0][0]]
    for i, (pa, pb, u) in enumerate(segs):
        total += float(np.linalg.norm(pb - pa))
        pts.append(pb)
        if i + 1 < len(segs):
            c, r, s = nodes[i + 1]
            u2 = segs[i + 1][2]
            ang = abs(math.atan2(u[0] * u2[1] - u[1] * u2[0], u @ u2))
            total += r * ang
            # arc points
            c = np.asarray(c)
            a0 = math.atan2(*(pb - c)[::-1])
            a1 = math.atan2(*(segs[i + 1][0] - c)[::-1])
            da = (a1 - a0 + math.pi) % (2 * math.pi) - math.pi
            for t in np.linspace(0, 1, 6)[1:]:
                pts.append(c + r * np.array([math.cos(a0 + da * t), math.sin(a0 + da * t)]))
    return total, np.array(pts)


def measured_module_geometry(p, built=None):
    """Measure the TR lower-deck line route from the modelled solids."""
    def centre(w):
        bb = solid_of(w).BoundingBox()
        return np.array([(bb.xmin + bb.xmax) / 2, (bb.ymin + bb.ymax) / 2, (bb.zmin + bb.zmax) / 2]), bb

    def axis(w, r, tol=0.05):
        """Average centre of the circular edges of radius r (measured axis)."""
        cs = []
        for e in solid_of(w).Edges():
            if e.geomType() == "CIRCLE" and abs(e.radius() - r) < tol:
                c = e.arcCenter()
                cs.append([c.x, c.y, c.z])
        return np.mean(cs, axis=0) if cs else centre(w)[0]

    def get(name, fn):
        if built and name in built:
            return built[name][1]
        return fn()
    drum = get("winch_drum_l", lambda: W.drum(p, fast=True))
    dc, dbb = centre(drum)
    # drum axis = centre of the flange bounding box in x/z (pins only on the gear side in y)
    da = axis(drum, p.flange_r)
    drum_xz = np.array([da[0], da[2]])
    r1 = get("sensor_roller_fixed", lambda: W.roller_sleeve(p, "fixed"))
    rc = get("sensor_roller_centre", lambda: W.roller_sleeve(p, "centre"))
    c1 = axis(r1, p.sr_sleeve_r)
    cc = axis(rc, p.sr_sleeve_r)
    L = W.layout(p)
    c3 = c1 + np.array([L["sr"][2][0] - L["sr"][0][0], 0, 0])
    pul = get("exit_pulley", lambda: W.exit_pulley(p))
    pc = axis(pul, p.exit_r + 2.0)
    fair = W.fairlead_positions(p)
    rl = p.sr_line_r
    nodes = [(drum_xz, p.drum_r_line, +1), (c1[[0, 2]], rl, -1), (cc[[0, 2]], rl, +1),
             (c3[[0, 2]], rl, -1), (np.array([fair[0][0], pc[2]]), 0.0, 0)]
    l_sensor, pts = string_path(nodes)
    # fairlead -> arrival point on the exit pulley (straight, along y = run_y)
    arrival = np.array([pc[0], pc[1] - p.exit_r])
    l_tail = arrival[0] - fair[0][0]
    return dict(drum_axis_xz=drum_xz.tolist(), departure_x=float(pts[0][0]), departure_z=float(pts[0][1]),
                roller_axes_xz=[c1[[0, 2]].tolist(), cc[[0, 2]].tolist(), c3[[0, 2]].tolist()],
                fairlead_x=fair[0][0], exit_pulley_centre=pc.tolist(), exit_height=float(pc[2]),
                fleet_distance=0.0,     # self-traversing drum: departure fixed, kinematic fleet = 0
                drum_setback=float(fair[0][0] - pts[0][0]),   # physical drum-axis -> fairlead x gap
                internal_length=float(l_sensor + l_tail), path_xz=pts.tolist(),
                arrival=arrival.tolist())


def line_paths_3d(p, geo=None):
    """Internal line path (drum -> arrival) for every tether, pod frame, 3D."""
    geo = geo or measured_module_geometry(p)
    lo = p.levels[p.decks[0]]
    out = {}
    pts = np.array(geo["path_xz"])
    for t in p.tethers:
        sx, sy = CORNER_SIGN[t["corner"]]
        dz = p.levels[t["level"]] - lo
        xs = list(pts[:, 0]) + [geo["arrival"][0]]
        zs = list(pts[:, 1]) + [pts[-1, 1]]
        ys = [p.run_y] * len(xs)
        out[t["name"]] = np.array([[sx * x, sy * y, z + dz] for x, y, z in zip(xs, ys, zs)])
    return out


def departure(p, tether, wrap_deg, centre=None, z=None):
    """Exit-pulley departure point and direction for a wrap angle (kinematics.md)."""
    c = np.asarray(centre if centre is not None else tether["exit"], float)
    s = int(tether["wrap"])
    a = math.radians(tether["arrival_deg"]) + s * math.radians(wrap_deg)
    r = p.exit_r
    P0 = c + r * np.array([math.cos(a), math.sin(a)])
    d = s * np.array([-math.sin(a), math.cos(a)])
    z = p.levels[tether["level"]] if z is None else z
    return np.array([P0[0], P0[1], z]), np.array([d[0], d[1], 0.0])


def to_assembly(p, insts, name="opentether"):
    colors = {"pod": (0.85, 0.45, 0.10), "winch": (0.15, 0.45, 0.85), "zaxis": (0.2, 0.7, 0.3),
              "hardware": (0.55, 0.55, 0.58)}
    asm = cq.Assembly(name=name)
    count = {}
    for i in insts:
        count[i.name] = count.get(i.name, 0) + 1
        c = colors.get(i.group, (0.7, 0.7, 0.7))
        if i.name == "router":
            c = (0.1, 0.3, 0.6)
        asm.add(i.wp, name=f"{i.name}_{count[i.name]}", color=cq.Color(*c, 1.0))
    return asm
