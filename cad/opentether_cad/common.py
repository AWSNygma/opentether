"""Geometry helpers shared by all subassemblies.

Convention: corner-module parts are modelled at the TR corner (all positive
coordinates, pod frame, lower-deck height). TR and BL use the "left" variant
(BL = TR rotated 180 deg about z); BR and TL use the mirrored "right" variant.
"""
from __future__ import annotations

import math

import cadquery as cq
import numpy as np

Vec = cq.Vector


# ------------------------------------------------------------------ primitives
def box(x0, x1, y0, y1, z0, z1) -> cq.Workplane:
    xa, xb = sorted((x0, x1))
    ya, yb = sorted((y0, y1))
    za, zb = sorted((z0, z1))
    return cq.Workplane("XY").box(xb - xa, yb - ya, zb - za, centered=False).translate((xa, ya, za))


def cyl(r, length, centre=(0, 0, 0), axis="z") -> cq.Workplane:
    """Cylinder centred on `centre` along a principal axis."""
    s = cq.Solid.makeCylinder(r, length, Vec(0, 0, -length / 2), Vec(0, 0, 1))
    w = cq.Workplane("XY").add(s)
    if axis == "x":
        w = w.rotate((0, 0, 0), (0, 1, 0), 90)
    elif axis == "y":
        w = w.rotate((0, 0, 0), (1, 0, 0), 90)
    return w.translate(centre)


def cyl_between(r, z0, z1, x=0.0, y=0.0) -> cq.Workplane:
    return cyl(r, abs(z1 - z0), (x, y, (z0 + z1) / 2), "z")


def ycyl(r, y0, y1, x, z) -> cq.Workplane:
    return cyl(r, abs(y1 - y0), (x, (y0 + y1) / 2, z), "y")


def xcyl(r, x0, x1, y, z) -> cq.Workplane:
    return cyl(r, abs(x1 - x0), ((x0 + x1) / 2, y, z), "x")


def tube(ro, ri, length, centre=(0, 0, 0), axis="z") -> cq.Workplane:
    return cyl(ro, length, centre, axis).cut(cyl(ri, length + 2, centre, axis))


def hexprism(across_corners, length, centre=(0, 0, 0), axis="z") -> cq.Workplane:
    w = cq.Workplane("XY").polygon(6, across_corners).extrude(length).translate((0, 0, -length / 2))
    if axis == "x":
        w = w.rotate((0, 0, 0), (0, 1, 0), 90)
    elif axis == "y":
        w = w.rotate((0, 0, 0), (1, 0, 0), 90)
    return w.translate(centre)


def slot_z(x0, y0, x1, y1, w, z0, z1) -> cq.Workplane:
    """Vertical-axis obround slot between two centre points."""
    L = math.hypot(x1 - x0, y1 - y0)
    ang = math.degrees(math.atan2(y1 - y0, x1 - x0))
    s = cq.Workplane("XY").slot2D(L + w, w).extrude(abs(z1 - z0))
    return s.rotate((0, 0, 0), (0, 0, 1), ang).translate(((x0 + x1) / 2, (y0 + y1) / 2, min(z0, z1)))


def slot_y(xa, za, xb, zb, w, y0, y1) -> cq.Workplane:
    """Obround slot whose axis is parallel to y (lies in the xz plane)."""
    L = math.hypot(xb - xa, zb - za)
    ang = math.degrees(math.atan2(zb - za, xb - xa))
    s = cq.Workplane("XZ").slot2D(L + w, w).extrude(-(abs(y1 - y0)))  # XZ normal is -y
    s = s.rotate((0, 0, 0), (0, 1, 0), -ang)
    return s.translate(((xa + xb) / 2, min(y0, y1), (za + zb) / 2))


def union_all(items):
    items = [i for i in items if i is not None]
    out = items[0]
    for i in items[1:]:
        out = out.union(i)
    return out


def cut_all(base, items):
    for i in items:
        if i is not None:
            base = base.cut(i)
    return base


def mirror_x(w: cq.Workplane) -> cq.Workplane:
    """Mirror across the plane x = 0."""
    return w.mirror("YZ")


def mirror_y(w: cq.Workplane) -> cq.Workplane:
    return w.mirror("XZ")


def rot180(w: cq.Workplane) -> cq.Workplane:
    return w.rotate((0, 0, 0), (0, 0, 1), 180)


# corner placement of a TR-modelled part
def place_corner(w: cq.Workplane, corner: str, right_variant_given: bool = False) -> cq.Workplane:
    """Place geometry modelled at TR into `corner`.

    If `right_variant_given`, `w` is already the right-hand (mirrored) part
    in its BR pose."""
    if corner == "tr":
        return w
    if corner == "bl":
        return rot180(w)
    if corner == "br":
        return mirror_y(w)
    if corner == "tl":
        return mirror_x(w)
    raise ValueError(corner)


CORNER_SIGN = {"bl": (-1, -1), "br": (1, -1), "tr": (1, 1), "tl": (-1, 1)}


# ------------------------------------------------------------------ gears
def involute_gear_profile(module: float, teeth: int, pressure_deg: float = 20.0,
                          clearance: float = 0.25, backlash: float = 0.1, pts: int = 6, addendum: float = 1.0):
    """2D point list of an external involute spur gear (counter-clockwise)."""
    m, z = module, teeth
    a = math.radians(pressure_deg)
    rp = m * z / 2
    rb = rp * math.cos(a)
    ra = rp + addendum * m
    rf = max(rp - (1 + clearance) * m, 0.5)

    def inv(t):
        return math.tan(t) - t

    # half tooth angular thickness at the pitch circle
    half_t = (math.pi / (2 * z)) - backlash / (2 * rp)
    pitch_ang = 2 * math.pi / z
    r0 = max(rb, rf)
    flank = []                                   # root -> tip, (r, half angle)
    if rf < rb:
        flank.append((rf, half_t + inv(a)))
    for i in range(pts + 1):
        r = r0 + (ra - r0) * i / pts
        t = math.acos(min(rb / r, 1.0))
        flank.append((r, half_t + inv(a) - inv(t)))
    amax = flank[0][1]
    out = []
    for k in range(z):
        c = pitch_ang * k
        for r, ang in flank:                     # right flank, angle increasing
            out.append((r * math.cos(c - ang), r * math.sin(c - ang)))
        for r, ang in reversed(flank):           # left flank
            out.append((r * math.cos(c + ang), r * math.sin(c + ang)))
        a0, a1 = c + amax, c + pitch_ang - amax  # root arc to the next tooth
        for j in range(1, 3):
            aa = a0 + (a1 - a0) * j / 3
            out.append((rf * math.cos(aa), rf * math.sin(aa)))
    # remove near-duplicates
    clean = [out[0]]
    for p in out[1:]:
        if math.hypot(p[0] - clean[-1][0], p[1] - clean[-1][1]) > 1e-3:
            clean.append(p)
    return clean


def spur_gear(module, teeth, face, bore=None, fast=False, addendum=1.0) -> cq.Workplane:
    """Spur gear, axis z, from z=0 to z=face."""
    if fast:
        g = cq.Workplane("XY").circle(module * teeth / 2 - 0.1).extrude(face)   # pitch-circle blank
    else:
        pts = involute_gear_profile(module, teeth, addendum=addendum)
        g = cq.Workplane("XY").polyline(pts).close().extrude(face)
    if bore:
        g = g.cut(cyl(bore / 2, face + 2, (0, 0, face / 2)))
    return g


# ------------------------------------------------------------------ meshes
def tessellate(shape, tol=0.4, ang=0.5):
    """Return (vertices (n,3), triangles (m,3)) for a Workplane/Shape."""
    if isinstance(shape, cq.Workplane):
        objs = [o for o in shape.vals() if isinstance(o, cq.Shape)]
        shape = cq.Compound.makeCompound(objs) if len(objs) != 1 else objs[0]
    verts, tris = shape.tessellate(tol, ang)
    v = np.array([(p.x, p.y, p.z) for p in verts], dtype=float)
    t = np.array(tris, dtype=np.int64).reshape(-1, 3)
    return v, t


def solid_of(w) -> cq.Shape:
    if isinstance(w, cq.Workplane):
        objs = [o for o in w.vals() if isinstance(o, cq.Shape)]
        if len(objs) == 1:
            return objs[0]
        return cq.Compound.makeCompound(objs)
    return w


def bbox_dims(w):
    bb = solid_of(w).BoundingBox()
    return (bb.xlen, bb.ylen, bb.zlen)


# ------------------------------------------------------------------ belts
def convex_hull_2d(pts):
    """Monotone-chain convex hull of 2D points -> CCW list."""
    pts = sorted(set((round(float(a), 6), round(float(b), 6)) for a, b in pts))

    def cross(o, a, b):
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])
    lo, up = [], []
    for q in pts:
        while len(lo) >= 2 and cross(lo[-2], lo[-1], q) <= 0:
            lo.pop()
        lo.append(q)
    for q in reversed(pts):
        while len(up) >= 2 and cross(up[-2], up[-1], q) <= 0:
            up.pop()
        up.append(q)
    return lo[:-1] + up[:-1]


def belt_loop_y(circles, back, inner, y0, y1, n=144) -> cq.Workplane:
    """Open-belt loop around pulleys whose axes are parallel to y.
    circles: [(x, z, pitch_r), ...] (convex arrangement). The belt solid spans
    pitch_r - inner .. pitch_r + back radially and y0..y1 axially."""
    def hull(dr):
        a = np.linspace(0.0, 2 * math.pi, n, endpoint=False)
        pts = []
        for cx, cz, r in circles:
            pts += list(zip(cx + (r + dr) * np.cos(a), cz + (r + dr) * np.sin(a)))
        return convex_hull_2d(pts)

    def prism(poly, ya, yb):
        # XZ workplane: local (x, y) = global (x, z), normal -y
        return cq.Workplane("XZ").polyline(poly).close().extrude(-(yb - ya)).translate((0, ya, 0))
    return prism(hull(back), y0, y1).cut(prism(hull(-inner), y0 - 1, y1 + 1))
