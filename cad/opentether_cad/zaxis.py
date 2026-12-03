"""Z axis: rods + LM8UU carriage with router clamp, T8 nut mount, rod
holders, Z top plate (NEMA17, rod clamps, end stop), router adapters.
Pod frame; the carriage is modelled at stroke 0 (lowest)."""
from __future__ import annotations

import math

import cadquery as cq

from . import params as P
from .common import box, cyl, cyl_between, ycyl, xcyl, tube, hexprism, union_all, slot_z


CROSSLINE_ANG = 60.0
CROSSLINE_R = 47.0


def carriage(p, clamp_d=None, stroke=0.0) -> cq.Workplane:
    d = clamp_d or p.router_d
    z0 = p.carriage_z0 + stroke
    h = p.carriage_h
    z1 = z0 + h
    rx = p.z_rod_x
    ring_o = d / 2 + 8.0
    c = cyl_between(ring_o, z0, z1)
    # LM8UU housings (2 bearings per rod)
    for sx in (-1, 1):
        c = c.union(cyl_between(11.5, z0, z1, sx * rx))
        c = c.union(box(sx * (ring_o - 4), sx * rx, -9, 9, z0, z1))
    # clamp ears (split on -y)
    c = c.union(box(-11, 11, -(ring_o + 12), -(ring_o - 4), z0, z1))
    # lead-screw nut arm (left bay)
    sxs, sys_ = p.z_screw_xy
    c = c.union(box(sxs, -rx, -14, 14, z0, z0 + 10))
    c = c.union(cyl_between(14, z0, z0 + 10, sxs, sys_))
    c = c.union(box(sxs + 10, -rx - 8, -2, 2, z0 + 10, z0 + 30))       # gusset
    # end-stop flag (right side, top)
    c = c.union(box(rx + 9, rx + 24, -11, -5, z1 - 6, z1 + 3))
    # ---- cuts
    c = c.cut(cyl_between(d / 2 + 0.15, z0 - 1, z1 + 1))
    c = c.cut(box(-1.25, 1.25, -(ring_o + 13), -(d / 2 - 1), z0 - 1, z1 + 1))   # clamp slit
    for zz in (z0 + 12, z1 - 12):
        c = c.cut(xcyl(P.CLR["M5"] / 2, -12, 12, -(ring_o + 5), zz))
        c = c.cut(hexprism(P.NUT["M5"], 6, (8.5, -(ring_o + 5), zz), "x"))
        c = c.cut(xcyl(4.8, -13, -7.5, -(ring_o + 5), zz))
    for sx in (-1, 1):
        x = sx * rx
        c = c.cut(cyl_between(P.LM8UU["od"] / 2 + 0.05, z0 - 1, z1 + 1, x))
        c = c.cut(box(x - 0.75 if sx > 0 else x - 13, x + 13 if sx > 0 else x + 0.75, -0.75, 0.75, z0 - 1, z1 + 1).intersect(
            box(x + sx * 4, x + sx * 13, -1, 1, z0 - 1, z1 + 1)))
        # zip-tie / M3 pinch across the housing slot
        for zz in (z0 + 12, z1 - 12):
            c = c.cut(ycyl(1.7, -12, 12, x + sx * 9.5, zz))
    # T8 nut: body hole + 4 M3 on PCD 16 (inserts)
    c = c.cut(cyl_between(P.T8NUT["body_d"] / 2 + 0.2, z0 - 1, z0 + 11, sxs, sys_))
    for k in range(4):
        a = math.radians(45 + 90 * k)
        r = P.T8NUT["hole_pcd"] / 2
        c = c.cut(cyl_between(P.INSERT["M3"] / 2, z0 - 1, z0 + 8, sxs + r * math.cos(a), sys_ + r * math.sin(a)))
    # dust-shoe / tool interface: 3 M4 inserts in the ring bottom, cross-line laser tab inserts
    for a in (90, 210, 330):
        r = d / 2 + 4
        c = c.cut(cyl_between(P.INSERT["M4"] / 2, z0 - 1, z0 + 8, r * math.cos(math.radians(a)), r * math.sin(math.radians(a))))
    # cross-line laser holder insert (ring bottom)
    a = math.radians(CROSSLINE_ANG)
    c = c.cut(cyl_between(P.INSERT["M4"] / 2, z0 - 1, z0 + 8, (d / 2 + 4) * math.cos(a), (d / 2 + 4) * math.sin(a)))
    return c


def router_adapter(p, inner_d=52.0) -> cq.Workplane:
    """Split sleeve: outer = clamp diameter, inner = tool diameter."""
    d = p.router_d
    h = p.carriage_h - 2
    a = tube(d / 2 - 0.15, inner_d / 2 + 0.15, h, (0, 0, h / 2))
    a = a.union(tube(d / 2 + 4, inner_d / 2 + 0.15, 2.5, (0, 0, h + 1.25)))    # top lip
    a = a.cut(box(-1, 1, -d, 0, -1, h + 5))
    return a


def rod_holder_bottom(p) -> cq.Workplane:
    z1 = p.base_z[1]
    rx = p.z_rod_x
    h = box(rx - 14, rx + 14, -40, 40, z1, z1 + 14)
    h = h.union(cyl_between(10, z1, z1 + 22, rx, 0))
    h = h.cut(cyl_between(P.Z_ROD["d"] / 2 + 0.1, p.z_rod_bottom, z1 + 23, rx, 0))
    h = h.cut(box(rx - 0.75, rx + 12, -0.75, 0.75, z1 + 8, z1 + 23))
    h = h.cut(ycyl(1.7, -12, 12, rx + 7, z1 + 17))
    # v0.2 belt drive: the drum motors sit low over the holder wings (|y| >= 14.5);
    # lower the wings under the motor zone and sink the M4 heads.
    from .winch import motor_zone_x, motor_zone_z
    xm0, xm1 = motor_zone_x(p)
    zz0 = motor_zone_z(p)[0]
    seat = z1 + 10
    if zz0 < z1 + 14:
        for sy in (-1, 1):
            h = h.cut(box(xm0, xm1, sy * 13.5, sy * 41, zz0, z1 + 15))
        seat = min(seat, zz0 - 4.5)
    for x in (rx - 10, rx + 10):
        for y in (-34, 34):
            h = h.cut(cyl_between(P.CLR["M4"] / 2, z1 - 1, z1 + 15, x, y))
            h = h.cut(cyl_between(4.0, seat, z1 + 15, x, y))
    # lightening slot over the dust duct
    h = h.cut(box(rx - 8, rx + 8, -24, 24, z1 - 1, z1 + 5))
    return h


def screw_bearing_holder(p) -> cq.Workplane:
    """Bottom 608 support for the T8 lead screw (left bay)."""
    z1 = p.base_z[1]
    sx, sy = p.z_screw_xy
    h = box(sx - 18, sx + 18, sy - 14, sy + 14, z1, z1 + 10).union(cyl_between(15, z1, z1 + 12, sx, sy))
    # v0.2: flats on the boss where the left-hand drum motors pass (|y| >= 14)
    from .winch import motor_zone_x, motor_zone_z
    xm0, xm1 = motor_zone_x(p)
    zz0 = motor_zone_z(p)[0]
    for s_ in (-1, 1):
        h = h.cut(box(-xm1, -xm0, sy + s_ * 14.0, sy + s_ * 16.0, zz0, z1 + 13))
    h = h.cut(cyl_between(P.B608["od"] / 2 + P.PRESS / 2, z1 + 12 - P.B608["w"], z1 + 13, sx, sy))
    h = h.cut(cyl_between(5, z1 - 1, z1 + 13, sx, sy))
    for x in (sx - 12, sx + 12):
        for y in (sy - 9, sy + 9):
            h = h.cut(cyl_between(P.CLR["M4"] / 2, z1 - 1, z1 + 11, x, y))
    return h


def top_plate_half(p, side="left") -> cq.Workplane:
    """Z top plate, split at x = 0. side='left' carries the Z motor."""
    za, zb = p.z_top_z
    s = -1 if side == "left" else 1
    hy = 70.0
    x_out = 138.0
    t = box(0, s * x_out, -hy, hy, za, zb)
    rx = p.z_rod_x
    # rod clamp boss (below the plate)
    t = t.union(cyl_between(10, p.z_rod_top - 10, za, s * rx, 0))
    t = t.union(box(s * rx - 6, s * rx + 6, 0, 22, p.z_rod_top - 10, za))
    t = t.cut(cyl_between(P.Z_ROD["d"] / 2 + 0.1, p.z_rod_top - 11, p.z_rod_top, s * rx, 0))
    t = t.cut(box(s * rx - 0.75, s * rx + 0.75, 0, 23, p.z_rod_top - 11, za - 1))
    t = t.cut(xcyl(1.7, s * rx - 7, s * rx + 7, 15, p.z_rod_top - 5))
    # ribs under the plate
    for y in (-48, 48):
        t = t.union(box(s * 44, s * (x_out - 4), y - 1.2, y + 1.2, za - 8, za))
    # router opening (cap 72 + clearance)
    t = t.cut(cyl_between(43, za - 20, zb + 1))
    # tie rods / frame holes
    from .frame import tie_rods
    for x, y in tie_rods(p):
        for sy in (-1, 1):
            if abs(y) <= hy:
                t = t.cut(cyl_between(P.CLR["M4"] / 2, za - 9, zb + 1, s * x, sy * y))
    # joint: M4 through the joint flanges at x = 0
    t = t.union(box(0, s * 8, -54, 54, za - 10, za))
    t = t.cut(cyl_between(43, za - 20, zb + 1))
    for y in (-55, 55):
        t = t.cut(xcyl(P.CLR["M4"] / 2, -9, 9, y, za - 5))
    # handle feet inserts at (0, +-60)
    for y in (-60, 60):
        for dx in (6.0,):
            t = t.cut(cyl_between(P.INSERT["M4"] / 2, za - 1, zb + 1, s * dx, y))
    if side == "left":
        sx, sy = p.z_screw_xy
        t = t.cut(cyl_between(P.NEMA17["boss_d"] / 2 + 0.3, za - 9, zb + 1, sx, sy))
        hp = P.NEMA17["hole_pitch"] / 2
        for ex in (-hp, hp):
            for ey in (-hp, hp):
                t = t.cut(cyl_between(P.CLR["M3"] / 2, za - 9, zb + 1, sx + ex, sy + ey))
                t = t.cut(cyl_between(3.2, za - 9, za + 3, sx + ex, sy + ey))
    else:
        # end-stop microswitch mount pad (two M2 holes 9.5 apart)
        t = t.union(box(rx + 8, rx + 30, -22, -18.4, za - 10, za))
        for x in (rx + 14, rx + 23.5):
            t = t.cut(ycyl(1.0, -23, -17, x, za - 5))
    return t


def top_plate_bottom_holes(p):
    return []


def endstop_flag_z(p):
    return p.carriage_z0 + p.carriage_h + 3.0


def hardware(p, stroke=0.0):
    """Placeholder solids for rods, LM8UU, T8 screw, Z motor, router."""
    out = []
    rx = p.z_rod_x
    for sx in (-1, 1):
        out.append(("z_rod_8mm", cyl_between(4, p.z_rod_bottom, p.z_rod_top, sx * rx), P.Z_ROD["mass"]))
    z0 = p.carriage_z0 + stroke
    for sx in (-1, 1):
        for k in range(2):
            zz = z0 + 1.5 + k * (P.LM8UU["l"] + 1)
            out.append(("lm8uu", tube(7.5, 4, P.LM8UU["l"], (sx * rx, 0, zz + 12)), P.LM8UU["mass"]))
    sx, sy = p.z_screw_xy
    out.append(("t8_screw", cyl_between(4, p.base_z[1] + 6, p.z_top_z[0] - 25, sx, sy), P.HW_MASS["t8_screw"]))
    out.append(("coupler_5_8", cyl_between(9.5, p.z_top_z[0] - 25, p.z_top_z[0], sx, sy), P.HW_MASS["coupler"]))
    out.append(("t8_nut", cyl_between(P.T8NUT["flange_d"] / 2, z0 - 3.5, z0, sx, sy).union(
        cyl_between(P.T8NUT["body_d"] / 2, z0, z0 + 10, sx, sy)), P.T8NUT["mass"]))
    s = P.NEMA17["size"] / 2
    zb = p.z_top_z[1]
    out.append(("nema17_z", box(sx - s, sx + s, sy - s, sy + s, zb, zb + P.NEMA17["length"]), P.NEMA17["mass"]))
    out.append(("microswitch", box(p.z_rod_x + 9, p.z_rod_x + 29, -18.4, -12, p.z_top_z[0] - 10, p.z_top_z[0]), P.HW_MASS["microswitch"]))
    out.append(("router", router(p, stroke), P.ROUTER["mass"]))
    return out


def router(p, stroke=0.0) -> cq.Workplane:
    zb = p.router_bottom_z0 + stroke
    R = P.ROUTER
    r = cyl_between(R["clamp_d"] / 2, zb, zb + R["body_l"] - 40)
    r = r.union(cyl_between(36, zb + R["body_l"] - 40, zb + R["body_l"]))
    r = r.union(cyl_between(R["nose_d"] / 2, zb - R["nose_l"], zb))
    r = r.union(cyl_between(R["collet_d"] / 2, zb - R["nose_l"] - 15, zb - R["nose_l"]))
    r = r.union(cyl_between(3.175, zb - R["nose_l"] - 40, zb - R["nose_l"] - 15))
    return r


def router_bit_tip_z(p, stroke=0.0):
    return p.router_bottom_z0 + stroke - P.ROUTER["nose_l"] - 40
