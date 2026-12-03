"""Dust shoe + port elbow, electronics bay covers, connector panel, drum-bay
top covers, carry handle. Pod frame."""
from __future__ import annotations

import math

import cadquery as cq

from . import params as P
from .common import box, cyl, cyl_between, ycyl, xcyl, tube, hexprism, union_all

PORT_XY = (100.0, 0.0)
PORT_OUT_Z = 70.0
BAY_X = 138.0
NOTCH_Y = 14.2          # |y| of the NEMA17 notch in the dust elbow (motor body from 14.5)


def dust_shoe(p) -> cq.Workplane:
    z_bot = 2.0
    zb0, zb1 = p.base_z
    r_cup = p.base_opening / 2 - 0.4
    cup = cyl_between(r_cup, z_bot, zb1 - 1)
    flange = cyl_between(r_cup + 14, zb0 - 3, zb0)
    duct = box(30, 121.5, -29.5, 29.5, zb0 - 3, zb1 - 1).edges("|Z").fillet(3.5)
    stub = cyl_between(20, zb1 - 1, zb1 + 10, *PORT_XY)
    s = union_all([cup, flange, duct, stub])
    # cavities: open-bottom plenum, duct, riser
    s = s.cut(cyl_between(r_cup - 2.4, z_bot - 1, zb1 - 3.4))
    s = s.cut(box(30, 119, -26.5, 26.5, zb0 - 1, zb1 - 3.4))
    s = s.cut(cyl_between(17, zb0 - 1, zb1 + 11, *PORT_XY))
    s = s.cut(cyl_between(25, zb1 - 5, zb1 + 1))                   # router nose / bit
    # duct floor (the plenum bottom is open; the duct needs a floor)
    s = s.union(box(r_cup - 1, 121.5, -29.5, 29.5, zb0 - 3, zb0 - 1.5).cut(cyl_between(17, 0, 30, *PORT_XY)))
    # brush strip slot in the cup rim
    s = s.cut(cyl_between(r_cup - 0.6, z_bot - 1, z_bot + 6).cut(cyl_between(r_cup - 2.0, 0, 20)))
    # magnets (10 x 3) in the flange top, matching the base plate pockets
    for q in ((1, 1), (-1, 1), (-1, -1), (1, -1)):
        for a in (50, 85):
            r = p.base_opening / 2 + 9
            x, y = q[0] * r * math.cos(math.radians(a)), q[1] * r * math.sin(math.radians(a))
            if abs(y) < 30 and x > 0:
                continue
            s = s.cut(cyl_between(P.MAGNET["d"] / 2 + 0.1, zb0 - P.MAGNET["t"] - 0.2, zb0 + 1, x, y))
    return s


def dust_elbow(p) -> cq.Workplane:
    """90 deg elbow from the shoe riser to a 38 mm hose port through the right bay cover."""
    x0, y0 = PORT_XY
    z_start = p.base_z[1] + 10
    R = 30.0
    zr = PORT_OUT_Z - R

    def bend(r):
        t = cq.Solid.makeTorus(R, r, cq.Vector(x0 + R, y0, zr), cq.Vector(0, 1, 0))
        return cq.Workplane("XY").add(t).intersect(box(x0 - 30, x0 + R, -30, 30, zr, zr + R + 30))

    outer = union_all([cyl_between(20, z_start, zr, x0, y0), bend(20), xcyl(20, x0 + R, BAY_X + 6, y0, PORT_OUT_Z)])
    inner = union_all([cyl_between(17, z_start - 1, zr + 0.01, x0, y0), bend(17), xcyl(17, x0 + R - 0.01, BAY_X + 7, y0, PORT_OUT_Z)])
    e = outer.cut(inner)
    # socket over the shoe stub
    e = e.union(tube(23, 20.2, 10, (x0, y0, z_start - 4))).union(tube(23, 17, 4, (x0, y0, z_start + 2)))
    # v0.2: notch for the NEMA17 bodies of the right-hand modules (motor at
    # |y| >= 14.5, over the full tension-slot travel). The notch stays outside
    # the 34 mm bore (checked in tests/test_cad.py).
    from .winch import motor_zone_x, motor_zone_z
    xm0, xm1 = motor_zone_x(p, margin=0.5)
    zz0, zz1 = motor_zone_z(p, margin=0.5)
    for sy in (-1, 1):
        e = e.cut(box(xm0, xm1, sy * NOTCH_Y, sy * 21.0, zz0, zz1))
    # hose spigot: 38 mm OD (1.5" hose), 30 long, outside the cover
    e = e.union(xcyl(19.0, BAY_X + 3.5, BAY_X + 36, y0, PORT_OUT_Z).cut(xcyl(16.5, BAY_X, BAY_X + 37, y0, PORT_OUT_Z)))
    e = e.union(xcyl(26, BAY_X + 3.5, BAY_X + 6, y0, PORT_OUT_Z).cut(xcyl(17, BAY_X, BAY_X + 7, y0, PORT_OUT_Z)))
    return e


def bay_cover(p, side="left") -> cq.Workplane:
    """Side cover of the electronics bay; left: fan grille, right: dust port.
    Both carry the connector-panel opening."""
    s = -1 if side == "left" else 1
    yi = p.y_inner_wall[0]
    z_lo, z_hi = p.base_z[1], p.z_top_z[0]
    t = 3.0
    c = box(s * BAY_X, s * (BAY_X + t), -yi, yi, z_lo, z_hi)
    yw = p.y_inner_wall[1]                                                    # bay wall inner face
    c = c.union(box(s * (BAY_X - 6), s * BAY_X, -yw + 0.2, -yw + 4, z_lo, z_hi))   # locating lips
    c = c.union(box(s * (BAY_X - 6), s * BAY_X, yw - 4, yw - 0.2, z_lo, z_hi))
    # screws into the deck-frame bay walls
    zl = (p.levels[p.decks[0]],)
    for zz in _bay_screw_z(p):
        for y in (-(yi - 2.5), yi - 2.5):
            c = c.cut(xcyl(P.CLR["M4"] / 2, s * (BAY_X - 7), s * (BAY_X + t + 1), y, zz))
    # connector panel opening (lower part) with 4 M3 inserts around
    cz = 52.0 if side == "left" else 128.0
    c = c.cut(box(s * (BAY_X - 1), s * (BAY_X + t + 1), -32, 32, cz - 22, cz + 22))
    for y in (-38, 38):
        for zz in (cz - 16, cz + 16):
            c = c.union(xcyl(4.5, s * (BAY_X - 6), s * BAY_X, y, zz))
            c = c.cut(xcyl(P.INSERT["M3"] / 2, s * (BAY_X - 7), s * (BAY_X + t + 1), y, zz))
    if side == "left":
        # 40 mm fan: grille + 32 mm hole pattern; vent slots
        fz = 140.0
        for k in range(-3, 4):
            c = c.cut(box(s * (BAY_X - 1), s * (BAY_X + t + 1), -18, 18, fz + k * 5 - 1.5, fz + k * 5 + 1.5)
                      .intersect(cyl(19, 20, (s * BAY_X, 0, fz), "x")))
        for y in (-16, 16):
            for zz in (fz - 16, fz + 16):
                c = c.cut(xcyl(1.7, s * (BAY_X - 1), s * (BAY_X + t + 1), y, zz))
    else:
        c = c.cut(xcyl(20.5, s * (BAY_X - 1), s * (BAY_X + t + 1), PORT_XY[1], PORT_OUT_Z))
        for k in range(5):
            zz = 160 + k * 5
            c = c.cut(box(s * (BAY_X - 1), s * (BAY_X + t + 1), -40, 40, zz - 1.5, zz + 1.5))
    return c


def _bay_screw_z(p):
    zs = []
    z0 = p.levels[p.decks[0]]
    zb, zt = p.base_z[1], z0 + p.deck_hi
    zs += [zb + 12, (zb + zt) / 2, zt - 12]
    zb2, zt2 = zt, zt + 80.0
    zs += [zb2 + 12, (zb2 + zt2) / 2, zt2 - 12]
    return zs


def connector_panel(p, side="left") -> cq.Workplane:
    """Panel for the bay cover opening. v0.2 left panel: 22 mm latching mushroom
    E-stop, 24 V DC input, USB-C and CAN (GX12). Mains (IEC inlet, fuse) and the
    no-volt-release (NVR) router switch / contactor live in a separate external
    box; only the E-stop's low-voltage contacts and the 24 V/data enter here."""
    s = -1 if side == "left" else 1
    cz = 52.0 if side == "left" else 128.0
    x0 = s * (BAY_X + 3.0)
    pnl = box(x0, x0 + s * 3.0, -44, 44, cz - 26, cz + 26)
    pnl = pnl.union(box(x0 - s * 3, x0, -31.6, 31.6, cz - 21.6, cz + 21.6))    # spigot into opening
    pnl = pnl.cut(box(x0 - s * 3.5, x0 - s * 0.0, -29.2, 29.2, cz - 19.2, cz + 19.2))
    # holes: 22 mm E-stop (r11), 24 V DC (r6.1), USB-C (r5), CAN GX12 (r6.1)
    holes = [(-18, cz + 9, 11.0), (14, cz + 10, 6.1), (-16, cz - 11, 5.0), (12, cz - 10, 6.1)]
    for y, zz, r in holes:
        if r:
            pnl = pnl.cut(xcyl(r, x0 - s * 4, x0 + s * 4, y, zz))
    for y in (-38, 38):
        for zz in (cz - 16, cz + 16):
            pnl = pnl.cut(xcyl(P.CLR["M3"] / 2, x0 - s * 4, x0 + s * 4, y, zz))
    return pnl


def drum_bay_cover(p) -> cq.Workplane:
    """Top cover over the TL/TR drum bays (y > 0); rotate 180 for the bottom side."""
    z = p.z_top_z[0]                                 # top of the upper deck frames
    y0, y1 = 70.0, p.y_outer_wall[0]
    x = 108.0
    c = box(-x, x, y0, y1, z + 2.0, z + 4.4)
    c = c.union(box(-x, x, y1 - 2.4, y1, z, z + 4.4))
    c = c.union(box(-x, -x + 2.4, y0, y1, z, z + 4.4)).union(box(x - 2.4, x, y0, y1, z, z + 4.4))
    for xx in range(-90, 91, 12):
        c = c.cut(box(xx - 2, xx + 2, 90, 140, z + 1, z + 5))
    from .frame import tie_rods
    for tx, ty in tie_rods(p):
        for sx in (-1, 1):
            if ty > y0:
                c = c.cut(cyl_between(P.CLR["M4"] / 2, z - 1, z + 6, sx * tx, ty))
                c = c.union(tube(5, P.CLR["M4"] / 2, 2, (sx * tx, ty, z + 1)))
    return c


def handle_upright(p) -> cq.Workplane:
    za = p.z_top_z[1]
    top = handle_top_z(p)
    y = 60.0
    u = box(-12, 12, y - 8, y + 8, za, top)
    u = u.union(box(-16, 16, y - 12, y + 12, za, za + 6))
    u = u.cut(box(-7, 7, y - 3, y + 3, za + 14, top - 16))          # lightening slot
    u = u.cut(cyl_between(P.CLR["M4"] / 2, za - 1, za + 7, 6, y)).cut(cyl_between(P.CLR["M4"] / 2, za - 1, za + 7, -6, y))
    u = u.cut(cyl_between(P.INSERT["M4"] / 2, top - 10, top + 1, 0, y))
    return u


def handle_top_z(p):
    return p.router_bottom_z0 + p.z_travel + P.ROUTER["body_l"] + 12.0


def handle_grip(p) -> cq.Workplane:
    top = handle_top_z(p)
    g = box(-14, 14, -70, 70, top, top + 22).edges("|Y").fillet(8)
    for y in (-60, 60):
        g = g.cut(cyl_between(P.CLR["M4"] / 2, top - 1, top + 23, 0, y)).cut(cyl_between(4, top + 18, top + 23, 0, y))
    for k in range(-4, 5):
        g = g.cut(box(-15, -13, k * 10 - 1.5, k * 10 + 1.5, top + 2, top + 20))
        g = g.cut(box(13, 15, k * 10 - 1.5, k * 10 + 1.5, top + 2, top + 20))
    return g
