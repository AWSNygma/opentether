"""Deck frames (lower/upper) and base plate quadrants, feet.

Deck frame quadrant (modelled TR): outer wall (drum outer support and roller
anchors), end wall (exit block mount, line window), bay wall (electronics bay
end), inner rails (motor mount), bottom tie, vertical tie-rod columns. Two
quadrants (mirror pair) bolt together at x = 0 to form one side; the bottom
and top sides of a deck are identical (rotated 180 deg).
"""
from __future__ import annotations

import math

import cadquery as cq

from . import params as P
from .common import box, cyl, cyl_between, ycyl, xcyl, hexprism, union_all, slot_z
from .winch import layout, exit_block_bolts, sensor_bracket_bolt_z, motor_mount_bolts, motor_zone_x, motor_zone_z, MOUNT_X

# vertical M4 tie-rod positions per TR quadrant (x, y)
def tie_rods(p):
    yo = p.y_outer_wall[1]
    yi = p.y_inner_wall[1]
    return [(3.0, yo - 4.0), (3.0, yi), (104.5, yo - 4.0), (107.0, yi + 5.0)]


def deck_frame(p, lower=True) -> cq.Workplane:
    L = layout(p)
    z0 = L["z0"]
    zb = p.base_z[1] if lower else L["deck_bot"]
    zt = L["deck_top"]
    yo1, yo0 = p.y_outer_wall                     # 160 .. 155
    yi1, yi0 = p.y_inner_wall                     # 67.5 .. 62.5
    xe1, xe0 = p.end_wall_x                       # 108 .. 102
    xb = 138.0
    rail_y = (yi0 - 6.0, yi1)                     # 56.5 .. 67.5
    parts = [
        box(0, xe1, yo0, yo1, zb, zt),                          # outer wall
        box(xe0, xe1, yi0, yo1, zb, zt),                        # end wall
        box(xe0, xb, yi0, yi1, zb, zt),                         # bay wall
        box(0, xe0, rail_y[0], rail_y[1], L["deck_bot"] - (L["deck_bot"] - zb), z0 - 20.0),  # bottom rail
        box(0, xe0, rail_y[0], rail_y[1], z0 + 44.0, zt),       # top rail
        box(14, 26, rail_y[0], yo0, zb, zb + 8),                # bottom tie
        box(0, 6, yo0 - 8, yo0, zb, zt),                        # joint column (outer)
        box(0, 6, rail_y[0], rail_y[1], zb, zt),                # joint column (inner)
        box(xe0, xe1, yo0 - 10, yo0, zb, zt),                   # corner column
        box(xe0, xe1 + 4, yi0, yi0 + 10, zb, zt),               # bay corner column
    ]
    f = union_all(parts)
    # diagonal gusset in the bottom (end wall to tie) to resist racking
    g = (cq.Workplane("XY").polyline([(26, yo0), (26, yo0 - 6), (xe0, rail_y[1] + 6), (xe0, rail_y[1])])
         .close().extrude(6).translate((0, 0, zb)))
    f = f.union(g.cut(box(L["cell_x"] - 9, L["cell_x"] + 9, 0, 200, zb - 1, zb + 9)))
    # ---- holes
    # drum shaft: outer 608 seat in the wall boss (self-traversing REX shaft).
    # The boss bulges to |y| = 166 (outboard of the drum travel); the drum bay
    # is locally wider than the 160 wall (see DESIGN_NOTES, drum sweep).
    f = f.union(ycyl(13, yo1, 166.0, L["drum_x"], L["drum_z"]))
    f = f.cut(ycyl(P.B608["od"] / 2 + P.PRESS / 2, 157.0, 164.0, L["drum_x"], L["drum_z"]))
    f = f.cut(ycyl(P.CLR["M8"] / 2, yo0 - 1, 167.0, L["drum_x"], L["drum_z"]))
    # fixed rollers M5 + counterbores
    for x, z, kind in L["sr"]:
        if kind == "fixed":
            f = f.cut(ycyl(P.CLR["M5"] / 2, yo0 - 1, yo1 + 1, x, z))
            f = f.cut(ycyl(4.6, yo1 - 2.5, yo1 + 1, x, z))
    # sensor bracket flange, load-cell mount
    xc = L["cell_x"]
    for zz in sensor_bracket_bolt_z(p):
        f = f.cut(ycyl(P.CLR["M4"] / 2, yo0 - 1, yo1 + 1, xc, zz))
    cz1 = L["cell_z"][1]
    for x in (xc - 8.5, xc + 8.5):
        for z in (cz1 + 7.0 - 2, L["cell_z"][0] + 6):
            f = f.cut(ycyl(P.CLR["M4"] / 2, yo0 - 1, yo1 + 1, x, z))
    # motor-mount rail holes (inserts)
    bot, top = motor_mount_bolts(p)
    for x in bot:
        f = f.cut(cyl_between(P.INSERT["M4"] / 2, z0 - 28.5, z0 - 19, x, yi0 - 3))
    for x in top:
        f = f.cut(cyl_between(P.INSERT["M4"] / 2, z0 + 43, z0 + 53, x, yi0 - 3))
    # bottom tie: sensor bracket M4
    # end wall: line window + exit block M4
    f = f.cut(box(xe0 - 3, xe1 + 5, L["run_y"] - 12, L["run_y"] + 12, z0 - 8, z0 + 8))
    for y in exit_block_bolts(p):
        for zz in (z0 - 6.5, z0 + 6.5):
            f = f.cut(xcyl(P.CLR["M4"] / 2, xe0 - 3, xe1 + 1, y, zz))
            f = f.cut(xcyl(4.0, xe0 - 3, xe0 + 2.5, y, zz))
    # centre joint: M4 through the joint columns (bolted to the mirror half)
    for y, zz in ((yo0 - 4, zb + 15), (yo0 - 4, zt - 15), ((rail_y[0] + rail_y[1]) / 2, zb + 4 + (z0 - 20 - zb) / 2),
                  ((rail_y[0] + rail_y[1]) / 2, zt - 4)):
        f = f.cut(xcyl(P.CLR["M4"] / 2, -1, 7, y, zz))
        f = f.cut(hexprism(P.NUT["M4"], 3.4, (4.6, y, zz), "x"))
    # vertical tie rods (M4 threaded rod through both decks)
    for x, y in tie_rods(p):
        f = f.cut(cyl_between(P.CLR["M4"] / 2, zb - 1, zt + 1, x, y))
    # bay wall: inserts for bay cover (edge at x = 138)
    for zz in (zb + 12, (zb + zt) / 2, zt - 12):
        f = f.cut(xcyl(P.INSERT["M4"] / 2, xb - 8, xb + 1, yi0 + 2.5, zz))
    # lightening windows in the outer wall away from the hardware
    f = f.cut(box(40, 50, yo0 - 1, yo1 + 1, z0 - 20, z0 + 2).edges("|Y").fillet(3))
    f = f.cut(box(10, 22, yo0 - 1, yo1 + 1, zb + 12, z0 - 2).edges("|Y").fillet(3)) if lower else f
    if lower:
        # clearance for the ball-transfer adapter over the foot at (118, 118)
        fx, fy_ = p.feet[2]
        f = f.cut(box(xe0 - 3, xe1 + 5, fy_ - 24, fy_ + 24, zb - 1, zb + 19))
    # v0.2 GT2 belt drive: the NEMA17 sits low (outward-down of the drum, so
    # the tight span passes under the load-cell yoke). Clear the rail for the
    # motor body over the whole tension-slot travel and for the motor-mount
    # extension that reaches down to z0 - 28; clear the top rail for the motor
    # of the deck above.
    xm0, xm1 = motor_zone_x(p)
    zz0, zz1 = motor_zone_z(p)
    f = f.cut(box(xm0, xm1, rail_y[0] - 1, yi0 + 0.5, zz0, z0 - 19.0))
    f = f.cut(box(xm0 - 3.5, MOUNT_X[1] + 0.5, rail_y[0] - 1, rail_y[1] + 1, z0 - 28.5, z0 - 19.0))
    dz_up = (p.levels[p.decks[-1]] - p.levels[p.decks[0]]) if len(p.decks) > 1 else 80.0
    f = f.cut(box(xm0, xm1, rail_y[0] - 1, yi0 + 0.5, zz0 + dz_up, zt + 1))
    return f


def deck_frame_upper(p):
    """Upper deck frame modelled in lower-deck coordinates (translate by hi-lo)."""
    return deck_frame(p, lower=False)


# ===================================================================== base plate
def base_plate_quadrant(p, with_keys=True) -> cq.Workplane:
    """TR quadrant of the base plate (z 8..20). Mirror for the others."""
    z0, z1 = p.base_z
    hx = p.half
    hy = p.y_outer_wall[0]
    q = box(0, hx, 0, hy, z0, z1)
    # corner chamfer under the exit block
    q = q.cut(cq.Workplane("XY").polyline([(hx - 14, hy), (hx, hy - 14), (hx + 1, hy + 1)]).close()
              .extrude(20).translate((0, 0, z0 - 2)))
    q = q.cut(cyl_between(p.base_opening / 2, z0 - 1, z1 + 1))
    # dust duct channel along +x (y = +-30) to the port riser at x = 100
    q = q.cut(box(0, 122, -1, 30, z0 - 1, z1 + 1).edges("|Z").fillet(4))
    q = q.cut(cyl_between(22.5, z0 - 1, z1 + 1, 100, 0))
    # foot
    fx, fy = p.feet[2]
    q = q.cut(cyl_between(16.6, z0 - 1, z1 + 1, fx, fy))
    for k in range(3):
        a = math.radians(90 + 120 * k)
        q = q.cut(cyl_between(P.INSERT["M4"] / 2, z0 - 1, z0 + 8, fx + 21 * math.cos(a), fy + 21 * math.sin(a)))
    # deck frame tie rods (M4, nut below in a hex pocket)
    for x, y in tie_rods(p):
        q = q.cut(cyl_between(P.CLR["M4"] / 2, z0 - 1, z1 + 1, x, y))
        q = q.cut(hexprism(P.NUT["M4"], 3.5, (x, y, z0 + 1.7)))
    # Z rod bottom holder inserts (holder bridges the y = 0 joint)
    for x in (p.z_rod_x - 10, p.z_rod_x + 10):
        q = q.cut(cyl_between(P.INSERT["M4"] / 2, z1 - 8, z1 + 1, x, 34))
    # Z screw bearing holder inserts (left side only, mirrored builds take it there)
    # dust shoe magnets underneath around the opening
    for a in (50, 85):
        r = p.base_opening / 2 + 9
        q = q.cut(cyl_between(P.MAGNET["d"] / 2 + 0.1, z0 - 1, z0 + P.MAGNET["t"] + 0.2, r * math.cos(math.radians(a)), r * math.sin(math.radians(a))))
    # weight relief pockets from below (ribbed underside)
    for (x0, x1, y0, y1) in ((60, 92, 70, 100), (20, 52, 112, 146), (70, 96, 125, 146)):
        q = q.cut(box(x0, x1, y0, y1, z0 - 1, z1 - 4).edges("|Z").fillet(3))
    if with_keys:
        # butterfly key pockets across the joints (top face, 6 deep)
        for kx, ky, ang in ((0, 112, 0), (131, 0, 90)):
            q = q.cut(butterfly(z1 - 6, z1 + 1, ang).translate((kx, ky, 0)))
            for s in (-1, 1):
                dx, dy = (s * 8, 0) if ang == 0 else (0, s * 8)
                q = q.cut(cyl_between(P.INSERT["M4"] / 2, z0 + 1, z1, kx + dx, ky + dy))
    return q


def butterfly(z0, z1, ang=0.0, L=32.0, w_end=14.0, w_mid=8.0) -> cq.Workplane:
    pts = [(-L / 2, -w_end / 2), (0, -w_mid / 2), (L / 2, -w_end / 2), (L / 2, w_end / 2), (0, w_mid / 2), (-L / 2, w_end / 2)]
    b = cq.Workplane("XY").polyline(pts).close().extrude(z1 - z0).translate((0, 0, z0))
    return b.rotate((0, 0, 0), (0, 0, 1), ang)


def base_key(p) -> cq.Workplane:
    z1 = p.base_z[1]
    k = butterfly(z1 - 6 + 0.0, z1, 0, L=31.6, w_end=13.6, w_mid=7.6)
    for s in (-1, 1):
        k = k.cut(cyl_between(P.CLR["M4"] / 2, z1 - 7, z1 + 1, s * 8, 0))
        k = k.cut(cyl_between(3.9, z1 - 2.5, z1 + 1, s * 8, 0))
    return k


def base_plate_full(p) -> cq.Workplane:
    from .common import mirror_x, mirror_y, rot180
    q = base_plate_quadrant(p, with_keys=False)
    # The TR quadrant has its own dust channel; mirrored left quadrants drop it
    ql = base_plate_quadrant_left(p, with_keys=False)
    return union_all([q, mirror_y(q), mirror_x(ql), rot180(ql)])


def base_plate_quadrant_left(p, with_keys=True) -> cq.Workplane:
    """Left-side quadrant (TL modelled as TR geometry then mirrored by the caller):
    no dust channel, Z-screw holder inserts instead."""
    z0, z1 = p.base_z
    hx = p.half
    hy = p.y_outer_wall[0]
    q = base_plate_quadrant(p, with_keys=with_keys)
    # refill the dust channel and port hole
    fill = box(0, 122, 0, 30, z0, z1).union(cyl_between(22.5, z0, z1, 100, 0).intersect(box(0, 140, 0, 30, z0, z1)))
    fill = fill.cut(cyl_between(p.base_opening / 2, z0 - 1, z1 + 1))
    q = q.union(fill)
    # Z screw bottom bearing holder inserts at |x| = 92
    sx = abs(p.z_screw_xy[0])
    for x in (sx - 12, sx + 12):
        q = q.cut(cyl_between(P.INSERT["M4"] / 2, z1 - 8, z1 + 1, x, 9))
    return q


def base_plate_dxf(p, path):
    """2D outline of the whole plate for cutting from 12 mm ply / 6 mm alu."""
    full = base_plate_full(p)
    sec = full.section(p.base_z[0] + 0.5)
    cq.exporters.export(sec, str(path), exportType="DXF")


# ===================================================================== feet
def foot_socket(p) -> cq.Workplane:
    fx, fy = p.feet[2]
    z_top = p.base_z[0]
    s = cyl_between(25, 5.0, z_top, fx, fy).union(cyl_between(16.3, z_top, z_top + 10, fx, fy))
    s = s.cut(cyl_between(20.3, 4, 7.0, fx, fy))                # puck recess
    s = s.cut(cyl_between(P.INSERT["M4"] / 2, 6, z_top + 11, fx, fy))
    for k in range(3):
        a = math.radians(90 + 120 * k)
        x, y = fx + 21 * math.cos(a), fy + 21 * math.sin(a)
        s = s.cut(cyl_between(P.CLR["M4"] / 2, 4, z_top + 1, x, y))
        s = s.cut(cyl_between(4.0, 4, 6.5, x, y))
    s = s.cut(cyl_between(10, z_top + 3, z_top + 11, fx, fy).cut(cyl_between(4, z_top, z_top + 12, fx, fy)))
    return s


def skid_puck(p) -> cq.Workplane:
    fx, fy = p.feet[2]
    k = cyl_between(20.0, 0.0, 7.0, fx, fy)
    k = k.edges("<Z").chamfer(1.5)
    k = k.cut(cyl_between(P.CLR["M4"] / 2, -1, 8, fx, fy))
    k = k.cut(cyl_between(4.0, -1, 3.5, fx, fy))                # head below the tape line
    k = k.cut(cyl_between(18.5, -0.1, 0.25, fx, fy).cut(cyl_between(5, -1, 1, fx, fy)))  # tape recess
    return k


def btu_adapter(p) -> cq.Workplane:
    """Cup on top of the base plate holding a 25 mm ball-transfer unit (M8 stud)."""
    fx, fy = p.feet[2]
    z1 = p.base_z[1]
    c = cyl_between(26, z1, z1 + 16, fx, fy)
    c = c.cut(cyl_between(16.3, z1 - 1, z1 + 4, fx, fy))       # BTU housing top
    c = c.cut(cyl_between(P.CLR["M8"] / 2, z1, z1 + 17, fx, fy))
    c = c.cut(hexprism(P.NUT["M8"], 7, (fx, fy, z1 + 16 - 3.4)))
    for k in range(3):
        a = math.radians(90 + 120 * k)
        x, y = fx + 21 * math.cos(a), fy + 21 * math.sin(a)
        c = c.cut(cyl_between(P.CLR["M4"] / 2, z1 - 1, z1 + 17, x, y))
        c = c.cut(cyl_between(4.0, z1 + 12, z1 + 17, x, y))
    return c


def btu_hardware(p):
    fx, fy = p.feet[2]
    b = cyl(P.BTU25["ball_d"] / 2, 0.01, (fx, fy, 12.5)).union(
        cq.Workplane("XY").add(cq.Solid.makeSphere(12.5, cq.Vector(fx, fy, 12.5))))
    b = b.union(cyl_between(16, 10, 24, fx, fy)).union(cyl_between(4, 24, 36, fx, fy))
    return b
