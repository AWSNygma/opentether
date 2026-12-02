"""Winch module (one line): drum, gears, motor mount, tension sensor,
fairlead + exit pulley block. Modelled at the TR corner of the lower deck
(pod frame, positive x/y); the right-hand variant is the mirror image.

Line route (TR, lower deck, z0 = levels.lo):
  drum bottom (x = drum_x, z0)  ->  over fixed roller 1  ->  under centre
  roller (load cell)  ->  over fixed roller 3  ->  fairlead slot (x = fair_x)
  ->  exit pulley arrival point (exit_x, run_y)  ->  wraps CCW  ->  post.
"""
from __future__ import annotations

import math

import cadquery as cq

from . import params as P
from .common import (box, cyl, cyl_between, ycyl, xcyl, tube, hexprism, slot_y,
                     slot_z, spur_gear, union_all, cut_all)


def layout(p, z0=None) -> dict:
    """Key coordinates of the TR winch module (pod frame)."""
    z0 = p.levels[p.decks[0]] if z0 is None else z0
    L = dict(z0=z0)
    L["drum_x"] = p.drum_x
    L["drum_z"] = z0 + p.drum_r_line
    L["fair_x"] = p.fair_x
    L["exit_c"] = p.exit_xy
    L["run_y"] = p.run_y
    a = math.radians(p.motor_angle)          # BL convention: 210 deg = outward, down
    L["motor_x"] = p.drum_x - p.centre_dist * math.cos(a)   # outward (+x at TR)
    L["motor_z"] = L["drum_z"] + p.centre_dist * math.sin(a)
    L["mesh_dir"] = (-math.cos(a), math.sin(a))              # drum -> motor, (x, z)
    L["sr"] = [(p.sr_x1, z0 - p.sr_line_r, "fixed"),
               (p.sr_xc, z0 + p.sr_zc_off, "centre"),
               (p.sr_x3, z0 - p.sr_line_r, "fixed")]
    L["deck_bot"] = z0 + p.deck_lo
    L["deck_top"] = z0 + p.deck_hi
    # load cell (along y) and its yoke
    L["cell_x"] = p.sr_xc
    L["cell_z"] = (z0 + 27.5, z0 + 27.5 + P.LOAD_CELL["h"])
    L["yoke_z"] = (z0 + 19.5, z0 + 26.5)
    return L


# ====================================================================== drum
def drum(p, fast=False) -> cq.Workplane:
    """Helical-groove drum, axis along y, two 608 seats, line anchor."""
    L = layout(p)
    root = p.drum_root_r
    land = root + 1.3
    yo, yi = p.y_flange_out[0], p.y_flange_in[1]          # 154 .. 92
    length = yo - yi
    # model along +z from 0 (inner end, gear side) to length (outer end)
    zg0 = p.y_flange_in[1] - yi                            # 0
    g_in, g_out = p.groove_inner_y - yi, p.groove_outer_y - yi   # 3 .. 59
    body = cq.Workplane("XY").circle(land).extrude(length)
    fl = p.flange_t
    body = body.union(cyl_between(p.flange_r, 0, fl)).union(cyl_between(p.flange_r, length - fl, length))
    if fast:
        for k in range(int(p.turns + p.dead_turns)):
            zc = g_in + p.pitch * (k + 0.5)
            ring = cq.Workplane("XY").add(cq.Solid.makeTorus(root + 0.85, 0.85, cq.Vector(0, 0, zc)))
            body = body.cut(ring)
    else:
        h = g_out - g_in - 1.0
        rr = root + 0.85
        helix = cq.Wire.makeHelix(p.pitch, h, rr, center=cq.Vector(0, 0, g_in + 0.5))
        prof = cq.Workplane("XZ").center(rr, g_in + 0.5).circle(0.85)
        sw = cq.Solid.sweep(prof.wires().val(), [], helix, isFrenet=True)
        body = body.cut(cq.Workplane().add(sw))
    # bore: 608 press seats both ends, relief between
    seat = P.B608["od"] / 2 + P.PRESS / 2
    body = body.cut(cyl_between(seat, -1, P.B608["w"]))
    body = body.cut(cyl_between(seat, length - P.B608["w"], length + 1))
    body = body.cut(cyl_between(9.0, 0, length))          # bearing shoulder 18 dia
    body = body.cut(cyl_between(seat - 1.5, P.B608["w"] + 2, length - P.B608["w"] - 2))  # lightening
    # gear bolt circle: 4x M3 inserts in the inner flange face
    for k in range(4):
        a = math.radians(45 + 90 * k)
        body = body.cut(cyl_between(P.INSERT["M3"] / 2, -1, 6, 15 * math.cos(a), 15 * math.sin(a)))
    # gear locating pins (2x 3 mm) to take torque off the screws
    for a in (0, 180):
        x, y = 15 * math.cos(math.radians(a)), 15 * math.sin(math.radians(a))
        body = body.union(cyl_between(1.45, -3, 0.0, x, y))
    # line anchor: radial cross hole at the first dead turn + axial M3 set screw
    za = g_in + p.pitch * 0.5
    body = body.cut(xcyl(1.1, 0, land + 2, 0, za))
    body = body.cut(cyl_between(P.INSERT["M3"] / 2, -1, za + 1.5, 15.0 * math.cos(math.radians(-20)), 15 * math.sin(math.radians(-20))))
    # knot pocket between the cross hole and the bore
    body = body.cut(box(10, 14.5, -2.5, 2.5, za - 2.5, za + 2.5))
    # orient: z -> -y (inner end at yi), then place
    body = body.rotate((0, 0, 0), (1, 0, 0), -90)          # z -> +y
    return body.translate((L["drum_x"], yi, L["drum_z"]))


def drum_departure_y(p, paid_turns: float) -> float:
    """|y| of the departure point (TR) after `paid_turns` turns paid out."""
    return p.run_y + p.pitch * (p.fleet_center_turns - paid_turns)


# ====================================================================== gears
def gear60(p, fast=False) -> cq.Workplane:
    """60T m1 spur gear, rim + 6 mm web + hub, bolted to the drum inner flange."""
    L = layout(p)
    face = p.gear_face
    # addendum 0.8 m on the 60T: tip relief against the 12T pinion's undercut zone
    g = spur_gear(p.gear_m, p.gear_z, face, fast=fast, addendum=0.8)
    g = g.cut(tube(27.0, 19.5, face, (0, 0, face / 2 + 6.0)))       # web 6 mm at the motor side
    g = g.cut(cyl_between(7.0, -1, face + 1))                       # clears the 12 mm axle spacer
    for k in range(4):                                              # M3 to the drum inserts
        a = math.radians(45 + 90 * k)
        x, y = 15 * math.cos(a), 15 * math.sin(a)
        g = g.cut(cyl_between(P.CLR["M3"] / 2, -1, face + 1, x, y))
        g = g.cut(cyl_between(3.2, -1, 3.2, x, y))                  # head counterbore (motor side)
    for a in (0, 180):                                              # drum locating pins
        g = g.cut(cyl_between(1.6, face - 4, face + 1, 15 * math.cos(math.radians(a)), 15 * math.sin(math.radians(a))))
    for k in range(6):                                              # web lightening holes
        a = math.radians(30 + 60 * k)
        g = g.cut(cyl_between(3.2, -1, 7, 23.25 * math.cos(a), 23.25 * math.sin(a)))
    # z = face faces the drum (y = 92); z = 0 faces the motor plate (y = 72)
    g = g.rotate((0, 0, 0), (1, 0, 0), -90)
    return g.translate((L["drum_x"], p.y_gear[1], L["drum_z"]))


def pinion12(p, fast=False) -> cq.Workplane:
    L = layout(p)
    face = p.gear_face
    hub = p.y_pinion_hub[0] - p.y_pinion_hub[1]
    g = spur_gear(p.gear_m, p.pinion_z, face, fast=fast).translate((0, 0, hub))
    g = g.union(cyl_between(6.0, 0, hub + 0.01))
    # D bore 5 mm with flat
    sd = P.NEMA17["shaft_d"] + 0.15
    bore = cyl_between(sd / 2, -1, face + hub + 1).cut(box(sd / 2 - P.NEMA17["shaft_flat"], 5, -5, 5, -2, face + hub + 2))
    g = g.cut(bore)
    # M3 set screw onto the flat + nut trap in the hub
    g = g.cut(xcyl(1.7, 0, 7, 0, hub / 2 + 0.25))
    g = g.cut(box(3.0, 5.6, -3.0, 3.0, -1, hub / 2 + 3.2))
    # mesh phase: a tooth gap of the pinion faces the gear tooth on the line of centres
    g = g.rotate((0, 0, 0), (0, 0, 1), 180.0 / p.pinion_z)
    # hub at y = 68 (motor side), teeth 72..92
    g = g.rotate((0, 0, 0), (1, 0, 0), -90)      # local z -> +y (hub on the motor side)
    return g.translate((L["motor_x"], p.y_pinion_hub[1], L["motor_z"]))


# ====================================================================== motor mount
def motor_mount(p) -> cq.Workplane:
    """Inner axle support + slotted NEMA17 mount (centre distance 36 +- 1)."""
    L = layout(p)
    y1, y0 = p.y_inner_wall           # 67.5 .. 62.5
    zb, zt = L["z0"] - 20.0, L["z0"] + 44.0
    x0, x1 = 8.0, 92.0
    plate = box(x0, x1, y0, y1, zb, zt)
    # flanges onto the deck frame rails (bottom, top), towards the motor side
    plate = plate.union(box(x0, x1, y0 - 0.0, y1 + 0.0, zb, zb + 0.01))
    plate = plate.union(box(x0, x1, y0 - 6, y0, zb, zb + 5))      # bottom flange
    plate = plate.union(box(x0, x1, y0 - 6, y0, zt - 5, zt))      # top flange
    # stiffening ribs on the motor side
    for x in (x0 + 2.4, x1 - 2.4):
        plate = plate.union(box(x - 1.2, x + 1.2, y0 - 6, y0, zb, zt))
    # axle boss (inner support of the fixed 8 mm axle) with M3 pinch
    plate = plate.union(ycyl(11, y1, y1 + 2.0, L["drum_x"], L["drum_z"]))
    plate = plate.cut(ycyl(P.CLR["M8"] / 2, y0 - 10, y1 + 5, L["drum_x"], L["drum_z"]))
    # motor: 22 mm boss slot + 4 M3 slots along the line of centres
    mx, mz = L["motor_x"], L["motor_z"]
    dx, dz = L["mesh_dir"]
    s = 1.0
    plate = plate.cut(slot_y(mx - dx * s, mz - dz * s, mx + dx * s, mz + dz * s,
                             P.NEMA17["boss_d"] + 0.6, y0 - 10, y1 + 5))
    hp = P.NEMA17["hole_pitch"] / 2
    for ex in (-hp, hp):
        for ez in (-hp, hp):
            plate = plate.cut(slot_y(mx + ex - dx * s, mz + ez - dz * s, mx + ex + dx * s,
                                     mz + ez + dz * s, P.CLR["M3"], y0 - 10, y1 + 5))
    # M3 head counterbores on the gear side
    for ex in (-hp, hp):
        for ez in (-hp, hp):
            plate = plate.cut(slot_y(mx + ex - dx * s, mz + ez - dz * s, mx + ex + dx * s,
                                     mz + ez + dz * s, 6.4, y1 - 2.0, y1 + 1))
    # clear the motor body footprint in the flanges
    plate = plate.cut(box(mx - 21.5, mx + 21.5, y0 - 7, y0, mz - 21.5, mz + 21.5))
    # M4 holes in the flanges (to inserts in the deck rails)
    for x in (x0 + 10, x1 - 10, (x0 + x1) / 2):
        plate = plate.cut(cyl_between(P.CLR["M4"] / 2, zb - 1, zb + 6, x, y0 - 3))
        plate = plate.cut(cyl_between(P.CLR["M4"] / 2, zt - 6, zt + 1, x, y0 - 3))
    # lightening window above the drum axle
    plate = plate.cut(box(16, 50, y0 - 1, y1 + 1, L["drum_z"] + 15, zt - 8))
    return plate


def axle_spacer_inner(p) -> cq.Workplane:
    L = layout(p)
    y0, y1 = p.y_inner_wall[0] + 2.0, p.y_flange_in[1]
    return ycyl(6.0, y0, y1, L["drum_x"], L["drum_z"]).cut(ycyl(P.CLR["M8"] / 2, y0 - 1, y1 + 1, L["drum_x"], L["drum_z"]))


# ====================================================================== sensor
def roller_sleeve(p, kind="fixed") -> cq.Workplane:
    """Printed roller sleeve over two 625 bearings (axis y), modelled at roller 1."""
    L = layout(p)
    y_out, y_in = p.y_rollers
    if kind == "centre":
        y_out, y_in = y_out - 1.0, y_in + 1.0
    x, z = L["sr"][0][:2] if kind == "fixed" else L["sr"][1][:2]
    t = ycyl(p.sr_sleeve_r, y_in, y_out, x, z)
    seat = P.B625["od"] / 2 + P.PRESS / 2
    t = t.cut(ycyl(seat, y_in - 1, y_in + P.B625["w"], x, z))
    t = t.cut(ycyl(seat, y_out - P.B625["w"], y_out + 1, x, z))
    t = t.cut(ycyl(6.5, y_in, y_out, x, z))
    # shallow crown-free lands at the ends keep the line on the roller
    t = t.union(ycyl(p.sr_sleeve_r + 1.5, y_out - 1.5, y_out, x, z).cut(ycyl(seat, y_out - 2, y_out + 1, x, z)))
    t = t.union(ycyl(p.sr_sleeve_r + 1.5, y_in, y_in + 1.5, x, z).cut(ycyl(seat, y_in - 1, y_in + 2, x, z)))
    return t


def sensor_bracket(p) -> cq.Workplane:
    """Holds the inner ends of the two fixed rollers; bolts to the outer wall
    with a bottom beam running under the centre roller."""
    L = layout(p)
    z0 = L["z0"]
    zb = L["deck_bot"]
    yo_face = p.y_outer_wall[1]                     # 155
    yp0, yp1 = p.y_gear[0] + 0.5, p.y_rollers[1]    # 92.5 .. 95.5 roller plate
    xs = [r[0] for r in L["sr"] if r[2] == "fixed"]
    zr = z0 - p.sr_line_r
    x0, x1 = xs[0] - 8, xs[1] + 8
    plate = box(x0, x1, yp0, yp1, zb, zr + 6)
    for x in xs:
        plate = plate.union(ycyl(7.5, yp0, yp1, x, zr))
    plate = plate.cut(box(x0 - 1, x0 + 14, yp0 - 1, yp1 + 1, zr - 4, zr + 20).intersect(
        box(xs[0] + 9, x0 + 14, yp0 - 1, yp1 + 1, zr - 4, zr + 20)))
    # beam along y to the outer wall, under the centre roller
    xc = L["sr"][1][0]
    beam = box(xc - 5.5, xc + 5.5, yp0, yo_face, zb, zb + 8)
    flange = box(xc - 5.5, xc + 5.5, yo_face - 5, yo_face, zb, zb + 16)
    br = union_all([plate, beam, flange])
    # diagonal gussets
    for sx in (-1, 1):   # gussets between the roller plate and the beam
        br = br.union(box(xc + sx * 5.5 - (2.4 if sx > 0 else 0), xc + sx * 5.5 + (0 if sx > 0 else 2.4),
                          yp0, yp0 + 25, zb, zb + 14))
    # holes: M5 roller bolt ends (inserts), M4 to the outer wall, M4 down to deck tie
    for x in xs:
        br = br.cut(ycyl(P.INSERT["M5"] / 2, yp0 - 1, yp1 + 1, x, zr))
    for zz in sensor_bracket_bolt_z(p):
        br = br.cut(ycyl(P.INSERT["M4"] / 2, yo_face - 9, yo_face + 1, xc, zz))
    for y in (yp0 + 12, yp0 + 40):
        br = br.cut(cyl_between(P.CLR["M4"] / 2, zb - 1, zb + 9, xc, y))
    return br


def sensor_bracket_bolt_z(p):
    zb = layout(p)["deck_bot"]
    return (zb + 4.5, zb + 12.0)


def load_cell_mount(p) -> cq.Workplane:
    """Shelf hanging the load-cell fixed end (M5) from the outer wall."""
    L = layout(p)
    xc = L["cell_x"]
    yo = p.y_outer_wall[1]
    cz1 = L["cell_z"][1]
    zs0, zs1 = cz1 + 1.0, cz1 + 7.0
    y_end = p.y_cell[0]
    shelf = box(xc - 8, xc + 8, y_end - 25, yo, zs0, zs1)
    flange = box(xc - 12, xc + 12, yo - 4, yo, L["cell_z"][0] + 1, zs1 + 4)
    rib = box(xc - 1.2, xc + 1.2, y_end - 25, yo, zs1, zs1 + 4)
    m = union_all([shelf, flange, rib])
    # spacer pad under the shelf at the bolt positions (cell bends freely)
    for off in P.LOAD_CELL["hole_from_end"]:
        y = y_end - off
        m = m.union(cyl_between(5.0, zs0 - 1.0, zs0, xc, y))
        m = m.cut(cyl_between(P.CLR["M5"] / 2, zs0 - 2, zs1 + 5, xc, y))
        m = m.cut(cyl_between(5.0, zs1 - 0.01, zs1 + 5, xc, y))     # head seat
    for x in (xc - 8.5, xc + 8.5):
        m = m.cut(ycyl(P.INSERT["M4"] / 2, yo - 9, yo + 1, x, zs1 - 2))
        m = m.cut(ycyl(P.INSERT["M4"] / 2, yo - 9, yo + 1, x, L["cell_z"][0] + 6))
    return m


def sensor_yoke(p) -> cq.Workplane:
    """Beam on the load-cell free end (M4) with two arms holding the centre roller."""
    L = layout(p)
    xc, zc = L["sr"][1][0], L["sr"][1][1]
    zy0, zy1 = L["yoke_z"]
    y_out, y_in = p.y_rollers[0] - 1.0, p.y_rollers[1] + 1.0          # centre roller ends
    arm_t = 2.0
    ya0, ya1 = y_in - arm_t, y_out + arm_t
    beam = box(xc - 6, xc + 6, p.y_cell[1], ya1, zy0, zy1)
    arms = [box(xc - 6, xc + 6, ya0, y_in, zc - 6, zy1), box(xc - 6, xc + 6, y_out, ya1, zc - 6, zy1)]
    y = union_all([beam] + arms)
    for ya in (ya0, y_out):
        y = y.union(ycyl(6, ya, ya + arm_t, xc, zc))
    y = y.cut(ycyl(P.CLR["M5"] / 2, ya0 - 1, ya1 + 1, xc, zc))
    # M4 to the load cell free end (counterbored from below)
    for off in P.LOAD_CELL["hole_from_end"]:
        yy = p.y_cell[1] + off
        y = y.cut(cyl_between(P.CLR["M4"] / 2, zy0 - 1, zy1 + 1, xc, yy))
        y = y.cut(cyl_between(3.8, zy0 - 1, zy0 + 4.2, xc, yy))
    # rib under the beam between the arms, clear of the roller
    y = y.cut(box(xc - 3, xc + 3, y_in + 4, y_out - 4, zy0 - 1, zy0 + 2.5))
    return y


# ====================================================================== exit block
def exit_pulley(p) -> cq.Workplane:
    """Grooved exit pulley, line-centre radius = exit.radius_mm, on a 5 mm pin."""
    L = layout(p)
    r = p.exit_r
    root = r - P.LINE_D / 2
    pts = [(2.5, -5.0), (r + 2.0, -5.0), (r + 2.0, -3.6), (r + 0.1, -1.0), (root, -0.55),
           (root, 0.55), (r + 0.1, 1.0), (r + 2.0, 3.6), (r + 2.0, 5.0), (2.5, 5.0)]
    prof = cq.Workplane("XZ").polyline(pts).close()
    pul = prof.revolve(360, (0, 0, 0), (0, 1, 0))
    # in XZ workplane local y is global z: revolve about local y = global z
    cx, cy = L["exit_c"]
    return pul.translate((cx, cy, L["z0"]))


FAIR_OUT = dict(od=6.0, id=3.0, w=2.5, name="MR63", mass=0.001)   # corner-side fairlead roller


def fairlead_positions(p):
    """[(x, y, roller_r), ...] inner (pod side) roller = 625, outer = MR63.
    The outer roller is small because a 625 at x = fair_x would overlap the
    exit pulley flange (centre distance 14 mm < 8 + 10)."""
    L = layout(p)
    g = p.fair_gap / 2
    return [(L["fair_x"], L["run_y"] - g - p.fair_roller_r, p.fair_roller_r),
            (L["fair_x"], L["run_y"] + g + FAIR_OUT["od"] / 2, FAIR_OUT["od"] / 2)]


def exit_block_bolts(p):
    ry = p.run_y
    return [ry - 23.25, ry + 23.5]


def exit_block(p) -> cq.Workplane:
    """Fairlead (two vertical rollers, 2 mm slot) + exit pulley housing +
    terminal zero seat, bolted to the deck-frame end wall."""
    L = layout(p)
    z0 = L["z0"]
    cx, cy = L["exit_c"]
    (fx, fy_in, r_in), (_, fy_out, r_out) = fairlead_positions(p)
    ry = L["run_y"]
    gap = 5.5            # half gap between plates (rollers/pulley are 10 tall)
    pt = 6.0
    xw = p.end_wall_x[0]  # 108, end wall outer face
    y_s0, y_s1 = ry - 27.0, ry - 19.5          # inner pillar (97 .. 104.5)
    y_n0, y_n1 = ry + 19.5, cy + 20.0          # outer pillar (143.5 .. 152)
    plates = []
    for zlo, zhi in ((z0 - gap - pt, z0 - gap), (z0 + gap, z0 + gap + pt)):
        plates.append(union_all([
            cyl_between(13.0, zlo, zhi, cx, cy),
            cyl_between(r_in + 3.0, zlo, zhi, fx, fy_in),
            box(xw, cx, y_s0, cy + 8, zlo, zhi),
            box(xw, fx + 3, y_s0, y_n1, zlo, zhi),
        ]))
    blk = union_all(plates)
    pil_s = box(xw, fx + 10, y_s0, y_s1, z0 - gap - pt, z0 + gap + pt)
    pil_n = box(xw, fx + 3, y_n0, y_n1, z0 - gap - pt, z0 + gap + pt)
    blk = union_all([blk, pil_s, pil_n])
    # zero seat: lips around the pulley over the departure arc, 5 mm slot left
    seat = []
    for zlo, zhi in ((z0 + 2.5, z0 + gap), (z0 - gap, z0 - 2.5)):
        ring = cyl_between(13.0, zlo, zhi, cx, cy).cut(cyl_between(11.2, zlo - 1, zhi + 1, cx, cy))
        a0, a1 = math.radians(-100), math.radians(15)
        wedge = cq.Workplane("XY").polyline([(0, 0), (30 * math.cos(a0), 30 * math.sin(a0)), (30, -30),
                                             (30, 30 * math.tan(a1)), (30 * math.cos(a1), 30 * math.sin(a1))]
                                            ).close().extrude(zhi - zlo + 2).translate((cx, cy, zlo - 1))
        seat.append(ring.intersect(wedge))
    blk = union_all([blk] + seat)
    # pulley pin in a 625 pair (seats in both plates)
    s625 = P.B625["od"] / 2 + P.PRESS / 2
    blk = blk.cut(cyl_between(s625, z0 + gap + pt - P.B625["w"], z0 + gap + pt + 1, cx, cy))
    blk = blk.cut(cyl_between(s625, z0 - gap - pt - 1, z0 - gap - pt + P.B625["w"], cx, cy))
    blk = blk.cut(cyl_between(3.0, z0 - gap - pt - 1, z0 + gap + pt + 1, cx, cy))
    # fairlead rollers: M5 (625 pair) and M3 (MR63 pair) with race shoulders
    for y, bolt, sh in ((fy_in, "M5", 4.2), (fy_out, "M3", 2.6)):
        blk = blk.cut(cyl_between(P.CLR[bolt] / 2, z0 - gap - pt - 1, z0 + gap + pt + 1, fx, y))
        blk = blk.cut(hexprism(P.NUT[bolt], 4.2, (fx, y, z0 - gap - pt + 2.0)))
        for zz in ((z0 - gap, z0 - gap + 0.5), (z0 + gap - 0.5, z0 + gap)):
            blk = blk.union(tube(sh, P.CLR[bolt] / 2, zz[1] - zz[0], (fx, y, (zz[0] + zz[1]) / 2)))
    # MR63 stack is 5 mm tall: spacer bosses fill the rest of the 11 mm gap
    for zz in ((z0 - gap, z0 - 2.5), (z0 + 2.5, z0 + gap)):
        blk = blk.union(tube(2.6, P.CLR["M3"] / 2, zz[1] - zz[0], (fx, fy_out, (zz[0] + zz[1]) / 2)))
    # M4 mounting into the end wall (horizontal, inserts in this part)
    for y in exit_block_bolts(p):
        for zz in (z0 - 6.5, z0 + 6.5):
            blk = blk.cut(xcyl(P.INSERT["M4"] / 2, xw - 1, xw + 8, y, zz))
    # line passage through the mounting face region
    blk = blk.cut(box(xw - 1, fx - 8.5, ry - 8, ry + 8, z0 - 3.5, z0 + 3.5))
    return blk.intersect(box(xw, xw + 60, 0, 200, 0, 400))


def pulley_pin(p) -> cq.Workplane:   # hardware placeholder: 5 mm steel pin
    L = layout(p)
    cx, cy = L["exit_c"]
    return cyl_between(2.5, L["z0"] - 11.5, L["z0"] + 11.5, cx, cy)


# ====================================================================== hardware placeholders
def hardware(p):
    """Non-printed parts of one TR lower-deck module as (name, solid, mass_kg)."""
    L = layout(p)
    z0 = L["z0"]
    out = []
    mx, mz = L["motor_x"], L["motor_z"]
    y0 = p.y_inner_wall[1]
    s = P.NEMA17["size"] / 2
    motor = box(mx - s, mx + s, y0 - P.NEMA17["length"], y0, mz - s, mz + s)
    motor = motor.union(ycyl(P.NEMA17["boss_d"] / 2, y0, y0 + 2, mx, mz))
    motor = motor.union(ycyl(2.5, y0, y0 + P.NEMA17["shaft_len"], mx, mz))
    out.append(("nema17", motor, P.NEMA17["mass"]))
    out.append(("axle_m8", ycyl(4.0, p.y_inner_wall[1] - 4, p.y_outer_wall[0] + 4, L["drum_x"], L["drum_z"]), P.HW_MASS["m8_axle"]))
    for y in (p.y_flange_in[1], p.y_flange_out[0] - P.B608["w"]):
        out.append(("608", ycyl(11, y, y + 7, L["drum_x"], L["drum_z"]).cut(ycyl(4.05, y - 1, y + 8, L["drum_x"], L["drum_z"])), P.B608["mass"]))
    # load cell
    xc = L["cell_x"]
    lc = box(xc - 6.35, xc + 6.35, p.y_cell[1], p.y_cell[0], *L["cell_z"])
    out.append(("load_cell_5kg", lc, P.LOAD_CELL["mass"]))
    # roller bolts / bearings
    for x, z, kind in L["sr"]:
        out.append(("m5_bolt", ycyl(2.5, p.y_rollers[1] - 4, p.y_outer_wall[0] + 1, x, z) if kind == "fixed"
                    else ycyl(2.5, p.y_rollers[1] - 3.5, p.y_rollers[0] + 1.5, x, z), P.HW_MASS["m5_bolt"]))
        y0r, y1r = (p.y_rollers[1], p.y_rollers[0]) if kind == "fixed" else (p.y_rollers[1] + 1, p.y_rollers[0] - 1)
        brg = union_all([ycyl(8, y0r, y0r + 5, x, z), ycyl(8, y1r - 5, y1r, x, z)]).cut(ycyl(2.55, y0r - 1, y1r + 1, x, z))
        out.append(("625x2", brg, 2 * P.B625["mass"]))
    (fx, fyi, ri), (_, fyo, ro) = fairlead_positions(p)
    out.append(("625x2_fairlead", tube(ri, 2.5, 10, (fx, fyi, z0)), 2 * P.B625["mass"]))
    out.append(("m5_bolt", cyl_between(2.5, z0 - 12, z0 + 12, fx, fyi), P.HW_MASS["m5_bolt"]))
    out.append(("mr63x2_fairlead", tube(ro, 1.5, 5, (fx, fyo, z0)), 2 * FAIR_OUT["mass"]))
    out.append(("m3_bolt", cyl_between(1.5, z0 - 12, z0 + 12, fx, fyo), P.HW_MASS["m3_bolt"]))
    out.append(("pin5_625x2", pulley_pin(p), 2 * P.B625["mass"] + 0.004))
    return out
