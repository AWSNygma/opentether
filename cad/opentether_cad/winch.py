"""Winch module (one line): drum, GT2 belt drive (stock 16T motor pulley,
printed 96T drum pulley, closed-loop 9 mm belt), slotted motor mount, tension
sensor, fairlead + exit pulley block. Modelled at the TR corner of the lower deck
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
                     slot_z, union_all, cut_all, belt_loop_y)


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
    L["drive_dir"] = (-math.cos(a), math.sin(a))             # drum -> motor unit vector, (x, z)
    # upper (tight) belt span tangent angle on the drum pulley, TR frame (deg from +x)
    beta = math.degrees(math.asin((p.rp_drum - p.rp_motor) / p.centre_dist))
    L["belt_beta"] = beta
    L["belt_alpha"] = math.degrees(math.atan2(L["drive_dir"][1], L["drive_dir"][0])) + 90.0 - beta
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


def hex_bore_corners(clearance):
    """Across-corners size for hexprism() of a bore that slides on the REX
    shaft (7 mm across flats + clearance)."""
    return (P.HEX_SHAFT["across_flats"] + clearance) / math.cos(math.radians(30))


# ====================================================================== drum
def drum(p, fast=False) -> cq.Workplane:
    """Helical-groove drum, axis along y, two 608 seats, line anchor."""
    L = layout(p)
    root = p.drum_root_r
    land = root + 1.3
    yo, yi = p.y_flange_out[0], p.y_flange_in[1]          # 154 .. 92
    length = yo - yi
    # model along +z from 0 (inner end, pulley side) to length (outer end)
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
    # bore: the drum slides on an 8 mm REX (rounded-hex) shaft; bore is a 7 mm
    # hex so the shaft drives it while it slides axially (self-traversing). The
    # shaft itself is carried by two 608 in the frame, not in the drum.
    body = body.cut(hexprism(hex_bore_corners(0.25), length + 2, (0, 0, length / 2)))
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
    """|y| of the departure point (TR). v0.2 self-traversing drum: the follower
    keeps the departure fixed in space at run_y for every payout."""
    return p.run_y


# ====================================================================== belt drive
def pulley96_y(p):
    """Axial layout of the printed drum pulley: (teeth y0, teeth y1, flange y1, hub y0, hub y1)."""
    yc = (p.y_belt[0] + p.y_belt[1]) / 2
    t0, t1 = yc - 5.5, yc + 5.5                     # 11 mm toothed face for the 9 mm belt
    return t0, t1, t1 + 1.2, p.y_inner_wall[0] + 3.0, p.y_drive[0] - 0.5


def pulley96(p, fast=False) -> cq.Workplane:
    """Printed GT2 96T pulley for a 9 mm belt (pitch dia 61.1, OD 60.6), one
    guide flange on the drum side (the double-flanged 16T sets the tracking).
    Hub with a 7 mm hex bore on the REX shaft, axially fixed by an M3 set screw
    in a heat-set insert. Built along +z from the motor side, then placed."""
    L = layout(p)
    t0, t1, f1, h0, h1 = pulley96_y(p)
    r_od = p.rp_drum - P.GT2["pld"]                 # 30.30
    rim_in = 26.0
    z = lambda y: y - h0                            # local z from the hub start
    g = cyl_between(r_od, z(t0), z(t1)).cut(cyl_between(rim_in, z(t0) - 1, z(t1) + 1))
    g = g.union(cyl_between(r_od + 1.0, z(t1), z(f1)))                       # guide flange (r 31.3)
    g = g.union(cyl_between(rim_in + 0.5, z(f1) - 5.0, z(f1)))               # web, drum side
    g = g.union(cyl_between(9.0, z(h0), z(h1)))                              # hub
    for k in range(6):                                                       # web lightening holes
        a = math.radians(30 + 60 * k)
        g = g.cut(cyl_between(4.5, z(f1) - 6, z(f1) + 1, 17.5 * math.cos(a), 17.5 * math.sin(a)))
    if not fast:
        # GT2 grooves (approximation of the 2 mm profile: r 0.6 at OD - 0.16,
        # depth 0.76). Use a pulley generator for the final print if preferred.
        rc = r_od - 0.16
        pts = [(rc * math.cos(2 * math.pi * k / p.pulley_drum_z), rc * math.sin(2 * math.pi * k / p.pulley_drum_z))
               for k in range(p.pulley_drum_z)]
        grooves = cq.Workplane("XY").pushPoints(pts).circle(0.6).extrude(t1 - t0 + 0.2).translate((0, 0, z(t0) - 0.2))
        g = g.cut(grooves)
    g = g.cut(hexprism(hex_bore_corners(0.2), h1 - h0 + 2, (0, 0, (h1 - h0) / 2)))
    # M3 set screw: radial heat-set insert in the hub, between the web and the drum
    g = g.cut(xcyl(P.INSERT["M3"] / 2, 2.5, 9.5, 0, z(h1) - 2.3))
    g = g.rotate((0, 0, 0), (1, 0, 0), -90)         # local z -> +y
    return g.translate((L["drum_x"], h0, L["drum_z"]))


def pulley16(p) -> cq.Workplane:
    """Stock GT2 16T pulley (steel/aluminium, 5 mm bore, 9 mm belt), placeholder."""
    L = layout(p)
    q = P.PULLEY16
    y0 = p.y_pulley16[0]
    mx, mz = L["motor_x"], L["motor_z"]
    ya = y0 + q["hub_l"]
    yb = ya + q["flange_t"]
    yc = yb + q["teeth_l"]
    parts = [ycyl(q["hub_d"] / 2, y0, ya, mx, mz), ycyl(q["flange_d"] / 2, ya, yb, mx, mz),
             ycyl(p.rp_motor - P.GT2["pld"], yb, yc, mx, mz), ycyl(q["flange_d"] / 2, yc, yc + q["flange_t"], mx, mz)]
    return union_all(parts).cut(ycyl(q["bore"] / 2, y0 - 1, yc + 2, mx, mz))


def belt(p, slot=0.0) -> cq.Workplane:
    """Closed GT2 9 mm belt around both pulleys (pitch line +0.38 back, -1.0 to
    the tooth tips). `slot` moves the motor along the line of centres."""
    L = layout(p)
    dx, dz = L["drive_dir"]
    mx, mz = L["motor_x"] + dx * slot, L["motor_z"] + dz * slot
    g = P.GT2
    return belt_loop_y([(L["drum_x"], L["drum_z"], p.rp_drum), (mx, mz, p.rp_motor)],
                       g["back"], g["pld"] + g["tooth_h"], *p.y_belt)


# ====================================================================== motor mount
MOUNT_X = (8.0, 92.0)


def motor_zone_x(p, margin=1.0):
    """x range kept clear for the NEMA17 body over the full tension-slot travel."""
    L = layout(p)
    dx, _ = L["drive_dir"]
    s0, s1 = p.tension_slot
    xs = [L["motor_x"] + dx * s for s in (s0, s1)]
    h = P.NEMA17["size"] / 2 + margin
    return min(xs) - h, max(xs) + h


def motor_zone_z(p, dz=0.0, margin=1.0):
    L = layout(p)
    _, ddz = L["drive_dir"]
    s0, s1 = p.tension_slot
    zs = [L["motor_z"] + ddz * s for s in (s0, s1)]
    h = P.NEMA17["size"] / 2 + margin
    return min(zs) - h + dz, max(zs) + h + dz


def motor_mount_bolts(p):
    """x of the M4 bolts from the motor-mount flanges into the deck-frame rails
    (bottom, top). Bottom bolts only outside the motor zone."""
    x0, x1 = MOUNT_X
    xm0 = motor_zone_x(p)[0]
    bottom = [x for x in (x0 + 6.0, x0 + 28.0) if x < xm0 - 6.0]
    top = [x0 + 10, x1 - 10, (x0 + x1) / 2]
    return bottom, top


def motor_mount(p) -> cq.Workplane:
    """Inner shaft support + NEMA17 mount with a tensioning slot along the line
    of centres (GT2 belt). In the motor zone the plate reaches down to the deck
    bottom (z0 - 28) because the motor sits low (clears the load cell/yoke with
    the tight belt span)."""
    L = layout(p)
    y1, y0 = p.y_inner_wall           # 67.5 .. 62.5
    zb, zt = L["z0"] - 20.0, L["z0"] + 44.0
    zlow = L["z0"] - 28.0
    x0, x1 = MOUNT_X
    xm0, xm1 = motor_zone_x(p)
    plate = box(x0, x1, y0, y1, zb, zt)
    plate = plate.union(box(xm0 - 1.5, x1, y0, y1, zlow, zb + 0.01))           # low extension under the motor
    plate = plate.union(box(x0, xm0 - 1.5, y0 - 6, y0, zb, zb + 5))           # bottom flange
    plate = plate.union(box(x0, x1, y0 - 6, y0, zt - 5, zt))                  # top flange
    # stiffening ribs on the motor side
    for x in (x0 + 2.4, x1 - 2.4):
        plate = plate.union(box(x - 1.2, x + 1.2, y0 - 6, y0, zb, zt))
    plate = plate.union(box(xm0 - 2.7, xm0 - 0.3, y0 - 6, y0, zlow, zt))       # rib at the motor zone edge
    # inner 608 seat for the REX shaft (self-traversing): boss with a 22 mm
    # bore 7 mm deep from the inner face + an 8.4 through hole for the 8 mm tip
    plate = plate.union(ycyl(13.0, 58.0, 69.5, L["drum_x"], L["drum_z"]))
    plate = plate.cut(ycyl(P.B608["od"] / 2 + P.PRESS / 2, 58.0, 58.0 + P.B608["w"], L["drum_x"], L["drum_z"]))
    plate = plate.cut(ycyl(P.CLR["M8"] / 2, 57.0, 69.6, L["drum_x"], L["drum_z"]))
    # motor: 22 mm boss slot + 4 M3 slots along the line of centres
    mx, mz = L["motor_x"], L["motor_z"]
    dx, dz = L["drive_dir"]
    s0, s1 = p.tension_slot
    plate = plate.cut(slot_y(mx + dx * s0, mz + dz * s0, mx + dx * s1, mz + dz * s1,
                             P.NEMA17["boss_d"] + 0.6, y0 - 10, y1 + 5))
    hp = P.NEMA17["hole_pitch"] / 2
    for ex in (-hp, hp):
        for ez in (-hp, hp):
            plate = plate.cut(slot_y(mx + ex + dx * s0, mz + ez + dz * s0, mx + ex + dx * s1,
                                     mz + ez + dz * s1, P.CLR["M3"], y0 - 10, y1 + 5))
            # M3 head counterbores on the belt side
            plate = plate.cut(slot_y(mx + ex + dx * s0, mz + ez + dz * s0, mx + ex + dx * s1,
                                     mz + ez + dz * s1, 6.4, y1 - 2.0, y1 + 1))
    # clear the motor body (whole slot travel) in the flanges and ribs
    zz0, zz1 = motor_zone_z(p)
    plate = plate.cut(box(xm0, xm1 + 5, y0 - 7, y0, zz0, zz1))
    # M4 holes in the flanges (to inserts in the deck rails)
    bot, top = motor_mount_bolts(p)
    for x in bot:
        plate = plate.cut(cyl_between(P.CLR["M4"] / 2, zb - 1, zb + 6, x, y0 - 3))
    for x in top:
        plate = plate.cut(cyl_between(P.CLR["M4"] / 2, zt - 6, zt + 1, x, y0 - 3))
    # lightening window above the drum axle
    plate = plate.cut(box(16, 50, y0 - 1, y1 + 1, L["drum_z"] + 15, zt - 8))
    return plate


def axle_spacer_inner(p) -> cq.Workplane:
    """Shaft spacer over the round 8 mm tip between the outer 608 and the drum
    outer flange; sets the drum's home (fully-wound) position on the shaft."""
    L = layout(p)
    y0, y1 = p.y_flange_out[0] + 0.5, p.y_flange_out[0] + 4.0
    return ycyl(7.0, y0, y1, L["drum_x"], L["drum_z"]).cut(ycyl(P.CLR["M8"] / 2, y0 - 1, y1 + 1, L["drum_x"], L["drum_z"]))


def follower(p) -> cq.Workplane:
    """Fixed follower tooth (PTFE or printed), bolted to the sensor bracket,
    that rides in the empty groove next to the departure point and advances the
    self-traversing drum one groove pitch per turn. Modelled at the departure
    (x = drum_x, y = run_y, drum bottom)."""
    L = layout(p)
    x, z0 = L["drum_x"], L["z0"]
    root = p.drum_root_r
    # small body standing up from the deck floor to the groove, with a tooth
    base = box(x - 7, x + 7, p.run_y - 5, p.run_y + 5, L["deck_bot"], z0 - root - 2)
    post = box(x - 4, x + 4, p.run_y - 2.5, p.run_y + 2.5, L["deck_bot"], z0 - root + 0.6)
    tip = box(x - P.FOLLOWER["tip_w"] / 2, x + P.FOLLOWER["tip_w"] / 2, p.run_y - 1.0, p.run_y + 1.0,
              z0 - root - 1.0, z0 - root + 1.4)
    f = union_all([base, post, tip])
    # M3 to the sensor bracket / deck floor
    for dy in (-3.0, 3.0):
        f = f.cut(cyl_between(P.CLR["M3"] / 2, L["deck_bot"] - 1, L["deck_bot"] + 10, x, p.run_y + dy))
    return f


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
    # shallow crown-free lands at the ends keep the line on the roller (v0.2:
    # slim 0.6 mm lands so adjacent rollers clear in the shorter 72T drum run)
    t = t.union(ycyl(p.sr_sleeve_r + 0.6, y_out - 1.5, y_out, x, z).cut(ycyl(seat, y_out - 2, y_out + 1, x, z)))
    t = t.union(ycyl(p.sr_sleeve_r + 0.6, y_in, y_in + 1.5, x, z).cut(ycyl(seat, y_in - 1, y_in + 2, x, z)))
    return t


def sensor_bracket(p) -> cq.Workplane:
    """Holds the inner ends of the two fixed rollers; bolts to the outer wall
    with a bottom beam running under the centre roller."""
    L = layout(p)
    z0 = L["z0"]
    zb = L["deck_bot"]
    yo_face = p.y_outer_wall[1]                     # 155
    yp0, yp1 = p.y_drive[0] + 0.5, p.y_rollers[1]    # 92.5 .. 95.5 roller plate
    xs = [r[0] for r in L["sr"] if r[2] == "fixed"]
    zr = z0 - p.sr_line_r
    x0, x1 = xs[0] - 6, xs[1] + 6
    plate = box(x0, x1, yp0, yp1, zb, zr + 1)
    for x in xs:
        plate = plate.union(ycyl(6.6, yp0, yp1, x, zr))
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
    # M4 to the load cell free end (counterbored from below, M4 SHCS head 7.0)
    for off in P.LOAD_CELL["hole_from_end"]:
        yy = p.y_cell[1] + off
        y = y.cut(cyl_between(P.CLR["M4"] / 2, zy0 - 1, zy1 + 1, xc, yy))
        y = y.cut(cyl_between(3.6, zy0 - 1, zy0 + 4.2, xc, yy))
    # v0.2 belt drive: the tight GT2 span passes under the drum-side edge of the
    # beam end; narrow the beam to xc - 4.5 there and chamfer the lower edge.
    yb0, yb1 = p.y_cell[1] - 1, p.y_belt[1] + 2.5
    y = y.cut(box(xc - 7, xc - 4.5, yb0, yb1, zy0 - 1, zy1 + 1))
    ch = 1.5
    tri = (cq.Workplane("XZ").polyline([(xc - 4.5 - 0.01, zy0 - 0.01), (xc - 4.5 + ch, zy0 - 0.01),
                                         (xc - 4.5 - 0.01, zy0 + ch)]).close()
           .extrude(-(yb1 - yb0)).translate((0, yb0, 0)))
    y = y.cut(tri)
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
    out.append(("gt2_pulley16", pulley16(p), P.PULLEY16["mass"]))
    out.append((f"gt2_belt_{p.belt_len:.0f}", belt(p), P.GT2["mass_per_m"] * p.belt_len / 1000))
    # self-traversing REX hex shaft through two 608 carried by the frame bosses
    y_sh0, y_sh1 = 58.0, p.y_outer_wall[0] + 4.0
    out.append(("rex_shaft_8mm", ycyl(4.0, y_sh0, y_sh1, L["drum_x"], L["drum_z"]), P.HEX_SHAFT["mass"]))
    for y in (60.0, 157.0):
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
