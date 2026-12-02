"""Corner post kit (modelled for the BL post, post-local frame: post axis at
the origin, spoilboard top z = 0, the stock corner at (+offset, +offset)).

Chain: spoilboard corner clamp bracket -> 20x20 extrusion (or 2 x 12 mm
tubes) -> post socket -> 12 mm rod; split collars set the line heights;
swivel rings carry the line terminals; gauge blocks set the collars.
"""
from __future__ import annotations

import math

import cadquery as cq

from . import params as P
from .common import box, cyl, cyl_between, xcyl, ycyl, tube, hexprism, union_all

SPOIL_MARGIN = 60.0        # spoilboard extends this far beyond the stock corner
ARM_Z = 12.0               # arm centre height above the spoilboard top
SOCKET_TOP = 24.0          # top face of the post socket (z, post frame)
POST_BOTTOM = -26.0
COLLAR_H = 10.0
RING_H = 8.0
RING_EYE_R = 17.0          # terminal eye radius from the post axis


def _diag(w, ang=45.0):
    return w.rotate((0, 0, 0), (0, 0, 1), ang)


def arm_geometry(p):
    off = p.post_offset
    corner = off - SPOIL_MARGIN                       # spoilboard corner (x = y)
    d_corner = corner * math.sqrt(2)                  # distance post -> spoilboard corner
    s_in = 22.0                                       # socket pocket bottom (from post axis)
    b_in = d_corner - 6.0                             # bracket pocket bottom
    return dict(corner=corner, d_corner=d_corner, s_in=s_in, b_in=b_in, arm_len=round(b_in - s_in - 1.0))


def _arm_pocket(start, depth, arm="extrusion"):
    """Pocket along +x from `start` (to be rotated 45 deg)."""
    if arm == "extrusion":
        a = P.EXTRUSION["size"] + 0.4
        return box(start, start + depth, -a / 2, a / 2, ARM_Z - a / 2, ARM_Z + a / 2)
    return union_all([xcyl(6.2, start, start + depth, y, ARM_Z) for y in (-8.0, 8.0)])


def corner_bracket(p, arm="extrusion") -> cq.Workplane:
    g = arm_geometry(p)
    c = g["corner"]
    jaw = 56.0
    t = 6.0
    top = union_all([box(c, c + jaw, c, c + 115, 0, t), box(c, c + 115, c, c + jaw, 0, t)])
    lips = union_all([box(c - 6, c, c - 6, c + 115, -44, t), box(c - 6, c + 115, c - 6, c, -44, t)])
    # lower jaws with thumbscrew bosses (spoilboard 12..40 thick)
    lower = union_all([box(c - 6, c + 30, c + 70, c + 100, -52, -44), box(c + 70, c + 100, c - 6, c + 30, -52, -44)])
    b = union_all([top, lips, lower])
    # arm boss: 45 deg, outward from the corner
    boss = box(-40, 0, -17, 17, 0, ARM_Z + 14).union(box(-40, 0, -17, 17, -44, 0))
    boss = _diag(boss).translate((c, c, 0))
    b = b.union(boss)
    pk = _diag(_arm_pocket(-60, 52, arm)).translate((c, c, 0))
    b = b.cut(pk)
    # arm retention: M4 through the boss top into the extrusion T-nut / tube
    for dd in (-30, -16):
        x, y = c + dd / math.sqrt(2), c + dd / math.sqrt(2)
        b = b.cut(cyl_between(P.CLR["M4"] / 2, ARM_Z, ARM_Z + 15, x, y))
    # thumbscrews (M6, captive nut in the lower jaw) and wood screws in the top jaw
    for (x, y) in ((c + 12, c + 85), (c + 85, c + 12)):
        b = b.cut(cyl_between(3.2, -53, -43, x, y))
        b = b.cut(hexprism(11.6, 5.2, (x, y, -48)))
    for (x, y) in ((c + 28, c + 90), (c + 90, c + 28)):
        b = b.cut(cyl_between(2.4, -1, t + 1, x, y)).cut(cyl_between(4.6, t - 2.5, t + 1, x, y))
    # ribs
    b = b.union(box(c + jaw - 3, c + jaw, c + jaw, c + 115, t, t + 8)).union(box(c + jaw, c + 115, c + jaw - 3, c + jaw, t, t + 8))
    return b


def post_socket(p, arm="extrusion") -> cq.Workplane:
    g = arm_geometry(p)
    s = cyl_between(15, POST_BOTTOM, SOCKET_TOP)
    s = s.union(_diag(box(0, g["s_in"] + 34, -17, 17, ARM_Z - 14, ARM_Z + 14)))
    s = s.cut(cyl_between(P.POST_ROD["d"] / 2 + 0.1, POST_BOTTOM - 1, SOCKET_TOP + 1))
    s = s.cut(_diag(_arm_pocket(g["s_in"], 40, arm)))
    # pinch slot + 2 M4 for the rod, M4 retention for the arm
    s = s.cut(_diag(box(-20, -5, -0.8, 0.8, POST_BOTTOM - 1, SOCKET_TOP + 1), 225))
    for zz in (POST_BOTTOM + 8, SOCKET_TOP - 8):
        s = s.cut(_diag(ycyl(P.CLR["M4"] / 2, -20, 20, -11, zz), 225))
        s = s.cut(_diag(hexprism(P.NUT["M4"], 3.5, (-11, 9, zz), "y"), 225))
    for dd in (g["s_in"] + 10, g["s_in"] + 24):
        x = y = dd / math.sqrt(2)
        s = s.cut(cyl_between(P.CLR["M4"] / 2, ARM_Z, ARM_Z + 15, x, y))
    return s


def split_collar(p) -> cq.Workplane:
    c = tube(14, P.POST_ROD["d"] / 2 + 0.15, COLLAR_H, (0, 0, COLLAR_H / 2))
    c = c.union(box(10, 22, -7, 7, 0, COLLAR_H))
    c = c.cut(box(10, 23, -0.8, 0.8, -1, COLLAR_H + 1)).cut(box(5, 12, -0.8, 0.8, -1, COLLAR_H + 1))
    c = c.cut(ycyl(P.CLR["M4"] / 2, -8, 8, 17, COLLAR_H / 2))
    c = c.cut(hexprism(P.NUT["M4"], 3.4, (17, -5.5, COLLAR_H / 2), "y"))
    return c


def swivel_ring(p) -> cq.Workplane:
    r = tube(11, P.POST_ROD["d"] / 2 + 0.35, RING_H, (0, 0, RING_H / 2))
    ear = box(8, RING_EYE_R + 5, -5, 5, 1, RING_H - 1).union(cyl_between(5, 1, RING_H - 1, RING_EYE_R, 0))
    r = r.union(ear).cut(cyl_between(2.2, -1, RING_H + 1, RING_EYE_R, 0))
    r = r.cut(cyl_between(P.POST_ROD["d"] / 2 + 0.35, -1, RING_H + 1))
    return r


def line_terminal(p) -> cq.Workplane:
    """Seats against the exit-block zero lips (head 9 mm > 5 mm slot)."""
    L = 18.0
    t = cyl_between(4.5, 0, L - 6).union(
        cq.Workplane("XY").add(cq.Solid.makeCone(4.5, 1.5, 6, cq.Vector(0, 0, L - 6))))
    t = t.cut(cyl_between(1.0, -1, L + 1))                  # line through, knot below
    t = t.cut(cyl_between(2.6, -1, 5))                      # knot pocket
    hook = tube(5.5, 2.5, 3, (0, -7.0, 1.5)).union(box(-2.5, 2.5, -4, 0, 0, 3))
    t = t.union(hook)
    return t.rotate((0, 0, 0), (1, 0, 0), 0)


def gauge_height(p, stock_t):
    lo = p.levels[p.decks[0]]
    return stock_t + lo - SOCKET_TOP - COLLAR_H - RING_H / 2


def height_gauge(p, stock_t) -> cq.Workplane:
    """C-shaped block clipped on the post between socket top and lower collar."""
    h = gauge_height(p, stock_t)
    g = box(-14, 14, -14, 14, 0, h).cut(cyl_between(P.POST_ROD["d"] / 2 + 0.3, -1, h + 1))
    g = g.cut(box(-5.9, 5.9, 0, 15, -1, h + 1))
    # engraved thickness label notches (one per 3 mm) on the side
    for k in range(int(stock_t // 3)):
        g = g.cut(box(13, 15, -12 + k * 2.2, -11 + k * 2.2, h - 6, h - 1))
    return g.translate((0, 0, SOCKET_TOP))


def deck_spacer(p) -> cq.Workplane:
    """Sets the upper ring exactly (hi - lo) above the lower ring."""
    if len(p.decks) < 2:
        return None
    dz = p.levels[p.decks[1]] - p.levels[p.decks[0]]
    h = dz - 2 * COLLAR_H - RING_H - 1.0
    g = box(-14, 14, -14, 14, 0, h).cut(cyl_between(P.POST_ROD["d"] / 2 + 0.3, -1, h + 1))
    return g.cut(box(-5.9, 5.9, 0, 15, -1, h + 1))


def stack_positions(p, stock_t=None):
    """z of collars / rings on the post (post frame) for a given stock thickness."""
    t = p.stock_t if stock_t is None else stock_t
    out = []
    for lv in p.decks:
        line_z = t + p.anchor_h[lv]
        out.append(dict(level=lv, line_z=line_z, collar_lo=line_z - RING_H / 2 - COLLAR_H,
                        ring=line_z - RING_H / 2, collar_hi=line_z + RING_H / 2 + 0.5))
    return out


def assembled_post(p, with_hardware=True):
    """List of (name, solid, printed) for the full BL post kit in post frame."""
    g = arm_geometry(p)
    items = [("post_corner_bracket", corner_bracket(p), True), ("post_socket", post_socket(p), True)]
    st = stack_positions(p)
    for s in st:
        items.append(("post_collar", split_collar(p).translate((0, 0, s["collar_lo"])), True))
        items.append(("swivel_ring", swivel_ring(p).rotate((0, 0, 0), (0, 0, 1), 45).translate((0, 0, s["ring"])), True))
        items.append(("post_collar", split_collar(p).translate((0, 0, s["collar_hi"])), True))
    items.append(("height_gauge", height_gauge(p, p.stock_t), True))
    if with_hardware:
        items.append(("post_rod_12", cyl_between(6, POST_BOTTOM, POST_BOTTOM + P.POST_ROD["l"]), False))
        a = P.EXTRUSION["size"]
        ext = _diag(box(g["s_in"] + 0.5, g["s_in"] + 0.5 + g["arm_len"], -a / 2, a / 2, ARM_Z - a / 2, ARM_Z + a / 2))
        items.append(("extrusion_2020", ext, False))
        c = g["corner"]
        items.append(("spoilboard", box(c, c + 400, c, c + 400, -18, 0), False))
        items.append(("stock", box(p.post_offset, p.post_offset + 340, p.post_offset, p.post_offset + 340, 0, p.stock_t), False))
    return items
