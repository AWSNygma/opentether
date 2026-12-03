"""Corner post kit, v0.2 braced truss (review P-1).

Modelled for the BL post in the post-local frame: post (mast) axis at the
origin, table/spoilboard top z = 0, the stock corner toward (+offset, +offset).

A vertical 25 mm steel tube mast carries the line collars; three 2020 struts
splay down to feet on the table at 120 deg, so the post is stiff (>= 500 N/mm,
isotropic) in every horizontal direction at both line heights.  The stiffness
is computed in `post_fea.py`.  Chain:

  base bracket (clamps the table corner, holds the mast foot and the lower
  strut ends) -> 25 mm steel tube mast -> apex gusset (upper strut ends) ->
  3 x 2020 struts -> 3 strut feet.  Split collars set the line heights; swivel
  rings carry the line terminals; gauge blocks set the collars.
"""
from __future__ import annotations

import math

import cadquery as cq

from . import params as P
from .common import box, cyl, cyl_between, xcyl, ycyl, tube, hexprism, union_all

SPOIL_MARGIN = 60.0        # spoilboard extends this far beyond the stock corner
MAST_OD = P.POST_TUBE["od"]        # 25 mm steel tube
MAST_TOP = 175.0
BASE_Z = 0.0
FOOT_R = 170.0             # strut feet radius on the table (post_fea.py)
COLLAR_H = 12.0
RING_H = 8.0
RING_EYE_R = 22.0          # terminal eye radius from the mast axis
STRUT = P.EXTRUSION["size"]        # 2020


def _diag(w, ang=45.0):
    return w.rotate((0, 0, 0), (0, 0, 1), ang)


def arm_geometry(p):
    """Footprint description used by the setup-layout drawing and part notes.
    `offset` = post distance in x and y from the stock corner (TOML anchors)."""
    off = p.post_offset
    foot = FOOT_R
    # strut lengths (apex at MAST_TOP, upper line node) to the feet at z=0
    lo = p.levels[p.decks[0]]
    hi = p.levels[p.decks[-1]]
    stock = p.stock_t
    line_hi = stock + hi
    l_apex = round(math.hypot(foot, MAST_TOP))
    l_mid = round(math.hypot(foot, line_hi))
    return dict(offset=off, foot_r=foot, mast_len=round(MAST_TOP),
                strut_apex=l_apex, strut_mid=l_mid,
                d_corner=off * math.sqrt(2),                 # post -> stock corner (layout only)
                arm_len=l_mid)                               # back-compat alias


def foot_xy(k):
    a = math.radians(90 + 120 * k)
    return FOOT_R * math.cos(a), FOOT_R * math.sin(a)


# ------------------------------------------------------------- printed parts
def corner_bracket(p, arm="truss") -> cq.Workplane:
    """Base plate that clamps the table/spoilboard corner and sockets the mast
    foot and the three strut lower ends."""
    r_hub = MAST_OD / 2 + 7.0
    b = cyl_between(r_hub, 0.0, 16.0)                          # mast foot hub
    b = b.cut(cyl_between(MAST_OD / 2 + 0.3, 2.0, 17.0))       # mast socket
    b = b.cut(cyl_between(3.3, -1, 17.0))                     # drain / central bolt
    # three strut feet lugs at 120 deg
    for k in range(3):
        fx, fy = foot_xy(k)
        ux, uy = fx / FOOT_R, fy / FOOT_R
        lug = box(-STRUT / 2 - 1, STRUT / 2 + 1, -1.0, 46.0, 0, STRUT + 6).rotate(
            (0, 0, 0), (0, 0, 1), math.degrees(math.atan2(uy, ux)) - 90)
        b = b.union(lug)
    # table clamp plate reaching toward the stock corner (+x,+y), two thumbscrews
    plate = _diag(box(10, 150, -46, 46, -8, 0))
    b = b.union(plate)
    for d in (70, 120):
        x, y = d / math.sqrt(2), d / math.sqrt(2)
        b = b.cut(cyl_between(3.2, -9, 17, x, y))             # clamp screws into the table
    return b


def post_socket(p, arm="truss") -> cq.Workplane:
    """Apex gusset at the mast top: clamps the mast and sockets the three upper
    strut ends."""
    r_hub = MAST_OD / 2 + 7.0
    s = cyl_between(r_hub, MAST_TOP - 30, MAST_TOP)
    s = s.cut(cyl_between(MAST_OD / 2 + 0.2, MAST_TOP - 31, MAST_TOP + 1))
    # pinch slot + M4
    s = s.cut(box(-r_hub - 1, 0, -0.8, 0.8, MAST_TOP - 30, MAST_TOP + 1))
    s = s.cut(ycyl(P.CLR["M4"] / 2, -r_hub, r_hub, -MAST_OD / 2 - 4, MAST_TOP - 10))
    for k in range(3):
        fx, fy = foot_xy(k)
        ang = math.degrees(math.atan2(fy, fx))
        lug = box(-STRUT / 2 - 1, STRUT / 2 + 1, 0, 34.0, MAST_TOP - 30, MAST_TOP - 30 + STRUT + 6)
        lug = lug.rotate((0, 0, 0), (0, 0, 1), ang - 90)
        s = s.union(lug)
    return s


def strut_foot(p) -> cq.Workplane:
    """Printed foot pad that pins a 2020 strut lower end to the table."""
    f = box(-16, 16, -16, 16, 0, 6)
    f = f.union(box(-STRUT / 2, STRUT / 2, -STRUT / 2, STRUT / 2, 6, 6 + STRUT + 2))
    f = f.cut(cyl_between(P.CLR["M5"] / 2, -1, 7, 0, 0))      # anchor to the table
    f = f.cut(box(-STRUT / 2 + 2, STRUT / 2 - 2, -STRUT / 2 + 2, STRUT / 2 - 2, 7, 6 + STRUT + 3))
    return f


def split_collar(p) -> cq.Workplane:
    c = tube(MAST_OD / 2 + 5, MAST_OD / 2 + 0.2, COLLAR_H, (0, 0, COLLAR_H / 2))
    c = c.union(box(MAST_OD / 2, MAST_OD / 2 + 12, -7, 7, 0, COLLAR_H))
    c = c.cut(box(MAST_OD / 2, MAST_OD / 2 + 13, -0.8, 0.8, -1, COLLAR_H + 1))
    c = c.cut(box(2, MAST_OD / 2 + 2, -0.8, 0.8, -1, COLLAR_H + 1))
    c = c.cut(ycyl(P.CLR["M4"] / 2, -8, 8, MAST_OD / 2 + 7, COLLAR_H / 2))
    c = c.cut(hexprism(P.NUT["M4"], 3.4, (MAST_OD / 2 + 7, -5.5, COLLAR_H / 2), "y"))
    return c


def swivel_ring(p) -> cq.Workplane:
    r = tube(MAST_OD / 2 + 4, MAST_OD / 2 + 0.4, RING_H, (0, 0, RING_H / 2))
    ear = box(MAST_OD / 2, RING_EYE_R + 5, -5, 5, 1, RING_H - 1).union(
        cyl_between(5, 1, RING_H - 1, RING_EYE_R, 0))
    r = r.union(ear).cut(cyl_between(2.4, -1, RING_H + 1, RING_EYE_R, 0))
    r = r.cut(cyl_between(MAST_OD / 2 + 0.4, -1, RING_H + 1))
    return r


def line_terminal(p) -> cq.Workplane:
    """Seats against the exit-block zero lips (head 9 mm > 5 mm slot)."""
    L = 18.0
    t = cyl_between(4.5, 0, L - 6).union(
        cq.Workplane("XY").add(cq.Solid.makeCone(4.5, 1.5, 6, cq.Vector(0, 0, L - 6))))
    t = t.cut(cyl_between(1.0, -1, L + 1))
    t = t.cut(cyl_between(2.6, -1, 5))
    hook = tube(5.5, 2.5, 3, (0, -7.0, 1.5)).union(box(-2.5, 2.5, -4, 0, 0, 3))
    t = t.union(hook)
    return t


def gauge_height(p, stock_t):
    lo = p.levels[p.decks[0]]
    return stock_t + lo - COLLAR_H - RING_H / 2


def height_gauge(p, stock_t) -> cq.Workplane:
    """Block that sits on the table and sets the lower collar height on the mast."""
    h = gauge_height(p, stock_t)
    g = box(-18, 18, -18, 18, 0, h).cut(cyl_between(MAST_OD / 2 + 0.3, -1, h + 1))
    g = g.cut(box(-MAST_OD / 2 - 0.3, MAST_OD / 2 + 0.3, 0, 20, -1, h + 1))
    for k in range(int(stock_t // 3)):
        g = g.cut(box(17, 19, -16 + k * 2.2, -15 + k * 2.2, h - 6, h - 1))
    return g


def deck_spacer(p) -> cq.Workplane:
    if len(p.decks) < 2:
        return None
    dz = p.levels[p.decks[1]] - p.levels[p.decks[0]]
    h = dz - 2 * COLLAR_H - RING_H - 1.0
    g = box(-18, 18, -18, 18, 0, h).cut(cyl_between(MAST_OD / 2 + 0.3, -1, h + 1))
    return g.cut(box(-MAST_OD / 2 - 0.3, MAST_OD / 2 + 0.3, 0, 20, -1, h + 1))


def stack_positions(p, stock_t=None):
    """z of collars / rings on the mast (post frame) for a given stock thickness."""
    t = p.stock_t if stock_t is None else stock_t
    out = []
    for lv in p.decks:
        line_z = t + p.anchor_h[lv]
        out.append(dict(level=lv, line_z=line_z, collar_lo=line_z - RING_H / 2 - COLLAR_H,
                        ring=line_z - RING_H / 2, collar_hi=line_z + RING_H / 2 + 0.5))
    return out


def assembled_post(p, with_hardware=True):
    """List of (name, solid, printed) for the full BL post kit, post frame."""
    items = [("post_corner_bracket", corner_bracket(p), True),
             ("post_socket", post_socket(p), True)]
    for k in range(3):
        fx, fy = foot_xy(k)
        items.append(("strut_foot", strut_foot(p).translate((fx, fy, 0)), True))
    st = stack_positions(p)
    for s in st:
        items.append(("post_collar", split_collar(p).translate((0, 0, s["collar_lo"])), True))
        items.append(("swivel_ring", swivel_ring(p).rotate((0, 0, 0), (0, 0, 1), 45).translate((0, 0, s["ring"])), True))
        items.append(("post_collar", split_collar(p).translate((0, 0, s["collar_hi"])), True))
    items.append(("height_gauge", height_gauge(p, p.stock_t), True))
    if with_hardware:
        items.append(("mast_tube_25", cyl_between(MAST_OD / 2, BASE_Z, MAST_TOP), False))
        for k in range(3):
            fx, fy = foot_xy(k)
            for (zt, node_z) in (("apex", MAST_TOP), ("mid", p.stock_t + p.levels[p.decks[-1]])):
                a = STRUT
                L = math.hypot(math.hypot(fx, fy), node_z)
                ux, uy, uz = fx / L, fy / L, -node_z / L
                # strut as a thin box from node (0,0,node_z) to foot (fx,fy,0)
                strut = (cq.Workplane("XY").box(math.hypot(fx, fy, ), a, a, centered=(False, True, True)))
                ang = math.degrees(math.atan2(fy, fx))
                tilt = math.degrees(math.atan2(node_z, math.hypot(fx, fy)))
                strut = strut.rotate((0, 0, 0), (0, 1, 0), tilt).rotate((0, 0, 0), (0, 0, 1), ang).translate((fx, fy, 0))
                items.append(("strut_2020", strut, False))
        c = p.post_offset
        items.append(("spoilboard", box(c - 220, c + 220, c - 220, c + 220, -18, 0), False))
        items.append(("stock", box(p.post_offset, p.post_offset + 340, p.post_offset, p.post_offset + 340, 0, p.stock_t), False))
    return items
