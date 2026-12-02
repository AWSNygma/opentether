"""Tool modules sharing the router clamp: pen plotter plug, laser plug + air
nozzle, cross-line laser pointer holder. Modelled at the origin (tool axis z),
plug top at z = carriage height; translate to the carriage in the assembly."""
from __future__ import annotations

import math

import cadquery as cq

from . import params as P
from .common import box, cyl, cyl_between, xcyl, ycyl, tube, hexprism, union_all

PEN_MAX_D = 13.0
LASER_PATTERN = 32.0      # M3 square pattern on a 40 x 40 heatsink
LASER_FOCAL = 20.0        # module face -> focus


def _plug(p, h):
    d = p.router_d - 0.3
    b = cyl_between(d / 2, 0, h).union(cyl_between(d / 2 + 4, h, h + 3))
    return b


def pen_plug(p) -> cq.Workplane:
    h = p.carriage_h
    b = _plug(p, h)
    b = b.cut(cyl_between(11.2, -1, h + 4))                       # carrier bore
    b = b.cut(box(10, 13.2, -2.2, 2.2, -1, h - 6))                # anti-rotation key way
    for a in (0, 120, 240):                                       # lightening + cap screws
        x, y = 22 * math.cos(math.radians(a)), 22 * math.sin(math.radians(a))
        b = b.cut(cyl_between(7, 4, h - 4, x, y))
        b = b.cut(cyl_between(P.INSERT["M3"] / 2, h - 6, h + 4, 17 * math.cos(math.radians(a + 60)), 17 * math.sin(math.radians(a + 60))))
    return b


def pen_carrier(p) -> cq.Workplane:
    L = 60.0
    c = cyl_between(10.9, 0, L).cut(cyl_between(PEN_MAX_D / 2 + 0.2, -1, L + 1))
    c = c.union(box(10.5, 12.9, -1.9, 1.9, 10, L))                # key
    c = c.union(cyl_between(14, L - 3, L).cut(cyl_between(PEN_MAX_D / 2 + 0.2, L - 4, L + 1)))  # spring seat
    c = c.cut(xcyl(P.INSERT["M3"] / 2, 4, 12, 0, 8))              # pen thumbscrew
    return c.translate((0, 0, -20))


def pen_cap(p) -> cq.Workplane:
    h = p.carriage_h + 3
    c = cyl_between(30, h, h + 4).cut(cyl_between(7.2, h - 1, h + 5))
    for a in (60, 180, 300):
        x, y = 17 * math.cos(math.radians(a)), 17 * math.sin(math.radians(a))
        c = c.cut(cyl_between(P.CLR["M3"] / 2, h - 1, h + 5, x, y))
    c = c.union(tube(10, 7.2, 8, (0, 0, h - 4)))                  # spring guide
    return c


def laser_plug(p) -> cq.Workplane:
    h = 40.0
    b = _plug(p, h)
    b = b.cut(cyl_between(p.router_d / 2 - 3.5, 6, h + 4))
    b = b.union(box(-26, 26, -26, 26, -4, 6))
    b = b.cut(box(-21, 21, -21, 21, -5, 0.5))                     # heatsink locating recess
    hp = LASER_PATTERN / 2
    for x in (-hp, hp):
        for y in (-hp, hp):
            b = b.cut(cyl_between(P.CLR["M3"] / 2, -5, 7, x, y)).cut(cyl_between(3.1, 3.5, 7, x, y))
    for y in (-12, 0, 12):                                         # airflow slots for the fan
        b = b.cut(box(-14, 14, y - 3, y + 3, -5, 7))
    # air nozzle mount tab
    b = b.union(box(26, 36, -6, 6, -4, 6)).cut(cyl_between(P.INSERT["M3"] / 2, -5, 7, 31, 0))
    return b


def air_nozzle(p) -> cq.Workplane:
    """Clips to the laser plug tab; 6 mm barb, nozzle aimed at the focus."""
    n = box(26, 36, -6, 6, -10, -4).cut(cyl_between(P.CLR["M3"] / 2, -11, -3, 31, 0))
    tubeb = cyl_between(4.0, -40, -6, 31, 0).cut(cyl_between(1.6, -41, -5, 31, 0))
    n = n.union(tubeb)
    barb = xcyl(3.2, 36, 50, 0, -8).union(xcyl(3.8, 44, 47, 0, -8)).cut(xcyl(1.6, 30, 51, 0, -8))
    n = n.union(barb).cut(xcyl(1.6, 31, 37, 0, -8))
    return n


def crossline_holder(p) -> cq.Workplane:
    """12 mm cross-line laser clamp hanging under the carriage ring (60 deg),
    beam through the base-plate opening. Pod frame, stroke 0."""
    from .zaxis import CROSSLINE_ANG, CROSSLINE_R
    a = math.radians(CROSSLINE_ANG)
    z0 = p.carriage_z0
    rb = p.router_d / 2 + 4
    bx, by = rb * math.cos(a), rb * math.sin(a)
    cx, cy = CROSSLINE_R * math.cos(a), CROSSLINE_R * math.sin(a)
    pad = cyl_between(7, z0 - 5, z0, bx, by)
    clamp = cyl_between(9, z0 - 34, z0 - 0.5, cx, cy)
    web = cyl_between(5, z0 - 5, z0 - 0.5, (bx + cx) / 2, (by + cy) / 2)
    h = union_all([pad, clamp, web])
    h = h.cut(cyl_between(6.1, z0 - 35, z0 - 4, cx, cy))
    h = h.cut(cyl_between(P.CLR["M4"] / 2, z0 - 6, z0 + 1, bx, by)).cut(cyl_between(4, z0 - 6, z0 - 3, bx, by))
    slit = box(-0.7, 0.7, 0, 12, z0 - 35, z0 - 14).rotate((0, 0, 0), (0, 0, 1), CROSSLINE_ANG - 90).translate((cx, cy, 0))
    h = h.cut(cyl_between(33.5, z0 - 40, z0 + 1))            # clear of the router body
    return h.cut(slit)
