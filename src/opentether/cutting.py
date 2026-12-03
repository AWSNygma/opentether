"""Mean cutting loads of a straight-flute end mill (chip-load model).

Mechanistic (Altintas) linear edge-force model, integrated over the
immersion and averaged over a revolution:

    h(phi) = f_z sin(phi)                    chip thickness, f_z = feed / (rpm * z)
    dF_t = (K_tc h + K_te) a,  dF_r = (K_rc h + K_re) a     per engaged tooth
    slotting (phi 0..pi), z teeth:
      F_feed   = -(z a / 2 pi) (K_rc f_z pi/2 + 2 K_re)    (opposes the feed)
      F_normal = +(z a / 2 pi) (K_tc f_z pi/2 + 2 K_te)    (to the LEFT of the
                 feed for a clockwise-turning router seen from above)
      torque   =  (z a R / 2 pi) (2 K_tc f_z + pi K_te)

Default coefficients for 18 mm birch plywood with a sharp 6.35 mm 2-flute
upcut bit are ASSUMPTIONS (no measurement yet): K_tc = 20 N/mm^2,
K_rc = 10 N/mm^2, K_te = 1.5 N/mm, K_re = 2.0 N/mm. They give ~60 J/cm^3
specific energy at 0.056 mm/tooth, inside the 10-80 J/cm^3 range reported
for wood routing; edge (rubbing) terms dominate at these small chip loads,
so the force grows mainly with depth of cut. The tooth-pass frequency
(z * rpm / 60 = 600 Hz at 18k rpm) is far above the pod modes (4-25 Hz), so
the pod sees the mean force.

Router: Makita RT0701C (710 W input, 10,000-30,000 rpm on a 1-6 speed dial,
1/4" collet, 1.8 kg with the standard base, clockwise rotation seen from
above).
"""
from __future__ import annotations

import math
from dataclasses import dataclass


@dataclass
class Cutter:
    diameter: float = 6.35       # mm
    flutes: int = 2
    K_tc: float = 20.0           # N/mm^2
    K_rc: float = 10.0
    K_te: float = 1.5            # N/mm
    K_re: float = 2.0
    clockwise: bool = True       # spindle seen from above


ROUTER = {"name": "Makita RT0701C", "power_in_W": 710.0, "rpm_min": 10000.0, "rpm_max": 30000.0,
          "collet_in": 0.25, "mass_kg": 1.8, "rotation": "clockwise seen from above",
          # speed dial setting -> no-load rpm (instruction manual table; electronic speed
          # control holds it under load). No M3 S control: set the dial by hand.
          "dial_rpm": {1: 10000, 2: 12000, 3: 17000, 4: 22000, 5: 27000, 6: 30000}}


def dial_for_rpm(rpm: float) -> float:
    """RT0701C dial setting (interpolated, 1-6) for a spindle speed."""
    d = ROUTER["dial_rpm"]
    keys = sorted(d)
    if rpm <= d[keys[0]]:
        return float(keys[0])
    for a, b in zip(keys[:-1], keys[1:]):
        if rpm <= d[b]:
            return a + (rpm - d[a]) / (d[b] - d[a])
    return float(keys[-1])


@dataclass
class CutLoad:
    chip_load: float             # mm/tooth
    force: float                 # N, magnitude of the mean force on the tool
    angle_deg: float             # rotation from -feed, CCW positive (dynamics convention)
    feed_comp: float             # N, along -feed
    normal_comp: float           # N, to the left of the feed (+) / right (-)
    torque_Nmm: float            # cutter torque = router reaction torque on the pod
    power_W: float


def slot_load(feed_mm_min: float, doc: float, rpm: float = 18000.0, cutter: Cutter = Cutter()) -> CutLoad:
    z = cutter.flutes
    fz = feed_mm_min / (rpm * z)
    k = z * doc / (2 * math.pi)
    f_feed = k * (cutter.K_rc * fz * math.pi / 2 + 2 * cutter.K_re)
    f_norm = k * (cutter.K_tc * fz * math.pi / 2 + 2 * cutter.K_te)
    if not cutter.clockwise:
        f_norm = -f_norm
    R = cutter.diameter / 2
    tq = k * R * (2 * cutter.K_tc * fz + math.pi * cutter.K_te)
    # dynamics convention: force = |F| * rot(angle) (-v_hat); a force to the
    # left of the feed is a negative (clockwise) rotation of -feed
    ang = -math.degrees(math.atan2(f_norm, f_feed))
    w = rpm * 2 * math.pi / 60
    return CutLoad(fz, math.hypot(f_feed, f_norm), ang, f_feed, f_norm, tq, tq * 1e-3 * w)
