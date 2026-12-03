"""Design checks: bed fit, line clearance, Z-travel interference, static
interference, as-modeled geometry and mass."""
from __future__ import annotations

import itertools
import json
import math

import cadquery as cq
import numpy as np

from . import params as P
from . import assembly as A
from .common import tessellate, solid_of

# intended contacts / fits (name patterns) excluded from interference checks
INTENDED = [
    ("nema17", "gt2_pulley16"),          # motor shaft in the pulley bore
    ("gt2_belt", "gt2_pulley16"),        # belt teeth in the pulley grooves (placeholder is a plain loop)
    ("gt2_belt", "winch_pulley96"),
    ("nema17_z", "coupler_5_8"),
    ("lm8uu", "z_rod_8mm"),
    ("t8_nut", "t8_screw"),
    ("coupler_5_8", "t8_screw"),
    ("rex_shaft_8mm", "winch_drum"),     # hex shaft drives the drum (sliding) - intended
    ("rex_shaft_8mm", "winch_pulley96"), # hex shaft drives the pulley - intended
    ("rex_shaft_8mm", "608"),            # shaft runs in the bearing bore
    ("608", "winch_motor_mount"),        # inner 608 press seat in the boss
    ("608", "deck_frame"),               # outer 608 press seat in the wall boss
    ("608", "winch_axle_spacer"),        # spacer bears on the 608 inner race
    ("winch_axle_spacer", "rex_shaft_8mm"),
]
PRESS_FIT_TOL = 3.0      # mm3, press-fit bearing seats etc.


# ---------------------------------------------------------------- (a) bed fit
def fits_bed(dims, bed=P.BED):
    for perm in itertools.permutations(dims):
        if all(d <= b + 1e-6 for d, b in zip(perm, bed)):
            return True
    return False


def bed_fit(built):
    res = {}
    for name, (part, wp) in built.items():
        bb = solid_of(wp).BoundingBox()
        dims = (bb.xlen, bb.ylen, bb.zlen)
        res[name] = dict(bbox=[round(d, 1) for d in dims], fits=fits_bed(dims))
    return res


# ---------------------------------------------------------------- (b) line clearance
def _ray_tri(orig, dirn, length, V0, E1, E2, eps=1e-9):
    """Moller-Trumbore for one segment vs many triangles -> bool array."""
    pvec = np.cross(dirn, E2)
    det = np.einsum("ij,ij->i", E1, pvec)
    ok = np.abs(det) > eps
    inv = np.where(ok, 1.0 / np.where(ok, det, 1.0), 0.0)
    tvec = orig - V0
    u = np.einsum("ij,ij->i", tvec, pvec) * inv
    qvec = np.cross(tvec, E1)
    v = (qvec @ dirn) * inv
    t = np.einsum("ij,ij->i", E2, qvec) * inv
    return ok & (u >= 0) & (v >= 0) & (u + v <= 1) & (t > 0) & (t < length)


def pod_mesh(insts, tol=0.25):
    tris, owners = [], []
    for k, i in enumerate(insts):
        v, t = tessellate(i.wp, tol, 0.3)
        if len(t) == 0:
            continue
        tris.append(v[t])
        owners.append(np.full(len(t), k))
    return np.concatenate(tris), np.concatenate(owners)


def line_clearance(p, insts, step_deg=1.0, length=400.0, line_r=None, mesh=None):
    line_r = P.LINE_D / 2 if line_r is None else line_r
    T, own = mesh if mesh is not None else pod_mesh(insts)
    V0, E1, E2 = T[:, 0], T[:, 1] - T[:, 0], T[:, 2] - T[:, 0]
    tmin, tmax = T.min(axis=1), T.max(axis=1)
    results = []
    wraps = np.arange(p.wrap_min, p.wrap_max + 1e-9, step_deg)
    for t in p.tethers:
        hits = []
        z = p.levels[t["level"]]
        # candidate triangles: inside the fan's bounding box
        pts = []
        for w in (wraps[0], wraps[-1], (wraps[0] + wraps[-1]) / 2):
            P0, d = A.departure(p, t, w)
            pts += [P0, P0 + length * d]
        pts = np.array(pts)
        lo, hi = pts.min(axis=0) - 2.0, pts.max(axis=0) + 2.0
        lo[2], hi[2] = z - 2.0, z + 2.0
        sel = np.all(tmax >= lo, axis=1) & np.all(tmin <= hi, axis=1)
        idx = np.nonzero(sel)[0]
        for w in wraps:
            P0, d = A.departure(p, t, w)
            side = np.array([-d[1], d[0], 0.0])
            offs = [np.zeros(3), np.array([0, 0, line_r]), np.array([0, 0, -line_r]), side * line_r, -side * line_r]
            for o in offs:
                orig = P0 + o + d * 0.3
                if len(idx) == 0:
                    continue
                h = _ray_tri(orig, d, length, V0[idx], E1[idx], E2[idx])
                if h.any():
                    names = sorted({insts[own[j]].name for j in idx[h]})
                    hits.append(dict(wrap=float(w), offset=o.round(2).tolist(), parts=names))
        results.append(dict(line=t["name"], n_rays=len(wraps) * 5, candidates=int(len(idx)), hits=hits,
                            ok=len(hits) == 0))
    return results


# ---------------------------------------------------------------- interference
def _bb(w):
    return solid_of(w).BoundingBox()


def _overlap(b1, b2, tol=0.01):
    return (b1.xmin < b2.xmax - tol and b2.xmin < b1.xmax - tol and b1.ymin < b2.ymax - tol
            and b2.ymin < b1.ymax - tol and b1.zmin < b2.zmax - tol and b2.zmin < b1.zmax - tol)


def _intended(a, b):
    for x, y in INTENDED:
        if (a.startswith(x) and b.startswith(y)) or (a.startswith(y) and b.startswith(x)):
            return True
    return False


def common_volume(w1, w2):
    try:
        s = solid_of(w1).intersect(solid_of(w2))
        return abs(s.Volume())
    except Exception:
        return -1.0


def interference(set_a, set_b=None, tol=PRESS_FIT_TOL):
    """Pairs with common volume > tol (mm3)."""
    out = []
    bbs_a = [_bb(i.wp) for i in set_a]
    if set_b is None:
        pairs = [(i, j) for i in range(len(set_a)) for j in range(i + 1, len(set_a))]
        B, bbs_b = set_a, bbs_a
    else:
        B = set_b
        bbs_b = [_bb(i.wp) for i in set_b]
        pairs = [(i, j) for i in range(len(set_a)) for j in range(len(set_b))]
    for i, j in pairs:
        a, b = set_a[i], B[j]
        if not _overlap(bbs_a[i], bbs_b[j]):
            continue
        if _intended(a.name, b.name):
            continue
        v = common_volume(a.wp, b.wp)
        lim = tol
        if any(n.startswith(("608", "625", "mr63", "pin5")) for n in (a.name, b.name)):
            lim = max(tol, 20.0)        # press-fit bearing seats (-0.05 mm)
        if v > lim:
            out.append(dict(a=a.name, b=b.name, volume_mm3=round(v, 2),
                            at=[round((max(bbs_a[i].xmin, bbs_b[j].xmin) + min(bbs_a[i].xmax, bbs_b[j].xmax)) / 2, 1),
                                round((max(bbs_a[i].ymin, bbs_b[j].ymin) + min(bbs_a[i].ymax, bbs_b[j].ymax)) / 2, 1),
                                round((max(bbs_a[i].zmin, bbs_b[j].zmin) + min(bbs_a[i].zmax, bbs_b[j].zmax)) / 2, 1)]))
    return out


def z_travel(p, built):
    res = {}
    for s in (0.0, p.z_travel):
        ins = A.instances(p, built, stroke=s)
        mov = [i for i in ins if i.moving]
        sta = [i for i in ins if not i.moving]
        res[f"stroke_{s:.0f}"] = interference(mov, sta)
    return res


# ---------------------------------------------------------------- mass / as-modeled
def printed_grams(volume_mm3):
    return volume_mm3 / 1000.0 * P.PETG_DENSITY * P.FILL_FACTOR


def pod_mass(p, insts):
    printed = sum(printed_grams(abs(solid_of(i.wp).Volume())) for i in insts if i.printed) / 1000.0
    hw = sum(i.mass for i in insts if not i.printed)
    n = len(p.tethers)
    # hardware not modelled as solids
    extra = {
        "electronics (controller, drivers, PSU-less)": P.HW_MASS["electronics"],
        "fan 40 mm": P.HW_MASS["fan"],
        "wiring + connectors": P.HW_MASS["wiring"],
        "fasteners + inserts (est.)": 0.004 * 40 * (n / 4) + 0.12,
        "M4 tie rods (4 per quadrant)": 16 * 0.018,
        "magnets + brush": 0.03,
        "line on drums (3.4 m each)": n * 3.4 * P.HW_MASS["line_per_m"],
        "cross-line laser": 0.015,
    }
    total = printed + hw + sum(extra.values())
    return dict(printed_kg=round(printed, 3), modelled_hardware_kg=round(hw, 3),
                other_hardware_kg={k: round(v, 3) for k, v in extra.items()}, total_kg=round(total, 3))


def as_modeled(p, built, insts):
    geo = A.measured_module_geometry(p, built)
    lo = p.levels[p.decks[0]]
    # measure the pulley of every placed exit_pulley instance
    pulleys = []
    for i in insts:
        if i.name == "exit_pulley":
            cs = [e.arcCenter() for e in solid_of(i.wp).Edges()
                  if e.geomType() == "CIRCLE" and abs(e.radius() - (p.exit_r + 2.0)) < 0.05]
            c = np.mean([[v.x, v.y, v.z] for v in cs], axis=0)
            pulleys.append([round(float(x), 4) for x in c])
    exits = []
    for t in p.tethers:
        want = np.array([t["exit"][0], t["exit"][1], p.levels[t["level"]]])
        best = min(pulleys, key=lambda q: np.linalg.norm(np.array(q) - want))
        exits.append(dict(line=t["name"], toml=want.tolist(), model=best,
                          delta=round(float(np.linalg.norm(np.array(best) - want)), 4)))
    mass = pod_mass(p, insts)
    envelope = None
    xs, ys, zs = [], [], []
    for i in insts:
        bb = _bb(i.wp)
        xs += [bb.xmin, bb.xmax]
        ys += [bb.ymin, bb.ymax]
        zs += [bb.zmin, bb.zmax]
    envelope = dict(x=[round(min(xs), 1), round(max(xs), 1)], y=[round(min(ys), 1), round(max(ys), 1)],
                    z=[round(min(zs), 1), round(max(zs), 1)])
    out = dict(variant=p.variant, exit_pulleys=exits, fleet_distance=round(geo["fleet_distance"], 3),
               fleet_distance_toml=p.fleet, drum_setback=round(geo["drum_setback"], 2),
               internal_length=round(geo["internal_length"], 2),
               internal_length_toml=p.internal_length_toml,
               internal_length_diff=round(geo["internal_length"] - p.internal_length_toml, 2),
               drum_departure=dict(x=geo["departure_x"], z=geo["departure_z"], side="bottom"),
               sensor_rollers_xz=geo["roller_axes_xz"], mass=mass, mass_toml=p.mass_toml,
               mass_diff_kg=round(mass["total_kg"] - p.mass_toml, 3), envelope=envelope)
    return out
