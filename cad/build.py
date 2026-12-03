#!/usr/bin/env python3
"""Build the OpenTether v0.2 CAD.

    python cad/build.py --variant pro|lite [--parts NAME ...] [--fast]
                        [--no-render] [--no-checks] [--no-step]

Outputs (cad/build/): stl/<part>.stl, step/<part>.step, assembly_<variant>.step,
manifest_<variant>.json, checks_<variant>.json, as_modeled_<variant>.json,
base_plate_<variant>.dxf; renders in docs/images/cad_*.png.
"""
from __future__ import annotations

import argparse
import json
import math
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

import cadquery as cq  # noqa: E402
import numpy as np  # noqa: E402

from opentether_cad import params as P  # noqa: E402
from opentether_cad import assembly as A, checks as K, frame as F, posts as S  # noqa: E402
from opentether_cad.common import solid_of, CORNER_SIGN  # noqa: E402

T0 = time.time()


def log(*a):
    print(f"[{time.time() - T0:7.1f}s]", *a, flush=True)


def export_parts(built, out, step=True):
    (out / "stl").mkdir(parents=True, exist_ok=True)
    (out / "step").mkdir(parents=True, exist_ok=True)
    for name, (part, wp) in built.items():
        cq.exporters.export(wp, str(out / "stl" / f"{name}.stl"), tolerance=0.05, angularTolerance=0.2)
        if step:
            cq.exporters.export(wp, str(out / "step" / f"{name}.step"))


def manifest(p, built, fit):
    rows = []
    for name, (part, wp) in built.items():
        vol = abs(solid_of(wp).Volume())
        g = K.printed_grams(vol)
        q = part.qty(p)
        rows.append(dict(part=name, qty=q, group=part.group, material=part.material,
                         volume_cm3=round(vol / 1000, 2), est_grams_each=round(g, 1),
                         est_grams_total=round(g * q, 1), bbox_mm=fit[name]["bbox"],
                         fits_220_bed=fit[name]["fits"], orientation=part.orient,
                         hardware=part.hardware, note=part.note))
    tot = sum(r["est_grams_total"] for r in rows)
    return dict(variant=p.variant, density_g_cm3=P.PETG_DENSITY, fill_factor=P.FILL_FACTOR,
                bed_mm=P.BED, total_printed_grams=round(tot, 1), parts=rows)


# ---------------------------------------------------------------- renders
def renders(p, built, insts, geo):
    from opentether_cad import render as Rn
    import matplotlib.pyplot as plt
    img = P.IMG_DIR
    img.mkdir(parents=True, exist_ok=True)
    v = p.variant
    col = Rn.GROUP_COLORS

    def items(inst_list, skip=()):
        return [(i.wp, (0.1, 0.3, 0.6) if i.name == "router" else col.get(i.group, (0.7, 0.7, 0.7)))
                for i in inst_list if i.name not in skip]
    log("render: tessellating pod")
    meshes = Rn.mesh_items(items(insts), tol=0.8)
    paths = A.line_paths_3d(p, geo)
    lines = []
    for t in p.tethers:            # external line segments only (internal runs are hidden)
        P0, d = A.departure(p, t, 45.0)
        lines.append((np.array([P0, P0 + 120 * d]), dict(color="red", lw=1.5)))
    Rn.render(meshes, img / f"cad_pod_{v}.png", azim=-55, elev=24, lines=lines,
              title=f"OpenTether {v.title()} pod v0.2 (isometric)")
    log("render: top view")
    skip = ("drum_bay_cover", "handle_upright", "handle_grip", "z_top_plate_l", "z_top_plate_r", "nema17_z")
    meshes_t = Rn.mesh_items(items(insts, skip), tol=0.8)
    tl = []
    for t in p.tethers:
        pts = paths[t["name"]]
        tl.append((pts, dict(color="red", lw=1.5)))
        for w in (p.wrap_min, 45.0, p.wrap_max):
            P0, d = A.departure(p, t, w)
            arc = []
            s = int(t["wrap"])
            for ww in np.linspace(0, w, 12):
                Q, _ = A.departure(p, t, ww)
                arc.append(Q)
            tl.append((np.array(arc), dict(color="red", lw=1.5)))
            tl.append((np.array([P0, P0 + 90 * d]), dict(color="magenta", lw=0.8, ls="--")))
    ax = Rn.render(meshes_t, None, azim=-90, elev=90, lines=tl, size=(10, 10), ax=None,
                   title=f"Top view (covers off): line runs (red), departure at wrap 3/45/92 deg (magenta)")
    fig = ax.figure
    for t in p.tethers:
        if t["level"] != p.decks[0]:
            continue
        ex = np.array(t["exit"])
        ax.annotate(t["corner"].upper(), ex * 1.12, ha="center", fontsize=11, color="k")
    fig.savefig(img / f"cad_pod_{v}_top.png", dpi=130)
    plt.close(fig)
    if v == "pro" or not (img / "cad_winch_module.png").exists():
        log("render: winch module")
        names = {"winch_drum_l", "winch_pulley96", "winch_motor_mount_l", "winch_axle_spacer",
                 "sensor_roller_fixed", "sensor_roller_centre", "sensor_bracket", "load_cell_mount",
                 "sensor_yoke", "exit_pulley", "exit_block_l", "deck_frame_lower_l"}
        mod = []
        for n in names:
            part, wp = built[n]
            mod.append((wp, col["pod"] if n.startswith("deck") else col["winch"]))
            if n == "sensor_roller_fixed":
                L = A.W.layout(p)
                mod.append((wp.translate((L["sr"][2][0] - L["sr"][0][0], 0, 0)), col["winch"]))
        for name, s, m in A.W.hardware(p):
            mod.append((s, col["hardware"]))
        mm = Rn.mesh_items(mod, tol=0.3)
        tr = paths["tr_lo"] if "tr_lo" in paths else list(paths.values())[0]
        Rn.render(mm, img / "cad_winch_module.png", azim=-125, elev=22, size=(11, 8),
                  lines=[(tr, dict(color="red", lw=2))],
                  title="Winch module (TR, lower deck, left-hand) with deck-frame quadrant; line in red")
        log("render: corner post")
        kit = S.assembled_post(p)
        pm = Rn.mesh_items([(w, col["posts"] if pr else ((0.75, 0.72, 0.6) if n in ("spoilboard", "stock") else col["hardware"]))
                            for n, w, pr in kit], tol=0.4)
        Rn.render(pm, img / "cad_corner_post.png", azim=-140, elev=25, size=(10, 8),
                  title="Corner post kit (BL): clamp bracket, 20x20 arm, socket, 12 mm post, collars, swivel rings")
    log("render: setup layout")
    setup_layout(p, img / ("cad_setup_layout.png" if v == "pro" else f"cad_setup_layout_{v}.png"))


def setup_layout(p, path):
    import matplotlib.pyplot as plt
    from matplotlib.patches import Rectangle, Polygon, Circle
    fig, ax = plt.subplots(figsize=(13, 8))
    so, ss = np.array(p.sheet_origin), np.array(p.sheet_size)
    ax.add_patch(Rectangle(so, *ss, fc=(0.93, 0.87, 0.72), ec="k", lw=1, label="2440 x 1220 sheet"))
    g = S.arm_geometry(p)
    anchors = {c: np.array(v) for c, v in p.anchors.items()}
    corners = {"bl": so, "br": so + [ss[0], 0], "tr": so + ss, "tl": so + [0, ss[1]]}
    foot_r = g["foot_r"]
    for c, a in anchors.items():
        # braced-truss post: mast at the anchor, three feet splayed at 120 deg
        feet = [a + foot_r * np.array([math.cos(math.radians(90 + 120 * k)),
                                       math.sin(math.radians(90 + 120 * k))]) for k in range(3)]
        for fpt in feet:
            ax.plot([a[0], fpt[0]], [a[1], fpt[1]], color="gray", lw=3, solid_capstyle="round", zorder=1)
            ax.add_patch(Circle(fpt, 10, fc=(0.6, 0.6, 0.62), ec="k"))
        ax.add_patch(Circle(a, 13, fc=(0.85, 0.35, 0.35), ec="k"))
        ax.annotate(f"{c.upper()} post\n({a[0]:.0f}, {a[1]:.0f})", a,
                    xytext=(a[0] + (-150 if a[0] > 1000 else 40), a[1] + (-120 if a[1] > 800 else 60)),
                    fontsize=9)
    pod_c = so + ss / 2
    for pose, alpha in ((pod_c, 1.0), (so + np.array([400, 300]), 0.5)):
        half = p.half
        hy = p.pod_half_y
        ax.add_patch(Rectangle(pose - [half, hy], 2 * half, 2 * hy, fc=(0.9, 0.5, 0.15, 0.6 * alpha), ec="k"))
        for t in p.tethers:
            if t["level"] != p.decks[0]:
                continue
            C = pose + np.array(t["exit"])
            A_ = anchors[t["corner"]]
            vv = A_ - C
            d = np.linalg.norm(vv)
            r = p.exit_r
            tt = math.sqrt(d * d - r * r)
            beta = math.atan2(vv[1], vv[0])
            alpha_ = beta - t["wrap"] * math.atan2(tt, r)
            Pd = C + r * np.array([math.cos(alpha_), math.sin(alpha_)])
            ax.plot([Pd[0], A_[0]], [Pd[1], A_[1]], color="red", lw=1.0, alpha=alpha)
    ax.set_xlim(-150, anchors["br"][0] + 150)
    ax.set_ylim(-150, anchors["tl"][1] + 150)
    ax.set_aspect("equal")
    ax.set_title(f"Setup layout ({p.variant}): sheet, corner posts from the TOML anchors, pod at the sheet centre and near BL")
    ax.set_xlabel("anchor frame x [mm]")
    ax.set_ylabel("y [mm]")
    ax.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(path, dpi=120)
    plt.close(fig)


def write_parts_md(out):
    """cad/parts.md from manifest_pro.json + manifest_lite.json (whichever exist)."""
    mans = {}
    for v in ("pro", "lite"):
        f = out / f"manifest_{v}.json"
        if f.exists():
            mans[v] = {r["part"]: r for r in json.loads(f.read_text())["parts"]}
    if not mans:
        return
    base = mans.get("pro") or mans.get("lite")
    lines = ["# OpenTether v0.2 printed parts", "",
             "Generated by `cad/build.py` from the part registry (`cad/opentether_cad/parts.py`).",
             f"Mass estimate: PETG {P.PETG_DENSITY} g/cm3 x {P.FILL_FACTOR:.0%} fill factor. "
             "Qty 0 = optional / alternative part.", "",
             "| part | qty Pro | qty Lite | group | material | print orientation | hardware per part | g each | bbox mm | fits 220 bed | note |",
             "|---|---|---|---|---|---|---|---|---|---|---|"]
    for name, r in base.items():
        qp = mans.get("pro", {}).get(name, {}).get("qty", "-")
        ql = mans.get("lite", {}).get(name, {}).get("qty", "-")
        bb = " x ".join(f"{d:.0f}" for d in r["bbox_mm"])
        lines.append(f"| {name} | {qp} | {ql} | {r['group']} | {r['material']} | {r['orientation']} | {r['hardware']} | "
                     f"{r['est_grams_each']} | {bb} | {'yes' if r['fits_220_bed'] else 'NO'} | {r['note']} |")
    for v, m in mans.items():
        tot = sum(r["est_grams_total"] for r in m.values())
        lines.append("")
        lines.append(f"Total printed ({v}, all qty > 0 incl. post kit and tools): {tot / 1000:.2f} kg")
    (HERE / "parts.md").write_text("\n".join(lines) + "\n")


def hardware_list(p, built):
    """Aggregate non-printed hardware quantities to cad/build/hardware_<variant>.json
    (per machine: all lines, both decks on the Pro)."""
    from collections import Counter
    nl = len(p.tethers)
    nd = len(p.decks)
    hw = Counter()
    hw["608 bearing (22x8x7)"] += 2 * nl
    hw["8 mm REX hex shaft (7 mm A/F), ~150 mm"] += nl
    hw["follower tooth (PTFE or printed)"] += nl
    hw["GT2 16T pulley, 9 mm belt, 5 mm bore (steel/aluminium, 2 set screws)"] += nl
    hw[f"GT2 closed-loop belt 9 mm, {p.belt_len:.0f} mm ({p.belt_teeth}T), glass-fibre"] += nl
    hw["625 bearing (16x5x5)"] += nl * 6
    hw["MR63 bearing (6x3x2.5)"] += 2 * nl
    hw["5 kg bar load cell"] += nl
    hw["M5x70 shoulder bolt"] += 2 * nl
    hw["M5x65 bolt + nyloc"] += nl
    hw["M5x30 pin (fairlead)"] += nl
    hw["5 mm steel pin 23 mm (exit pulley)"] += nl
    hw["NEMA17 (17HS19-2004S1)"] += nl
    hw["NEMA17 (17HS19-2004S1)"] += 1
    hw["LM8UU linear bearing"] += 4
    hw["8 mm linear rod 200 mm"] += 2
    hw["T8 lead screw lead-8 + anti-backlash nut"] += 1
    hw["flexible coupler 5x8"] += 1
    hw["608 bearing (22x8x7)"] += 1
    hw["microswitch endstop"] += 1
    if p.foot_type == "ball":
        hw["25 mm ball transfer unit, M8 stud + nut"] += 4
    else:
        hw["UHMW/PTFE skid tape puck"] += 4
    hw["M4 threaded rod 250 mm (tie rods)"] += 8 * nd
    hw["heat-set insert M3"] += 60 * nl // 4 + 40
    hw["heat-set insert M4"] += 40 * nl // 4 + 40
    hw["heat-set insert M5"] += 2 * nl
    hw["latching mushroom E-stop, 22 mm, 2 NC"] += 1
    hw["no-volt-release switch / contactor box (external)"] += 1
    hw["IEC inlet + fuse + switch"] += 1
    hw["SSR or contactor for the router"] += 1
    hw["24 V PSU"] += 1
    hw["GX12 connector"] += 3
    hw["40 mm fan 24 V"] += 2
    hw["25 mm steel tube 175 mm (mast)"] += 4
    hw["2020 aluminium extrusion strut (cut per arm_geometry)"] += 4 * 6
    hw["M5 T-nut (2020)"] += 4 * 12
    hw["M5 bolt (strut / foot)"] += 4 * 12
    hw["M4 thumbscrew (collars)"] += 4 * 2 * nd
    hw["M6 table clamp screw"] += 4 * 2
    hw["1.5 mm UHMWPE braid, 3.4 m + spare per line"] += nl
    return dict(variant=p.variant, lines=nl, decks=nd, foot_type=p.foot_type,
                hardware={k: int(v) for k, v in sorted(hw.items())})


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--variant", default="pro", choices=["pro", "lite"])
    ap.add_argument("--parts", nargs="*", help="only build/export these parts (skips assembly/checks)")
    ap.add_argument("--fast", action="store_true", help="ring grooves instead of a helix, gear blanks")
    ap.add_argument("--no-render", action="store_true")
    ap.add_argument("--no-checks", action="store_true")
    ap.add_argument("--no-step", action="store_true", help="skip per-part STEP export")
    ap.add_argument("--out", default=str(P.BUILD_DIR))
    a = ap.parse_args(argv)
    p = P.load(a.variant)
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    log(f"variant {p.variant}: {len(p.tethers)} lines, decks {p.decks}")
    built = A.build_parts(p, fast=a.fast, names=set(a.parts) if a.parts else None)
    log(f"built {len(built)} parts")
    export_parts(built, out, step=not a.no_step)
    log("exported STL/STEP")
    fit = K.bed_fit(built)
    man = manifest(p, built, fit)
    if a.parts:
        (out / f"manifest_{p.variant}_partial.json").write_text(json.dumps(man, indent=1))
        bad = [n for n, f in fit.items() if not f["fits"]]
        log("bed fit failures:", bad or "none")
        return 0 if not bad else 1
    (out / f"manifest_{p.variant}.json").write_text(json.dumps(man, indent=1))
    (out / f"hardware_{p.variant}.json").write_text(json.dumps(hardware_list(p, built), indent=1))
    log("hardware list written")
    F.base_plate_dxf(p, out / f"base_plate_{p.variant}.dxf")
    insts = A.instances(p, built, stroke=0.0)
    log(f"assembly: {len(insts)} instances")
    asm = A.to_assembly(p, insts, name=f"opentether_{p.variant}")
    asm.export(str(out / f"assembly_{p.variant}.step"))
    log("assembly STEP written")
    status = 0
    if not a.no_checks:
        res = {}
        res["bed_fit"] = {n: f for n, f in fit.items()}
        bad_fit = [n for n, f in fit.items() if not f["fits"]]
        log(f"(a) bed fit: {len(fit) - len(bad_fit)}/{len(fit)} parts fit", bad_fit or "")
        mesh = K.pod_mesh(insts)
        lc = K.line_clearance(p, insts, mesh=mesh)
        res["line_clearance"] = lc
        n_hits = sum(len(r["hits"]) for r in lc)
        log(f"(b) line clearance: {len(lc)} lines x {lc[0]['n_rays']} rays, hits = {n_hits}")
        zt = K.z_travel(p, built)
        res["z_travel"] = zt
        log("(c) Z travel interference:", {k: len(v) for k, v in zt.items()})
        st = K.interference(insts)
        res["static_interference"] = st
        log(f"    static interference pairs (> {K.PRESS_FIT_TOL} mm3, bearing press fits > 20 mm3): {len(st)}")
        am = K.as_modeled(p, built, insts)
        (out / f"as_modeled_{p.variant}.json").write_text(json.dumps(am, indent=1))
        log("(d) as-modeled:")
        log(f"    exit pulley max deviation from TOML: {max(e['delta'] for e in am['exit_pulleys']):.4f} mm")
        log(f"    exit heights: {sorted({e['model'][2] for e in am['exit_pulleys']})} (TOML {sorted(p.levels.values())})")
        log(f"    fleet distance {am['fleet_distance']} (TOML {am['fleet_distance_toml']})")
        log(f"    internal length {am['internal_length']} mm vs TOML {am['internal_length_toml']} -> diff {am['internal_length_diff']:+.1f} mm")
        log(f"    pod mass {am['mass']['total_kg']} kg vs TOML {am['mass_toml']} -> diff {am['mass_diff_kg']:+.2f} kg"
            f" (printed {am['mass']['printed_kg']} kg)")
        log(f"    envelope {am['envelope']}")
        (out / f"checks_{p.variant}.json").write_text(json.dumps(res, indent=1, default=float))
        ok = not bad_fit and n_hits == 0 and all(len(v) == 0 for v in zt.values()) and not st
        log("CHECKS", "PASS" if ok else "FAIL")
        status = 0 if ok else 2
        geo = A.measured_module_geometry(p, built)
    else:
        geo = A.measured_module_geometry(p, built)
    if not a.no_render:
        renders(p, built, insts, geo)
        log("renders written to", P.IMG_DIR)
    write_parts_md(out)
    log("done")
    return status


if __name__ == "__main__":
    sys.exit(main())
