"""Reproduce every number quoted in docs/design.md.

    .venv/bin/python sim/run_studies.py [--quick]

Writes results/summary.json and results/*.png.
"""
from __future__ import annotations

import argparse
import copy
import json
import math
import sys
import time
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

import matplotlib  # noqa: E402

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from scipy.optimize import linprog  # noqa: E402

from opentether import kinematics as K  # noqa: E402
from opentether.config import load_machine  # noqa: E402
from opentether.dynamics import SimConfig, Segment, contour_error, plan, simulate  # noqa: E402
from opentether.simcal import run_experiment  # noqa: E402
from opentether.statics import default_rows  # noqa: E402
from opentether.workspace import coverage, evaluate_grid, sheet_grid  # noqa: E402

OUT = ROOT / "results"
OUT.mkdir(exist_ok=True)


def with_layout(m, off, t_max=None):
    m = copy.deepcopy(m)
    W, H = m.sheet_size + 2 * off
    m.anchors_xy = {"bl": np.array([0.0, 0.0]), "br": np.array([W, 0.0]),
                    "tr": np.array([W, H]), "tl": np.array([0.0, H])}
    m.sheet_origin = np.array([off, off], float)
    if t_max:
        m.t_max = t_max
    return m


def pinwheel(m):
    m = copy.deepcopy(m)
    arr = {"bl": 0.0, "br": 90.0, "tr": 180.0, "tl": -90.0}
    for t in m.tethers:
        t.wrap = -1
        t.arrival = math.radians(arr[t.corner])
    return m


def study_workspace(summary, step):
    rows = {}
    for name in ["lite", "pro"]:
        m = load_machine(name)
        xs, ys = sheet_grid(m, step=step)
        g = evaluate_grid(m, xs, ys, friction=m.friction_skid)
        gb = evaluate_grid(m, xs, ys, friction=m.friction_ball)
        gp = evaluate_grid(pinwheel(m), xs, ys)
        rows[name] = {
            "coverage_full_sheet": coverage(g),
            "coverage_pinwheel_routing": coverage(gp),
            "k_min_median_N_per_mm": float(np.nanmedian(g.k_min)),
            "k_min_worst_N_per_mm": float(np.nanmin(g.k_min)),
            "friction_deflection_skid_median_mm": float(np.nanmedian(g.defl_friction)),
            "friction_deflection_skid_p95_mm": float(np.nanpercentile(g.defl_friction, 95)),
            "friction_deflection_ball_median_mm": float(np.nanmedian(gb.defl_friction)),
            "support_margin_min_mm": float(np.nanmin(g.cop_margin)),
            "planned_tension_max_N": float(np.nanmax(g.t_max_used)),
        }
        if name == "pro":
            fig, ax = plt.subplots(2, 2, figsize=(13, 7.5))
            ext = [xs[0], xs[-1], ys[0], ys[-1]]
            for a, data, title, cmap in [
                (ax[0, 0], np.where(np.isfinite(g.margin), g.margin, np.nan), "tension margin [N] (blank = infeasible)", "viridis"),
                (ax[0, 1], g.k_min, "min stiffness [N/mm]", "magma"),
                (ax[1, 0], g.defl_friction, "friction lag, skids, no feed-forward [mm]", "inferno_r"),
                (ax[1, 1], g.cop_margin, "support margin [mm]", "cividis")]:
                im = a.imshow(data, origin="lower", extent=ext, cmap=cmap, aspect="equal")
                a.set_title(title)
                fig.colorbar(im, ax=a, shrink=0.8)
                a.set_xlabel("x [mm]")
                a.set_ylabel("y [mm]")
            fig.suptitle(f"{m.name}: full 2440 x 1220 sheet, posts 250 mm out")
            fig.tight_layout()
            fig.savefig(OUT / "workspace_pro.png", dpi=110)
            plt.close(fig)
    summary["workspace"] = rows


def study_layout(summary, step):
    m0 = load_machine("pro")
    res = []
    for off in [150, 200, 250, 300, 400]:
        for tmax in [60, 90, 120]:
            m = with_layout(m0, off, tmax)
            xs, ys = sheet_grid(m, step=step)
            g = evaluate_grid(m, xs, ys)
            res.append({"post_offset_mm": off, "t_max_N": tmax, "coverage": coverage(g),
                        "k_min_median": float(np.nanmedian(g.k_min))})
    summary["layout_sweep"] = res


def leveling_capacity(m, pose):
    """Largest pitch moment (N*mm) the lines can apply with Fx=Fy=Mz=0 and
    tensions in bounds; divided by the normal force it is the reachable shift
    of the table reaction (how far the pod can hang over an edge/cut-out)."""
    st = K.line_states(m, pose)
    W = K.structure_matrix(m, pose, st)
    n = m.n
    out = {}
    for axis, row in [("My", 4), ("Mx", 3)]:
        A_eq = np.vstack([W[[0, 1, 5]], ])
        c = np.zeros(n)
        c -= W[row]
        r = linprog(c, A_eq=A_eq, b_eq=np.zeros(3), bounds=[(m.t_min, m.t_max)] * n, method="highs")
        M = float(W[row] @ r.x) if r.status == 0 else 0.0
        Fz = float(W[2] @ r.x) if r.status == 0 else 0.0
        N = m.weight - Fz
        out[axis] = {"moment_Nmm": M, "cop_shift_mm": M / N}
    return out


def study_leveling(summary):
    res = {}
    for name in ["lite", "pro"]:
        m = load_machine(name)
        res[name] = {"centre": leveling_capacity(m, (*m.sheet_center(), 0.0)),
                     "near_bl": leveling_capacity(m, (*(m.sheet_origin + 300), 0.0))}
    summary["leveling"] = res


def study_calibration(summary, trials):
    res = {}
    for name in ["lite", "pro"]:
        m = load_machine(name)
        for label, kw in [("15 poses + tape", dict(nx=5, ny=3)),
                          ("28 poses + tape", dict(nx=7, ny=4)),
                          ("28 poses + tape 0.5 mm", dict(nx=7, ny=4, tape_sigma=0.5)),
                          ("28 poses, no tape", dict(nx=7, ny=4, use_tape=False))]:
            p95, ppm = [], []
            for s in range(trials):
                kw2 = dict(kw)
                use_tape = kw2.pop("use_tape", True)
                r = run_experiment(m, seed=s, grid_step=122, use_tape=use_tape, **kw2)
                p95.append(float(np.nanpercentile(r["shape_err"], 95)))
                ppm.append(abs(r["scale_ppm"]))
            res[f"{name}: {label}"] = {"shape_err_p95_mean_mm": float(np.mean(p95)),
                                       "shape_err_p95_worst_mm": float(np.max(p95)),
                                       "scale_err_mean_ppm": float(np.mean(ppm)),
                                       "scale_err_worst_ppm": float(np.max(ppm))}
    summary["calibration"] = res


def square_circle(c, size=200, r=60, feed=33.3):
    pts = [c + np.array(p) for p in [(-size / 2, -size / 2), (size / 2, -size / 2),
                                    (size / 2, size / 2), (-size / 2, size / 2), (-size / 2, -size / 2)]]
    segs = [Segment(pts[i], pts[i + 1], feed, True) for i in range(4)]
    n = 72
    circ = [c + np.array([r * math.cos(2 * math.pi * k / n), r * math.sin(2 * math.pi * k / n)]) for k in range(n + 1)]
    segs.append(Segment(pts[-1], circ[0], 40, False))
    segs += [Segment(circ[k], circ[k + 1], feed, True) for k in range(n)]
    return segs, np.array([pts[0]] + pts[1:] + circ)


def study_dynamics(summary):
    res = {}
    for name in ["lite", "pro"]:
        m = load_machine(name)
        for where, c in [("centre", m.sheet_center()), ("near BL", m.sheet_origin + np.array([300, 250]))]:
            segs, path = square_circle(c)
            t, xy, v, cut = plan(segs, accel=300)
            for label, cfg in [
                ("skid", SimConfig(mu=m.friction_skid)),
                ("skid + ideal feed-forward (model 30 % / 50 % off)",
                 SimConfig(mu=m.friction_skid, feedforward=True, ff_mu=0.7 * m.friction_skid, ff_cut=4.0)),
                ("ball", SimConfig(mu=m.friction_ball)),
                ("ball + ideal feed-forward (model off)",
                 SimConfig(mu=m.friction_ball, feedforward=True, ff_mu=0.045, ff_cut=4.0))]:
                r = simulate(m, t, xy, v, cut, cfg)
                e = contour_error(path, r.actual[r.cutting])
                res[f"{name} {where}: {label}"] = {"mean_mm": float(e.mean()),
                                                   "p95_mm": float(np.percentile(e, 95)),
                                                   "max_mm": float(e.max())}
                if name == "pro" and where == "near BL" and label in ("skid",):
                    fig, ax = plt.subplots(figsize=(6, 6))
                    ax.plot(path[:, 0], path[:, 1], "k-", lw=0.8, label="target")
                    sc = 200.0
                    act = r.actual[r.cutting]
                    tgt = r.target[r.cutting]
                    ax.plot(tgt[:, 0] + (act[:, 0] - tgt[:, 0]) * sc, tgt[:, 1] + (act[:, 1] - tgt[:, 1]) * sc,
                            "r-", lw=0.8, label=f"actual, error x{sc:.0f}")
                    ax.set_aspect("equal")
                    ax.legend()
                    ax.set_title("Pro near BL corner, skid feet, no feed-forward")
                    fig.tight_layout()
                    fig.savefig(OUT / "dynamics_pro_nearBL.png", dpi=110)
                    plt.close(fig)
    summary["dynamics_square_circle"] = res


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--quick", action="store_true")
    a = ap.parse_args()
    step = 80 if a.quick else 40
    trials = 3 if a.quick else 8
    summary = {"generated": time.strftime("%Y-%m-%d %H:%M"), "quick": a.quick}
    for fn, args in [(study_workspace, (step,)), (study_layout, (80,)), (study_leveling, ()),
                     (study_calibration, (trials,)), (study_dynamics, ())]:
        t0 = time.time()
        fn(summary, *args)
        print(f"{fn.__name__}: {time.time() - t0:.0f}s", flush=True)
        (OUT / "summary.json").write_text(json.dumps(summary, indent=1))
    print(json.dumps(summary, indent=1))


if __name__ == "__main__":
    main()
