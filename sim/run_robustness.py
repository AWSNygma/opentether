"""Deeper simulation studies (v0.2 model): plant model change, yaw model
check, loaded workspace, modal analysis / input shaper, Monte Carlo cutting
accuracy, sensitivity, fault scenarios and the feeds / depth-of-cut
envelope for the Makita RT0701C.

    .venv/bin/python sim/run_robustness.py [--quick] [--processes N] [--only a,b]

Writes results/robustness_summary.json and results/robust_*.png (v0.1
results: results/v0.1/). The full run takes about 50 min on a 16-core
machine; --quick a few minutes. Every v0.2 number in docs/simulation.md
comes from here.
"""
from __future__ import annotations

import argparse
import json
import math
import os
import sys
import time
from pathlib import Path

os.environ.setdefault("OMP_NUM_THREADS", "1")
os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")
os.environ.setdefault("MKL_NUM_THREADS", "1")
os.environ.setdefault("VECLIB_MAXIMUM_THREADS", "1")

import numpy as np  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

import matplotlib  # noqa: E402

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

from opentether import cutting as CUT  # noqa: E402
from opentether import dynamics as D  # noqa: E402
from opentether import faults as F  # noqa: E402
from opentether import modal as MO  # noqa: E402
from opentether import robust as R  # noqa: E402
from opentether.config import load_machine  # noqa: E402
from opentether.kinematics import PLANAR  # noqa: E402
from opentether.statics import force_capacity  # noqa: E402
from opentether.workspace import sheet_grid  # noqa: E402

OUT = ROOT / "results"
OUT.mkdir(exist_ok=True)
VARIANTS = ("lite", "pro")


def log(msg):
    print(f"[{time.strftime('%H:%M:%S')}] {msg}", flush=True)


def rnd(x, d=4):
    if isinstance(x, dict):
        return {k: rnd(v, d) for k, v in x.items()}
    if isinstance(x, (list, tuple)):
        return [rnd(v, d) for v in x]
    if isinstance(x, (np.floating, float)):
        x = float(x)
        return None if not math.isfinite(x) else round(x, d)
    if isinstance(x, np.integer):
        return int(x)
    if isinstance(x, np.ndarray):
        return rnd(x.tolist(), d)
    return x


def sq_circ(c, size=200, r=60, feed=33.3, square_only=False):
    h = size / 2
    pts = [c + np.array(p) for p in [(-h, -h), (h, -h), (h, h), (-h, h), (-h, -h)]]
    segs = [D.Segment(pts[i], pts[i + 1], feed, True) for i in range(4)]
    path = [pts[0]] + pts[1:]
    if not square_only:
        n = 144
        circ = [c + np.array([r * math.cos(2 * math.pi * k / n), r * math.sin(2 * math.pi * k / n)])
                for k in range(n + 1)]
        segs.append(D.Segment(pts[-1], circ[0], 40, False))
        segs += [D.Segment(circ[k], circ[k + 1], feed, True) for k in range(n)]
        path += circ
    return segs, np.array(path)


# ------------------------------------------------------------ 1 model change
def study_model_change(S, quick):
    """Old plant (Coulomb at the origin, yaw friction mu*N*100 mm) vs the
    new one (per-foot elasto-plastic friction with stiction, stepper
    compliance), same cases as the design.md table."""
    res = {}
    for name in VARIANTS:
        m = load_machine(name)
        runs, keys, paths = [], [], []
        for where, c in [("centre", m.sheet_center()), ("near BL", m.sheet_origin + np.array([300, 250]))]:
            segs, path = sq_circ(c)
            t, xy, v, cut = D.plan(segs, accel=300)
            for feet, mu in (("skid", m.friction_skid), ("ball", m.friction_ball)):
                for model in ("legacy", "feet"):
                    for ff in (False, True):
                        kw = dict(mu=mu, friction_model=model)
                        if model == "legacy":
                            kw.update(stepper=False)
                        if ff:
                            kw.update(feedforward=True, ff_mu=0.7 * mu * (1 if feet == "skid" else 1.5), ff_cut=4.0)
                        runs.append(D.Run(m, t, xy, v, cut, D.SimConfig(**kw)))
                        keys.append(f"{name} {where} {feet} {'wrench-FF (model off)' if ff else 'no FF'} [{model}]")
                        paths.append(path)
        out = D.simulate_batch(runs)
        for k, p, r in zip(keys, paths, out):
            e = D.contour_error(p, r.actual[r.cutting])
            res[k] = {"p95_mm": float(np.percentile(e, 95)), "max_mm": float(e.max())}
        log(f"model change {name} done")
    S["model_change"] = res


# ------------------------------------------------------- 2 loaded workspace
def study_loaded_workspace(S, quick):
    """Planar force capacity (lines within [t_min, t_max], worst direction)
    over the sheet, and the share of the sheet that holds the expected
    load (foot friction + cutting force)."""
    step = 160 if quick else 60
    res = {}
    fig, axs = plt.subplots(2, 3, figsize=(19, 6.5))
    for row, name in enumerate(VARIANTS):
        m = load_machine(name)
        xs, ys = sheet_grid(m, step=step)
        cap = np.array([[force_capacity(m, (x, y, 0.0), n_dirs=16, rows=PLANAR).min() for x in xs] for y in ys])
        m1 = m.copy(t_min=1.0)
        cap1 = np.array([[force_capacity(m1, (x, y, 0.0), n_dirs=16, rows=PLANAR).min() for x in xs] for y in ys])
        W = m.weight
        loads = {"ball + 8 N cut": m.friction_ball * W + 8.0, "skid + 8 N cut": m.friction_skid * W + 8.0,
                 "ball + 20 N cut": m.friction_ball * W + 20.0, "skid + 20 N cut": m.friction_skid * W + 20.0,
                 "skid, no cut": m.friction_skid * W}
        res[name] = {"loads_N": loads, "t_min": m.t_min, "t_max": m.t_max,
                     "coverage_T>=t_min": {k: float((cap >= v).mean()) for k, v in loads.items()},
                     "coverage_T>=1N": {k: float((cap1 >= v).mean()) for k, v in loads.items()},
                     "coverage_zero_load": float((cap >= 0).mean()),
                     "capacity_median_N": float(np.median(cap[cap > 0])),
                     "capacity_min_N": float(cap.min())}
        if m.n == 8:
            # leveling rows held at zero too (Mx = My = 0, what the firmware's distribution imposes)
            capl = np.array([[force_capacity(m, (x, y, 0.0), n_dirs=16).min() for x in xs] for y in ys])
            res[name]["coverage_T>=t_min_leveling_rows"] = {k: float((capl >= v).mean()) for k, v in loads.items()}
            res[name]["capacity_median_leveling_rows_N"] = float(np.median(capl[capl > 0]))
        ext = [xs[0], xs[-1], ys[0], ys[-1]]
        for col, (data, title) in enumerate([
                (cap, f"min force capacity, all T in [{m.t_min:g}, {m.t_max:g}] N (N)"),
                (cap >= loads["ball + 8 N cut"], f"holds ball friction + 8 N ({loads['ball + 8 N cut']:.0f} N)"),
                (cap >= loads["skid + 8 N cut"], f"holds skid friction + 8 N ({loads['skid + 8 N cut']:.0f} N)")]):
            a = axs[row, col]
            im = a.imshow(data.astype(float), origin="lower", extent=ext, aspect="equal",
                          cmap="viridis" if col == 0 else "RdYlGn", vmin=0, vmax=60 if col == 0 else 1)
            a.set_title(f"{m.name}: {title}", fontsize=9)
            if col == 0:
                fig.colorbar(im, ax=a, shrink=0.8)
    fig.tight_layout()
    fig.savefig(OUT / "robust_loaded_workspace.png", dpi=110)
    plt.close(fig)
    S["loaded_workspace"] = res
    log("loaded workspace done")


# --------------------------------------------------------------- 3 modal
def study_modal(S, quick):
    step = 200 if quick else 80
    res = {}
    fig, axs = plt.subplots(2, 3, figsize=(16, 6.5))
    for row, name in enumerate(VARIANTS):
        m = load_machine(name)
        xs, ys = sheet_grid(m, step=step)
        f, kmin, yawp, K = MO.modal_grid(m, xs, ys)
        cap = np.array([[force_capacity(m, (x, y, 0.0), n_dirs=12, rows=PLANAR).min() for x in xs] for y in ys])
        cutting_area = cap >= m.friction * m.weight + 8.0          # default (ball) feet + 8 N
        f1 = f[..., 0]
        ok = np.isfinite(f1)
        ca = ok & cutting_area
        amax = MO.accel_for_lag(m, kmin, 0.05)
        r = {"f1_hz": {"min": float(np.nanmin(f1)), "p5": float(np.nanpercentile(f1, 5)),
                       "median": float(np.nanmedian(f1)), "max": float(np.nanmax(f1))},
             "f1_cutting_area_hz": {"min": float(f1[ca].min()), "p5": float(np.percentile(f1[ca], 5)),
                                    "median": float(np.median(f1[ca])), "p95": float(np.percentile(f1[ca], 95)),
                                    "max": float(f1[ca].max())},
             "f2_median_hz": float(np.nanmedian(f[..., 1])), "f3_median_hz": float(np.nanmedian(f[..., 2])),
             "centre_hz": [float(v) for v in MO.modes(m, MO.plant_stiffness(m, [(*m.sheet_center(), 0)])[0]).freq_hz],
             "lowest_mode_yaw_share_median": float(np.nanmedian(yawp)),
             "accel_for_0.05mm_lag": {"median": float(np.nanmedian(amax)), "p5": float(np.nanpercentile(amax, 5)),
                                      "min": float(np.nanmin(amax)),
                                      "cutting_area_p5": float(np.percentile(amax[ca], 5))}}
        f_lo, f_hi = r["f1_cutting_area_hz"]["p5"], r["f1_cutting_area_hz"]["p95"]
        rows, choice = MO.recommend_shaper(f_lo, f_hi)
        rows_c, choice_c = MO.recommend_shaper(*np.percentile(f1[ca], [5, 50]))
        r["shaper_table_p5_p95"] = rows
        r["shaper_choice"] = choice
        # stiffness without the stepper spring (how much the motors cost)
        Kc = MO.plant_stiffness(m, [(*m.sheet_center(), 0)], D.SimConfig(stepper=False, quantize=False))[0]
        r["centre_hz_rigid_motors"] = [float(v) for v in MO.modes(m, Kc).freq_hz]
        # time-domain confirmation
        checks = []
        for p in [m.sheet_center(), m.sheet_origin + np.array([450, 450]), m.sheet_origin + np.array([350, 610])]:
            pose = (p[0], p[1], 0.0)
            md = MO.modes(m, MO.plant_stiffness(m, [pose])[0])
            fp, _ = MO.step_response_freqs(m, pose, seconds=2.0 if quick else 4.0)
            checks.append({"pose": [float(p[0]), float(p[1])], "modal_hz": md.freq_hz.tolist(),
                           "step_response_peaks_hz": fp.tolist()})
        r["time_domain_check"] = checks
        res[name] = r
        ext = [xs[0], xs[-1], ys[0], ys[-1]]
        for col, (data, title, cm) in enumerate([(f1, "lowest natural frequency (Hz)", "viridis"),
                                                 (f[..., 1], "2nd natural frequency (Hz)", "viridis"),
                                                 (amax, "max accel for 0.05 mm inertial lag (mm/s^2)", "magma")]):
            a = axs[row, col]
            im = a.imshow(data, origin="lower", extent=ext, aspect="equal", cmap=cm)
            a.set_title(f"{m.name}: {title}", fontsize=9)
            fig.colorbar(im, ax=a, shrink=0.8)
        log(f"modal {name}: f1 median {r['f1_hz']['median']:.1f} Hz, cutting area p5..p95 {f_lo:.1f}..{f_hi:.1f} Hz,"
            f" shaper {choice['shaper']} @ {choice['freq_hz']:.1f} Hz")
    fig.tight_layout()
    fig.savefig(OUT / "robust_modal.png", dpi=110)
    plt.close(fig)
    # accel sweep: corner error with exact wrench feed-forward (isolates inertia)
    acc_list = [100, 200, 300, 400, 600] if quick else [100, 200, 300, 400, 600, 1000]
    sweep = {}
    for name in VARIANTS:
        m = load_machine(name)
        for where, c in [("centre", m.sheet_center()), ("bl", m.sheet_origin + 450)]:
            segs, path = sq_circ(c, square_only=True)
            runs = []
            for a in acc_list:
                t, xy, v, cut = D.plan(segs, accel=a)
                runs.append(D.Run(m, t, xy, v, cut, D.SimConfig(feedforward=True, mu=m.friction_skid)))
            out = D.simulate_batch(runs)
            for a, rr in zip(acc_list, out):
                e = D.contour_error(path, rr.actual[rr.cutting])
                sweep[f"{name} {where} accel {a}"] = {"p95_mm": float(np.percentile(e, 95)), "max_mm": float(e.max())}
    # shaped vs unshaped straight moves (friction on, skids)
    shaped = {}
    for name in VARIANTS:
        m = load_machine(name)
        ch = res[name]["shaper_choice"]
        A, T = MO.shaper(ch["shaper"], ch["freq_hz"])
        c = m.sheet_center()
        for accel in (100, 400, 1000):
            t, xy, v, cut = D.plan([D.Segment(c, c + [120.0, 0], 40.0, False)], accel=accel)
            # extend the command by the shaper duration + settling time, then shape it
            text = np.arange(t[-1] + 0.002, t[-1] + T[-1] + 0.6, 0.002)
            t = np.r_[t, text]
            xy = np.vstack([xy, np.tile(xy[-1], (len(text), 1))])
            v = np.vstack([v, np.zeros((len(text), 2))])
            cut = np.r_[cut, np.zeros(len(text), bool)]
            xys = MO.apply_shaper(t, xy, A, T)
            vs = np.gradient(xys, t, axis=0)
            t_end_s = t[-1] - 0.6 + 1e-9           # shaped command has arrived
            cfg0 = dict(t_tail=0.0)
            cfg0["mu"] = m.friction_skid
            runs = [D.Run(m, t, xy, v, cut, D.SimConfig(**cfg0)), D.Run(m, t, xys, vs, cut, D.SimConfig(**cfg0)),
                    D.Run(m, t, xy, v, cut, D.SimConfig(**{**cfg0, "mu": 0.0})),
                    D.Run(m, t, xys, vs, cut, D.SimConfig(**{**cfg0, "mu": 0.0}))]
            out = D.simulate_batch(runs)
            for lab, rr in zip(["skid unshaped", "skid shaped", "frictionless unshaped", "frictionless shaped"], out):
                sel = (rr.t > t_end_s) & (rr.t < t_end_s + 0.4)
                dev = rr.actual[sel] - xy[-1]
                # vibration while cruising (after the accel ramp, before decel)
                ta = 40.0 / accel
                cr = (rr.t > ta + 0.05) & (rr.t < ta + 0.05 + 120.0 / 40.0 - 2 * ta - 0.1)
                lag = rr.actual[cr, 0] - rr.target[cr, 0]
                shaped[f"{name} accel {accel} {lab}"] = {
                    "settle_pp_mm": float(np.ptp(dev[:, 0])) if sel.any() else None,
                    "final_err_mm": float(np.linalg.norm(rr.actual[-1] - xy[-1])),
                    "cruise_lag_pp_mm": float(np.ptp(lag)) if cr.sum() > 5 else None}
    S["modal"] = {"variants": res, "accel_sweep_square": sweep, "shaper_check": shaped}
    log("modal done")


# ------------------------------------------------------------ 4/5 MC + OAT
# post-processor and calibration configurations of the Monte Carlo. Every
# configuration cuts with the v0.2 post defaults (yaw 'free', cutting force
# 45 deg left of the feed for the clockwise RT0701C, planner accel 100 /
# scv 0.5).
MC_CONFIGS = {
    "v02": {"cal": "v02", "trim": True, "feet": ("ball", "skid"),
            "what": "two-level calibration + EA + post fit, rest tension trim"},
    "v01cal": {"cal": "v01", "trim": True, "feet": ("ball",),
               "what": "v0.1 calibration (one level, rigid posts, config EA), rest tension trim"},
    "v02_notrim": {"cal": "v02", "trim": False, "feet": ("ball",),
                   "what": "two-level calibration + EA + post fit, no tension trim"},
    "v02_ea_only": {"cal": "v02ea", "trim": True, "feet": ("ball", "skid"),
                    "what": "two-level calibration + EA fit only (posts rigid in the fit), rest tension trim"},
}
OAT_CONFIG = ("v02", "ball")
KEYS = [f"{v}_{f}" for f in ("ball", "skid") for v in VARIANTS]


def _skid_from_ball(prm):
    """Same machine with skids: map the friction quantile onto the skid range."""
    lb, hb, _ = R.MU_RANGE["ball"]
    ls, hs, _ = R.MU_RANGE["skid"]
    q = dict(prm)
    q["mu_k"] = ls + (prm["mu_k"] - lb) / (hb - lb) * (hs - ls)
    return q


def study_monte_carlo(S, quick, processes, configs=None):
    """Same machine samples (same seeds) in every configuration; ball feet
    and skids share all parameters except the friction (same quantile).
    configs: run only these MC configurations (no OAT) and merge them into
    the existing results/robustness_mc_raw.json."""
    n = 4 if quick else 64
    rng = np.random.default_rng(20261203)
    base = {v: R.sample_params(rng, n, "ball") for v in VARIANTS}
    samples = {"ball": base, "skid": {v: [_skid_from_ball(p) for p in base[v]] for v in VARIANTS}}
    jobs, tags = [], []
    popt = R.post_options()
    for label, c in MC_CONFIGS.items():
        if configs and label not in configs:
            continue
        for feet in c["feet"]:
            for v in VARIANTS:
                for k, prm in enumerate(samples[feet][v]):
                    jobs.append((v, prm, 1000 + k, {"popt": popt, "trim": c["trim"], "feet": feet, "cal": c["cal"]}))
                    tags.append(("mc", label, f"{v}_{feet}", None))
    lab0, feet0 = OAT_CONFIG
    c0 = MC_CONFIGS[lab0]
    ps = R.params_for(feet0)
    names = [p.name for p in ps] if not quick else ["mu_k", "cut_force", "EA_rel", "post_k"]
    for v in (VARIANTS if not configs else ()):
        nom = R.nominal_params(feet0)
        kw = {"popt": popt, "trim": c0["trim"], "feet": feet0, "cal": c0["cal"]}
        jobs.append((v, nom, 7, kw))
        tags.append(("oat", lab0, f"{v}_{feet0}", "oat base"))
        jobs.append((v, nom, 7, dict(kw, perfect_cal=True)))
        tags.append(("oat", lab0, f"{v}_{feet0}", "oat perfect_cal"))
        for p in ps:
            if p.name not in names:
                continue
            for lvl, val in (("lo", p.lo), ("hi", p.hi)):
                prm = dict(nom)
                prm[p.name] = val
                jobs.append((v, prm, 7, kw))
                tags.append(("oat", lab0, f"{v}_{feet0}", f"oat {p.name} {lvl}"))
    log(f"Monte Carlo: {n} samples x {sum(len(c['feet']) for c in MC_CONFIGS.values()) * len(VARIANTS)} "
        f"(config, variant, feet) x 9 locations + {sum(1 for t in tags if t[0] == 'oat')} OAT instances, "
        f"{len(jobs)} instances on {processes} processes")
    t0 = time.time()
    out = R.run_parallel([(v, p, s_, kw, i) for i, (v, p, s_, kw) in enumerate(jobs)], processes,
                         log=log if not quick else None)
    log(f"Monte Carlo pool done in {time.time() - t0:.0f}s")
    by_id = {r["jid"]: r for r in out}
    mc = {lab: {} for lab in MC_CONFIGS}
    oat_res = {}
    for i, (kind, lab, key, tag) in enumerate(tags):
        r = by_id[i]
        if kind == "mc":
            mc[lab].setdefault(key, []).append(r)
        else:
            oat_res.setdefault(key, {})[tag] = r
    mc = {k: v for k, v in mc.items() if v}
    if configs:
        raw = json.loads((OUT / "robustness_mc_raw.json").read_text())
        raw["mc"].update(rnd(mc, 5))
        mc, oat_res = raw["mc"], raw["oat"]
    with open(OUT / "robustness_mc_raw.json", "w") as fh:
        json.dump(rnd({"mc": mc, "oat": oat_res}, 5), fh)
    summarize_mc(S, mc, oat_res)
    log("Monte Carlo summary done")


def summarize_mc(S, mc, oat_res):
    S["monte_carlo"] = {lab: mc_summary(mc[lab]) for lab in MC_CONFIGS if lab in mc}
    S["monte_carlo"]["configs"] = {k: {kk: (list(vv) if isinstance(vv, tuple) else vv) for kk, vv in c.items()}
                                   for k, c in MC_CONFIGS.items()}
    S["monte_carlo"]["params"] = {f: [p.__dict__ for p in R.params_for(f)] for f in ("ball", "skid")}
    S["sensitivity"] = {lab: sens_summary(mc[lab], oat_res if lab == OAT_CONFIG[0] else {}) for lab in mc}
    mc_plots(mc, S["sensitivity"])


METRICS = ["contour_p95", "contour_max", "shape_p95", "square_size_err", "square_dx", "square_dy",
           "squareness_mm", "circle_dD", "roundness", "placement_x", "placement_y", "T_min", "T_max",
           "T_rest_min", "T_rest_max"]


def mc_summary(mc):
    out = {}
    for key, res in mc.items():
        v, feet = key.split("_")
        m = load_machine(v)
        Fs = D.stepper_params(m)[0]
        ok = [r for r in res if "error" not in r]
        d = {"samples": len(res), "failed": len(res) - len(ok), "runs": len(ok) * 9,
             "errors": sorted({r["error"] for r in res if "error" in r})[:5]}
        for mname in METRICS:
            d[mname] = dist_stats_safe(R.collect(ok, mname))
        pl = np.hypot(R.collect(ok, "placement_x"), R.collect(ok, "placement_y"))
        d["placement_abs"] = dist_stats_safe(pl)
        Tmin, Tmax = R.collect(ok, "T_min"), R.collect(ok, "T_max")
        d["slack_runs_T<1N"] = int(np.sum(Tmin < 1.0))
        d["runs_T<t_min"] = int(np.sum(Tmin < m.t_min))
        d["runs_T<watchdog(0.5 t_min)"] = int(np.sum(Tmin < 0.5 * m.t_min))
        d["runs_T>t_max"] = int(np.sum(Tmax > m.t_max))
        d["runs_T>watchdog(1.2 t_max)"] = int(np.sum(Tmax > 1.2 * m.t_max))
        d["stepper_slip_runs"] = int(np.sum(R.collect(ok, "stepper_slip_steps") > 0))
        d["stepper_Fs_N"] = Fs
        d["rest_slack_runs_T<1N"] = int(np.sum(R.collect(ok, "T_rest_min") < 1.0))
        d["rest_runs_T<t_min"] = int(np.sum(R.collect(ok, "T_rest_min") < m.t_min))
        d["rest_runs_T>t_max"] = int(np.sum(R.collect(ok, "T_rest_max") > m.t_max))
        good = Tmin >= 1.0
        d["controlled_runs"] = int(good.sum())
        d["lost_runs_no_dimensions"] = int(sum(1 for r in ok for x in r["loc"].values() if x.get("lost")))
        for mname in ("contour_p95", "shape_p95", "square_size_err", "circle_dD"):
            d[mname + "_controlled"] = dist_stats_safe(R.collect(ok, mname)[good])
        per_loc = {}
        for loc in R.locations(m):
            vals = np.array([r["loc"][loc]["contour_p95"] for r in ok])
            sz = np.array([r["loc"][loc].get("square_size_err", np.nan) for r in ok])
            dd = np.array([r["loc"][loc].get("circle_dD", np.nan) for r in ok])
            tmn = np.array([r["loc"][loc].get("T_min", np.nan) for r in ok])
            per_loc[loc] = {"contour_p95_median": float(np.median(vals)), "contour_p95_p95": float(np.percentile(vals, 95)),
                            "square_size_abs_p95": float(np.nanpercentile(np.abs(sz), 95)),
                            "circle_dD_abs_p95": float(np.nanpercentile(np.abs(dd), 95)),
                            "slack_runs_T<1N": int(np.sum(tmn < 1.0))}
        d["per_location"] = per_loc
        cal = [r["cal"] for r in ok if r["cal"].get("anchor_err_rms_mm") is not None]
        if cal:
            ae = [c["anchor_err_rms_mm"] for c in cal]
            d["calibration"] = {"anchor_err_rms_median_mm": float(np.median(ae)),
                                "anchor_err_rms_p95_mm": float(np.percentile(ae, 95)),
                                "zero_point_err_median_mm": float(np.median([np.hypot(*c["zero_err"]) for c in cal])),
                                "EA_err_rel_abs_median": float(np.median([abs(c.get("EA_err_rel", 0.0)) for c in cal])),
                                "EA_err_rel_abs_p95": float(np.percentile([abs(c.get("EA_err_rel", 0.0)) for c in cal], 95)),
                                "converged": int(sum(bool(c.get("converged")) for c in cal))}
            kf = [(c["post_k_fit"], c["post_k_true"]) for c in cal if c.get("post_k_fit") is not None]
            if kf:
                a = np.array(kf)
                d["calibration"]["post_k_fit_over_true_median"] = float(np.median(a[:, 0] / a[:, 1]))
                d["calibration"]["post_compliance_fit_minus_true_um_per_N_median"] = float(
                    np.median(1e3 / a[:, 0] - 1e3 / a[:, 1]))
            d["calibration"]["post_rigid_fits"] = int(sum(1 for c in cal if c.get("post_k_fit") is None))
        out[key] = d
    return out


def dist_stats_safe(v):
    v = np.asarray(v, float)
    return R.dist_stats(v) if np.isfinite(v).any() else {}


Y_DEFS = {"contour_p95 (median over 9 places)": ("contour_p95", "median"),
          "shape_p95 (median over 9 places)": ("shape_p95", "median"),
          "|square size error| (mean)": ("square_size_err", "abs_mean"),
          "|circle diameter error| (mean)": ("circle_dD", "abs_mean")}
AMP = {"anchor_sigma", "scale_drift", "collar_err", "lc_noise", "lc_bias", "post_k"}


def _X(ok, feet):
    """Inputs for the sensitivity analysis: distance of each parameter from
    the value the controller / post-processor assumes (|x - nominal|; most
    effects are symmetric), raw value for amplitudes and the post
    stiffness, plus the calibration anchor error as a derived variable."""
    nom = R.nominal_params(feet)
    X = np.array([[r["params"][k] if k in AMP else abs(r["params"][k] - nom[k]) for k in R.PNAMES]
                  + [r["cal"].get("anchor_err_rms_mm", 0.0)] for r in ok])
    names = [k if k in AMP else f"|{k} - nominal|" for k in R.PNAMES]
    return X, names + ["cal_anchor_err_rms (derived)"]


def sens_summary(mc, oat):
    out = {}
    for key, res in mc.items():
        feet = key.split("_")[1]
        ok = [r for r in res if "error" not in r]
        X, names = _X(ok, feet)
        vb, vb_phys = {}, {}
        for label, (metric, agg) in Y_DEFS.items():
            y = R.collect(ok, metric, agg)
            if len(y) >= 8 and np.isfinite(y).sum() >= 8:
                s_, r2 = R.sensitivity(X, y, names)
                vb[label] = {"R2_rank_regression": r2,
                             "ranking": [[k, d] for k, d in sorted(s_.items(), key=lambda kv: -abs(kv[1]["src_rank"]))]}
                s_, r2 = R.sensitivity(X[:, :-1], y, names[:-1])
                vb_phys[label] = {"R2_rank_regression": r2,
                                  "ranking": [[k, d] for k, d in sorted(s_.items(), key=lambda kv: -abs(kv[1]["src_rank"]))]}
        o = {}
        base = oat.get(key, {}).get("oat base")
        if base and "error" not in base:
            def means(r):
                L = r["loc"].values()
                return {"contour_p95": float(np.mean([d["contour_p95"] for d in L])),
                        "shape_p95": float(np.mean([d.get("shape_p95", np.nan) for d in L])),
                        "abs_size": float(np.mean([abs(d.get("square_size_err", np.nan)) for d in L])),
                        "abs_dD": float(np.mean([abs(d.get("circle_dD", np.nan)) for d in L])),
                        "T_min": float(np.min([d["T_min"] for d in L]))}
            b = means(base)
            o["base"] = b
            effects = {}
            for tag, r in oat[key].items():
                if tag == "oat base" or "error" in r:
                    continue
                mm = means(r)
                effects[tag[4:]] = {k: mm[k] - b[k] for k in b}
                effects[tag[4:]]["T_min_abs"] = mm["T_min"]
            o["delta_vs_base"] = effects
            sw, swd = {}, {}
            for k, d in effects.items():
                pname = k.rsplit(" ", 1)[0]
                sw[pname] = max(sw.get(pname, 0.0), abs(d["contour_p95"]))
                swd[pname] = max(swd.get(pname, 0.0), abs(d["abs_size"]), abs(d["abs_dD"]))
            o["swing_contour_p95"] = dict(sorted(sw.items(), key=lambda kv: -kv[1]))
            o["swing_dimensions"] = dict(sorted(swd.items(), key=lambda kv: -kv[1]))
        out[key] = {"variance_based": vb, "variance_based_inputs_only": vb_phys, "oat": o}
    return out


def mc_plots(mc, sens):
    rows = [(lab, key) for lab in mc for key in KEYS if key in mc[lab]]
    labs = list(mc)
    fig, axs = plt.subplots(len(labs), 4, figsize=(19, 3.8 * len(labs)), squeeze=False)
    colors = {"lite_ball": "tab:orange", "pro_ball": "tab:blue", "lite_skid": "tab:red", "pro_skid": "tab:purple"}
    for row, lab in enumerate(labs):
        for key in KEYS:
            if key not in mc[lab]:
                continue
            ok = [r for r in mc[lab][key] if "error" not in r]
            for a, (metric, title) in zip(axs[row, :3], [("shape_p95", "shape error p95 per run (mm)"),
                                                         ("square_size_err", "square size error (mm)"),
                                                         ("circle_dD", "circle diameter error (mm)")]):
                vals = R.collect(ok, metric)
                vals = vals[np.isfinite(vals)]
                if metric == "shape_p95":
                    vals = np.minimum(vals, 2.0)
                else:
                    vals = np.clip(vals, -2.0, 2.0)
                a.hist(vals, bins=40, alpha=0.5, color=colors[key], label=key)
                a.set_title(f"{lab}: {title} (clipped at 2 mm)", fontsize=9)
                a.legend(fontsize=7)
        a = axs[row, 3]
        key = "pro_ball" if "pro_ball" in sens.get(lab, {}) else None
        vb = sens[lab][key]["variance_based_inputs_only"].get("shape_p95 (median over 9 places)") if key else None
        if vb:
            names = [k for k, _ in vb["ranking"]][:10]
            vals = [d["src_rank"] for _, d in vb["ranking"]][:10]
            a.barh(names[::-1], vals[::-1], color="tab:gray")
            a.set_title(f"pro ball, {lab}: rank-regression coef., shape p95 (R2 {vb['R2_rank_regression']:.2f})",
                        fontsize=8)
            a.tick_params(labelsize=7)
    fig.tight_layout()
    fig.savefig(OUT / "robust_monte_carlo.png", dpi=110)
    plt.close(fig)


# ------------------------------------------------------------- yaw model
def study_yaw(S, quick, processes):
    """Evidence for the post-processor's yaw model under the v0.2 plant:
    nominal machine, perfect calibration (model = plant), no trim, 9
    places, yaw 'lag' (tau 1.5 s, the v0.1 default) vs 'free'."""
    jobs, tags = [], []
    for feet in ("ball", "skid"):
        for v in VARIANTS:
            prm = R.nominal_params(feet)
            for ym in ("lag", "free"):
                jobs.append((v, prm, 7, {"popt": R.post_options(yaw_model=ym), "perfect_cal": True,
                                         "feet": feet}))
                tags.append((v, feet, ym))
    out = R.run_parallel([(v, p, s_, kw, i) for i, (v, p, s_, kw) in enumerate(jobs)], processes)
    by = {r["jid"]: r for r in out}
    res = {}
    for i, (v, feet, ym) in enumerate(tags):
        r = by[i]
        if "error" in r:
            res[f"{v} {feet} {ym}"] = {"error": r["error"]}
            continue
        res[f"{v} {feet} {ym}"] = {loc: {"contour_p95": d["contour_p95"], "shape_p95": d.get("shape_p95"),
                                         "square_size_err": d.get("square_size_err"),
                                         "circle_dD": d.get("circle_dD")} for loc, d in r["loc"].items()}
        L = list(r["loc"].values())
        res[f"{v} {feet} {ym}"]["mean"] = {k: float(np.nanmean([d.get(k, np.nan) for d in L]))
                                           for k in ("contour_p95", "shape_p95")}
        res[f"{v} {feet} {ym}"]["abs_mean"] = {k: float(np.nanmean([abs(d.get(k, np.nan)) for d in L]))
                                               for k in ("square_size_err", "circle_dD")}
    S["yaw_model"] = res
    log("yaw model study done")


# ---------------------------------------------------------------- 6 faults
def study_faults(S, quick):
    res = {"line_break": {}, "knot": {}, "slot": {}, "overhang": {}}
    fig, axs = plt.subplots(1, 2, figsize=(13, 4.5))
    for vi, name in enumerate(VARIANTS):
        m = load_machine(name)
        spots = {"centre": m.sheet_center() - [100, 0], "bl": m.sheet_origin + [350, 450]}
        if quick:
            spots.pop("bl")
        for where, c in spots.items():
            lines = range(m.n) if not quick else [0]
            for i in lines:
                r, rr, base = F.line_break(m, c, (1, 0), i)
                res["line_break"][f"{name} {where} {r['line']}"] = r
                if where == "centre" and i == 0:
                    a = axs[vi]
                    sel = (rr.t > 1.8) & (rr.t < 2.6)
                    a.plot(rr.t[sel] - 2.0, np.linalg.norm(rr.actual[sel] - base.actual[sel], axis=1) * 10,
                           "k-", label="pod displacement x10 (mm)")
                    for j in range(m.n):
                        a.plot(rr.t[sel] - 2.0, rr.tensions[sel, j], lw=0.8, label=m.tethers[j].name)
                    wd = r["watchdog"]
                    if wd:
                        a.axvline(wd["detect_after_break_s"], color="r", ls="--", label="watchdog condition")
                        a.axvline(wd["reported_after_break_s"], color="r", ls=":", label="host sees it (batch)")
                    a.set_title(f"{m.name}: line {r['line']} breaks at t = 0 (centre, cutting +x at 33 mm/s)", fontsize=9)
                    a.set_xlabel("s after break")
                    a.set_ylabel("N")
                    a.legend(fontsize=6, ncol=2)
            for ang in (0.0, 90.0):
                r, _, _ = F.knot(m, c, (1, 0), angle_deg=ang)
                res["knot"][f"{name} {where} {'against feed' if ang == 0 else 'sideways'}"] = r
        res["slot"][f"{name} static"] = F.slot_static(m)
        for ang in (90.0, 45.0):
            r, *_ = F.slot_crossing(m, m.sheet_center() - [150, 0], (1, 0), slot_angle_deg=ang)
            res["slot"][f"{name} ball feet, slot at {ang:g} deg to the feed"] = r
        for side in ("x+", "y+"):
            for ft in ("ball", "skid"):
                r = F.max_overhang(m, side, ft, step=2.0 if not quick else 10.0)
                res["overhang"][f"{name} {side} {ft}"] = {"max_no_leveling_mm": r["no_leveling_mm"],
                                                         "max_with_leveling_mm": r["leveling_mm"]}
        res["overhang"][f"{name} leveling CoP shift (x, y) mm"] = {
            "centre": F.leveling_shift(m, (*m.sheet_center(), 0.0)),
            "right edge": F.leveling_shift(m, (m.sheet_origin[0] + m.sheet_size[0] - 120, m.sheet_center()[1], 0.0)),
            "top edge": F.leveling_shift(m, (m.sheet_center()[0], m.sheet_origin[1] + m.sheet_size[1] - 150, 0.0))}
        res["overhang"][f"{name} hole under one foot (ball)"] = F.hole_under_foot(
            m, [(*m.sheet_center(), 0.0), (*(m.sheet_origin + 450), 0.0)])
        log(f"faults {name} done")
    fig.tight_layout()
    fig.savefig(OUT / "robust_line_break.png", dpi=110)
    plt.close(fig)
    S["faults"] = res


# --------------------------------------------------------------- 7 envelope
ENV_POSTS = {"tuned": "post cut force / angle / torque set from the chip-load model",
             "default": "post v0.2 defaults (8 N at -45 deg, 60 N*mm)"}
# Makita RT0701C speed dial (instruction manual table): dial -> rpm
MAKITA_DIAL_RPM = {1: 10000, 2: 12000, 3: 17000, 4: 22000, 5: 27000, 6: 30000}
ENV_DIALS = (1, 3)


def _envelope_batch(args):
    name, feet, where, feed, docs, rpm, post = args
    m = load_machine(name).copy(foot_type=feet)
    c = m.sheet_origin + m.sheet_size / 4 if where == "quarter" else R.locations(m)[where]
    runs, loads = [], []
    for doc in docs:
        L = CUT.slot_load(feed, doc, rpm)
        if post == "tuned":
            popt = R.post_options(mu=None, cut_force=L.force, cut_angle=L.angle_deg, torque=L.torque_Nmm)
        else:
            popt = R.post_options(mu=None)
        gc = R.job_gcode(feed_mm_min=feed, doc=doc)
        bundle = R.MachineBundle(m, None, None, None, "nominal")
        t, xy, v, cc = R.planned_job(bundle, c, gc, popt)
        runs.append(D.Run(m, t, xy, v, cc, D.SimConfig(cut_force=L.force, cut_angle_deg=L.angle_deg,
                                                       router_torque=L.torque_Nmm)))
        loads.append(L)
    out = D.simulate_batch(runs)
    rows = []
    for doc, L, r in zip(docs, loads, out):
        pm = R.part_metrics(r, c)
        rows.append({"variant": name, "feet": feet, "where": where, "post": post, "feed": feed, "doc": doc,
                     "rpm": rpm, "chip_load": L.chip_load, "force_N": L.force, "angle_deg": L.angle_deg,
                     "torque_Nmm": L.torque_Nmm, "power_W": L.power_W, "t_min": m.t_min, "t_max": m.t_max, **pm})
    return rows


def study_envelope(S, quick, processes):
    """Feeds x DOC for slotting with a 6.35 mm 2-flute in birch ply on the
    Makita RT0701C at dial 1 (10k rpm) and dial 3 (17k rpm). strict pass =
    contour p95 < 0.2 mm and every line within [t_min + 2, t_max - 2] N
    during the cut; practical pass = contour p95 < 0.2 mm and every line
    within [0.5 t_min + 2, t_max - 2] (2 N clear of the firmware watchdog).
    Evaluated at the sheet centre, the quarter point (sheet origin + size /
    4) and the Monte Carlo 'left' edge spot. Nominal machine, model = plant
    (no calibration error)."""
    import multiprocessing as mp

    feeds = [1000, 2000, 3000] if quick else [1000, 1500, 2000, 2500, 3000]
    docs = [1, 3, 6] if quick else [1, 2, 3, 4, 5, 6]
    wheres = ["centre", "quarter", "left"]
    jobs = [(n, ft, w, f, docs, float(MAKITA_DIAL_RPM[dial]), post) for dial in ENV_DIALS for post in ENV_POSTS
            for n in VARIANTS for ft in ("ball", "skid") for w in wheres for f in feeds]
    with mp.get_context("spawn").Pool(processes) as pool:
        rows = [r for batch in pool.imap_unordered(_envelope_batch, jobs) for r in batch]
    margin = 2.0
    for r in rows:
        r["ok_contour"] = r["contour_p95"] < 0.2
        r["ok"] = r["ok_contour"] and (r["T_min"] >= r["t_min"] + margin) and (r["T_max"] <= r["t_max"] - margin)
        r["ok_noslack"] = r["ok_contour"] and r["T_min"] >= 2.0 and r["T_max"] <= r["t_max"]
        r["ok_practical"] = (r["ok_contour"] and r["T_min"] >= 0.5 * r["t_min"] + margin
                             and r["T_max"] <= r["t_max"] - margin)

    def max_doc(sel, key):
        best = 0
        for d in docs:
            rr = [r for r in rows if sel(r) and r["doc"] == d]
            if rr and all(r[key] for r in rr):
                best = d
            else:
                break
        return best

    table = {}
    for dial in ENV_DIALS:
        rpm = float(MAKITA_DIAL_RPM[dial])
        for post in ENV_POSTS:
            for n in VARIANTS:
                for ft in ("ball", "skid"):
                    for f in feeds:
                        base = lambda r, w: (r["rpm"] == rpm and r["post"] == post and r["variant"] == n
                                             and r["feet"] == ft and r["feed"] == f and r["where"] in w)
                        table[f"dial{dial} {post} {n} {ft} {f}"] = {
                            "strict_centre_mm": max_doc(lambda r: base(r, ("centre",)), "ok"),
                            "strict_centre_quarter_mm": max_doc(lambda r: base(r, ("centre", "quarter")), "ok"),
                            "practical_centre_quarter_mm": max_doc(lambda r: base(r, ("centre", "quarter")), "ok_practical"),
                            "practical_all_mm": max_doc(lambda r: base(r, ("centre", "quarter", "left")), "ok_practical"),
                            "noslack_edge_mm": max_doc(lambda r: base(r, ("left",)), "ok_noslack")}
    loads = {f"dial {dial} ({MAKITA_DIAL_RPM[dial]} rpm), {f} mm/min, DOC {d} mm":
             rnd(CUT.slot_load(f, d, float(MAKITA_DIAL_RPM[dial])).__dict__, 3)
             for dial in ENV_DIALS for f in feeds for d in docs}
    S["envelope"] = {"router": CUT.ROUTER, "dial_rpm": MAKITA_DIAL_RPM, "dials": list(ENV_DIALS),
                     "cutter": CUT.Cutter().__dict__, "tension_margin_N": margin,
                     "locations": wheres, "posts": ENV_POSTS, "loads": loads, "max_doc_table": table,
                     "runs": [{k: v for k, v in r.items() if k not in ("n",)} for r in rows]}
    fig, axs = plt.subplots(len(ENV_DIALS), 4, figsize=(20, 3.8 * len(ENV_DIALS)), squeeze=False)
    for row, dial in enumerate(ENV_DIALS):
        rpm = float(MAKITA_DIAL_RPM[dial])
        for a, (n, ft) in zip(axs[row], [(n, ft) for n in VARIANTS for ft in ("ball", "skid")]):
            M = np.zeros((len(docs), len(feeds)))
            OK = np.zeros_like(M)
            for i, d in enumerate(docs):
                for j, f in enumerate(feeds):
                    rr = [r for r in rows if r["rpm"] == rpm and r["post"] == "tuned" and r["variant"] == n
                          and r["feet"] == ft and r["feed"] == f and r["doc"] == d
                          and r["where"] in ("centre", "quarter")]
                    M[i, j] = max(r["contour_p95"] for r in rr)
                    OK[i, j] = all(r["ok_practical"] for r in rr)
            df = (feeds[1] - feeds[0]) / 2 if len(feeds) > 1 else 250
            im = a.imshow(M, origin="lower", cmap="RdYlGn_r", vmin=0, vmax=0.4, aspect="auto",
                          extent=[feeds[0] - df, feeds[-1] + df, docs[0] - 0.5, docs[-1] + 0.5])
            for i, d in enumerate(docs):
                for j, f in enumerate(feeds):
                    a.text(f, d, f"{M[i, j]:.2f}{'' if OK[i, j] else ' x'}", ha="center", va="center", fontsize=7)
            a.set_title(f"{n} {ft}, RT0701C dial {dial} ({rpm:.0f} rpm), post tuned: contour p95 (mm), "
                        "centre+quarter; x = fails", fontsize=8)
            a.set_xlabel("feed (mm/min)")
            a.set_ylabel("DOC (mm)")
            fig.colorbar(im, ax=a, shrink=0.8)
    fig.tight_layout()
    fig.savefig(OUT / "robust_envelope.png", dpi=110)
    plt.close(fig)
    log("envelope done")


# ------------------------------------------------------------------- main
def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--quick", action="store_true")
    ap.add_argument("--processes", type=int, default=max(1, (os.cpu_count() or 2) - 2))
    ap.add_argument("--only", default="", help="comma list: model,yaw,loaded,modal,faults,envelope,mc")
    ap.add_argument("--mc-configs", default="",
                    help="with --only mc: run only these MC configurations and merge them into the raw file")
    ap.add_argument("--resummarize", action="store_true",
                    help="recompute the Monte Carlo summary / sensitivity from results/robustness_mc_raw.json")
    a = ap.parse_args()
    path = OUT / "robustness_summary.json"
    if a.resummarize:
        S = json.loads(path.read_text())
        raw = json.loads((OUT / "robustness_mc_raw.json").read_text())
        summarize_mc(S, raw["mc"], raw["oat"])
        path.write_text(json.dumps(rnd(S), indent=1))
        log("resummarized")
        return
    S = json.loads(path.read_text()) if (a.only and path.exists()) else {}
    if S.get("model_version") not in (None, "v0.2"):
        S = {}
    S.update({"generated": time.strftime("%Y-%m-%d %H:%M"), "quick": a.quick, "model_version": "v0.2"})
    only = set(x for x in a.only.split(",") if x)
    steps = [("model", lambda: study_model_change(S, a.quick)),
             ("yaw", lambda: study_yaw(S, a.quick, a.processes)),
             ("loaded", lambda: study_loaded_workspace(S, a.quick)),
             ("modal", lambda: study_modal(S, a.quick)),
             ("faults", lambda: study_faults(S, a.quick)),
             ("envelope", lambda: study_envelope(S, a.quick, a.processes)),
             ("mc", lambda: study_monte_carlo(S, a.quick, a.processes,
                                              [x for x in a.mc_configs.split(",") if x] or None))]
    for key, fn in steps:
        if only and key not in only:
            continue
        t0 = time.time()
        fn()
        S.setdefault("timing_s", {})[key] = round(time.time() - t0, 1)
        path.write_text(json.dumps(rnd(S), indent=1))
    log(f"wrote {path}")


if __name__ == "__main__":
    main()
