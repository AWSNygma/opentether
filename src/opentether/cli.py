"""`opentether` command line interface.

    opentether export     --machine pro -o pro.machine.json [--yaw-map]
    opentether workspace  --machine pro -o results/workspace_pro.png [--step 40]
    opentether tape       --bl-br .. --br-tr .. --tr-tl .. --tl-bl .. --bl-tr .. [--br-tl ..]
    opentether solve-cal  DATA.json --machine M.machine.json -o OUT.machine.json
    opentether calibrate-sim --machine pro --trials 10
    opentether post       IN.nc -o OUT.gcode --machine M --origin X Y [--no-ff]
    opentether check      IN.nc --machine M --origin X Y
    opentether simulate   IN.nc --machine M --origin X Y [--post] [--plot out.png]

Exit codes: 0 ok; 1 invalid input / job not OK (check: out of bounds at
rest or under the expected load, or the pod loses support); 2 usage error
(argparse); 3 calibration did not converge; 4 calibration quality poor
(output not written unless --force).

solve-cal runs on the Klipper host (BTT CB1: Python 3.9, numpy only): this
module imports nothing beyond numpy at module level, the yaw map rebuild is
skipped (old map kept, warning) when scipy is missing.
"""
from __future__ import annotations

import argparse
import json
import math
import sys
import time
from pathlib import Path

import numpy as np

from ._compat import ensure_tomllib, have_scipy

ensure_tomllib()

EXIT_OK, EXIT_BAD, EXIT_USAGE, EXIT_NOCONV, EXIT_POOR = 0, 1, 2, 3, 4
CORNER_PAIRS = [("bl", "br"), ("br", "tr"), ("tr", "tl"), ("tl", "bl"), ("bl", "tr"), ("br", "tl")]


def _p(*a, **k):
    print(*a, **k, flush=True)


def _err(msg):
    print(f"opentether: error: {msg}", file=sys.stderr, flush=True)


# ------------------------------------------------------------------ helpers
def _bundle(spec):
    from .post import resolve_machine

    return resolve_machine(spec)


def _origin(args, bundle):
    if args.origin is None:
        o = bundle.machine.sheet_origin
        _p(f"note: --origin not given, using the sheet origin ({o[0]:g}, {o[1]:g}) in the anchor frame")
        return np.array(o, float)
    return np.array(args.origin, float)


def _add_machine(p, required=True, default=None):
    p.add_argument("--machine", "-m", required=required and default is None, default=default,
                   help="pro | lite | path to a machine TOML or machine JSON")


def _add_origin(p):
    p.add_argument("--origin", nargs=2, type=float, metavar=("X", "Y"),
                   help="anchor-frame position of the work origin (G-code X0 Y0); default: sheet origin")
    p.add_argument("--rotation", type=float, default=0.0, help="work frame rotation in the anchor frame (deg)")


def _add_post_options(p):
    g = p.add_argument_group("post-processor / feed-forward")
    g.add_argument("--no-ff", action="store_true", help="disable the load feed-forward")
    g.add_argument("--mu", type=float, help="foot friction coefficient (default: machine; skid 0.18, ball 0.03)")
    g.add_argument("--cut-force", type=float, default=8.0, help="cutting force while below the surface (N)")
    g.add_argument("--cut-angle", type=float, default=None,
                   help="cutting force rotation from -feed (deg, CCW +); default from --spindle-rotation")
    g.add_argument("--spindle-rotation", choices=["cw", "ccw"], default="cw",
                   help="spindle rotation seen from above (Makita RT0701C: cw -> force 45 deg left of the "
                        "feed); verify on the machine")
    g.add_argument("--torque", type=float, default=60.0, help="router reaction torque while cutting (N*mm)")
    g.add_argument("--surface-z", type=float, default=0.0, help="work z of the stock top (cutting below)")
    g.add_argument("--window", type=float, default=1.5, help="direction blend half-width (mm)")
    g.add_argument("--v0", type=float, default=3.0, help="speed ramp tanh(v/v0) (mm/s)")
    g.add_argument("--resample", type=float, default=1.0, help="max segment length while shifting (mm, <= 2)")
    g.add_argument("--max-dev", type=float, default=2.0, help="cap of the feed-forward shift (mm)")
    g.add_argument("--accel", type=float, default=100.0, help="planner acceleration = Klipper max_accel (mm/s^2)")
    g.add_argument("--corner-model", choices=["plan", "klipper"], default="klipper",
                   help="junction speed model: klipper (junction deviation, default) or plan (stop at > 8 deg)")
    g.add_argument("--scv", type=float, default=0.5, help="Klipper square_corner_velocity (mm/s)")
    g.add_argument("--rapid-feed", type=float, default=3000.0, help="G0 feed (mm/min)")
    g.add_argument("--spinup", type=float, default=2.0, help="dwell after spindle start (s, 0 = none)")
    g.add_argument("--frame", choices=["work", "anchor"], default="work", help="output coordinates")
    g.add_argument("--grid-step", type=float, default=100.0, help="compliance grid step (mm)")
    g.add_argument("--chord-tol", type=float, default=0.01, help="arc chord tolerance (mm)")
    g.add_argument("--yaw-model", choices=["lag", "free", "held"], default="free",
                   help="pod yaw response used for the shift: free (settled, default), lag, held")
    g.add_argument("--yaw-tau", type=float, default=1.5, help="yaw settling time constant for --yaw-model lag (s)")
    g.add_argument("--dwell-ms", action="store_true", help="input G4 P is milliseconds (Marlin style)")


def _post_options(args):
    from .post import PostOptions

    return PostOptions(
        feedforward=not args.no_ff, mu=args.mu, cut_force=args.cut_force, cut_angle_deg=args.cut_angle,
        spindle_rotation=args.spindle_rotation,
        router_torque=args.torque, surface_z=args.surface_z, window=args.window, v0=args.v0,
        resample=args.resample, max_deviation=args.max_dev, accel=args.accel,
        corner_model=args.corner_model, square_corner_velocity=args.scv,
        rapid_feed=args.rapid_feed / 60.0, rotation_deg=args.rotation, output_frame=args.frame,
        grid_step=args.grid_step, chord_tol=args.chord_tol, spinup_dwell=args.spinup,
        yaw_model=args.yaw_model, yaw_tau=args.yaw_tau, dwell_units="ms" if args.dwell_ms else "s")


def _read_text(path):
    with open(path, encoding="utf-8", errors="replace") as fh:
        return fh.read()


# ----------------------------------------------------------------- commands
def cmd_export(args):
    from .config import load_machine
    from .export import write_machine_json
    from .yawmap import build_yaw_map

    m = load_machine(args.machine)
    ym = None
    if args.yaw_map:
        t = time.perf_counter()
        ym = build_yaw_map(m, step=args.yaw_step)
        _p(f"yaw map: {ym.psi.shape[1]} x {ym.psi.shape[0]} nodes, step {args.yaw_step:g} mm, "
           f"|psi| max {math.degrees(np.abs(ym.psi).max()):.2f} deg ({time.perf_counter() - t:.1f} s)")
    out = Path(args.output)
    out.parent.mkdir(parents=True, exist_ok=True)
    write_machine_json(out, m, yaw_map=ym)
    _p(f"wrote {out} ({m.name}, {m.n} lines)")
    return EXIT_OK


def cmd_workspace(args):
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    from .workspace import coverage, evaluate_grid, sheet_grid

    b = _bundle(args.machine)
    m = b.machine
    xs, ys = sheet_grid(m, args.step)
    t = time.perf_counter()
    gr = evaluate_grid(m, xs, ys, optimize_yaw=args.optimize_yaw, friction=args.mu)
    dt = time.perf_counter() - t
    f = gr.feasible
    cov = coverage(gr)

    def stat(a):
        v = a[f & np.isfinite(a)]
        if not len(v):
            return None
        return {"min": float(v.min()), "median": float(np.median(v)), "max": float(v.max())}

    summary = {"machine": m.name, "source": b.source, "step_mm": args.step, "mu": gr.meta["mu"],
               "optimize_yaw": args.optimize_yaw, "nodes": int(f.size), "coverage": cov,
               "tension_margin_N": stat(gr.margin), "k_min_N_per_mm": stat(gr.k_min),
               "friction_deflection_mm": stat(gr.defl_friction), "support_margin_mm": stat(gr.cop_margin),
               "max_tension_N": stat(gr.t_max_used), "seconds": dt}
    out = Path(args.output)
    out.parent.mkdir(parents=True, exist_ok=True)
    fig, axs = plt.subplots(2, 2, figsize=(13, 7.5))
    ext = [xs[0] - args.step / 2, xs[-1] + args.step / 2, ys[0] - args.step / 2, ys[-1] + args.step / 2]
    maps = [("tension margin (N), feasible >= 0", np.where(np.isfinite(gr.margin), gr.margin, np.nan), "RdYlGn"),
            ("min translational stiffness (N/mm)", gr.k_min, "viridis"),
            (f"friction deflection, mu={gr.meta['mu']:g} (mm)", gr.defl_friction, "magma_r"),
            ("support (CoP) margin (mm)", gr.cop_margin, "viridis")]
    so, ss = m.sheet_origin, m.sheet_size
    for ax, (title, data, cmap) in zip(axs.ravel(), maps):
        im = ax.imshow(data, origin="lower", extent=ext, cmap=cmap, aspect="equal")
        ax.contour(xs, ys, f.astype(float), levels=[0.5], colors="k", linewidths=0.8)
        ax.add_patch(plt.Rectangle(so, ss[0], ss[1], fill=False, ec="0.3", ls="--", lw=0.8))
        ax.set_title(title, fontsize=10)
        fig.colorbar(im, ax=ax, shrink=0.8)
    fig.suptitle(f"{m.name}: workspace over the sheet (step {args.step:g} mm), coverage {100 * cov:.1f} %")
    fig.tight_layout()
    fig.savefig(out, dpi=120)
    plt.close(fig)
    js = Path(args.json) if args.json else out.with_suffix(".json")
    js.write_text(json.dumps(summary, indent=1))
    _p(f"coverage {100 * cov:.1f} % of {f.size} nodes; k_min median "
       f"{summary['k_min_N_per_mm']['median']:.1f} N/mm; friction deflection max "
       f"{summary['friction_deflection_mm']['max']:.2f} mm ({dt:.1f} s)")
    _p(f"wrote {out} and {js}")
    return EXIT_OK


def _tape_from_args(args):
    tape = {}
    for a, b in CORNER_PAIRS:
        v = getattr(args, f"{a}_{b}")
        if v is not None:
            if not v > 0:
                raise ValueError(f"--{a}-{b} must be positive")
            tape[(a, b)] = float(v)
    return tape


def cmd_tape(args):
    from .calibration import anchors_from_tape

    tape = _tape_from_args(args)
    a = anchors_from_tape(tape)
    _p("anchors (gauge: BL = (0, 0), BR on +x), mm:")
    for c in ["bl", "br", "tr", "tl"]:
        _p(f"  {c}: {a[c][0]:9.1f} {a[c][1]:9.1f}")
    result = {"anchors_xy": {k: [float(v[0]), float(v[1])] for k, v in a.items()}}
    if ("br", "tl") in tape:
        pred = float(np.linalg.norm(a["tl"] - a["br"]))
        diff = tape[("br", "tl")] - pred
        result["br_tl_check_mm"] = diff
        verdict = "ok" if abs(diff) < 3 else "CHECK THE TAPE (posts not where the other distances put them)"
        _p(f"second diagonal br-tl: measured {tape[('br', 'tl')]:.1f}, predicted {pred:.1f} "
           f"(diff {diff:+.1f} mm) -> {verdict}")
    if args.update:
        from .export import load_machine_json, machine_json
        from .yawmap import build_yaw_map

        m, off, sc, ym = load_machine_json(args.update)
        m2 = m.with_anchors(a)
        if args.yaw_map:
            ym = build_yaw_map(m2, step=args.yaw_step)
        elif ym is not None:
            _p("note: existing yaw map kept (built for the old anchors); use --yaw-map to rebuild")
        rec = {"method": "tape", "timestamp": time.strftime("%Y-%m-%dT%H:%M:%S"),
               "tape_mm": {f"{k[0]}-{k[1]}": v for k, v in tape.items()}, "rms_mm": None}
        d = machine_json(m2, offsets=off, scales=sc, yaw_map=ym, calibration=rec)
        out = Path(args.output or args.update)
        out.write_text(json.dumps(d, indent=1))
        _p(f"wrote {out}")
    if args.json:
        _p(json.dumps(result))
    return EXIT_OK


def _parse_tape_json(t):
    out = {}
    for k, v in (t or {}).items():
        parts = k.lower().replace("_", "-").split("-")
        if len(parts) != 2 or any(p not in ("bl", "br", "tr", "tl") for p in parts) or parts[0] == parts[1]:
            raise ValueError(f"bad tape key {k!r} (use corner pairs like 'bl-br')")
        out[(parts[0], parts[1])] = float(v)
    return out


def load_cal_data(path):
    """Read a solve-cal data file -> (CalData, dict)."""
    from .calibration import CalData

    d = json.loads(Path(path).read_text())
    if d.get("schema", 1) != 1:
        raise ValueError(f"unsupported schema {d.get('schema')}")
    pg = np.asarray(d["poses_guess"], float)
    q = np.asarray(d["q"], float)
    T = np.asarray(d["T"], float)
    if pg.ndim != 2 or pg.shape[1] != 3:
        raise ValueError("poses_guess must be a list of [x, y, psi]")
    if q.shape != T.shape or q.shape[0] != pg.shape[0]:
        raise ValueError(f"shape mismatch: poses {pg.shape}, q {q.shape}, T {T.shape}")
    if not (np.all(np.isfinite(pg)) and np.all(np.isfinite(q)) and np.all(np.isfinite(T))):
        raise ValueError("data contains NaN/inf")
    return CalData(pg, q, T, _parse_tape_json(d.get("tape"))), d


def quality_verdict(res, tape_resid_max=None):
    sig = max(float(np.max(v)) for v in res.anchor_sigma.values())
    if not res.converged:
        return "not converged"
    if res.rms_mm <= 0.1 and sig <= 1.0:
        v = "good"
    elif res.rms_mm <= 0.3 and sig <= 3.0:
        v = "fair"
    else:
        v = "poor"
    if tape_resid_max is not None and tape_resid_max > 5.0 and v != "poor":
        v = "fair"
    return v


def tension_levels(data, raw=None, tol_mm=0.5, tol_N=3.0):
    """Distinct pretension levels recorded at each calibration pose.
    Records are grouped by poses_guess (within tol_mm). Inside a group two
    records are the same level when their tension vectors agree within
    tol_N on every line (the optional per-record "t_ref" list of the data
    file is used instead when present). Returns (levels per pose group,
    description of the levels for the report)."""
    pg = np.asarray(data.poses_guess, float)
    T = np.asarray(data.T, float)
    tref = None if raw is None else raw.get("t_ref")
    if tref is not None and len(tref) != len(pg):
        tref = None
    groups = []
    for k in range(len(pg)):
        for g in groups:
            if np.max(np.abs(pg[g[0], :2] - pg[k, :2])) <= tol_mm:
                g.append(k)
                break
        else:
            groups.append([k])
    per = []
    for g in groups:
        reps = []
        for k in g:
            same = [r for r in reps if (abs(float(tref[r]) - float(tref[k])) <= tol_N if tref is not None
                                        else np.max(np.abs(T[r] - T[k])) <= tol_N)]
            if not same:
                reps.append(k)
        per.append(len(reps))
    if tref is not None:
        desc = "t_ref " + ", ".join(f"{v:g}" for v in sorted(set(float(x) for x in tref))) + " N"
    else:
        mt = T.mean(axis=1)
        desc = f"record mean tension {mt.min():.0f}-{mt.max():.0f} N"
    return per, desc


def _auto_fit(flag, per_pose, auto=True):
    """--fit-ea / --fit-post: explicit choice, else (if `auto`) on when at
    least half of the poses (and >= 3) were recorded at two or more tension
    levels."""
    if flag is not None:
        return bool(flag)
    multi = sum(1 for n in per_pose if n >= 2)
    return auto and multi >= 3 and multi >= 0.5 * len(per_pose)


POST_STIFFNESS_MAX = 5000.0      # N/mm; stiffer than this is reported as rigid (null)
# Post compliance is fitted only on request. Monte Carlo (docs/simulation.md,
# v0.2 section 4): with load-cell noise of 0.5-1 N per record the joint EA +
# post fit splits the series compliance wrongly (Pro: EA error 23 % median,
# 60 % p95, 4 of 64 machines get a model the post-processor rejects), while
# the EA-only fit (EA then also carries the post and stepper compliance) stays
# within 10 % / 17 % and halves the Pro's p95 part-size error. Set True to
# auto-enable --fit-post with two-level data.
FIT_POST_AUTO = False


def cmd_solve_cal(args):
    from .calibration import CalOptions, calibrate
    from .export import calibration_record, load_machine_json, machine_json

    try:
        data, raw = load_cal_data(args.data)
    except (OSError, ValueError, KeyError, json.JSONDecodeError) as e:
        _err(f"cannot read calibration data {args.data}: {e}")
        return EXIT_BAD
    mpath = args.machine or raw.get("machine_file")
    if not mpath:
        _err("no machine file (--machine or 'machine_file' in the data)")
        return EXIT_BAD
    if not Path(mpath).exists() and not args.machine:
        mpath = str(Path(args.data).parent / mpath)
    try:
        m, off0, sc0, ym0 = load_machine_json(mpath)
    except (OSError, KeyError, ValueError, json.JSONDecodeError) as e:
        _err(f"cannot read machine JSON {mpath}: {e}")
        return EXIT_BAD
    if data.q.shape[1] != m.n:
        _err(f"data has {data.q.shape[1]} lines per pose, machine has {m.n}")
        return EXIT_BAD
    warn = []
    if not data.tape:
        warn.append("no tape distances: the overall scale is weakly observable")
    per_pose, levels = tension_levels(data, raw)
    fit_ea = _auto_fit(args.fit_ea, per_pose)
    fit_post = _auto_fit(args.fit_post, per_pose, auto=FIT_POST_AUTO)
    if (fit_ea or fit_post) and sum(1 for n in per_pose if n >= 2) < 3:
        warn.append("EA / post compliance requested but fewer than 3 poses have two tension levels: "
                    "they are only weakly observable")
    opt = CalOptions(fit_scales=not args.no_scales, sigma_q=args.sigma_q, sigma_tape=args.sigma_tape,
                     max_iter=args.max_iter, fit_EA=fit_ea, fit_post=fit_post)
    t = time.perf_counter()
    res = calibrate(m, data, opt)
    dt = time.perf_counter() - t
    tape_res = {f"{a}-{b}": float(np.linalg.norm(res.anchors[b] - res.anchors[a]) - v)
                for (a, b), v in data.tape.items()}
    tmax = max((abs(v) for v in tape_res.values()), default=None)
    verdict = quality_verdict(res, tmax)
    EA_new = float(m.EA * res.EA_factor)
    cp = float(res.post_compliance)
    k_post = None
    if fit_post:
        if cp > 1.0 / POST_STIFFNESS_MAX:
            k_post = 1.0 / cp
        elif cp < 0:
            warn.append(f"fitted post compliance is negative ({cp * 1e3:.2f} um/N): posts treated as rigid")
    if (fit_ea and not 0.6 <= res.EA_factor <= 1.6) or (k_post is not None and k_post < 150.0):
        warn.append(f"implausible EA / post split (EA factor {res.EA_factor:.2f}, post "
                    f"{'rigid' if k_post is None else f'{k_post:.0f} N/mm'}): load-cell noise biases it "
                    "(sim: 0.4 N per record -> EA +12 %, 1 N -> EA x1.6-1.9). Average the tensions longer "
                    "per record and check the load-cell calibration before using this result")
    summary = {"converged": res.converged, "iterations": res.iterations, "rms_mm": res.rms_mm,
               "verdict": verdict, "poses": int(data.q.shape[0]), "lines": m.n,
               "anchors_xy": {k: [float(v[0]), float(v[1])] for k, v in res.anchors.items()},
               "anchor_sigma_mm": {k: [float(x) for x in v] for k, v in res.anchor_sigma.items()},
               "scales": [float(x) for x in res.scales], "offsets": [float(x) for x in res.offsets],
               "tape_residual_mm": tape_res, "seconds": dt, "output": None,
               "tension_levels": levels, "poses_with_two_levels": int(sum(1 for n in per_pose if n >= 2)),
               "pose_groups": len(per_pose), "fit_ea": fit_ea, "fit_post": fit_post,
               "EA_factor": float(res.EA_factor), "EA_N": EA_new,
               "post_compliance_mm_per_N": cp if fit_post else None,
               "anchor_stiffness_N_per_mm": k_post, "warnings": warn}
    if not args.json:
        for w in warn:
            _p("warning: " + w)
        _p(f"calibration: {data.q.shape[0]} records ({len(per_pose)} poses, "
           f"{summary['poses_with_two_levels']} with two or more tension levels; {levels}) x {m.n} lines, "
           f"{res.iterations} iterations, "
           f"{'converged' if res.converged else 'NOT CONVERGED'} ({dt:.2f} s)")
        _p(f"rms payout residual {res.rms_mm:.4f} mm")
        _p("anchors (mm)                 sigma (mm)")
        for c in ["bl", "br", "tr", "tl"]:
            a, s = res.anchors[c], res.anchor_sigma[c]
            _p(f"  {c}: {a[0]:9.2f} {a[1]:9.2f}     {s[0]:6.3f} {s[1]:6.3f}")
        _p("drum scales: " + " ".join(f"{x:.5f}" for x in res.scales))
        if fit_ea:
            _p(f"line EA: factor {res.EA_factor:.3f} -> {EA_new:.0f} N (config {m.EA:.0f} N)")
        else:
            _p(f"line EA: not fitted ({'single tension level' if summary['poses_with_two_levels'] < 3 else 'off'}),"
               f" {m.EA:.0f} N kept")
        if fit_post:
            _p(f"post compliance: {cp * 1e3:.3f} um/N -> anchor_stiffness "
               + (f"{k_post:.0f} N/mm" if k_post is not None else
                  f"null (rigid or not identifiable, > {POST_STIFFNESS_MAX:.0f} N/mm)"))
        else:
            _p("post compliance: not fitted, anchor_stiffness null (rigid, as fitted; with --fit-ea the EA "
               "factor carries the post and stepper compliance)")
        if tape_res:
            _p("tape residuals (mm): " + ", ".join(f"{k} {v:+.2f}" for k, v in tape_res.items()))
        _p(f"quality: {verdict}")
    code = EXIT_OK
    if not res.converged:
        code = EXIT_NOCONV
    elif verdict == "poor" and not args.force:
        code = EXIT_POOR
    if code == EXIT_OK or (args.force and res.converged):
        m2 = m.with_anchors(res.anchors)
        m2.EA = EA_new
        # the fit assumed rigid posts unless fit_post: write what the anchors were fitted with
        m2.anchor_stiffness = math.inf if k_post is None else float(k_post)
        ym, ym_note = ym0, "old yaw map kept"
        if args.no_yaw_map:
            ym, ym_note = None, "no yaw map"
        elif have_scipy():
            from .yawmap import build_yaw_map

            ym, ym_note = build_yaw_map(m2, step=args.yaw_step), "yaw map rebuilt"
        else:
            msg = ("scipy not available: yaw map not rebuilt, "
                   + ("the previous map (built for the old anchors) is kept" if ym0 is not None else
                      "the machine has no yaw map (yaw 0)")
                   + "; rebuild with `opentether export --yaw-map` on a PC if needed")
            warn.append(msg)
            if not args.json:
                _p("warning: " + msg)
        rec = calibration_record(res, method="solve-cal")
        rec.update({"verdict": verdict, "poses": int(data.q.shape[0]), "tape_residual_mm": tape_res,
                    "data_file": str(args.data), "fit_ea": fit_ea, "fit_post": fit_post,
                    "EA_factor": float(res.EA_factor), "EA_config_N": float(m.EA),
                    "post_compliance_mm_per_N": cp if fit_post else None,
                    "tension_levels": levels, "yaw_map": ym_note})
        d = machine_json(m2, offsets=res.offsets, scales=res.scales, yaw_map=ym, calibration=rec)
        out = Path(args.output)
        out.parent.mkdir(parents=True, exist_ok=True)
        out.write_text(json.dumps(d, indent=1))
        summary["output"] = str(out)
        summary["yaw_map"] = ym_note
        if not args.json:
            _p(f"wrote {out} ({ym_note})")
    elif not args.json:
        _p("output NOT written" + (" (use --force to write a poor calibration)" if code == EXIT_POOR else ""))
    if args.json:
        _p(json.dumps(summary))
    return code


def cmd_calibrate_sim(args):
    from .config import load_machine
    from .simcal import run_experiment

    m = load_machine(args.machine)
    rows = []
    _p(f"{'trial':>5s} {'conv':>5s} {'rms':>7s} {'anchor err max':>15s} {'shape p95':>10s} {'shape max':>10s} {'scale ppm':>10s}")
    for k in range(args.trials):
        seed = args.seed + k
        r = run_experiment(m, seed=seed, nx=args.nx, ny=args.ny, use_tape=not args.no_tape,
                           tape_sigma=args.tape_sigma, fit_scales=not args.no_scales)
        sh = r["shape_err"][np.isfinite(r["shape_err"])]
        row = {"seed": seed, "converged": bool(r["result"].converged), "rms": r["result"].rms_mm,
               "anchor_err_max": max(r["anchor_err"].values()), "shape_p95": float(np.percentile(sh, 95)),
               "shape_max": float(sh.max()), "ppm": float(r["scale_ppm"])}
        rows.append(row)
        _p(f"{seed:5d} {str(row['converged']):>5s} {row['rms']:7.4f} {row['anchor_err_max']:15.2f} "
           f"{row['shape_p95']:10.3f} {row['shape_max']:10.3f} {row['ppm']:10.0f}")
    p95 = np.array([r["shape_p95"] for r in rows])
    ppm = np.array([r["ppm"] for r in rows])
    summary = {"trials": len(rows), "shape_p95_mm": {"median": float(np.median(p95)), "max": float(p95.max())},
               "scale_ppm": {"mean": float(ppm.mean()), "std": float(ppm.std()), "max_abs": float(np.abs(ppm).max())},
               "anchor_err_max_mm": float(max(r["anchor_err_max"] for r in rows)),
               "converged": int(sum(r["converged"] for r in rows))}
    _p(f"shape error p95: median {summary['shape_p95_mm']['median']:.3f} mm, worst {summary['shape_p95_mm']['max']:.3f} mm")
    _p(f"scale: mean {summary['scale_ppm']['mean']:.0f} ppm, std {summary['scale_ppm']['std']:.0f} ppm, "
       f"max |.| {summary['scale_ppm']['max_abs']:.0f} ppm; converged {summary['converged']}/{len(rows)}")
    if args.json:
        Path(args.json).write_text(json.dumps({"summary": summary, "trials": rows}, indent=1))
    return EXIT_OK


def cmd_post(args):
    from .gcode import GCodeError
    from .post import post_process_ex

    b = _bundle(args.machine)
    origin = _origin(args, b)
    try:
        text = _read_text(args.input)
        res = post_process_ex(text, b, origin, _post_options(args), source_name=Path(args.input).name)
    except GCodeError as e:
        _err(f"{args.input}: {e}")
        return EXIT_BAD
    out = Path(args.output)
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(res.text)
    s = res.stats
    _p(f"{args.input}: {s['input_lines']} lines -> {out}: {s['output_lines']} lines "
       f"({s['seconds']:.2f} s, {s['lines_per_s']:.0f} lines/s)")
    if not args.no_ff:
        _p(f"feed-forward shift: max {s['shift_max_mm']:.3f} mm, mean {s['shift_mean_mm']:.3f} mm, "
           f"capped {s['shift_capped']}")
    for w in res.warnings:
        _p("warning: " + w)
    return EXIT_OK


def cmd_check(args):
    from .gcode import GCodeError
    from .jobs import JobOptions, check_job

    b = _bundle(args.machine)
    origin = _origin(args, b)
    opt = JobOptions(surface_z=args.surface_z, rotation_deg=args.rotation, overhang_allow=args.overhang_allow,
                     accel=args.accel, rapid_feed=args.rapid_feed / 60.0, feas_step=args.feas_step,
                     corner_model=args.corner_model, square_corner_velocity=args.scv,
                     loaded=not args.no_load, mu=args.mu, cut_force=args.cut_force,
                     cut_angle_deg=args.cut_angle, spindle_rotation=args.spindle_rotation,
                     router_torque=args.torque, support_margin=args.support_margin,
                     support_extend=args.support_extend)
    try:
        rep = check_job(_read_text(args.input), b, origin, opt)
    except GCodeError as e:
        _err(f"{args.input}: {e}")
        return EXIT_BAD
    _p(f"job            {args.input}")
    _p(rep.to_text())
    if args.json:
        Path(args.json).write_text(json.dumps(rep.to_dict(), indent=1))
    return EXIT_OK if rep.ok else EXIT_BAD


def cmd_simulate(args):
    from .gcode import GCodeError
    from .jobs import plot_simulation, simulate_job

    b = _bundle(args.machine)
    origin = _origin(args, b)
    cases = ["raw"] + (["post"] if args.post else []) + (["ideal"] if args.ideal else [])
    popt = _post_options(args)
    t = time.perf_counter()
    try:
        rep = simulate_job(_read_text(args.input), b, origin, popt, cases=tuple(cases),
                           max_seconds=args.max_seconds, line_range=args.lines,
                           plant_mu=args.plant_mu, plant_cut_force=args.plant_cut_force)
    except (GCodeError, ValueError) as e:
        _err(f"{args.input}: {e}")
        return EXIT_BAD
    dt = time.perf_counter() - t
    _p(f"simulated {rep.seconds_simulated:.1f} s of motion ({rep.items_used} program items) in {dt:.1f} s")
    _p(rep.table())
    if args.plot:
        Path(args.plot).parent.mkdir(parents=True, exist_ok=True)
        plot_simulation(rep, args.plot, magnify=args.magnify, title=f"{Path(args.input).name}: {b.machine.name}")
        _p(f"wrote {args.plot}")
    if args.json:
        Path(args.json).write_text(json.dumps({k: c.stats for k, c in rep.cases.items()}
                                              | {"seconds_simulated": rep.seconds_simulated}, indent=1))
    return EXIT_OK


# --------------------------------------------------------------------- main
def build_parser():
    ap = argparse.ArgumentParser(prog="opentether", description="OpenTether host toolchain")
    sub = ap.add_subparsers(dest="cmd", required=True)

    p = sub.add_parser("export", help="machine TOML -> machine JSON for the firmware")
    _add_machine(p)
    p.add_argument("-o", "--output", required=True)
    p.add_argument("--yaw-map", action="store_true", help="build and include the yaw map")
    p.add_argument("--yaw-step", type=float, default=100.0)
    p.set_defaults(func=cmd_export)

    p = sub.add_parser("workspace", help="workspace maps over the sheet + JSON summary")
    _add_machine(p)
    p.add_argument("-o", "--output", required=True, help="PNG path")
    p.add_argument("--step", type=float, default=40.0)
    p.add_argument("--mu", type=float)
    p.add_argument("--optimize-yaw", action="store_true", help="best yaw per node (slower)")
    p.add_argument("--json", help="summary path (default: PNG path with .json)")
    p.set_defaults(func=cmd_workspace)

    p = sub.add_parser("tape", help="post positions from tape measurements")
    for a, b in CORNER_PAIRS:
        p.add_argument(f"--{a}-{b}", type=float, required=(a, b) != ("br", "tl"), metavar="MM")
    p.add_argument("--update", metavar="MACHINE_JSON", help="write the anchors into this machine JSON")
    p.add_argument("-o", "--output", help="output path for --update (default: overwrite)")
    p.add_argument("--yaw-map", action="store_true", help="rebuild the yaw map with --update")
    p.add_argument("--yaw-step", type=float, default=100.0)
    p.add_argument("--json", action="store_true", help="also print a JSON result line")
    p.set_defaults(func=cmd_tape)

    p = sub.add_parser("solve-cal", help="solve a recorded self-calibration (called by the firmware)")
    p.add_argument("data", help="calibration data JSON (schema 1)")
    p.add_argument("--machine", "-m", help="machine JSON used while recording (default: data['machine_file'])")
    p.add_argument("-o", "--output", required=True, help="output machine JSON")
    p.add_argument("--no-scales", action="store_true", help="do not fit drum scales")
    p.add_argument("--sigma-q", type=float, default=0.05, help="payout noise (mm)")
    p.add_argument("--sigma-tape", type=float, default=1.0, help="tape noise (mm)")
    p.add_argument("--max-iter", type=int, default=200)
    p.add_argument("--fit-ea", action=argparse.BooleanOptionalAction, default=None,
                   help="fit a global line EA factor (default: on when the poses were recorded at two or "
                        "more tension levels)")
    p.add_argument("--fit-post", action=argparse.BooleanOptionalAction, default=None,
                   help="also fit a global post compliance (needs two tension levels; default off: "
                        "load-cell noise biases the EA / post split, see docs/toolchain.md)")
    p.add_argument("--yaw-step", type=float, default=100.0)
    p.add_argument("--no-yaw-map", action="store_true",
                   help="write no yaw map (default: rebuild it; needs scipy, else the old map is kept)")
    p.add_argument("--force", action="store_true", help="write the result even if the quality is poor")
    p.add_argument("--json", action="store_true", help="print only a JSON summary")
    p.set_defaults(func=cmd_solve_cal)

    p = sub.add_parser("calibrate-sim", help="Monte Carlo of the self-calibration")
    _add_machine(p, default="pro")
    p.add_argument("--trials", type=int, default=10)
    p.add_argument("--seed", type=int, default=0)
    p.add_argument("--nx", type=int, default=5)
    p.add_argument("--ny", type=int, default=3)
    p.add_argument("--no-tape", action="store_true")
    p.add_argument("--tape-sigma", type=float, default=1.0)
    p.add_argument("--no-scales", action="store_true")
    p.add_argument("--json")
    p.set_defaults(func=cmd_calibrate_sim)

    p = sub.add_parser("post", help="CAM G-code -> Klipper G-code with load feed-forward")
    p.add_argument("input")
    p.add_argument("-o", "--output", required=True)
    _add_machine(p)
    _add_origin(p)
    _add_post_options(p)
    p.set_defaults(func=cmd_post)

    p = sub.add_parser("check", help="job report; exit 1 if out of bounds (at rest or loaded) or support is lost")
    p.add_argument("input")
    _add_machine(p)
    _add_origin(p)
    p.add_argument("--surface-z", type=float, default=0.0)
    p.add_argument("--overhang-allow", type=float, default=20.0, help="pod overhang beyond the sheet before a warning (mm)")
    p.add_argument("--support-margin", type=float, default=20.0,
                   help="required distance of the centre of gravity inside the feet still on the sheet (mm)")
    p.add_argument("--support-extend", type=float, default=0.0,
                   help="supporting surface extends this far past the sheet (boards of the same thickness, mm)")
    p.add_argument("--no-load", action="store_true", help="feasibility at zero load only (v0.1 behaviour)")
    p.add_argument("--mu", type=float, help="foot friction for the loaded check (default: machine; ball 0.03, skid 0.18)")
    p.add_argument("--cut-force", type=float, default=8.0, help="cutting force for the loaded check (N)")
    p.add_argument("--cut-angle", type=float, default=None, help="cutting force rotation from -feed (deg)")
    p.add_argument("--spindle-rotation", choices=["cw", "ccw"], default="cw")
    p.add_argument("--torque", type=float, default=60.0, help="router reaction torque while cutting (N*mm)")
    p.add_argument("--accel", type=float, default=100.0, help="planner acceleration for the time estimate")
    p.add_argument("--corner-model", choices=["plan", "klipper"], default="klipper")
    p.add_argument("--scv", type=float, default=0.5, help="Klipper square_corner_velocity (mm/s)")
    p.add_argument("--rapid-feed", type=float, default=3000.0, help="G0 feed (mm/min)")
    p.add_argument("--feas-step", type=float, default=50.0, help="feasibility grid step (mm)")
    p.add_argument("--json", help="write the report as JSON")
    p.set_defaults(func=cmd_check)

    p = sub.add_parser("simulate", help="dynamics simulation of a job, raw vs post-processed")
    p.add_argument("input")
    _add_machine(p)
    _add_origin(p)
    p.add_argument("--post", action="store_true", help="also simulate the post-processed G-code")
    p.add_argument("--ideal", action="store_true", help="also simulate the ideal wrench feed-forward")
    p.add_argument("--plot", help="PNG: actual vs target and contour error")
    p.add_argument("--magnify", type=float, default=100.0, help="error magnification in the plot")
    p.add_argument("--max-seconds", type=float, default=60.0, help="simulate at most this much motion")
    p.add_argument("--lines", nargs=2, type=int, metavar=("FROM", "TO"), help="only these source lines")
    p.add_argument("--plant-mu", type=float, help="plant friction (default: same as --mu/machine)")
    p.add_argument("--plant-cut-force", type=float, help="plant cutting force (default: --cut-force)")
    p.add_argument("--json")
    _add_post_options(p)
    p.set_defaults(func=cmd_simulate)
    return ap


def main(argv=None) -> int:
    ap = build_parser()
    args = ap.parse_args(argv)
    try:
        return int(args.func(args) or 0)
    except FileNotFoundError as e:
        _err(str(e))
        return EXIT_BAD
    except ValueError as e:
        _err(str(e))
        return EXIT_BAD


if __name__ == "__main__":
    sys.exit(main())
