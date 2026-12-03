"""Print the tables of docs/simulation.md (v0.2 section) from
results/robustness_summary.json.

    .venv/bin/python sim/report_robustness.py [--v01 results/v0.1/robustness_summary.json]
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def f(x, d=2):
    return "-" if x is None else f"{x:.{d}f}"


def mc_table(S):
    mc = S["monte_carlo"]
    rows = [("contour p95 (mm)", "contour_p95", ("median", "p95", "abs_max")),
            ("shape p95 (mm)", "shape_p95", ("median", "p95", "abs_max")),
            ("square size error abs (mm)", "square_size_err", ("abs_median", "abs_p95", "abs_max")),
            ("squareness over 200 mm abs (mm)", "squareness_mm", ("abs_median", "abs_p95", "abs_max")),
            ("circle diameter error abs (mm)", "circle_dD", ("abs_median", "abs_p95", "abs_max")),
            ("placement abs (mm)", "placement_abs", ("median", "p95", "abs_max"))]
    counts = [("runs with a line < 1 N during the cut", "slack_runs_T<1N"),
              ("runs with a line < 0.5 t_min (watchdog) during the cut", "runs_T<watchdog(0.5 t_min)"),
              ("runs with a line < t_min during the cut", "runs_T<t_min"),
              ("runs with a line > t_max during the cut", "runs_T>t_max"),
              ("runs with a line < 1 N at rest", "rest_slack_runs_T<1N"),
              ("runs with a line > t_max at rest", "rest_runs_T>t_max"),
              ("runs where a stepper slips", "stepper_slip_runs"),
              ("runs where the path is > 3 mm off (no dimensions)", "lost_runs_no_dimensions")]
    for lab in [k for k in mc if k not in ("configs", "params")]:
        keys = list(mc[lab])
        print(f"\n### {lab}: {mc['configs'][lab]['what']}\n")
        print("| per run (median / p95 / worst) | " + " | ".join(keys) + " |")
        print("|---" * (len(keys) + 1) + "|")
        for title, mname, st in rows:
            cells = []
            for k in keys:
                d = mc[lab][k].get(mname, {})
                cells.append(" / ".join(f(d.get(s)) for s in st) if d else "-")
            print(f"| {title} | " + " | ".join(cells) + " |")
        for title, key in counts:
            print(f"| {title} | " + " | ".join(f"{mc[lab][k].get(key, '-')} / {mc[lab][k]['runs']}" for k in keys) + " |")
        print("| calibration anchor error rms median / p95 (mm) | " + " | ".join(
            f"{f(mc[lab][k]['calibration']['anchor_err_rms_median_mm'])} / "
            f"{f(mc[lab][k]['calibration']['anchor_err_rms_p95_mm'])}" for k in keys) + " |")
        print("| EA error after calibration abs median / p95 | " + " | ".join(
            f"{100 * mc[lab][k]['calibration']['EA_err_rel_abs_median']:.1f} % / "
            f"{100 * mc[lab][k]['calibration']['EA_err_rel_abs_p95']:.1f} %" for k in keys) + " |")
        print("| fitted / true post stiffness, median | " + " | ".join(
            f(mc[lab][k]['calibration'].get('post_k_fit_over_true_median')) for k in keys) + " |")
        print("| zero point error median (mm) | " + " | ".join(
            f(mc[lab][k]['calibration']['zero_point_err_median_mm']) for k in keys) + " |")
        for k in keys:
            d = mc[lab][k]
            c = {m: d.get(m + "_controlled", {}) for m in ("shape_p95", "square_size_err", "circle_dD")}
            print(f"  {k}: controlled runs {d['controlled_runs']}: shape p95 median {f(c['shape_p95'].get('median'))}, "
                  f"size abs p95 {f(c['square_size_err'].get('abs_p95'))}, dD abs p95 {f(c['circle_dD'].get('abs_p95'))}")
            pl = d["per_location"]
            print("     per location contour p95 median: " + ", ".join(
                f"{loc} {f(v['contour_p95_median'])}" for loc, v in pl.items()))
            print("     per location slack runs: " + ", ".join(f"{loc} {v['slack_runs_T<1N']}" for loc, v in pl.items()))


def sens(S):
    for lab, d in S["sensitivity"].items():
        for k, v in d.items():
            o = v.get("oat")
            if o:
                print(f"\nOAT {lab} {k}: base {json.dumps({a: round(b, 3) for a, b in o['base'].items()})}")
                print("  contour swing: " + ", ".join(f"{a} {b:.2f}" for a, b in list(o["swing_contour_p95"].items())[:8]))
                print("  dimension swing: " + ", ".join(f"{a} {b:.2f}" for a, b in list(o["swing_dimensions"].items())[:8]))
                pc = o["delta_vs_base"].get("perfect_cal")
                if pc:
                    print(f"  perfect cal delta: {json.dumps({a: round(b, 3) for a, b in pc.items()})}")
            for y, r in v["variance_based_inputs_only"].items():
                print(f"  {lab} {k} {y}: R2 {r['R2_rank_regression']:.2f}: " + ", ".join(
                    f"{a} {b['src_rank']:+.2f}" for a, b in r["ranking"][:5]))


def other(S):
    if "yaw_model" in S:
        print("\nyaw model (mean contour p95 / shape p95 over 9 places, perfect cal):")
        for k, v in S["yaw_model"].items():
            if "mean" in v:
                locs = ["centre", "left", "right", "bl", "br"]
                print(f"  {k:16s} " + " ".join(f"{l} {v[l]['contour_p95']:.3f}" for l in locs)
                      + f" | mean {v['mean']['contour_p95']:.3f}")
    if "loaded_workspace" in S:
        print("\nloaded workspace:")
        for k, v in S["loaded_workspace"].items():
            print(f"  {k}: {json.dumps({a: round(b, 3) for a, b in v['coverage_T>=t_min'].items()})}, "
                  f"median cap {v['capacity_median_N']:.1f} N; T>=1N {json.dumps({a: round(b, 3) for a, b in v['coverage_T>=1N'].items()})}")
            if "coverage_T>=t_min_leveling_rows" in v:
                print(f"    leveling rows: {json.dumps({a: round(b, 3) for a, b in v['coverage_T>=t_min_leveling_rows'].items()})}")
    if "modal" in S:
        print("\nmodal:")
        for k, v in S["modal"]["variants"].items():
            print(f"  {k}: centre {[round(x, 2) for x in v['centre_hz']]}, rigid motors {[round(x, 2) for x in v['centre_hz_rigid_motors']]}, "
                  f"f1 {json.dumps({a: round(b, 2) for a, b in v['f1_hz'].items()})}, cutting area {json.dumps({a: round(b, 2) for a, b in v['f1_cutting_area_hz'].items()})}, "
                  f"yaw share {v['lowest_mode_yaw_share_median']:.2f}, accel {json.dumps({a: round(b) for a, b in v['accel_for_0.05mm_lag'].items()})}, "
                  f"shaper {v['shaper_choice']['shaper']} @ {v['shaper_choice']['freq_hz']:.1f} Hz ({v['shaper_choice']['worst_vibration']:.3f}, {v['shaper_choice']['duration_s']:.2f} s)")
            for r in v["shaper_table_p5_p95"]:
                print(f"     {r['shaper']:9s} {r['freq_hz']:.1f} Hz vib {r['worst_vibration']:.3f} dur {r['duration_s']:.2f}")
            for c in v["time_domain_check"]:
                print(f"     td {c['pose']}: modal {[round(x, 2) for x in c['modal_hz']]} peaks {[round(x, 2) for x in c['step_response_peaks_hz']]}")
        for k, v in S["modal"]["accel_sweep_square"].items():
            print(f"   {k}: p95 {v['p95_mm']:.3f}")
        for k, v in S["modal"]["shaper_check"].items():
            print(f"   {k}: {json.dumps({a: (round(b, 3) if b is not None else None) for a, b in v.items()})}")
    if "faults" in S:
        print("\nline break:")
        for k, v in S["faults"]["line_break"].items():
            wd = v["watchdog"]
            print(f"  {k}: peak {v['peak_disp_mm']:.2f} mm (end {v['disp_at_window_end_mm']:.2f}), v {v['peak_speed_mm_s']:.0f}, "
                  f"yaw {v['yaw_change_deg']:.2f} deg, others {v['other_T_min_N']:.1f}-{v['other_T_max_N']:.1f} N, "
                  f"slack {v['lines_slack_below_1N']}, >tmax {v['lines_over_t_max']}, slip {v['stepper_slip']}, "
                  f"wd {None if wd is None else (round(wd['detect_after_break_s'], 3), round(wd['reported_after_break_s'], 3), wd['kind'], wd['line'])}")
        print("knot:")
        for k, v in S["faults"]["knot"].items():
            print(f"  {k}: {json.dumps({a: (round(b, 3) if isinstance(b, float) else b) for a, b in v.items()})}")
        print("slot:")
        for k, v in S["faults"]["slot"].items():
            print(f"  {k}: {json.dumps(v)[:400]}")
        print("overhang:")
        for k, v in S["faults"]["overhang"].items():
            print(f"  {k}: {json.dumps(v)[:300]}")
    if "envelope" in S:
        e = S["envelope"]
        print("\nenvelope max DOC (practical, centre+quarter / strict centre+quarter / practical all):")
        for k, v in e["max_doc_table"].items():
            print(f"  {k}: {v['practical_centre_quarter_mm']} / {v['strict_centre_quarter_mm']} / {v['practical_all_mm']}"
                  f" (strict centre {v['strict_centre_mm']}, noslack edge {v['noslack_edge_mm']})")
        for k, v in e["loads"].items():
            if "DOC 3 mm" in k or "DOC 6 mm" in k:
                print(f"  {k}: fz {v['chip_load']}, F {v['force']} N @ {v['angle_deg']} deg, {v['torque_Nmm']} N*mm, {v['power_W']} W")
    if "model_change" in S:
        print("\nmodel change:")
        for k, v in S["model_change"].items():
            print(f"  {k}: {v['p95_mm']:.3f}")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--summary", default=str(ROOT / "results" / "robustness_summary.json"))
    ap.add_argument("--only", default="mc,sens,other")
    a = ap.parse_args()
    S = json.loads(Path(a.summary).read_text())
    only = a.only.split(",")
    if "other" in only:
        other(S)
    if "mc" in only and "monte_carlo" in S:
        mc_table(S)
    if "sens" in only and "sensitivity" in S:
        sens(S)


if __name__ == "__main__":
    main()
