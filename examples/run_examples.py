#!/usr/bin/env python3
"""Run check + post + simulate on the example jobs and print the numbers
used in examples/README.md. Outputs go to results/tmp/examples/ (ignored
by git).

    .venv/bin/python examples/run_examples.py [--quick]
"""
from __future__ import annotations

import argparse
import contextlib
import io
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
REPO = HERE.parent
sys.path.insert(0, str(REPO / "src"))

from opentether.cli import main  # noqa: E402

OUT = REPO / "results" / "tmp" / "examples"


def run(args, log):
    buf = io.StringIO()
    t = time.perf_counter()
    with contextlib.redirect_stdout(buf):
        rc = main([str(a) for a in args])
    dt = time.perf_counter() - t
    txt = buf.getvalue()
    log.write(f"$ opentether {' '.join(str(a) for a in args)}\n{txt}(exit {rc}, {dt:.1f} s)\n\n")
    return rc, txt


def first_line(path, needle):
    for k, line in enumerate(Path(path).read_text().splitlines(), 1):
        if needle in line:
            return k
    raise ValueError(needle)


def main_():
    ap = argparse.ArgumentParser()
    ap.add_argument("--quick", action="store_true", help="shorter simulations")
    a = ap.parse_args()
    OUT.mkdir(parents=True, exist_ok=True)
    pro = OUT / "pro.machine.json"
    pro_skid = OUT / "pro_skid.machine.json"
    log = open(OUT / "log.txt", "w")
    # always re-export: the machine definition changes between model versions
    run(["export", "--machine", "pro", "-o", pro, "--yaw-map"], log)
    skid_toml = OUT / "pro_skid.toml"
    skid_toml.write_text((REPO / "config" / "machines" / "pro.toml").read_text()
                         .replace('foot_type = "ball"', 'foot_type = "skid"'))
    run(["export", "--machine", skid_toml, "-o", pro_skid, "--yaw-map"], log)
    secs = 30 if a.quick else 120
    nest = HERE / "sheet_nesting_4x8.nc"
    top = first_line(nest, "(part: top")
    # origins: the jobs centred on the sheet (sheet origin (400, 400), centre (1620, 1010)); the nest
    # starts at the sheet's BL corner
    jobs = [
        # name, file, machine, origin, extra post/sim options, simulate kwargs, extra check options
        ("calibration_square", HERE / "calibration_square.nc", pro, (1492.5, 900.0), [], ["--max-seconds", 200], []),
        ("vcarve_inch_sample", HERE / "vcarve_inch_sample.nc", pro, (1504.0, 932.0), [], ["--max-seconds", 200], []),
        ("sheet_nesting_4x8 (first part)", nest, pro, (400.0, 400.0), [], ["--max-seconds", secs],
         [["--support-extend", 150]]),
        ("sheet_nesting_4x8 (top panel)", nest, pro, (400.0, 400.0), [],
         ["--max-seconds", secs, "--lines", top, top + 400], []),
        ("pen_plot_sample (Lite)", HERE / "pen_plot_sample.nc", "lite", (1430.0, 867.0),
         ["--cut-force", 0, "--torque", 0], ["--max-seconds", secs], []),
        ("sheet_nesting_4x8 (skid feet, first part)", nest, pro_skid, (400.0, 400.0), ["--mu", 0.18],
         ["--max-seconds", secs], []),
    ]
    done_check = set()
    for name, f, mach, origin, popts, sopts, extra_checks in jobs:
        stem = f.stem
        print(f"== {name}")
        key = (stem, str(mach))
        if key not in done_check:
            for extra in [[]] + extra_checks:
                rc, txt = run(["check", f, "--machine", mach, "--origin", *origin, *extra], log)
                keep = [l for l in txt.splitlines() if l.split() and l.split()[0] in (
                    "bbox", "cut", "est.", "depth", "workspace", "margin", "pod", "support", "result", "max")]
                print(f"  check {' '.join(str(x) for x in extra)}".rstrip() + ":")
                print("\n".join("    " + l for l in keep) + f"\n    (check exit {rc})")
            gname = f"{stem}{'_skid' if mach == pro_skid else ''}.gcode"
            rc, txt = run(["post", f, "-o", OUT / gname, "--machine", mach, "--origin", *origin, *popts], log)
            print("\n".join("  " + l for l in txt.splitlines()))
            done_check.add(key)
        tag = name.split("(")[-1].rstrip(")").replace(" ", "_").replace(",", "") if "(" in name else stem
        rc, txt = run(["simulate", f, "--machine", mach, "--origin", *origin, "--post", "--ideal",
                       "--plot", OUT / f"{stem}_{tag}.png", *popts, *sopts], log)
        print("\n".join("  " + l for l in txt.splitlines()))
    log.close()
    print(f"full log: {OUT / 'log.txt'}")


if __name__ == "__main__":
    main_()
