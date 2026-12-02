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
    log = open(OUT / "log.txt", "w")
    if not pro.exists():
        run(["export", "--machine", "pro", "-o", pro, "--yaw-map"], log)
    secs = 30 if a.quick else 120
    nest = HERE / "sheet_nesting_4x8.nc"
    top = first_line(nest, "(part: top")
    jobs = [
        # name, file, machine, origin, extra post/sim options, simulate kwargs
        ("calibration_square", HERE / "calibration_square.nc", pro, (1342.5, 750.0), [], ["--max-seconds", 200]),
        ("vcarve_inch_sample", HERE / "vcarve_inch_sample.nc", pro, (1354.0, 782.0), [], ["--max-seconds", 200]),
        ("sheet_nesting_4x8 (first part)", nest, pro, (250.0, 250.0), [], ["--max-seconds", secs]),
        ("sheet_nesting_4x8 (top panel)", nest, pro, (250.0, 250.0), [],
         ["--max-seconds", secs, "--lines", top, top + 400]),
        ("pen_plot_sample (Lite)", HERE / "pen_plot_sample.nc", "lite", (1280.0, 717.0),
         ["--cut-force", 0, "--torque", 0], ["--max-seconds", secs]),
    ]
    done_check = set()
    for name, f, mach, origin, popts, sopts in jobs:
        stem = f.stem
        print(f"== {name}")
        if stem not in done_check:
            rc, txt = run(["check", f, "--machine", mach, "--origin", *origin], log)
            keep = [l for l in txt.splitlines() if l.split()[0] in ("bbox", "cut", "est.", "depth", "workspace",
                                                                  "pod", "result", "max")]
            print("\n".join("  " + l for l in keep) + f"\n  (check exit {rc})")
            rc, txt = run(["post", f, "-o", OUT / f"{stem}.gcode", "--machine", mach, "--origin", *origin, *popts], log)
            print("\n".join("  " + l for l in txt.splitlines()))
            done_check.add(stem)
        tag = name.split("(")[-1].rstrip(")").replace(" ", "_") if "(" in name else stem
        rc, txt = run(["simulate", f, "--machine", mach, "--origin", *origin, "--post", "--ideal",
                       "--plot", OUT / f"{stem}_{tag}.png", *popts, *sopts], log)
        print("\n".join("  " + l for l in txt.splitlines()))
    log.close()
    print(f"full log: {OUT / 'log.txt'}")


if __name__ == "__main__":
    main_()
