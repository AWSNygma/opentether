#!/usr/bin/env python3
"""Generate the example jobs in examples/ (deterministic).

    .venv/bin/python examples/make_examples.py            # write the .nc files
    .venv/bin/python examples/make_examples.py --bench    # + post-processor speed on a 100k-line job
    .venv/bin/python examples/make_examples.py --cal-data # + a synthetic solve-cal data file

Jobs (work origin = bottom-left of the job area, Z0 = stock top):
  calibration_square.nc   Fusion 360 grbl dialect: 100 mm square, 50 mm circle (G2/G3 IJK),
                          200 mm X and Y lines with end ticks for the scale check.
  vcarve_inch_sample.nc   VCarve "GRBL (inch)" dialect: rounded plaque outline, two holes.
  sheet_nesting_4x8.nc    full 2440 x 1220 sheet of cabinet parts: rounded corners, helical holes,
                          handle slots, tabs, 6 depth passes, 6.35 mm end mill, 18 mm plywood.
  pen_plot_sample.nc      Kiri:Moto-style pen plot (; comments): spirograph + hatched square.
"""
from __future__ import annotations

import argparse
import math
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent


# ------------------------------------------------------------------ writers
def f_fusion(v):
    """Fusion 360 number style: 3 decimals, trailing zeros stripped, '15.'"""
    s = f"{v:.3f}".rstrip("0")
    return "0" if s in ("0.", "-0.") else s


def f_vc(v):
    return f"{v:.4f}"


class Modal:
    """Emit only changed words (what the CAM posts do)."""

    def __init__(self, fmt, sep=" "):
        self.fmt, self.sep = fmt, sep
        self.g = None
        self.pos = {"X": None, "Y": None, "Z": None}
        self.f = None
        self.out = []

    def raw(self, s):
        self.out.append(s)

    def move(self, g, x=None, y=None, z=None, f=None, **arc):
        words = [g] if g != self.g else []
        newpos = {}
        for k, v in (("X", x), ("Y", y), ("Z", z)):
            if v is None:
                continue
            sv = self.fmt(v)
            if g in ("G2", "G3") or self.pos[k] != sv:
                words.append(k + sv)
                newpos[k] = sv
        if not newpos and g not in ("G2", "G3"):
            return                      # nothing moves: emit nothing, keep the modal state
        for k in ("I", "J"):
            if k in arc:
                words.append(k + self.fmt(arc[k]))
        if f is not None and g != "G0":
            sf = self.fmt(f) if self.fmt is f_fusion else f"{f:.1f}"
            if sf != self.f:
                words.append("F" + sf)
                self.f = sf
        self.g = g
        self.pos.update(newpos)
        self.out.append(self.sep.join(words))


# ------------------------------------------------- (a) calibration square
def calibration_square():
    w = Modal(f_fusion)
    R = w.raw
    for s in ["%", "(calibration_square)", "(Machine)", "(  vendor: OpenTether)", "(  description: Generic grbl)",
              "(T1  D=3.175 CR=0. - ZMIN=-1.5 - flat end mill)", "G90 G94", "G17", "G21", "(When using Fusion for"
              " Personal Use, the feedrate of rapid moves is reduced.)", "", "(2D Contour1)", "T1", "S18000 M3", "G54"]:
        R(s)
    feed, plunge = 1200.0, 300.0
    depths = [-0.75, -1.5]

    def lift():
        w.move("G0", z=5.0)

    # 100 mm square, engraved on-line, corners (20,20)..(120,120), with an arc lead-in
    w.move("G0", x=10.0, y=20.0)
    w.move("G0", z=15.0)
    w.move("G0", z=5.0)
    for d in depths:
        w.move("G1", z=1.0, f=plunge)
        w.move("G1", z=d, f=plunge)
        # lead-in: quarter arc from (10,20)... start on the left edge going down via arc? keep a straight lead
        w.move("G1", x=20.0, y=20.0, f=feed)
        w.move("G1", x=120.0)
        w.move("G1", y=120.0)
        w.move("G1", x=20.0)
        w.move("G1", y=20.0)
        # lead-out arc (tangent, CCW) away from the square
        w.move("G3", x=15.0, y=15.0, I=0.0, J=-5.0)
        lift()
        w.move("G0", x=10.0, y=20.0)
    R("")
    R("(2D Contour2 - 50 mm circle)")
    cx, cy, r = 190.0, 70.0, 25.0
    w.move("G0", z=15.0)
    w.move("G0", x=cx + r - 5.0, y=cy - 5.0)
    w.move("G0", z=5.0)
    for d in depths:
        w.move("G1", z=1.0, f=plunge)
        w.move("G1", z=d, f=plunge)
        # tangent quarter-arc lead-in (G3, radius 5) onto the circle at (cx + r, cy)
        w.move("G3", x=cx + r, y=cy, I=0.0, J=5.0, f=feed)
        # four quadrant arcs, CCW
        w.move("G3", x=cx, y=cy + r, I=-r, J=0.0)
        w.move("G3", x=cx - r, y=cy, I=0.0, J=-r)
        w.move("G3", x=cx, y=cy - r, I=r, J=0.0)
        w.move("G3", x=cx + r, y=cy, I=0.0, J=r)
        w.move("G3", x=cx + r - 5.0, y=cy + 5.0, I=-5.0, J=0.0)
        lift()
        w.move("G0", x=cx + r - 5.0, y=cy - 5.0)
    R("")
    R("(Trace1 - scale check: 200 mm lines in X and Y with end ticks)")
    w.move("G0", z=15.0)
    for (x0, y0, x1, y1) in [(20.0, 150.0, 220.0, 150.0), (250.0, 20.0, 250.0, 220.0)]:
        w.move("G0", x=x0, y=y0)
        w.move("G0", z=5.0)
        w.move("G1", z=-0.5, f=plunge)
        w.move("G1", x=x1, y=y1, f=feed)
        w.move("G0", z=5.0)
        # ticks: 10 mm marks perpendicular at both ends
        for (px, py) in [(x0, y0), (x1, y1)]:
            if y0 == y1:
                a, b = (px, py - 5.0), (px, py + 5.0)
            else:
                a, b = (px - 5.0, py), (px + 5.0, py)
            w.move("G0", x=a[0], y=a[1])
            w.move("G1", z=-0.5, f=plunge)
            w.move("G1", x=b[0], y=b[1], f=feed)
            w.move("G0", z=5.0)
    w.move("G0", z=15.0)
    for s in ["", "M5", "G28 G91 Z0.", "G90", "G28 G91 X0. Y0.", "G90", "M30", "%"]:
        R(s)
    return "\n".join(w.out) + "\n"


# ---------------------------------------------------- (b) VCarve inch sample
def vcarve_inch():
    w = Modal(f_vc, sep="")
    R = w.raw
    for s in ["%", "( VCarve Pro 11.5 )", "( vcarve_inch_sample )", "( File created: Monday December 01 2025 - 09:12 PM)",
              "( for Generic GRBL (inch) )", "( Material Size)", "( X= 10.000, Y= 7.000, Z= 0.750)", "()",
              "(Toolpaths used in this file:)", "(Profile 1)", "(Tools used in this file: )",
              "(1 = End Mill (0.25 inch))", "(|---------------------------------------)",
              "(| Toolpath:- Profile 1    )", "(|---------------------------------------)", "T1", "G17", "G20"]:
        R(s)
    w.move("G0", z=0.2)
    R("G0X0.0000Y0.0000S16000M3")
    w.g = "G0"
    w.pos.update({"X": f_vc(0), "Y": f_vc(0)})
    tr = 0.125
    # plaque 8 x 5 in with 0.5 in corners at (1, 1); outside profile -> offset by tool radius
    x0, y0, x1, y1, rc = 1.0 - tr, 1.0 - tr, 9.0 + tr, 6.0 + tr, 0.5 + tr
    for d in (-0.125, -0.25):
        w.move("G0", x=x0 + rc, y=y0, z=0.2)
        w.move("G1", z=d, f=30.0)
        w.move("G1", x=x1 - rc, f=60.0)
        w.move("G3", x=x1, y=y0 + rc, I=0.0, J=rc)
        w.move("G1", y=y1 - rc)
        w.move("G3", x=x1 - rc, y=y1, I=-rc, J=0.0)
        w.move("G1", x=x0 + rc)
        w.move("G3", x=x0, y=y1 - rc, I=0.0, J=-rc)
        w.move("G1", y=y0 + rc)
        w.move("G3", x=x0 + rc, y=y0, I=rc, J=0.0)
        w.move("G0", z=0.2)
    R("(| Toolpath:- Profile 2 - mounting holes 1 in)")
    for cx in (2.0, 8.0):
        cy, r = 3.5, 0.5 - tr
        for d in (-0.125, -0.25, -0.3):
            w.move("G0", x=cx + r, y=cy, z=0.2)
            w.move("G1", z=d, f=30.0)
            # VCarve writes circles as two half arcs, CW for inside profiles
            w.move("G2", x=cx - r, y=cy, I=-r, J=0.0, f=60.0)
            w.move("G2", x=cx + r, y=cy, I=r, J=0.0)
            w.move("G0", z=0.2)
    w.move("G0", z=0.2)
    w.move("G0", x=0.0, y=0.0)
    R("M05")
    R("M02")
    return "\n".join(w.out) + "\n"


# --------------------------------------------------- (c) sheet nesting 4x8
TOOL_D = 6.35
TR = TOOL_D / 2
PASSES = [-3.05, -6.1, -9.15, -12.2, -15.25, -18.3]
TAB_TOP = -14.0          # tabs 4.3 mm thick (above the 18.3 mm bottom)
TAB_LEN = 8.0 + TOOL_D
FEED, PLUNGE, SAFE, CLEAR = 1500.0, 300.0, 5.0, 15.0


def rounded_rect_path(x0, y0, x1, y1, rc, tabs_x=()):
    """CCW outside toolpath (already offset) as primitives starting at the
    middle of the bottom edge: ('L', x, y) / ('A', x, y, i, j) / ('TAB', x0, x1, y).
    tabs_x: x positions of tab centres on the bottom and top edges."""
    xm = (x0 + x1) / 2
    prim = []

    def edge_x(xa, xb, y, tabs):
        # straight edge along x from xa to xb (either direction) with tabs
        sgn = 1 if xb > xa else -1
        ts = sorted([t for t in tabs if min(xa, xb) + TAB_LEN < t < max(xa, xb) - TAB_LEN], key=lambda t: sgn * t)
        for t in ts:
            prim.append(("L", t - sgn * TAB_LEN / 2, y))
            prim.append(("TAB", t + sgn * TAB_LEN / 2, y))
        prim.append(("L", xb, y))

    edge_x(xm, x1 - rc, y0, tabs_x)
    prim.append(("A", x1, y0 + rc, 0.0, rc))
    prim.append(("L", x1, y1 - rc))
    prim.append(("A", x1 - rc, y1, -rc, 0.0))
    edge_x(x1 - rc, x0 + rc, y1, tabs_x)
    prim.append(("A", x0, y1 - rc, 0.0, -rc))
    prim.append(("L", x0, y0 + rc))
    prim.append(("A", x0 + rc, y0, rc, 0.0))
    edge_x(x0 + rc, xm, y0, tabs_x)
    return (xm, y0), prim


def sheet_nesting():
    w = Modal(f_fusion)
    R = w.raw
    for s in ["%", "(sheet_nesting_4x8 - base cabinet, 18 mm birch plywood 2440 x 1220)",
              "(generated by examples/make_examples.py - generic grbl dialect)",
              f"(T1 D={TOOL_D:g} - 1/4 in 2-flute upcut end mill, passes {len(PASSES)} x ~3.05 mm, tabs below Z{TAB_TOP:g})",
              "G90 G94 G17 G21", "T1 M6", "S18000 M3", "G4 P3", "G54", f"G0 Z{f_fusion(CLEAR)}"]:
        R(s)
    E = 60.0       # distance of the parts from the sheet edges (corner keep-out, see README)
    G = 14.0       # gap between parts (> tool diameter)
    parts = []     # (name, x0, y0, w, h, holes[(cx,cy,d)], slots[(cx,cy,len,width)])
    # row 1
    x, y = E, E
    for name, pw, ph in [("side L", 720.0, 540.0), ("side R", 720.0, 540.0), ("bottom", 764.0, 540.0)]:
        holes = [(x + 80, y + 460, 25.0), (x + pw - 80, y + 460, 25.0)]
        slots = [(x + pw / 2, y + 120, 120.0, 30.0)] if name.startswith("side") else []
        parts.append((name, x, y, pw, ph, holes, slots))
        x += pw + G
    for k in range(2):
        parts.append((f"stretcher {k + 1}", x, y, 30.0, 540.0, [], []))
        x += 30.0 + G
    # row 2
    x, y = E, E + 540.0 + G
    for name, pw, ph in [("shelf 1", 726.0, 500.0), ("shelf 2", 726.0, 500.0), ("top", 764.0, 546.0)]:
        holes = [(x + pw / 2, y + ph / 2, 40.0)] if name == "top" else []
        parts.append((name, x, y, pw, ph, holes, []))
        x += pw + G
    parts.append(("rail", x, y, 48.0, 500.0, [], []))
    for name, x0, y0, pw, ph, holes, slots in parts:
        if x0 + pw > 2440 - E + 1e-6 or y0 + ph > 1220 - E + 1e-6:
            raise SystemExit(f"part {name} does not fit")
    order = parts[:5] + parts[5:][::-1]   # serpentine (row 1 left->right, row 2 right->left)
    for name, x0, y0, pw, ph, holes, slots in order:
        R(f"(part: {name} {pw:g} x {ph:g} at {x0:g}, {y0:g})")
        # holes: helical bore 2 mm per turn, then a clean-up circle
        for cx, cy, dia in holes:
            r = dia / 2 - TR
            R(f"(  hole D{dia:g})")
            w.move("G0", x=cx + r, y=cy)
            w.move("G0", z=SAFE)
            w.move("G1", z=0.5, f=PLUNGE)
            z = 0.5
            while z > PASSES[-1] + 1e-9:
                z = max(z - 2.0, PASSES[-1])
                w.move("G3", x=cx + r, y=cy, z=z, I=-r, J=0.0, f=FEED * 0.6)
            w.move("G3", x=cx + r, y=cy, I=-r, J=0.0)
            w.move("G0", z=SAFE)
        # handle slots: stadium, inside profile CW, offset inwards
        for cx, cy, sl, sw in slots:
            rr = sw / 2 - TR
            half = sl / 2 - sw / 2
            R(f"(  slot {sl:g} x {sw:g})")
            w.move("G0", x=cx - half, y=cy - rr)
            w.move("G0", z=SAFE)
            for d in PASSES:
                w.move("G1", z=d, f=PLUNGE)
                w.move("G2", x=cx - half, y=cy + rr, I=0.0, J=rr, f=FEED)
                w.move("G1", x=cx + half)
                w.move("G2", x=cx + half, y=cy - rr, I=0.0, J=-rr)
                w.move("G1", x=cx - half)
            w.move("G0", z=SAFE)
        # outside profile with tabs on the long horizontal edges
        X0, Y0, X1, Y1 = x0 - TR, y0 - TR, x0 + pw + TR, y0 + ph + TR
        rc = 3.0 + TR
        tabs = [x0 + pw * 0.25, x0 + pw * 0.75] if pw > 200 else [x0 + pw / 2]
        start, prim = rounded_rect_path(X0, Y0, X1, Y1, rc, tabs)
        R("(  outside profile)")
        w.move("G0", x=start[0], y=start[1])
        w.move("G0", z=SAFE)
        for d in PASSES:
            tab_pass = d < TAB_TOP
            w.move("G1", z=d, f=PLUNGE)
            px, py = start
            for p in prim:
                if p[0] == "L":
                    w.move("G1", x=p[1], y=p[2], f=FEED)
                elif p[0] == "A":
                    w.move("G3", x=p[1], y=p[2], I=p[3], J=p[4], f=FEED)
                elif p[0] == "TAB":
                    if tab_pass:
                        w.move("G1", z=TAB_TOP, f=PLUNGE)
                        w.move("G1", x=p[1], y=p[2], f=FEED)
                        w.move("G1", z=d, f=PLUNGE)
                    else:
                        w.move("G1", x=p[1], y=p[2], f=FEED)
        w.move("G0", z=CLEAR)
    # park at the sheet centre: X0 Y0 (the sheet corner) is outside the workspace
    for s in ["M5", "(park)", "G0 X1220. Y610.", "M30", "%"]:
        R(s)
    return "\n".join(w.out) + "\n", parts


# ----------------------------------------------------------- (d) pen plot
def pen_plot():
    L = ["; Generated by Kiri:Moto 4.1.6 (laser/drag-knife style pen plot)", "; Pen down Z-0.5 (spring loaded holder)",
         "G21", "G90", "M3 S0", "G0 Z3"]
    zd, zu, F = -0.5, 3.0, 2400
    # spirograph (hypotrochoid) centred at (150, 150)
    R, r, d = 100.0, 36.0, 60.0
    n = 6000
    pts = []
    for k in range(n + 1):
        t = 2 * math.pi * 9 * k / n
        x = (R - r) * math.cos(t) + d * math.cos((R - r) / r * t)
        y = (R - r) * math.sin(t) - d * math.sin((R - r) / r * t)
        pts.append((150 + x * 1.1, 150 + y * 1.1))
    L.append("; layer: spirograph")
    L.append(f"G0 X{pts[0][0]:.3f} Y{pts[0][1]:.3f}")
    L.append(f"G1 Z{zd} F600")
    for i, (x, y) in enumerate(pts[1:]):
        L.append(f"G1 X{x:.3f} Y{y:.3f}" + (f" F{F}" if i == 0 else ""))
    L.append(f"G0 Z{zu}")
    # hatched 80 mm square at (300, 60) with 45 deg lines every 4 mm
    L.append("; layer: hatch")
    x0, y0, s = 300.0, 60.0, 80.0
    sq = [(x0, y0), (x0 + s, y0), (x0 + s, y0 + s), (x0, y0 + s), (x0, y0)]
    L.append(f"G0 X{x0:.3f} Y{y0:.3f}")
    L.append(f"G1 Z{zd} F600")
    for x, y in sq[1:]:
        L.append(f"G1 X{x:.3f} Y{y:.3f} F{F}")
    L.append(f"G0 Z{zu}")
    c = 4.0
    k = 0
    while c < 2 * s:
        # line x - x0 + y - y0 = c clipped to the square
        a = (x0 + max(0.0, c - s), y0 + min(c, s))
        b = (x0 + min(c, s), y0 + max(0.0, c - s))
        if k % 2:
            a, b = b, a
        L.append(f"G0 X{a[0]:.3f} Y{a[1]:.3f}")
        L.append(f"G1 Z{zd} F600")
        L.append(f"G1 X{b[0]:.3f} Y{b[1]:.3f} F{F}")
        L.append(f"G0 Z{zu}")
        c += 4.0
        k += 1
    L += ["M5", "G0 X0 Y0", "; end"]
    return "\n".join(L) + "\n"


# ------------------------------------------------------------ extras
def bench(n_target=100_000):
    sys.path.insert(0, str(HERE.parent / "src"))
    from opentether.config import load_machine
    from opentether.post import PostOptions, post_process_ex

    m = load_machine("pro")
    # 3D-finishing-like raster: many short G1 segments with varying Z
    L = ["G21 G90", "M3 S18000", "G0 Z5", "G0 X0 Y0", "G1 Z-1 F600"]
    k = 0
    y = 0.0
    while len(L) < n_target:
        xs = [i * 0.5 for i in range(800)]
        if k % 2:
            xs = xs[::-1]
        for x in xs:
            L.append(f"G1 X{x:.3f} Y{y:.3f} Z{-1 - 0.5 * math.sin(x / 15) * math.cos(y / 20):.3f} F1800")
        y += 1.0
        k += 1
    L += ["G0 Z5", "M5", "M30"]
    text = "\n".join(L)
    t = time.perf_counter()
    res = post_process_ex(text, m, m.sheet_center() - (200, 100), PostOptions())
    dt = time.perf_counter() - t
    print(f"bench: {len(L)} lines in {dt:.2f} s = {len(L) / dt:.0f} lines/s "
          f"({res.stats['output_lines']} output lines, shift max {res.stats['shift_max_mm']:.3f} mm)")
    t = time.perf_counter()
    res = post_process_ex(_read(HERE / "sheet_nesting_4x8.nc"), m, m.sheet_origin, PostOptions())
    dt = time.perf_counter() - t
    print(f"bench: sheet_nesting_4x8.nc {res.stats['input_lines']} lines in {dt:.2f} s = "
          f"{res.stats['input_lines'] / dt:.0f} lines/s ({res.stats['output_lines']} output lines)")


def _read(p):
    return Path(p).read_text()


def cal_data(path):
    """Synthetic solve-cal input (what the Klipper extras record)."""
    import json

    sys.path.insert(0, str(HERE.parent / "src"))
    import numpy as np

    from opentether.calibration import plan_poses, tape_from_anchors
    from opentether.config import load_machine
    from opentether.export import write_machine_json
    from opentether.simcal import measure, perturbed_truth

    m = load_machine("pro")
    rng = np.random.default_rng(7)
    truth = perturbed_truth(m, rng)
    # v0.2 recording: every pose at two pretension levels; the true line is
    # 10 % softer than the config EA and the posts are 400 N/mm (config 500)
    truth.machine.EA = 0.9 * m.EA
    truth.machine.anchor_stiffness = 400.0
    levels = [15.0, 45.0]
    poses = plan_poses(m, 5, 3)
    q, T, _ = measure(truth, poses, rng, t_refs=levels)
    tape = tape_from_anchors(truth.machine.anchors_xy, 1.0, rng)
    mfile = Path(path).with_name("pro_nominal.machine.json")
    write_machine_json(mfile, m)
    d = {"schema": 1, "machine_file": mfile.name,
         "poses_guess": np.repeat(poses, len(levels), axis=0).round(3).tolist(),
         "t_ref": levels * len(poses), "q": q.round(4).tolist(), "T": T.round(2).tolist(),
         "tape": {f"{a}-{b}": round(v, 1) for (a, b), v in tape.items()},
         "_truth_anchors_xy": {k: [round(float(x), 3) for x in v] for k, v in truth.machine.anchors_xy.items()},
         "_truth_EA_N": truth.machine.EA, "_truth_post_stiffness_N_per_mm": truth.machine.anchor_stiffness}
    Path(path).write_text(json.dumps(d, indent=1))
    print(f"wrote {path} and {mfile}")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--bench", action="store_true")
    ap.add_argument("--cal-data", action="store_true")
    ap.add_argument("--out", default=str(HERE))
    a = ap.parse_args()
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    nest, parts = sheet_nesting()
    for name, text in [("calibration_square.nc", calibration_square()), ("vcarve_inch_sample.nc", vcarve_inch()),
                       ("sheet_nesting_4x8.nc", nest), ("pen_plot_sample.nc", pen_plot())]:
        (out / name).write_text(text)
        print(f"wrote {out / name} ({text.count(chr(10))} lines)")
    print(f"sheet nesting: {len(parts)} parts")
    if a.cal_data:
        cal_data(out / "calibration_data_sample.json")
    if a.bench:
        bench()


if __name__ == "__main__":
    main()
