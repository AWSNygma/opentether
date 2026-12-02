import math

import numpy as np
import pytest

from opentether.gcode import GCodeError, ParseOptions, parse


def pts(prog, line=None):
    mv = [m for m in prog.moves if line is None or m.line == line]
    return np.array([m.end for m in mv])


def chord_dev(P, c, r):
    """Max distance of chord midpoints / vertices from the circle."""
    mids = (P[:-1, :2] + P[1:, :2]) / 2
    return (np.abs(np.hypot(*(P[:, :2] - c).T) - r).max(),
            np.abs(np.hypot(*(mids - c).T) - r).max())


def signed_area(P):
    x, y = P[:, 0], P[:, 1]
    return 0.5 * np.sum(x[:-1] * y[1:] - x[1:] * y[:-1])


# ------------------------------------------------------------- lexing
def test_comments_line_numbers_case_and_spacing():
    p = parse("""%
(header (nested) comment)
N10 g21 g90 ; trailing comment
N20G0X1.5Y-2Z5(inline)M3S1000
n30 G1 X 10 Y .5 F600. ; spaces between letter and number
G01 X-.25*45
/G1 X3
%""")
    ends = pts(p)
    assert np.allclose(ends[0], [1.5, -2, 5])
    assert np.allclose(ends[1], [10, 0.5, 5])
    assert np.allclose(ends[2], [-0.25, 0.5, 5])      # checksum stripped
    assert np.allclose(ends[3], [3, 0.5, 5])           # block delete executed
    assert any("header (nested) comment" in c for _, c in p.comments)
    assert p.moves[1].feed == pytest.approx(10.0)      # 600 mm/min
    assert p.moves[0].rapid and not p.moves[1].rapid
    assert p.moves[1].line == 5


def test_modal_motion_feed_and_axes():
    p = parse("G21 G90\nG1 X10 F1200\nY10\nX0 Z-1\nG0 Z5\nX20\nG1 Y20\n")
    m = p.moves
    assert [mv.rapid for mv in m] == [False, False, False, True, True, False]
    assert all(mv.feed == pytest.approx(20.0) for mv in m if not mv.rapid)
    assert np.allclose(m[2].end, [0, 10, -1])
    assert np.allclose(m[5].start, [20, 10, 5]) and np.allclose(m[5].end, [20, 20, 5])


def test_relative_mode_and_g92():
    p = parse("G21 G90\nG0 X10 Y10 Z0\nG91\nG1 X5 F100\nY5\nG90\nG92 X0 Y0\nG1 X1 Y1\n")
    e = pts(p)
    assert np.allclose(e[1], [15, 10, 0])
    assert np.allclose(e[2], [15, 15, 0])
    assert np.allclose(e[3], [16, 16, 0])              # G92 shifted the program frame
    assert any("G92" in w for _, w in p.warnings)


def test_inch_units_and_feeds():
    p = parse("G20 G90\nG0 X1 Y2 Z0.2\nG1 Z-0.125 F30\nG1 X2 F60\n")
    m = p.moves
    assert np.allclose(m[0].end, [25.4, 50.8, 5.08])
    assert m[1].end[2] == pytest.approx(-3.175)
    assert m[1].feed == pytest.approx(30 * 25.4 / 60)
    assert m[2].feed == pytest.approx(60 * 25.4 / 60)
    assert p.units == {"inch"}


# --------------------------------------------------------------- arcs
@pytest.mark.parametrize("tol", [0.01, 0.002])
def test_arc_ijk_quarter_and_chord_tolerance(tol):
    p = parse("G21 G90 G17\nG0 X10 Y0 Z0\nG3 X0 Y10 I-10 J0 F600\n", ParseOptions(chord_tol=tol))
    P = np.vstack([[10, 0, 0], pts(p, 3)])
    dv, dm = chord_dev(P, np.zeros(2), 10.0)
    assert dv < 1e-9 and dm <= tol + 1e-9
    assert np.allclose(P[-1], [0, 10, 0])
    assert signed_area(np.vstack([P[:, :2], [0, 0]])) > 0       # CCW
    assert all(m.arc for m in p.moves[1:])


def test_arc_cw_full_circle_and_direction():
    p = parse("G21 G90\nG0 X5 Y0 Z0\nG2 X5 Y0 I-5 J0 F600\n")
    P = np.vstack([[5, 0, 0], pts(p, 3)])
    assert np.hypot(*P[:, :2].T).max() == pytest.approx(5.0)
    assert signed_area(P[:, :2]) == pytest.approx(-math.pi * 25, rel=5e-3)   # CW full circle
    # first point goes clockwise (toward -y)
    assert P[1, 1] < 0


def test_arc_absolute_ijk_g901():
    a = parse("G21 G90 G91.1\nG0 X10 Y0\nG3 X0 Y10 I-10 J0 F100\n")
    b = parse("G21 G90 G90.1\nG0 X10 Y0\nG3 X0 Y10 I0 J0 F100\n")
    assert np.allclose(pts(a), pts(b))


def test_arc_r_format_minor_and_major():
    minor = parse("G21 G90\nG0 X0 Y0\nG2 X20 Y0 R10 F100\n")        # half circle, R = chord / 2
    P = pts(minor, 3)
    assert P[:, 1].max() == pytest.approx(10.0, abs=1e-6)               # CW over the top
    small = parse("G21 G90\nG0 X0 Y0\nG3 X10 Y0 R10 F100\n")           # 60 deg arc
    big = parse("G21 G90\nG0 X0 Y0\nG3 X10 Y0 R-10 F100\n")            # 300 deg arc
    L1 = sum(m.length for m in small.moves[1:])
    L2 = sum(m.length for m in big.moves[1:])
    assert L1 == pytest.approx(10 * math.pi / 3, rel=1e-3)
    assert L2 == pytest.approx(10 * 5 * math.pi / 3, rel=1e-3)
    with pytest.raises(GCodeError):
        parse("G21 G90\nG0 X0 Y0\nG2 X30 Y0 R10 F100\n")             # radius too small


def test_helix_z_linear_in_angle():
    p = parse("G21 G90\nG0 X10 Y0 Z0\nG3 X10 Y0 Z-4 I-10 J0 F300\nG3 X10 Y0 Z-6 I-10 J0 P2\n")
    P = np.vstack([[10, 0, 0], pts(p, 3)])
    ang = np.unwrap(np.arctan2(P[:, 1], P[:, 0]))
    assert ang[-1] == pytest.approx(2 * math.pi)
    assert np.allclose(P[:, 2], -4 * ang / (2 * math.pi), atol=1e-9)
    # P2 = two full turns
    Q = pts(p, 4)
    assert sum(m.xy_length for m in p.moves if m.line == 4) == pytest.approx(2 * 2 * math.pi * 10, rel=1e-3)
    assert Q[-1, 2] == pytest.approx(-6)


def test_freecad_k_word_ignored_in_g17():
    p = parse("G21 G90 G17\nG0 X10 Y0 Z0\nG2 X0 Y-10 Z0 I-10 J0 K0 F300\n")
    assert np.allclose(pts(p)[-1], [0, -10, 0])
    assert not p.warnings


# ---------------------------------------------------------- errors etc.
def test_planes_feed_modes_and_errors():
    parse("G18\nG1 X1 Z1 F100\n")                       # lines in G18 are fine
    with pytest.raises(GCodeError, match="plane"):
        parse("G18\nG0 X0 Y0\nG2 X10 Z0 I5 K0 F100\n")
    with pytest.raises(GCodeError, match="G93"):
        parse("G93 G1 X10 F2\n")
    with pytest.raises(GCodeError, match="feed"):
        parse("G21 G90\nG1 X10\n")
    with pytest.raises(GCodeError, match="canned"):
        parse("G21 G90\nG81 X1 Y1 Z-3 R2 F100\n")
    with pytest.raises(GCodeError, match="compensation"):
        parse("G41 D1\n")
    p = parse("G18\nG2 X1 Z1 I1 F100\n", ParseOptions(strict=False))
    assert p.errors


def test_g28_g53_wcs_and_unknown_codes_warn():
    p = parse("G21 G90 G54\nG0 X10 Y10 Z5\nG28 G91 Z0\nG90\nG53 G0 Z-2\nG55\nG1 X20 F100\nG12 X3\nM98\nG0 A10\n")
    msgs = " ".join(m for _, m in p.warnings)
    assert "G28" in msgs and "G53" in msgs and "more than one work coordinate" in msgs
    assert "unknown G1.2" in msgs or "unknown G12" in msgs
    assert "unknown M98" in msgs and "rotary" in msgs
    # G28 dropped (no motion), G91 from that block still applied until G90
    e = pts(p)
    assert np.allclose(e[0], [10, 10, 5])
    assert e[1][2] == pytest.approx(15.0)               # G53 Z -> safe_z (default 15)
    assert np.allclose(e[2], [20, 10, 15])
    assert p.work_offsets == {"G54", "G55"}


def test_actions_and_spindle_state():
    p = parse("""G21 G90
T2 M6
S12000 M3
G4 P1.5
G0 X1 Y1 Z1
M8
M7
G1 X2 F100
M9
M5
M0
G1 X3
M30
G1 X99
""")
    kinds = [(a.kind, a.params) for a in p.actions]
    assert kinds[0] == ("tool", {"tool": 2})
    assert kinds[1][0] == "spindle" and kinds[1][1]["on"] and kinds[1][1]["rpm"] == 12000
    assert kinds[2] == ("dwell", {"seconds": 1.5})
    assert [k for k, _ in kinds[3:]] == ["coolant", "coolant", "coolant", "spindle", "pause", "end"]
    m = p.moves
    assert m[0].spindle and m[0].tool == 2 and m[0].rpm == 12000
    assert not m[-1].spindle
    assert np.allclose(m[-1].end, [3, 1, 1])            # content after M30 ignored
    assert any("after program end" in w for _, w in p.warnings)
    q = parse("G4 P1500\n", ParseOptions(dwell_units="ms"))
    assert q.actions[0].params["seconds"] == pytest.approx(1.5)


def test_unprogrammed_axes_are_not_known():
    p = parse("G21 G90\nG0 Z5\nG0 X10 Y10\nG1 Z-1 F100\n")
    m = p.moves
    assert m[0].known == 4 and not m[0].start_known
    assert m[1].known == 7 and not m[1].start_known
    assert m[2].start_known
    # G0 Z0 from the assumed start z = 0 is still a move (the CAM asked for it)
    q = parse("G21 G90\nG0 Z0\nG0 X1 Y1\n")
    assert len(q.moves) == 2


# ------------------------------------------------------------ dialects
FUSION = """%
(1001)
(Machine)
(  vendor: Autodesk)
(T1  D=6.35 CR=0. - ZMIN=-3. - flat end mill)
G90 G94
G17
G21
(2D Contour1)
T1
S18000 M3
G54
G0 X12.5 Y-3.175
Z15.
Z5.
G1 Z1. F333.3
Z-3.
G3 X15.675 Y0. I0. J3.175 F1000.
G1 Y40.
G2 X25. Y49.325 I9.325 J0.
G1 X40.
G0 Z15.
G28 G91 Z0.
G90
M5
M30
%
"""

VCARVE_INCH = """%
( for Generic GRBL (inch) )
(1 = End Mill (0.25 inch))
T1
G17
G20
G0Z0.2000
G0X0.0000Y0.0000S16000M3
G0X1.0000Y1.0000Z0.2000
G1Z-0.1250F30.0
G1X3.0000Y1.0000F60.0
G2X4.0000Y2.0000I0.0000J1.0000
G0Z0.2000
G0X0.0000Y0.0000
M05
M02
"""

ESTLCAM = """(Project test)
(Created with Estlcam 11)
G90
G94
M03 S20000
G00 Z5.0000
G00 X10.0000 Y10.0000
G01 Z-1.0000 F300
G01 X20.0000 F1200
G02 X30.0000 Y20.0000 I0.0000 J10.0000
G00 Z5.0000
M05
"""

FREECAD = """(Exported by FreeCAD)
(Post Processor: grbl_post)
(Begin preamble)
G17 G90
G21
(Begin operation: Profile)
(Path: Profile)
M3 S18000
G0 Z15.000
G0 X0.000 Y-5.000
G0 Z5.000
G1 X0.000 Y-5.000 Z-1.000 F300.000
G2 X5.000 Y0.000 Z-1.000 I0.000 J5.000 K0.000 F600.000
G1 X10.000 Y0.000 Z-1.000
(Finish operation: Profile)
M05
G17 G90
M2
"""

CARBIDE = """(Carbide Create)
(Job: test)
G90
G21
M0 (MSG, Change to tool 1)
G0Z5.000
T1M6
G0X10.000Y10.000
M3S10000
G1Z-1.000F254.0
G1X20.000Y10.000F762.0
G3X30.000Y20.000I0.000J10.000
G0Z5.000
M5
M30
"""

KIRI = """; Generated by Kiri:Moto 4.1
; Tool #1 [endmill]
G21
G90
M3 S18000
G0 Z5
G0 X10 Y10
G1 Z-1 F300
G1 X20 Y10 F1200
G1 X20 Y20
G0 Z5
M5
"""


@pytest.mark.parametrize("name,text,end_xy,units", [
    ("fusion", FUSION, (40.0, 49.325), {"mm"}),
    ("vcarve-inch", VCARVE_INCH, (0.0, 0.0), {"inch"}),
    ("estlcam", ESTLCAM, (30.0, 20.0), set()),
    ("freecad", FREECAD, (10.0, 0.0), {"mm"}),
    ("carbide", CARBIDE, (30.0, 20.0), {"mm"}),
    ("kiri", KIRI, (20.0, 20.0), {"mm"}),
])
def test_cam_dialects(name, text, end_xy, units):
    p = parse(text)
    assert not p.errors
    assert np.allclose(p.moves[-1].end[:2], end_xy, atol=1e-6)
    assert p.units == units
    assert any(a.kind == "spindle" and a.params["on"] for a in p.actions)
    # every arc chord ends on its circle: no gap in the path
    for a, b in zip(p.moves[:-1], p.moves[1:]):
        assert np.allclose(a.end, b.start)
    unknown = [w for _, w in p.warnings if "unknown" in w or "unparsed" in w]
    assert not unknown, unknown


def test_vcarve_inch_arc_in_mm():
    p = parse(VCARVE_INCH)
    arc = [m for m in p.moves if m.arc]
    c = np.array([3.0, 2.0]) * 25.4
    r = np.hypot(*(np.array([m.end[:2] for m in arc]) - c).T)
    assert np.allclose(r, 25.4)


def test_parse_speed():
    import time

    text = "\n".join(f"G1 X{i % 100}.5 Y{(i * 7) % 50}.25 Z-1 F1000" for i in range(50000))
    t = time.perf_counter()
    parse(text)
    assert time.perf_counter() - t < 2.0          # > 25k lines/s even on a slow CI box
