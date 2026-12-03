"""CAD tests (cad/opentether_cad). Quick subset by default; the full build
runs with OT_SLOW=1."""
import json
import math
import os
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "cad"))

cq = pytest.importorskip("cadquery")

from opentether_cad import params as P  # noqa: E402
from opentether_cad import assembly as A, checks as K, winch as W, frame as F  # noqa: E402
from opentether_cad.common import solid_of, box  # noqa: E402

slow = pytest.mark.skipif(os.environ.get("OT_SLOW") != "1", reason="set OT_SLOW=1 for the full CAD build")


@pytest.fixture(scope="module")
def pro():
    return P.load("pro")


@pytest.fixture(scope="module")
def built(pro):
    return A.build_parts(pro, fast=True)


def test_params_come_from_toml(pro):
    import tomllib
    t = tomllib.loads((ROOT / "config/machines/pro.toml").read_text())
    assert pro.fleet == t["winch"]["fleet_distance_mm"]
    assert pro.exit_r == t["exit"]["radius_mm"]
    assert pro.levels == {k: float(v) for k, v in t["levels"].items()}
    assert pro.run_y == abs(t["tethers"][0]["exit"][1]) - t["exit"]["radius_mm"]
    assert pro.gear_ratio == t["winch"]["gear_ratio"]
    lite = P.load("lite")
    assert lite.decks == ["lo"]


def test_winch_geometry_matches_contract(pro):
    L = W.layout(pro)
    # line leaves the drum bottom at the exit height
    assert L["drum_z"] - pro.drum_r_line == pytest.approx(pro.levels["lo"])
    geo = A.measured_module_geometry(pro)
    assert geo["departure_z"] == pytest.approx(pro.levels["lo"], abs=1e-6)
    assert geo["fleet_distance"] == pytest.approx(pro.fleet, abs=1e-6)
    assert geo["exit_pulley_centre"][:2] == pytest.approx(list(pro.exit_xy), abs=1e-3)
    # departure point at fleet_center_turns is square to the fairlead
    assert W.drum_departure_y(pro, pro.fleet_center_turns) == pytest.approx(pro.run_y)
    # load-cell geometry: 10 deg each side
    r, Lh = pro.sr_line_r, pro.sr_L
    a = math.radians(pro.sr_defl)
    assert pro.sr_zc_off == pytest.approx(2 * r / math.cos(a) - r - Lh * math.tan(a))


def test_parts_valid_and_fit_bed(built):
    fit = K.bed_fit(built)
    for name, (part, wp) in built.items():
        assert solid_of(wp).isValid(), name
        assert len(wp.solids().vals()) == 1, name
    bad = [n for n, f in fit.items() if not f["fits"]]
    assert not bad, bad


def test_fits_bed_logic():
    assert K.fits_bed((240, 100, 100))            # 240 along z
    assert not K.fits_bed((230, 230, 10))


def test_belt_drive_geometry(pro):
    # v0.2: 6:1 via a stock GT2 16T motor pulley + printed GT2 96T, closed 9 mm belt
    assert pro.pulley_motor_z == 16
    assert pro.pulley_drum_z == 96
    assert pro.pulley_drum_z / pro.pulley_motor_z == pytest.approx(pro.gear_ratio)
    assert 2 * pro.rp_drum == pytest.approx(61.12, abs=0.01)
    assert pro.belt_len == pytest.approx(2.0 * pro.belt_teeth)
    # centre distance reproduces the closed-loop pitch length
    assert P.belt_length(pro.centre_dist, pro.rp_drum, pro.rp_motor) == pytest.approx(pro.belt_len, abs=1e-6)
    L = W.layout(pro)
    c = math.hypot(L["motor_x"] - L["drum_x"], L["motor_z"] - L["drum_z"])
    assert c == pytest.approx(pro.centre_dist, abs=1e-6)
    # pulleys do not touch each other; the belt plane is inside both pulley faces
    assert solid_of(W.pulley96(pro, fast=True)).distance(solid_of(W.pulley16(pro))) > 3.0
    t0, t1 = W.pulley96_y(pro)[:2]
    assert t0 < pro.y_belt[0] and pro.y_belt[1] < t1
    q = P.PULLEY16
    y16 = pro.y_pulley16[0] + q["hub_l"] + q["flange_t"]
    assert y16 <= pro.y_belt[0] and pro.y_belt[1] <= y16 + q["teeth_l"]
    # the motor shaft (24 mm from the face) reaches through the 16T pulley
    assert pro.y_inner_wall[1] + P.NEMA17["shaft_len"] >= pro.y_pulley16[1]


def test_belt_clears_sensor_over_slot(pro, built):
    # the tight span passes under the load-cell yoke: >= 1 mm over the whole slot
    yoke = solid_of(built["sensor_yoke"][1])
    cell = solid_of([s for n, s, m in W.hardware(pro) if n == "load_cell_5kg"][0])
    for s in (pro.tension_slot[0], 0.0, pro.tension_slot[1]):
        b = solid_of(W.belt(pro, s))
        assert b.distance(yoke) > 1.0, s
        assert b.distance(cell) > 1.0, s
    assert solid_of(built["winch_pulley96"][1]).distance(yoke) > 1.0


def test_dust_elbow_notch_keeps_bore_closed(pro):
    # the NEMA17 notch in the dust elbow must not open the 34 mm bore
    from opentether_cad import covers as C
    from opentether_cad.common import cyl_between, xcyl, union_all
    x0, y0 = C.PORT_XY
    R, zr, zs = 30.0, C.PORT_OUT_Z - 30.0, pro.base_z[1] + 10
    t = cq.Solid.makeTorus(R, 17, cq.Vector(x0 + R, y0, zr), cq.Vector(0, 1, 0))
    bend = cq.Workplane("XY").add(t).intersect(box(x0 - 30, x0 + R, -30, 30, zr, zr + R + 30))
    bore = solid_of(union_all([cyl_between(17, zs - 1, zr + 0.01, x0, y0), bend,
                               xcyl(17, x0 + R - 0.01, C.BAY_X + 7, y0, C.PORT_OUT_Z)]))
    xm0, xm1 = W.motor_zone_x(pro, margin=0.5)
    zz0, zz1 = W.motor_zone_z(pro, margin=0.5)
    for sy in (-1, 1):
        notch = solid_of(box(xm0, xm1, sy * C.NOTCH_Y, sy * 21.0, zz0, zz1))
        assert notch.intersect(bore).Volume() < 1e-6


def test_traversing_drum_departure_fixed(pro):
    # self-traversing drum: departure is fixed for every payout (fleet = 0)
    import numpy as np
    ys = [W.drum_departure_y(pro, n) for n in (0.0, 5.0, 13.0, 26.0)]
    assert np.allclose(ys, pro.run_y)
    assert pro.fleet == 0.0


def test_winch_calc_numbers(pro):
    from opentether_cad import winch_calc as WC
    b = WC.belt_check(pro)
    # 80 N line on the 20.75 mm drum -> 1.66 N*m -> ~54 N effective pull on the 96T
    assert b["drum_torque_Nm"] == pytest.approx(1.66, abs=0.01)
    assert b["effective_pull_N"] == pytest.approx(54.3, abs=0.5)
    assert b["slack_span_N"] > 0.0
    assert b["motor_torque_Nm"] < 0.59 / 1.5            # 17HS19-2004S1 holding torque with margin
    assert b["teeth_in_mesh_16T"] > 4.5
    f = WC.follower_load(pro)
    assert f["t_max"]["follower_axial_N"] == pytest.approx(16.0, abs=0.5)
    assert f["t_ref"]["follower_axial_N"] == pytest.approx(6.0, abs=0.5)


@pytest.fixture(scope="module")
def insts(pro, built):
    return A.instances(pro, built, stroke=0.0)


def test_line_clearance(pro, insts):
    res = K.line_clearance(pro, insts, step_deg=3.0)
    assert len(res) == len(pro.tethers)
    for r in res:
        assert r["ok"], r


def test_line_clearance_detects_obstacle(pro, insts):
    t = pro.tethers[0]
    P0, d = A.departure(pro, t, 45.0)
    c = P0 + 60 * d
    blocker = A.Inst("blocker", "pod", box(c[0] - 3, c[0] + 3, c[1] - 3, c[1] + 3, c[2] - 3, c[2] + 3), True)
    res = K.line_clearance(pro, insts + [blocker], step_deg=3.0)
    assert not res[0]["ok"]
    assert any("blocker" in h["parts"] for h in res[0]["hits"])


def test_z_travel_no_interference(pro, built):
    res = K.z_travel(pro, built)
    for k, v in res.items():
        assert not v, (k, v)


def test_static_interference_pro(insts):
    # v0.2 belt drive: no interference at all (only bearing press fits and the
    # intended shaft/bore and belt/pulley contacts in checks.INTENDED are exempt)
    assert not any(i.name.startswith(("winch_gear", "winch_pinion")) for i in insts)
    st = K.interference(insts)
    assert not st, st


def test_lite_assembly_clean():
    lite = P.load("lite")
    b = A.build_parts(lite, fast=True)
    ins = A.instances(lite, b)
    st = K.interference(ins)
    assert not st, st
    assert all(r["ok"] for r in K.line_clearance(lite, ins, step_deg=6.0))
    assert len([i for i in ins if i.name == "exit_pulley"]) == 4


def test_as_modeled(pro, built, insts):
    am = K.as_modeled(pro, built, insts)
    assert max(e["delta"] for e in am["exit_pulleys"]) < 1e-3
    assert am["fleet_distance"] == pytest.approx(pro.fleet)
    assert am["drum_setback"] == pytest.approx(85.0, abs=1.0)
    assert 50 < am["internal_length"] < 400
    assert 3.0 < am["mass"]["total_kg"] < 15.0


def test_post_truss_stiffness():
    # v0.2 braced-truss post (review P-1): >= 500 N/mm in x, y and 45 deg at
    # both line heights, after a lumped joint-compliance allowance.
    from opentether_cad import post_fea
    r = post_fea.report()
    for h in ("lo", "hi"):
        for d in ("x", "y", "45deg"):
            assert r[h][d] >= 500.0, (h, d, r[h][d])


@slow
def test_full_build(tmp_path):
    import subprocess
    out = tmp_path / "build"
    for v in ("pro", "lite"):
        r = subprocess.run([sys.executable, str(ROOT / "cad/build.py"), "--variant", v, "--no-render",
                            "--out", str(out)], capture_output=True, text=True, timeout=3000)
        assert r.returncode == 0, r.stdout[-3000:] + r.stderr[-3000:]
        man = json.loads((out / f"manifest_{v}.json").read_text())
        assert all(row["fits_220_bed"] for row in man["parts"])
        assert (out / f"assembly_{v}.step").stat().st_size > 1000
        assert (out / "stl" / "winch_drum_l.stl").exists()
