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
    assert pro.centre_dist == pytest.approx(36.0)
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


def test_gear_mesh_clean(pro):
    g = solid_of(W.gear60(pro))
    pn = solid_of(W.pinion12(pro))
    assert g.intersect(pn).Volume() < 0.1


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
    assert not K.interference(insts)


def test_lite_assembly_clean():
    lite = P.load("lite")
    b = A.build_parts(lite, fast=True)
    ins = A.instances(lite, b)
    assert not K.interference(ins)
    assert all(r["ok"] for r in K.line_clearance(lite, ins, step_deg=6.0))
    assert len([i for i in ins if i.name == "exit_pulley"]) == 4


def test_as_modeled(pro, built, insts):
    am = K.as_modeled(pro, built, insts)
    assert max(e["delta"] for e in am["exit_pulleys"]) < 1e-3
    assert am["fleet_distance"] == pytest.approx(pro.fleet)
    assert 50 < am["internal_length"] < 400
    assert 3.0 < am["mass"]["total_kg"] < 15.0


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
