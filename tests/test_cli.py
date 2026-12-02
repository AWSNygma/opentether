import json
import subprocess
import sys
from pathlib import Path

import numpy as np
import pytest

from opentether.calibration import plan_poses, tape_from_anchors
from opentether.cli import main
from opentether.config import load_machine
from opentether.export import load_machine_json, write_machine_json
from opentether.simcal import measure, perturbed_truth

REPO = Path(__file__).resolve().parents[1]

JOB = """G21 G90
M3 S18000
G0 X0 Y0
G0 Z5
G1 Z-1 F300
G1 X40 F1500
G3 X40 Y40 I0 J20
G1 X0
G1 Y0
G0 Z5
M5
M30
"""


@pytest.fixture(scope="module")
def tmp(tmp_path_factory):
    return tmp_path_factory.mktemp("cli")


@pytest.fixture(scope="module")
def job(tmp):
    p = tmp / "job.nc"
    p.write_text(JOB)
    return p


@pytest.fixture(scope="module")
def pro_json(tmp):
    p = tmp / "pro.machine.json"
    assert main(["export", "--machine", "pro", "-o", str(p)]) == 0
    return p


def test_export_with_yaw_map(tmp):
    out = tmp / "lite.machine.json"
    assert main(["export", "--machine", "lite", "-o", str(out), "--yaw-map", "--yaw-step", "300"]) == 0
    m, off, sc, ym = load_machine_json(out)
    assert m.n == 4 and ym is not None and np.allclose(sc, 1.0)


def test_tape_prints_anchors_and_updates_json(tmp, pro_json, capsys):
    upd = tmp / "tape.machine.json"
    rc = main(["tape", "--bl-br", "2950", "--br-tr", "1712", "--tr-tl", "2948", "--tl-bl", "1715",
               "--bl-tr", "3410.5", "--br-tl", "3405", "--update", str(pro_json), "-o", str(upd), "--json"])
    assert rc == 0
    out = capsys.readouterr().out
    res = json.loads(out.strip().splitlines()[-1])
    assert res["anchors_xy"]["br"] == [2950.0, 0.0]
    assert abs(res["br_tl_check_mm"]) < 10
    m, *_ = load_machine_json(upd)
    assert np.allclose(m.anchors_xy["br"], [2950, 0])
    assert np.linalg.norm(m.anchors_xy["tr"]) == pytest.approx(3410.5, abs=1e-6)


def _cal_data(tmp, seed=3, nominal="pro"):
    m = load_machine(nominal)
    rng = np.random.default_rng(seed)
    truth = perturbed_truth(m, rng)
    poses = plan_poses(m, 5, 3)
    q, T, _ = measure(truth, poses, rng)
    tape = tape_from_anchors(truth.machine.anchors_xy, 1.0, rng)
    mfile = tmp / f"{nominal}_nominal.machine.json"
    write_machine_json(mfile, m)
    data = {"schema": 1, "machine_file": mfile.name, "poses_guess": poses.tolist(), "q": q.tolist(),
            "T": T.tolist(), "tape": {f"{a}-{b}": v for (a, b), v in tape.items()}}
    p = tmp / f"cal_{nominal}_{seed}.json"
    p.write_text(json.dumps(data))
    return p, mfile, truth


@pytest.mark.parametrize("nominal,seed", [("pro", 3), ("lite", 11)])
def test_solve_cal_recovers_anchors(tmp, capsys, nominal, seed):
    data, mfile, truth = _cal_data(tmp, seed, nominal)
    out = tmp / f"cal_out_{nominal}.machine.json"
    # machine file found through data["machine_file"] (relative to the data file)
    rc = main(["solve-cal", str(data), "-o", str(out), "--json", "--yaw-step", "300"])
    summary = json.loads(capsys.readouterr().out.strip().splitlines()[-1])
    assert rc == 0, summary
    assert summary["converged"] and summary["verdict"] in ("good", "fair")
    m, off, sc, ym = load_machine_json(out)
    err = {c: float(np.linalg.norm(m.anchors_xy[c] - truth.machine.anchors_xy[c])) for c in m.anchors_xy}
    assert max(err.values()) < 2.0, err
    assert np.allclose(off, truth.offsets, atol=2.0)
    d = json.loads(out.read_text())
    assert d["calibration"]["converged"] and d["calibration"]["rms_mm"] < 0.1
    assert d["yaw_map"] is not None


def test_solve_cal_text_output(tmp, capsys):
    data, mfile, truth = _cal_data(tmp, 5)
    out = tmp / "cal_text.machine.json"
    assert main(["solve-cal", str(data), "--machine", str(mfile), "-o", str(out), "--no-yaw-map"]) == 0
    txt = capsys.readouterr().out
    assert "rms payout residual" in txt and "quality:" in txt and "sigma" in txt


def test_solve_cal_nonconvergence_and_bad_input_exit_nonzero(tmp, capsys):
    data, mfile, _ = _cal_data(tmp, 4)
    out = tmp / "nc.machine.json"
    rc = main(["solve-cal", str(data), "--machine", str(mfile), "-o", str(out), "--max-iter", "1", "--json"])
    assert rc == 3
    assert not out.exists()
    s = json.loads(capsys.readouterr().out.strip().splitlines()[-1])
    assert s["converged"] is False and s["output"] is None
    bad = tmp / "bad.json"
    d = json.loads(data.read_text())
    d["q"] = d["q"][:-1]
    bad.write_text(json.dumps(d))
    assert main(["solve-cal", str(bad), "--machine", str(mfile), "-o", str(out)]) == 1
    d = json.loads(data.read_text())
    d["tape"] = {"bl-xx": 100.0}
    bad.write_text(json.dumps(d))
    assert main(["solve-cal", str(bad), "--machine", str(mfile), "-o", str(out)]) == 1


def test_post_check_and_out_of_bounds(tmp, job, pro_json, capsys):
    out = tmp / "job.gcode"
    assert main(["post", str(job), "-o", str(out), "--machine", str(pro_json), "--origin", "1400", "800"]) == 0
    txt = out.read_text()
    assert "G2" not in txt.replace("G21", "") and "M3 S18000" in txt
    assert main(["post", str(job), "-o", str(tmp / "noff.gcode"), "--machine", "pro", "--origin", "1400", "800",
                 "--no-ff"]) == 0
    capsys.readouterr()
    assert main(["check", str(job), "--machine", str(pro_json), "--origin", "1400", "800",
                 "--json", str(tmp / "rep.json")]) == 0
    assert "all points inside" in capsys.readouterr().out
    rep = json.loads((tmp / "rep.json").read_text())
    assert rep["ok"] and rep["cut_length_mm"] == pytest.approx(40 + 20 * np.pi + 40 + 40 + 6, rel=1e-3)
    # near the BL post: outside the workspace -> exit 1 with the offending lines
    rc = main(["check", str(job), "--machine", str(pro_json), "--origin", "40", "60"])
    txt = capsys.readouterr().out
    assert rc == 1
    assert "OUT-OF-BOUNDS" in txt and "out of bounds  line" in txt


def test_check_reports_overhang(tmp, job, capsys):
    # job at the sheet's left edge: pod overhangs the sheet by ~140 - 0 mm
    rc = main(["check", str(job), "--machine", "pro", "--origin", "250", "800", "--overhang-allow", "50"])
    txt = capsys.readouterr().out
    assert "pod overhang   max 140 mm" in txt
    assert "overhang       line" in txt
    assert rc in (0, 1)


def test_simulate_smoke(tmp, job, pro_json, capsys):
    png = tmp / "sim.png"
    rc = main(["simulate", str(job), "--machine", str(pro_json), "--origin", "1400", "800", "--post",
               "--plot", str(png), "--max-seconds", "20", "--json", str(tmp / "sim.json")])
    assert rc == 0
    out = capsys.readouterr().out
    assert "raw" in out and "post" in out and "reduction" in out
    assert png.stat().st_size > 10000
    s = json.loads((tmp / "sim.json").read_text())
    assert s["post"]["mean"] < s["raw"]["mean"]


def test_workspace_and_calibrate_sim(tmp, capsys):
    png = tmp / "ws.png"
    assert main(["workspace", "--machine", "lite", "-o", str(png), "--step", "300"]) == 0
    s = json.loads(png.with_suffix(".json").read_text())
    assert 0.5 < s["coverage"] <= 1.0 and s["k_min_N_per_mm"]["min"] > 0
    assert main(["calibrate-sim", "--machine", "lite", "--trials", "2"]) == 0
    out = capsys.readouterr().out
    assert "shape error p95" in out and "ppm" in out


def test_module_entry_points(tmp):
    env_py = sys.executable
    for mod in ("opentether", "opentether.cli"):
        r = subprocess.run([env_py, "-m", mod, "tape", "--bl-br", "3000", "--br-tr", "1700", "--tr-tl", "3000",
                            "--tl-bl", "1700", "--bl-tr", str(np.hypot(3000, 1700))],
                           capture_output=True, text=True, cwd=REPO,
                           env={"PYTHONPATH": str(REPO / "src"), "PATH": "/usr/bin:/bin"})
        assert r.returncode == 0, r.stderr
        assert "tr:" in r.stdout and "3000.0" in r.stdout
