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


def _cal_data_two_levels(tmp, seed=7, nominal="pro", EA_rel=-0.2, k_post=300.0, t_ref_key=False):
    m = load_machine(nominal)
    rng = np.random.default_rng(seed)
    truth = perturbed_truth(m, rng)
    truth.machine.EA = m.EA * (1 + EA_rel)
    truth.machine.anchor_stiffness = k_post
    poses = plan_poses(m, 7, 4)
    q, T, _ = measure(truth, poses, rng, t_refs=[15, 45])
    tape = tape_from_anchors(truth.machine.anchors_xy, 1.0, rng)
    mfile = tmp / f"{nominal}_nominal2.machine.json"
    write_machine_json(mfile, m)
    data = {"schema": 1, "machine_file": mfile.name, "poses_guess": np.repeat(poses, 2, axis=0).tolist(),
            "q": q.tolist(), "T": T.tolist(), "tape": {f"{a}-{b}": v for (a, b), v in tape.items()}}
    if t_ref_key:
        data["t_ref"] = [15.0, 45.0] * len(poses)
    p = tmp / f"cal2_{nominal}_{seed}.json"
    p.write_text(json.dumps(data))
    return p, mfile, truth


@pytest.mark.parametrize("t_ref_key", [False, True])
def test_solve_cal_fits_ea_and_post_with_two_levels(tmp, capsys, t_ref_key):
    data, mfile, truth = _cal_data_two_levels(tmp, t_ref_key=t_ref_key)
    out = tmp / "cal2_out.machine.json"
    # default with two levels: EA fitted (it carries the post compliance too), posts rigid
    rc = main(["solve-cal", str(data), "-o", str(out), "--json", "--no-yaw-map"])
    s = json.loads(capsys.readouterr().out.strip().splitlines()[-1])
    assert rc == 0, s
    assert s["fit_ea"] and not s["fit_post"] and s["poses_with_two_levels"] >= 20
    d = json.loads(out.read_text())
    assert d["anchor_stiffness"] is None and d["EA"] < 0.95 * 45000.0
    m, *_ = load_machine_json(out)
    err = max(float(np.linalg.norm(m.anchors_xy[c] - truth.machine.anchors_xy[c])) for c in m.anchors_xy)
    assert err < 1.5
    # --fit-post: EA and post compliance separately
    rc = main(["solve-cal", str(data), "-o", str(out), "--json", "--no-yaw-map", "--fit-post"])
    s = json.loads(capsys.readouterr().out.strip().splitlines()[-1])
    assert rc == 0, s
    assert s["fit_ea"] and s["fit_post"]
    d = json.loads(out.read_text())
    # 36 kN true, 45 kN config; EA and post compliance partly trade off
    assert d["EA"] == pytest.approx(truth.machine.EA, rel=0.12)
    assert d["anchor_stiffness"] == pytest.approx(300.0, rel=0.5)
    assert d["calibration"]["fit_ea"] and d["calibration"]["EA_config_N"] == 45000.0
    m, *_ = load_machine_json(out)
    err = max(float(np.linalg.norm(m.anchors_xy[c] - truth.machine.anchors_xy[c])) for c in m.anchors_xy)
    assert err < 1.0
    # explicit --no-fit-*: EA kept, posts written as rigid (what the fit assumed)
    rc = main(["solve-cal", str(data), "-o", str(out), "--no-fit-ea", "--no-fit-post", "--no-yaw-map"])
    txt = capsys.readouterr().out
    # a deliberately mis-specified fit (EA 20 % off, soft posts, neither fitted)
    # may be rejected as poor (4) or not converge (3); both write nothing
    assert rc in (0, 3, 4)
    if rc == 0:
        d = json.loads(out.read_text())
        assert d["EA"] == 45000.0 and d["anchor_stiffness"] is None
    assert "not fitted" in txt


def test_solve_cal_single_level_does_not_fit_ea(tmp, capsys):
    data, mfile, truth = _cal_data(tmp, 3)
    out = tmp / "cal1_out.machine.json"
    assert main(["solve-cal", str(data), "-o", str(out), "--json", "--no-yaw-map"]) == 0
    s = json.loads(capsys.readouterr().out.strip().splitlines()[-1])
    assert not s["fit_ea"] and not s["fit_post"] and s["anchor_stiffness_N_per_mm"] is None
    assert json.loads(out.read_text())["EA"] == 45000.0


def test_solve_cal_runs_without_scipy(tmp):
    """CB1 image: numpy only. solve-cal must import and run, keep the old
    yaw map and warn."""
    data, mfile, truth = _cal_data(tmp, 3)
    m = load_machine("pro")
    from opentether.yawmap import zero_map
    write_machine_json(mfile, m, yaw_map=zero_map(m, 400.0))
    out = tmp / "noscipy.machine.json"
    code = (
        "import sys, importlib.abc\n"
        "class Block(importlib.abc.MetaPathFinder):\n"
        "    def find_spec(self, name, path, target=None):\n"
        "        if name == 'scipy' or name.startswith('scipy.'):\n"
        "            raise ImportError('blocked: ' + name)\n"
        "sys.meta_path.insert(0, Block())\n"
        "from opentether.cli import main\n"
        f"rc = main(['solve-cal', {str(data)!r}, '--machine', {str(mfile)!r}, '-o', {str(out)!r}])\n"
        "assert not any(k == 'scipy' or k.startswith('scipy.') for k in sys.modules)\n"
        "sys.exit(rc)\n")
    r = subprocess.run([sys.executable, "-c", code], capture_output=True, text=True, cwd=REPO,
                       env={"PYTHONPATH": str(REPO / "src"), "PATH": "/usr/bin:/bin"})
    assert r.returncode == 0, r.stdout + r.stderr
    assert "scipy not available" in r.stdout and "old yaw map kept" in r.stdout
    d = json.loads(out.read_text())
    assert d["yaw_map"] is not None and d["calibration"]["yaw_map"] == "old yaw map kept"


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
    # job starting on the sheet's left edge (sheet origin x = 400): the pod body
    # overhangs by its half width (140 mm), two feet leave the sheet -> NOT OK
    rc = main(["check", str(job), "--machine", "pro", "--origin", "400", "1000", "--overhang-allow", "50"])
    txt = capsys.readouterr().out
    assert "pod overhang   max 140 mm" in txt
    assert "overhang       line" in txt
    assert "SUPPORT LOST" in txt and "NOT OK" in txt
    assert rc == 1
    # 140 mm in from the edge the feet (118 mm out) stay on the sheet with 22 mm to spare
    rc = main(["check", str(job), "--machine", "pro", "--origin", "540", "1000"])
    txt = capsys.readouterr().out
    assert rc == 0, txt
    assert "SUPPORT LOST" not in txt
    # boards of the same thickness around the sheet carry the feet
    rc = main(["check", str(job), "--machine", "pro", "--origin", "400", "1000", "--support-extend", "200"])
    assert rc == 0, capsys.readouterr().out


def test_check_loaded_feasibility(tmp, capsys):
    """Near a post the lines hold the pod at rest but not against the
    expected friction + cutting load in the motion direction."""
    from opentether.config import load_machine
    from opentether.jobs import JobOptions, check_job

    m = load_machine("lite")
    job = "G21 G90\nM3\nG0 X0 Y0\nG0 Z5\nG1 Z-1 F300\nG1 X150 F1500\nG1 Y150\nG1 X0\nG1 Y0\nG0 Z5\nM5\n"
    found = None
    for x in np.arange(300.0, 900.0, 20.0):
        r0 = check_job(job, m, (x, x), JobOptions(loaded=False, support_extend=500))
        r1 = check_job(job, m, (x, x), JobOptions(support_extend=500))
        assert r1.min_margin_loaded_N is not None and r0.min_margin_loaded_N is None
        assert r1.min_margin_N <= r0.min_margin_N + 1e-9
        if r0.ok and not r1.ok:
            found = (x, r1)
            break
    assert found is not None
    x, r1 = found
    assert r1.out_of_bounds and r1.min_margin_zero_load_N >= 0 > r1.min_margin_loaded_N
    assert any("cannot hold the expected load" in w for w in r1.warnings)
    # skids (mu 0.18) need more capacity than ball feet at the same place
    rs = check_job(job, m, (x + 200, x + 200), JobOptions(mu=0.18, support_extend=500))
    rb = check_job(job, m, (x + 200, x + 200), JobOptions(support_extend=500))
    assert rs.min_margin_loaded_N < rb.min_margin_loaded_N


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
