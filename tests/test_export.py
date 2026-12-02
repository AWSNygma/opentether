import numpy as np

from opentether import kinematics as K
from opentether.config import load_machine
from opentether.export import machine_from_json, machine_json
from opentether.yawmap import build_yaw_map


def test_json_roundtrip_preserves_kinematics():
    for name in ["pro", "lite"]:
        m = load_machine(name)
        ym = build_yaw_map(m, step=200)
        d = machine_json(m, offsets=np.arange(m.n) + 300.0, scales=np.full(m.n, 1.001), yaw_map=ym)
        m2, off, sc, ym2 = machine_from_json(d)
        for pose in [(1470, 860, 0.0), (700, 500, 0.01)]:
            assert np.allclose(K.path_lengths(m, pose), K.path_lengths(m2, pose), atol=1e-9)
        assert np.allclose(off, np.arange(m.n) + 300.0)
        assert np.allclose(sc, 1.001)
        assert abs(ym(1000, 700) - ym2(1000, 700)) < 1e-6
        assert np.isclose(K.drum_payout(m, 50.0), K.drum_payout(m2, 50.0))
