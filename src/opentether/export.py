"""Machine state file shared with the firmware.

`opentether_machine.json` is what the Klipper kinematics and extras read.
It holds the geometry from the TOML plus the calibration state (anchors,
offsets, drum scales) and the yaw map. The host tools rewrite it after a
calibration. Schema version 1:

{
  "schema": 1,
  "name": str, "variant": "pro" | "lite",
  "stock_thickness": mm,
  "exit_radius": mm, "wrap_min": rad, "wrap_max": rad,
  "EA": N, "internal_length": mm,
  "t_min": N, "t_max": N, "t_ref": N,
  "rows": [0,1,5] or [0,1,5,3,4],          # wrench rows controlled
  "winch": {"drum_radius", "groove_pitch", "fleet_distance",
            "fleet_center_turns", "gear_ratio", "full_steps", "microsteps",
            "capacity"},
  "lines": [ {"name", "corner", "level",
              "exit": [x, y, z],            # pod frame, z above foot plane
              "wrap": +-1, "arrival": rad,
              "anchor": [x, y, z],           # anchor frame, absolute z
              "offset": c_i, "scale": s_i} ... ],
  "anchors_xy": {"bl": [x, y], ...},
  "anchor_height_above_stock": {"lo": mm, "hi": mm},
  "yaw_map": {"x0","y0","dx","dy","nx","ny","psi_rad": [...]} | null,
  "calibration": {"rms_mm", "timestamp", "method", ...} | null
}
"""
from __future__ import annotations

import json
import time

import numpy as np

from .config import Machine, machine_from_dict
from .statics import default_rows


def machine_json(m: Machine, offsets=None, scales=None, yaw_map=None, calibration=None) -> dict:
    n = m.n
    offsets = np.full(n, m.internal_length) if offsets is None else np.asarray(offsets, float)
    scales = np.ones(n) if scales is None else np.asarray(scales, float)
    w = m.winch
    lines = []
    for i, t in enumerate(m.tethers):
        lines.append({
            "name": t.name, "corner": t.corner, "level": t.level,
            "exit": [float(t.exit_xy[0]), float(t.exit_xy[1]), float(t.exit_z)],
            "wrap": int(t.wrap), "arrival": float(t.arrival),
            "anchor": [float(v) for v in m.anchor_point(t)],
            "offset": float(offsets[i]), "scale": float(scales[i]),
        })
    return {
        "schema": 1,
        "name": m.name, "variant": m.variant,
        "stock_thickness": float(m.stock_thickness),
        "exit_radius": float(m.exit_radius),
        "wrap_min": float(m.wrap_min), "wrap_max": float(m.wrap_max),
        "EA": float(m.EA), "internal_length": float(m.internal_length),
        "t_min": float(m.t_min), "t_max": float(m.t_max), "t_ref": float(m.t_ref),
        "rows": list(default_rows(m)),
        "winch": {"drum_radius": w.drum_radius, "groove_pitch": w.groove_pitch,
                  "fleet_distance": w.fleet_distance, "fleet_center_turns": w.fleet_center_turns,
                  "gear_ratio": w.gear_ratio, "full_steps": w.full_steps,
                  "microsteps": w.microsteps, "capacity": w.capacity},
        "lines": lines,
        "anchors_xy": {k: [float(v[0]), float(v[1])] for k, v in m.anchors_xy.items()},
        "anchor_height_above_stock": dict(m.anchor_height_above_stock),
        "pod": {"mass_kg": m.mass, "size": [float(v) for v in m.pod_size],
                "feet": m.feet.tolist(), "cog": m.cog.tolist(),
                "friction": m.friction, "foot_type": m.foot_type,
                "inertia_z_kgm2": m.inertia_z},
        "anchor_stiffness": (None if not np.isfinite(m.anchor_stiffness) else float(m.anchor_stiffness)),
        "sheet_origin": [float(v) for v in m.sheet_origin],
        "sheet_size": [float(v) for v in m.sheet_size],
        "yaw_map": None if yaw_map is None else yaw_map.to_json(),
        "calibration": calibration,
    }


def write_machine_json(path, m: Machine, **kw):
    d = machine_json(m, **kw)
    with open(path, "w") as fh:
        json.dump(d, fh, indent=1)
    return d


def calibration_record(res, method="auto") -> dict:
    return {"rms_mm": res.rms_mm, "iterations": res.iterations, "converged": res.converged,
            "method": method, "timestamp": time.strftime("%Y-%m-%dT%H:%M:%S"),
            "anchor_sigma_mm": {k: [float(x) for x in v] for k, v in res.anchor_sigma.items()}}


def machine_from_json(d: dict):
    """Rebuild (Machine, offsets, scales, yaw_map) from a machine JSON dict."""
    import math

    from .config import Machine, Tether, Winch
    from .yawmap import YawMap

    w = d["winch"]
    winch = Winch(drum_radius=w["drum_radius"], groove_pitch=w["groove_pitch"],
                  turns=w["capacity"] / (2 * math.pi * w["drum_radius"]), dead_turns=0.0,
                  fleet_distance=w["fleet_distance"], fleet_center_turns=w["fleet_center_turns"],
                  gear_ratio=w["gear_ratio"], full_steps=w["full_steps"], microsteps=w["microsteps"])
    tethers = [Tether(name=l["name"], corner=l["corner"], level=l["level"],
                      exit_xy=np.array(l["exit"][:2], float), exit_z=float(l["exit"][2]),
                      wrap=int(l["wrap"]), arrival=float(l["arrival"])) for l in d["lines"]]
    pod = d.get("pod", {})
    friction = pod.get("friction", 0.18)
    m = Machine(
        name=d["name"], variant=d["variant"],
        pod_size=np.array(pod.get("size", [280.0, 280.0]), float),
        mass=pod.get("mass_kg", 8.0), inertia_z=pod.get("inertia_z_kgm2", 0.1), cog=np.array(pod.get("cog", [0, 0, 90.0]), float),
        feet=np.array(pod.get("feet", [[-118, -118], [118, -118], [118, 118], [-118, 118]]), float),
        foot_type=pod.get("foot_type", "skid"), friction_skid=friction, friction_ball=friction,
        EA=d["EA"], damping_ratio=0.03, t_min=d["t_min"], t_max=d["t_max"], t_ref=d["t_ref"],
        internal_length=d["internal_length"], winch=winch, exit_radius=d["exit_radius"],
        wrap_min=d["wrap_min"], wrap_max=d["wrap_max"],
        levels={t.level: t.exit_z for t in tethers},
        anchors_xy={k: np.array(v, float) for k, v in d["anchors_xy"].items()},
        sheet_origin=np.array(d.get("sheet_origin", [0.0, 0.0]), float),
        sheet_size=np.array(d.get("sheet_size", [0.0, 0.0]), float),
        tethers=tethers, stock_thickness=d["stock_thickness"],
        anchor_height_above_stock={k: float(v) for k, v in d["anchor_height_above_stock"].items()},
        source="json",
        anchor_stiffness=(math.inf if d.get("anchor_stiffness") is None else float(d["anchor_stiffness"])))
    offsets = np.array([l["offset"] for l in d["lines"]], float)
    scales = np.array([l["scale"] for l in d["lines"]], float)
    ym = YawMap.from_json(d["yaw_map"]) if d.get("yaw_map") else None
    return m, offsets, scales, ym


def load_machine_json(path):
    with open(path) as fh:
        return machine_from_json(json.load(fh))
