"""Machine definition loaded from a TOML file (see config/machines/*.toml)."""
from __future__ import annotations

import copy
import math
try:
    import tomllib                     # Python >= 3.11
except ModuleNotFoundError:            # Python 3.9/3.10 (BTT CB1 image)
    from ._compat import ensure_tomllib
    ensure_tomllib()
    import tomllib
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

CORNERS = ("bl", "br", "tr", "tl")
REPO_ROOT = Path(__file__).resolve().parents[2]
MACHINE_DIR = REPO_ROOT / "config" / "machines"


@dataclass
class Tether:
    name: str
    corner: str
    level: str
    exit_xy: np.ndarray          # exit-pulley centre, pod frame (2,)
    exit_z: float                # exit height above the foot plane
    wrap: int                    # +1 CCW, -1 CW
    arrival: float               # radians, pod frame


@dataclass
class Winch:
    drum_radius: float
    groove_pitch: float
    turns: float
    dead_turns: float
    fleet_distance: float
    fleet_center_turns: float
    gear_ratio: float
    full_steps: int
    microsteps: int

    @property
    def capacity(self) -> float:
        return 2 * math.pi * self.drum_radius * self.turns

    @property
    def mm_per_microstep(self) -> float:
        return 2 * math.pi * self.drum_radius / (self.gear_ratio * self.full_steps * self.microsteps)


@dataclass
class Machine:
    name: str
    variant: str
    pod_size: np.ndarray
    mass: float
    inertia_z: float
    cog: np.ndarray
    feet: np.ndarray
    foot_type: str
    friction_skid: float
    friction_ball: float
    EA: float
    damping_ratio: float
    t_min: float
    t_max: float
    t_ref: float
    internal_length: float
    winch: Winch
    exit_radius: float
    wrap_min: float
    wrap_max: float
    levels: dict
    anchors_xy: dict             # corner -> (2,)
    sheet_origin: np.ndarray
    sheet_size: np.ndarray
    tethers: list
    stock_thickness: float
    anchor_height_above_stock: dict
    source: str = ""
    extra: dict = field(default_factory=dict)
    anchor_stiffness: float = math.inf   # N/mm per post in xy (inf = rigid)

    # ----------------------------------------------------------------- helpers
    @property
    def n(self) -> int:
        return len(self.tethers)

    @property
    def names(self) -> list:
        return [t.name for t in self.tethers]

    @property
    def friction(self) -> float:
        return self.friction_ball if self.foot_type == "ball" else self.friction_skid

    @property
    def weight(self) -> float:
        return self.mass * 9.81

    def anchor_point(self, t: Tether) -> np.ndarray:
        """3D attachment point of a tether on its post (anchor frame)."""
        xy = self.anchors_xy[t.corner]
        z = self.stock_thickness + self.anchor_height_above_stock[t.level]
        return np.array([xy[0], xy[1], z], dtype=float)

    def anchor_array(self) -> np.ndarray:
        return np.array([self.anchor_point(t) for t in self.tethers])

    def with_anchors(self, anchors_xy: dict) -> "Machine":
        m = copy.deepcopy(self)
        m.anchors_xy = {k: np.asarray(v, dtype=float) for k, v in anchors_xy.items()}
        return m

    def copy(self, **changes) -> "Machine":
        m = copy.deepcopy(self)
        for k, v in changes.items():
            setattr(m, k, v)
        return m

    def sheet_to_anchor(self, xy) -> np.ndarray:
        return np.asarray(xy, dtype=float) + self.sheet_origin

    def sheet_center(self) -> np.ndarray:
        return self.sheet_origin + self.sheet_size / 2


def _arr(v) -> np.ndarray:
    return np.asarray(v, dtype=float)


def load_machine(path_or_name: str | Path) -> Machine:
    p = Path(path_or_name)
    if not p.exists():
        p = MACHINE_DIR / f"{path_or_name}.toml"
    with open(p, "rb") as fh:
        d = tomllib.load(fh)
    return machine_from_dict(d, source=str(p))


def machine_from_dict(d: dict, source: str = "") -> Machine:
    levels = {k: float(v) for k, v in d["levels"].items()}
    tethers = []
    for t in d["tethers"]:
        tethers.append(
            Tether(
                name=t["name"],
                corner=t["corner"],
                level=t["level"],
                exit_xy=_arr(t["exit"]),
                exit_z=levels[t["level"]],
                wrap=int(t["wrap"]),
                arrival=math.radians(t["arrival_deg"]),
            )
        )
    w = d["winch"]
    winch = Winch(
        drum_radius=w["drum_radius_mm"],
        groove_pitch=w["groove_pitch_mm"],
        turns=w["turns"],
        dead_turns=w["dead_turns"],
        fleet_distance=w["fleet_distance_mm"],
        fleet_center_turns=w["fleet_center_turns"],
        gear_ratio=w["gear_ratio"],
        full_steps=int(w["full_steps"]),
        microsteps=int(w["microsteps"]),
    )
    pod, tet, ex, an, job = d["pod"], d["tether"], d["exit"], d["anchors"], d["job"]
    return Machine(
        name=d["machine"]["name"],
        variant=d["machine"]["variant"],
        pod_size=_arr(pod["size"]),
        mass=pod["mass_kg"],
        inertia_z=pod["inertia_z_kgm2"],
        cog=_arr(pod["cog"]),
        feet=_arr(pod["feet"]),
        foot_type=pod["foot_type"],
        friction_skid=pod["friction_skid"],
        friction_ball=pod["friction_ball"],
        EA=tet["EA_N"],
        damping_ratio=tet["damping_ratio"],
        t_min=tet["t_min_N"],
        t_max=tet["t_max_N"],
        t_ref=tet["t_ref_N"],
        internal_length=tet["internal_length_mm"],
        winch=winch,
        exit_radius=ex["radius_mm"],
        wrap_min=math.radians(ex["wrap_min_deg"]),
        wrap_max=math.radians(ex["wrap_max_deg"]),
        levels=levels,
        anchors_xy={c: _arr(an[c]) for c in CORNERS},
        sheet_origin=_arr(an["sheet_origin"]),
        sheet_size=_arr(an["sheet_size"]),
        tethers=tethers,
        stock_thickness=job["stock_thickness_mm"],
        anchor_height_above_stock={k: float(v) for k, v in job["anchor_height_above_stock"].items()},
        source=source,
        anchor_stiffness=float(d.get("posts", {}).get("stiffness_N_per_mm", math.inf)),
    )
