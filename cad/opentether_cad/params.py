"""Parameters for the OpenTether v0.1 CAD.

Kinematic geometry is READ from config/machines/<variant>.toml (single source
of truth). Everything else here is either a hardware dimension table or a
layout dimension derived from the TOML values. Units: mm.
"""
from __future__ import annotations

import math
import sys
import tomllib
from dataclasses import dataclass, field
from functools import lru_cache
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
CAD_DIR = REPO / "cad"
BUILD_DIR = CAD_DIR / "build"
IMG_DIR = REPO / "docs" / "images"
SRC = REPO / "src"
if str(SRC) not in sys.path:
    sys.path.insert(0, str(SRC))

# --------------------------------------------------------------------------
# Hardware dimension tables
# --------------------------------------------------------------------------
NEMA17 = dict(size=42.3, length=48.0, hole_pitch=31.0, hole="M3", boss_d=22.0,
              boss_h=2.0, shaft_d=5.0, shaft_flat=0.5, shaft_len=24.0, mass=0.36)
B608 = dict(od=22.0, id=8.0, w=7.0, mass=0.012)
B625 = dict(od=16.0, id=5.0, w=5.0, mass=0.005)
LM8UU = dict(od=15.0, id=8.0, l=24.0, mass=0.016)
T8NUT = dict(flange_d=22.0, flange_t=3.5, body_d=10.2, body_l=15.0,
             hole_pcd=16.0, hole_d=3.4, lead=8.0, screw_d=8.0, mass=0.03)
LOAD_CELL = dict(l=80.0, w=12.7, h=12.7, hole_m5=5.0, hole_m4=4.0,
                 hole_from_end=(5.0, 20.0), capacity_kg=5.0, mass=0.03)
ROUTER = dict(name="Makita RT0701C", clamp_d=65.0, body_l=200.0, cap_d=78.0,
              nose_d=42.0, nose_l=30.0, collet_d=22.0, mass=1.40,
              adapters=(69.0, 52.0))
BTU25 = dict(ball_d=25.0, flange_d=38.0, body_d=32.0, h=33.0, stud="M8", mass=0.07)
POST_ROD = dict(d=12.0, l=220.0, mass=0.195)
EXTRUSION = dict(size=20.0, slot=6.2, mass_per_m=0.5)
Z_ROD = dict(d=8.0, l=200.0, mass=0.079)
MAGNET = dict(d=10.0, t=3.0)
LINE_D = 1.5

# Screw clearance / insert holes (spec: holes +0.2, inserts M3 4.2, M4 5.6)
CLR = {"M3": 3.4, "M4": 4.5, "M5": 5.5, "M8": 8.4}
INSERT = {"M3": 4.2, "M4": 5.6, "M5": 6.4}
HEAD = {"M3": (6.0, 3.2), "M4": (7.5, 4.2), "M5": (9.0, 5.2)}   # cbore d, depth
NUT = {"M3": 6.4, "M4": 7.9, "M5": 8.9, "M8": 13.2}            # across corners
SLIDE = 0.3
PRESS = -0.05

# Masses of misc. hardware (kg) used by the as-modeled estimate
HW_MASS = dict(gear_pinion_steel=0.01, m5_bolt=0.006, m4_bolt=0.004, m3_bolt=0.002,
               m8_axle=0.045, t8_screw=0.08, coupler=0.02, electronics=0.35,
               fan=0.02, wiring=0.15, line_per_m=0.0015, skid=0.004,
               microswitch=0.005, extrusion_m=0.5, inserts=0.0005)

PETG_DENSITY = 1.27      # g/cm3
FILL_FACTOR = 0.40       # effective solid fraction (walls + 30 % infill)
BED = (220.0, 220.0, 250.0)


@dataclass
class Params:
    variant: str
    toml: dict
    machine: object = None
    # derived values filled in __post_init__
    d: dict = field(default_factory=dict)

    def __getattr__(self, item):
        d = self.__dict__.get("d")
        if d is not None and item in d:
            return d[item]
        raise AttributeError(item)


def _derive(t: dict) -> dict:
    """All layout dimensions, derived from the TOML where they matter."""
    pod = t["pod"]
    w = t["winch"]
    ex = t["exit"]
    lv = t["levels"]
    tethers = t["tethers"]
    d: dict = {}
    d["pod_size"] = tuple(pod["size"])
    d["half"] = pod["size"][0] / 2.0                       # 140
    d["feet"] = [tuple(f) for f in pod["feet"]]
    d["foot_type"] = pod["foot_type"]
    d["levels"] = {k: float(v) for k, v in lv.items()}
    d["decks"] = sorted(d["levels"], key=lambda k: d["levels"][k])   # ["lo", "hi"]
    d["tethers"] = tethers
    d["exit_r"] = float(ex["radius_mm"])                   # line-centre radius 8
    d["wrap_min"] = float(ex["wrap_min_deg"])
    d["wrap_max"] = float(ex["wrap_max_deg"])
    # BL reference exit pulley (all others are mirror images)
    bl = next(tt for tt in tethers if tt["corner"] == "bl")
    d["exit_xy"] = (abs(bl["exit"][0]), abs(bl["exit"][1]))            # (132, 132)
    d["run_y"] = d["exit_xy"][1] - d["exit_r"]                         # 124
    # Winch
    d["drum_r_line"] = float(w["drum_radius_mm"])                     # 20.75
    d["drum_root_r"] = d["drum_r_line"] - LINE_D / 2                   # 20.0
    d["pitch"] = float(w["groove_pitch_mm"])
    d["turns"] = float(w["turns"])
    d["dead_turns"] = float(w["dead_turns"])
    d["fleet"] = float(w["fleet_distance_mm"])
    d["fleet_center_turns"] = float(w["fleet_center_turns"])
    d["gear_ratio"] = float(w["gear_ratio"])
    d["groove_len"] = d["pitch"] * (d["turns"] + d["dead_turns"])      # 56
    d["flange_r"] = d["drum_root_r"] + 4.0
    d["flange_t"] = 3.0
    # Gears (m1.0, 12T:60T from gear_ratio)
    d["gear_m"] = 1.0
    d["pinion_z"] = 12
    d["gear_z"] = int(round(d["pinion_z"] * d["gear_ratio"]))         # 60
    d["gear_face"] = 20.0
    d["centre_dist"] = d["gear_m"] * (d["pinion_z"] + d["gear_z"]) / 2  # 36
    d["motor_angle"] = 210.0          # deg in the xz plane of the BL module
    # Fairlead: fleet distance from the drum departure point
    d["fair_x"] = d["exit_xy"][0] - 14.0                                # 118
    d["fair_gap"] = 2.0
    d["fair_roller_r"] = B625["od"] / 2
    d["drum_x"] = d["fair_x"] - d["fleet"]                              # 33 (BL: x=-33)
    # Fleet: groove position so that departure y = run_y at fleet_center_turns
    # Departure y (BL, positive = outward): y(n) = run_y + p*(n_c - n)... centred
    # anchor (dead turns) at the inner end, fully-wound departure at the outer end.
    # departure |y| at n paid-out turns = run_y + p*(n_c - n) -> run_y at n = n_c.
    d["dep_y_wound"] = d["run_y"] + d["pitch"] * d["fleet_center_turns"]           # 150
    d["dep_y_full"] = d["run_y"] - d["pitch"] * (d["turns"] - d["fleet_center_turns"])  # 98
    d["groove_outer_y"] = d["dep_y_wound"] + d["pitch"] / 2                         # 151
    d["groove_inner_y"] = d["groove_outer_y"] - d["groove_len"]                     # 95
    # Three-roller tension sensor
    d["sr_line_r"] = 10.75            # sleeve OD 20 + half line
    d["sr_sleeve_r"] = 10.0
    d["sr_L"] = 18.0                  # roller spacing (half span)
    d["sr_defl"] = 10.0               # deg each side
    d["sr_x1"] = 54.0                 # first fixed roller (|x|), from drum clearance
    d["sr_xc"] = d["sr_x1"] + d["sr_L"]
    d["sr_x3"] = d["sr_x1"] + 2 * d["sr_L"]
    r, L, a = d["sr_line_r"], d["sr_L"], math.radians(d["sr_defl"])
    d["sr_zc_off"] = 2 * r / math.cos(a) - r - L * math.tan(a)        # centre roller z - z0
    d["sr_len"] = 58.0
    # Y stack (BL, |y| ranges written (outer, inner))
    d["wall_t"] = 5.0
    go, gi = d["groove_outer_y"], d["groove_inner_y"]
    d["y_flange_out"] = (go + d["flange_t"], go)                        # 154..151
    d["y_flange_in"] = (gi, gi - d["flange_t"])                         # 95..92
    d["y_gear"] = (gi - d["flange_t"], gi - d["flange_t"] - d["gear_face"])   # 92..72
    d["y_pinion_hub"] = (d["y_gear"][1], d["y_gear"][1] - 4.0)          # 72..68
    d["y_inner_wall"] = (d["y_gear"][1] - 4.5, d["y_gear"][1] - 4.5 - d["wall_t"])  # 67.5..62.5
    d["y_outer_wall"] = (go + d["flange_t"] + 1.0 + d["wall_t"], go + d["flange_t"] + 1.0)  # 160..155
    d["y_rollers"] = (d["y_outer_wall"][1] - 1.5, d["y_outer_wall"][1] - 1.5 - d["sr_len"])  # 153.5..95.5
    d["y_cell"] = (go - 1.0, go - 1.0 - LOAD_CELL["l"])                 # 150..70
    d["pod_half_y"] = d["y_outer_wall"][0]
    d["deck_lo"] = -28.0              # deck layer bottom rel. z0
    d["deck_hi"] = 52.0               # deck layer top rel. z0
    d["end_wall_x"] = (108.0, 102.0)
    # Base / feet
    d["foot_z"] = 0.0
    d["base_z"] = (8.0, 20.0)
    d["base_opening"] = 110.0
    d["corner_relief"] = 124.0 - 6.0
    # Z axis
    d["z_rod_x"] = 60.0
    d["z_screw_xy"] = (-92.0, 0.0)
    d["z_travel"] = 50.0
    d["carriage_h"] = 52.0
    d["carriage_z0"] = 76.0
    d["z_top_z"] = (192.0, 200.0)
    d["router_d"] = ROUTER["clamp_d"]
    d["router_bottom_z0"] = 55.0      # router housing bottom at stroke 0
    d["z_rod_bottom"] = d["base_z"][1] + 2.0
    d["z_rod_top"] = d["z_top_z"][0] - 2.0
    d["stroke_zero"] = 25.0           # stroke at which the tool tip / laser focus is on the stock (Z = 0)
    # Posts
    d["post_offset"] = 250.0
    d["anchors"] = {c: tuple(t["anchors"][c]) for c in ("bl", "br", "tr", "tl")}
    d["sheet_origin"] = tuple(t["anchors"]["sheet_origin"])
    d["sheet_size"] = tuple(t["anchors"]["sheet_size"])
    d["stock_t"] = float(t["job"]["stock_thickness_mm"])
    d["anchor_h"] = {k: float(v) for k, v in t["job"]["anchor_height_above_stock"].items()}
    d["internal_length_toml"] = float(t["tether"]["internal_length_mm"])
    d["mass_toml"] = float(pod["mass_kg"])
    return d


@lru_cache(maxsize=4)
def load(variant: str = "pro") -> Params:
    path = REPO / "config" / "machines" / f"{variant}.toml"
    with open(path, "rb") as fh:
        t = tomllib.load(fh)
    p = Params(variant=variant, toml=t)
    p.d = _derive(t)
    try:
        from opentether.config import load_machine
        p.machine = load_machine(path)
    except Exception:  # pragma: no cover - CAD still works without the core
        p.machine = None
    return p
