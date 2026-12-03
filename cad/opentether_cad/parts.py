"""Part registry: every printable part with its builder, quantities per
variant, material, print orientation, hardware, and assembly placements."""
from __future__ import annotations

from dataclasses import dataclass, field
from typing import Callable

import cadquery as cq

from . import params as P
from . import winch as W, frame as F, zaxis as Z, covers as C, posts as S, tools as T
from .common import mirror_x, mirror_y, rot180, place_corner

CORNERS = ("bl", "br", "tr", "tl")
LEFT_CORNERS = ("tr", "bl")      # left-hand variant (modelled at TR)
RIGHT_CORNERS = ("br", "tl")


@dataclass
class Part:
    name: str
    build: Callable            # (p, fast) -> Workplane in its model pose
    qty: Callable              # (p) -> int
    group: str                 # pod | winch | zaxis | posts | tools | alt
    material: str = "PETG"
    orient: str = ""
    hardware: str = ""
    place: Callable = None     # (p, w) -> list of Workplane instances in the pod frame
    in_pod: bool = True        # counts toward the pod mass
    note: str = ""


def n_decks(p):
    return len(p.decks)


def deck_dz(p):
    lo = p.levels[p.decks[0]]
    return [p.levels[d] - lo for d in p.decks]


# ---------------------------------------------------------------- placements
def _winch_place(variant):
    corners = LEFT_CORNERS if variant == "l" else RIGHT_CORNERS

    def f(p, w):
        base = w                                         # right part is built in its BR pose
        out = []
        for dz in deck_dz(p):
            for c in corners:
                if variant == "l":
                    g = place_corner(w, c)
                else:
                    g = base if c == "br" else rot180(base)
                out.append(g.translate((0, 0, dz)))
        return out
    return f


def _sym_place_all_corners(per_deck=True):
    def f(p, w):
        out = []
        dzs = deck_dz(p) if per_deck else [0.0]
        for dz in dzs:
            for c in CORNERS:
                out.append(place_corner(w, c).translate((0, 0, dz)))
        return out
    return f


def _deck_frame_place(variant, lower):
    def f(p, w):
        if not lower and len(p.decks) < 2 and False:
            return []
        dz = 0.0 if lower else 80.0 if len(p.decks) < 2 else deck_dz(p)[1]
        out = []
        corners = LEFT_CORNERS if variant == "l" else RIGHT_CORNERS
        for c in corners:
            if variant == "l":
                out.append(place_corner(w, c).translate((0, 0, dz)))
            else:
                out.append((w if c == "br" else rot180(w)).translate((0, 0, dz)))
        return out
    return f


def _once(p, w):
    return [w]


def _mirror_x_pair(p, w):
    return [w, mirror_x(w)]


def _rot_pair(p, w):
    return [w, rot180(w)]


def _keys(p, w):
    return [w.translate((0, 112, 0)), w.translate((0, -112, 0)),
            w.rotate((0, 0, 0), (0, 0, 1), 90).translate((131, 0, 0)),
            w.rotate((0, 0, 0), (0, 0, 1), 90).translate((-131, 0, 0))]


def _carriage_place(p, w):
    return [w]


def upper_dz(p):
    return 80.0 if len(p.decks) < 2 else deck_dz(p)[1]


# ---------------------------------------------------------------- registry
def registry(p) -> list[Part]:
    nd = n_decks(p)
    nl = len(p.tethers)
    per_side = 2 * nd
    R = []
    add = R.append
    # ---- base / feet
    add(Part("base_plate_tr", lambda p, f: F.base_plate_quadrant(p), lambda p: 1, "pod",
             orient="flat (z 8 face down)", hardware="M4 inserts x9, 2 butterfly keys",
             place=_once))
    add(Part("base_plate_br", lambda p, f: mirror_y(F.base_plate_quadrant(p)), lambda p: 1, "pod",
             orient="flat", hardware="mirror of base_plate_tr", place=_once))
    add(Part("base_plate_tl", lambda p, f: mirror_x(F.base_plate_quadrant_left(p)), lambda p: 1, "pod",
             orient="flat", hardware="M4 inserts, Z-screw holder inserts", place=_once))
    add(Part("base_plate_bl", lambda p, f: rot180(F.base_plate_quadrant_left(p)), lambda p: 1, "pod",
             orient="flat", hardware="rotated copy of the TL geometry, mirrored", place=_once))
    add(Part("base_key", lambda p, f: F.base_key(p), lambda p: 4, "pod", orient="flat",
             hardware="2x M4x12 + inserts in the plate", place=_keys))
    add(Part("foot_socket", lambda p, f: F.foot_socket(p), lambda p: 4, "pod", orient="spigot up",
             hardware="3x M4x10 countersunk, 1 M4 insert", place=_sym_place_all_corners(False)))
    add(Part("skid_puck", lambda p, f: F.skid_puck(p), lambda p: 4 if p.foot_type == "skid" else 0, "pod",
             material="PETG + UHMW tape", orient="tape face down", hardware="M4x12 + UHMW/PTFE tape 37 mm",
             place=_sym_place_all_corners(False)))
    add(Part("btu_adapter", lambda p, f: F.btu_adapter(p), lambda p: 4 if p.foot_type == "ball" else 0, "alt",
             orient="flat", hardware="25 mm ball transfer unit M8 stud, M8 nut, 3x M4x20",
             place=_sym_place_all_corners(False), note="ball-transfer option (foot_type = ball)"))
    # ---- deck frames
    for lv, lower in (("lower", True), ("upper", False)):
        for v in ("l", "r"):
            b = (lambda lower: (lambda p, f: F.deck_frame(p, lower)))(lower)
            if v == "r":
                b = (lambda lower: (lambda p, f: mirror_y(F.deck_frame(p, lower))))(lower)
            add(Part(f"deck_frame_{lv}_{v}", b, lambda p: 2, "pod",
                     orient="outer wall face down", hardware="M4 inserts, M4 nuts, M4 tie rods",
                     place=_deck_frame_place(v, lower),
                     note="" if (lower or nd > 1) else "Lite: structural spacer, upgrade path to Pro"))
    # ---- winch module
    for v in ("l", "r"):
        side = "left" if v == "l" else "right"
        mk = (lambda fn, v: (lambda p, f: fn(p, f) if v == "l" else mirror_y(fn(p, f))))
        add(Part(f"winch_drum_{v}", mk(lambda p, f: W.drum(p, fast=f), v), lambda p: per_side, "winch",
                 orient="axis vertical, pulley end down", hardware="2x 608, 4x M3 insert, M3 set screw (anchor)",
                 place=_winch_place(v), note=f"{side}-hand helix"))
        add(Part(f"winch_motor_mount_{v}", mk(lambda p, f: W.motor_mount(p), v), lambda p: per_side, "winch",
                 orient="plate flat, flanges up", hardware="NEMA17 + GT2 16T pulley, 4x M3x8 + washers (tension slot), 5x M4x10",
                 place=_winch_place(v)))
        add(Part(f"exit_block_{v}", mk(lambda p, f: W.exit_block(p), v), lambda p: per_side, "winch",
                 orient="mounting face (x=108) down", hardware="2x 625 + 5 mm pin (pulley); fairlead 2x 625 on M5x30 + 2x MR63 on M3x30; 4x M4 inserts",
                 place=_winch_place(v)))
    add(Part("winch_pulley96", lambda p, f: W.pulley96(p, f), lambda p: 4 * nd, "winch", material="PETG/PA",
             orient="flange down (drum side down)",
             hardware="GT2 96T for 9 mm belt; 7 mm hex bore on the REX shaft, M3 insert + M3x6 set screw",
             place=None, note=f"6:1 with a stock GT2 16T motor pulley, {p.belt_len:.0f} mm closed belt"))
    R[-1].place = _sym_winch(None)
    add(Part("winch_axle_spacer", lambda p, f: W.axle_spacer_inner(p), lambda p: 0, "alt", orient="upright",
             hardware="8 mm REX shaft spacer (optional; shaft collars normally set the drum home)", place=None))
    R[-1].place = _sym_winch(None)
    add(Part("winch_follower", lambda p, f: W.follower(p), lambda p: 4 * nd, "winch", material="PTFE or PETG",
             orient="upright", hardware="2x M3 to the sensor bracket; rides in the empty groove", place=None))
    R[-1].place = _sym_winch(None)
    add(Part("sensor_roller_fixed", lambda p, f: W.roller_sleeve(p, "fixed"), lambda p: 8 * nd, "winch", orient="upright",
             hardware="2x 625, M5x70 shoulder bolt", place=None))
    R[-1].place = _roller_place
    add(Part("sensor_roller_centre", lambda p, f: W.roller_sleeve(p, "centre"), lambda p: 4 * nd, "winch", orient="upright",
             hardware="2x 625, M5x65 bolt + nyloc", place=None))
    R[-1].place = _sym_winch(None)
    add(Part("sensor_bracket", lambda p, f: W.sensor_bracket(p), lambda p: 4 * nd, "winch", orient="base beam down",
             hardware="2x M5 insert, 2x M4x12", place=None))
    R[-1].place = _sym_winch(None)
    add(Part("load_cell_mount", lambda p, f: W.load_cell_mount(p), lambda p: 4 * nd, "winch", orient="flange down",
             hardware="5 kg bar load cell, 2x M5x20, 4x M4 inserts", place=None))
    R[-1].place = _sym_winch(None)
    add(Part("sensor_yoke", lambda p, f: W.sensor_yoke(p), lambda p: 4 * nd, "winch", orient="beam top down",
             hardware="2x M4x12 into the load cell", place=None))
    R[-1].place = _sym_winch(None)
    add(Part("exit_pulley", lambda p, f: W.exit_pulley(p), lambda p: 4 * nd, "winch", orient="flat",
             hardware="5 mm steel pin 23 mm (press)", place=None))
    R[-1].place = _sym_winch(None)
    # ---- Z axis
    add(Part("z_carriage", lambda p, f: Z.carriage(p), lambda p: 1, "zaxis", orient="flat (bottom down)",
             hardware="4x LM8UU, T8 nut + 4x M3x10, 2x M5x30 clamp, M3 inserts", place=_once,
             note=f"router clamp {P.ROUTER['clamp_d']:.0f} mm"))
    add(Part("z_carriage_d69", lambda p, f: Z.carriage(p, 69.0), lambda p: 0, "alt", orient="flat",
             hardware="as z_carriage", place=None, in_pod=False, note="DeWalt DWP611 (69 mm) variant"))
    add(Part("router_adapter_52", lambda p, f: Z.router_adapter(p, 52.0), lambda p: 0, "alt", orient="lip down",
             hardware="-", place=None, in_pod=False, note="52 mm spindle in the 65 mm clamp (optional)"))
    add(Part("z_rod_holder", lambda p, f: Z.rod_holder_bottom(p), lambda p: 2, "zaxis", orient="flat",
             hardware="4x M4x16, M3x16 pinch", place=_mirror_x_pair))
    add(Part("z_screw_holder", lambda p, f: Z.screw_bearing_holder(p), lambda p: 1, "zaxis", orient="flat",
             hardware="608, 4x M4x12", place=_once))
    add(Part("z_top_plate_l", lambda p, f: Z.top_plate_half(p, "left"), lambda p: 1, "zaxis", orient="top face down",
             hardware="NEMA17 (Z) + 4x M3x10, 5-8 coupler, M3 rod pinch", place=_once))
    add(Part("z_top_plate_r", lambda p, f: Z.top_plate_half(p, "right"), lambda p: 1, "zaxis", orient="top face down",
             hardware="microswitch + 2x M2x12 (end stop), M3 rod pinch", place=_once))
    # ---- covers, dust
    add(Part("dust_shoe", lambda p, f: C.dust_shoe(p), lambda p: 1, "pod", orient="flange down",
             hardware="8x magnet 10x3, brush strip 2.5 mm", place=_once))
    add(Part("dust_elbow", lambda p, f: C.dust_elbow(p), lambda p: 1, "pod", orient="spigot up, supports in bend",
             hardware="1.5 in (38 mm) hose", place=_once))
    add(Part("bay_cover_l", lambda p, f: C.bay_cover(p, "left"), lambda p: 1, "pod", orient="outer face down",
             hardware="40 mm fan + 4x M3x16, 12x M4x10", place=_once))
    add(Part("bay_cover_r", lambda p, f: C.bay_cover(p, "right"), lambda p: 1, "pod", orient="outer face down",
             hardware="12x M4x10", place=_once))
    add(Part("connector_panel_l", lambda p, f: C.connector_panel(p, "left"), lambda p: 1, "pod", orient="face down",
             hardware="22 mm latching E-stop, 24 V DC input, USB-C, CAN GX12, 4x M3x8", place=_once))
    add(Part("connector_panel_r", lambda p, f: C.connector_panel(p, "right"), lambda p: 1, "pod", orient="face down",
             hardware="load-cell harness GX12, spare, 4x M3x8", place=_once))
    add(Part("drum_bay_cover", lambda p, f: C.drum_bay_cover(p), lambda p: 2, "pod", orient="top face down",
             hardware="M4 nuts on the tie rods", place=_rot_pair))
    add(Part("handle_upright", lambda p, f: C.handle_upright(p), lambda p: 2, "pod", orient="on its side",
             hardware="2x M4x12, 1 M4 insert", place=_rot_pair))
    add(Part("handle_grip", lambda p, f: C.handle_grip(p), lambda p: 1, "pod", orient="flat face down",
             hardware="2x M4x30", place=_once))
    # ---- post kit (braced truss; not part of the pod)
    lv = len(p.decks)
    add(Part("post_corner_bracket", lambda p, f: S.corner_bracket(p), lambda p: 4, "posts", orient="hub up",
             hardware="mast foot socket + 3 strut lugs; 2x M6 table screws", in_pod=False,
             note="base bracket, clamps the table/spoilboard corner"))
    add(Part("post_socket", lambda p, f: S.post_socket(p), lambda p: 4, "posts", orient="hub down",
             hardware="25 mm steel tube mast + 3x 2020 strut; M4 pinch", in_pod=False,
             note="apex gusset at the mast top"))
    add(Part("strut_foot", lambda p, f: S.strut_foot(p), lambda p: 12, "posts", orient="pad down",
             hardware="2020 strut end + M5 to the table", in_pod=False, note="3 per post"))
    add(Part("post_collar", lambda p, f: S.split_collar(p), lambda p: 4 * 2 * lv, "posts", orient="flat",
             hardware="M4 thumbscrew + nut (clamps the 25 mm mast)", in_pod=False))
    add(Part("swivel_ring", lambda p, f: S.swivel_ring(p), lambda p: 4 * lv, "posts", orient="flat", in_pod=False))
    add(Part("line_terminal", lambda p, f: S.line_terminal(p), lambda p: nl, "posts", orient="cone up",
             hardware="1.5 mm UHMWPE line (knot)", in_pod=False))
    for t in (6, 9, 12, 15, 18, 25):
        add(Part(f"height_gauge_{t}", (lambda t: (lambda p, f: S.height_gauge(p, t)))(t), lambda p: 4, "posts",
                 material="PLA", orient="flat", in_pod=False, note=f"stock {t} mm"))
    if lv > 1:
        add(Part("deck_spacer_gauge", lambda p, f: S.deck_spacer(p), lambda p: 4, "posts", material="PLA",
                 orient="flat", in_pod=False, note="sets hi ring (hi - lo) above lo ring"))
    # ---- tools
    add(Part("pen_plug", lambda p, f: T.pen_plug(p), lambda p: 1, "tools", orient="lip down", in_pod=False,
             hardware="3x M3 inserts"))
    add(Part("pen_carrier", lambda p, f: T.pen_carrier(p), lambda p: 1, "tools", orient="upright", in_pod=False,
             hardware="M3 thumbscrew + insert, compression spring 12x40"))
    add(Part("pen_cap", lambda p, f: T.pen_cap(p), lambda p: 1, "tools", orient="flat", in_pod=False,
             hardware="3x M3x8"))
    add(Part("laser_plug", lambda p, f: T.laser_plug(p), lambda p: 1, "tools", orient="lip down", in_pod=False,
             hardware="10 W diode module (40x40 heatsink), 4x M3x10"))
    add(Part("laser_air_nozzle", lambda p, f: T.air_nozzle(p), lambda p: 1, "tools", orient="tab down", in_pod=False,
             hardware="6 mm air hose, M3x10"))
    add(Part("crossline_holder", lambda p, f: T.crossline_holder(p), lambda p: 1, "pod", orient="tab down",
             hardware="12 mm 5 mW cross-line laser, M4x10 to the carriage", place=_crossline_place))
    return R


def _sym_winch(_unused):
    return _sym_place_all_corners(True)


def _roller_place(p, w):
    """Two fixed rollers per module: model is roller 1, roller 3 is +2L in x."""
    out = []
    L = W.layout(p)
    dx = L["sr"][2][0] - L["sr"][0][0]
    for ww in (w, w.translate((dx, 0, 0))):
        out += _sym_place_all_corners(True)(p, ww)
    return out


def _crossline_place(p, w):
    return [w]


def winch_hardware_instances(p):
    """(name, solid, mass) placed for every line."""
    out = []
    for name, s, m in W.hardware(p):
        for dz in deck_dz(p):
            for c in CORNERS:
                out.append((name, place_corner(s, c).translate((0, 0, dz)), m))
    return out
