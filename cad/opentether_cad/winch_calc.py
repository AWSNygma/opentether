"""v0.2 winch engineering checks (report-only; no CAD geometry).

    .venv/bin/python cad/opentether_cad/winch_calc.py [--variant pro]

Computes, from the machine TOML:
  * the GT2 belt stage (16T : 96T, 9 mm, closed loop): effective pull, span
    tensions with pretension, teeth in mesh, motor torque, against quoted 9 mm
    GT2 working-tension ratings,
  * the self-traversing follower-tooth axial load (drum-on-shaft friction),
  * the drum axial sweep (body + travel) against the pod half-depth.
"""
from __future__ import annotations

import argparse
import math

from . import params as P

# Quoted allowable working tension for 9 mm GT2 (2 mm pitch). Street belts
# are specified per inch of width; scaled linearly to 9 mm.
GT2_9MM_RATINGS_N = {
    "generic GT2 spec, 111 N per 25.4 mm (scaled)": 111.0 * 9 / 25.4,
    "glass-fibre GT2, 285 N per 25.4 mm (RobotDigg listing, scaled)": 285.0 * 9 / 25.4,
    "9 mm GT2 max tension, calculator reference": 120.0,
}


def teeth_in_mesh_factor(n):
    """Gates teeth-in-mesh factor (6 or more = 1.0, minus 0.2 per missing tooth)."""
    return max(0.0, min(1.0, 1.0 - 0.2 * (6.0 - n)))


def belt_check(p, tension=None, slack_frac=0.2):
    """GT2 belt stage at line tension T. The installation pretension per span
    Ti is set once so that the slack span keeps slack_frac * Te at t_max:
    Ti = (0.5 + slack_frac) * Te(t_max)."""
    t_max = p.toml["tether"]["t_max_N"]
    T = t_max if tension is None else tension
    torque = T * p.drum_r_line                      # N*mm on the drum / 96T pulley
    Te = torque / p.rp_drum                         # effective pull (tight - slack), N
    Te_max = t_max * p.drum_r_line / p.rp_drum
    beta = math.asin((p.rp_drum - p.rp_motor) / p.centre_dist)
    wrap = 180.0 - 2 * math.degrees(beta)
    tim = p.pulley_motor_z * wrap / 360.0
    Ti = (0.5 + slack_frac) * Te_max
    T1, T2 = Ti + Te / 2, Ti - Te / 2
    radial = math.sqrt(T1 ** 2 + T2 ** 2 + 2 * T1 * T2 * math.cos(2 * beta))
    out = dict(tension_N=T, drum_torque_Nm=round(torque / 1000, 3), effective_pull_N=round(Te, 1),
               pretension_per_span_N=round(Ti, 1), tight_span_N=round(T1, 1), slack_span_N=round(T2, 1),
               motor_torque_Nm=round(Te * p.rp_motor / 1000, 3),
               belt_len_mm=p.belt_len, belt_teeth=p.belt_teeth, centre_dist_mm=round(p.centre_dist, 2),
               wrap_16T_deg=round(wrap, 1), teeth_in_mesh_16T=round(tim, 2),
               teeth_in_mesh_factor=round(teeth_in_mesh_factor(tim), 2),
               wrap_96T_deg=round(360 - wrap, 1), shaft_radial_N=round(radial, 1),
               utilisation_tight_span={k: round(T1 / v, 2) for k, v in GT2_9MM_RATINGS_N.items()})
    return out


def follower_load(p, mu=0.2):
    """Self-traversing drum: a fixed follower tooth advances the drum one groove
    pitch per turn. The force it must apply is the axial friction of the drum
    sliding along the hex shaft under the line's radial load (~= line tension)."""
    out = {}
    for label, T in (("t_max", p.toml["tether"]["t_max_N"]), ("t_ref", p.toml["tether"]["t_ref_N"])):
        N = T                                    # radial reaction at the shaft ~ line tension
        F = mu * N                               # axial friction the follower overcomes
        out[label] = dict(line_N=T, radial_N=round(N, 1), follower_axial_N=round(F, 1))
    out["mu"] = mu
    out["note"] = ("radial reaction taken as the incoming tension (single tangent lead); "
                   "with a large wrap resultant it can reach ~1.4 T, so derate x1.4")
    return out


def drum_envelope(p):
    body = p.groove_len + 2 * p.flange_t         # groove + two flanges
    travel = p.groove_len                        # one pitch per turn over all turns
    sweep = body + travel - p.flange_t           # swept axial length (flanges overlap travel by one)
    drive = p.drive_face
    brg = 2 * P.B608["w"]
    axial_need = sweep + drive + brg
    half_depth = p.pod_half_y                     # outer wall face (|y|)
    # actual swept body for a departure fixed at run_y: the drum shifts by
    # run_y - dep_y(n) from its mid-travel (modelled) pose
    yi, yo = p.y_flange_in[1], p.y_flange_out[0]
    sweep_y = [yi + p.run_y - p.dep_y_wound, yo + p.run_y - p.dep_y_full]
    inner_stop = p.y_drive[0] - 0.5                 # 96T pulley hub end
    outer_stop = 157.0                              # outer 608 in the wall boss
    return dict(groove_len_mm=p.groove_len, drum_body_mm=round(body, 1), travel_mm=round(travel, 1),
                swept_len_mm=round(sweep, 1), plus_drive_mm=drive, plus_2x608_mm=brg,
                axial_need_mm=round(axial_need, 1), pod_half_depth_mm=round(half_depth, 1),
                departure_y=p.run_y, sweep_y=[round(v, 1) for v in sweep_y],
                sweep_overlap_inner_mm=round(max(0.0, inner_stop - sweep_y[0]), 1),
                sweep_overlap_outer_mm=round(max(0.0, sweep_y[1] - outer_stop), 1),
                fits=sweep_y[0] >= inner_stop and sweep_y[1] <= outer_stop)


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--variant", default="pro")
    a = ap.parse_args(argv)
    p = P.load(a.variant)
    import json
    print("== GT2 belt stage at t_max ==")
    print(json.dumps(belt_check(p), indent=2))
    print("\n== GT2 belt stage at t_ref ==")
    print(json.dumps(belt_check(p, p.toml["tether"]["t_ref_N"]), indent=2))
    print("\n== follower tooth load ==")
    print(json.dumps(follower_load(p), indent=2))
    print("\n== drum axial envelope ==")
    print(json.dumps(drum_envelope(p), indent=2))


if __name__ == "__main__":
    main()
