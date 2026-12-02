# OpenTether kinematics and control model

This is the contract between the Python reference (`src/opentether/`), the
Klipper module (`firmware/klipper/`) and the CAD (`cad/`). If you change the
math, change it here first and keep the golden tests green.

## Frames

* **Anchor frame** (machine frame). Origin on the bottom-left (BL) post axis,
  +x toward the bottom-right (BR) post, +y toward the top posts, z = 0 on the
  spoilboard top. After calibration BR lies exactly on the +x axis.
* **Pod frame**. Origin on the spindle axis, in the plane of the foot contact
  surfaces. Axes parallel to the anchor frame when yaw = 0.
* **Pose** `(x, y, psi)`: pod origin position in the anchor frame and yaw
  about +z (rad, CCW positive). The pod base rests on the stock, so the pod
  origin z equals `stock_thickness`. The bit is on the yaw axis, so the cut
  position is `(x, y)` regardless of `psi`.
* **Work frame**: what G-code uses. Set by `G92` after jogging the bit to the
  stock origin (Klipper keeps the offset). The firmware kinematics always see
  anchor-frame coordinates.

## Line geometry (per line i)

Constants from the machine file: exit pulley centre `e_i` (pod frame xy),
exit height `h_i` (pod frame z, from its level), pulley radius `r`, wrap
direction `s_i` (+1 CCW, -1 CW seen from above), arrival angle `a_i` (polar
angle about the pulley centre where the incoming run touches the pulley),
anchor point `A_i` (x, y from the post, z = stock_thickness + collar height of
the level).

For a pose `(x, y, psi)`:

```
R      = rot(psi)
C      = (x, y) + R e_i                         pulley centre, world xy
Cz     = stock_thickness + h_i
v      = A_i.xy - C ;  d = |v|                  (requires d > r)
t      = sqrt(d^2 - r^2)                        tangent length in xy
beta   = atan2(v.y, v.x)
alpha  = beta - s_i * atan2(t, r)               departure point polar angle
phi    = wrap_to_(-pi, pi]( s_i * (alpha - (a_i + psi)) )   wrap angle
P      = (C + r (cos alpha, sin alpha), Cz)     departure point, 3D
free   = sqrt(t^2 + (A_i.z - Cz)^2)
u      = (A_i - P) / free                       unit force direction on pod
l_i    = r * phi + free                         path length
valid  = wrap_min <= phi <= wrap_max
```

The tension `T_i` acts on the pod at `P` along `u`. Structure matrix column
`w_i = [u ; (P - O) x u]` with `O = (x, y, stock_thickness)`. Moments are in
N*mm. Virtual work gives `d l_i / d(x, y, psi) = -[u_x, u_y, ((P-O) x u)_z]`;
the tests check this numerically.

## Tension distribution (flex compensation)

Rows controlled:

* planar machines (one level, "Lite"): `Fx, Fy, Mz` (3 rows)
* two-level machines ("Pro"): `Fx, Fy, Mz, Mx, My` (5 rows). Mx = My = 0
  keeps the table reaction centred under the pod; non-zero targets shift it,
  which is how the Pro rides over an edge or a cut-out.

Find `T` minimising `|T - t_ref|^2` subject to `W_rows T = w_target` and
`t_min <= T <= t_max` (improved closed form, Pott 2009):

1. Scale moment rows by 1e-2 (N*mm -> N*100mm) for conditioning.
2. `T = t_ref + pinv(W) (w - W t_ref)` over the free lines.
3. If any free line violates a bound, clamp the worst one, mark it fixed,
   move its contribution to the right-hand side, repeat (max N times).

`w_target` is the wrench the lines must deliver: zero at rest, or minus the
expected external load (friction, cutting force) when feed-forward is on.

## From path length to winch command

```
L_tot   = internal_length + l_i                    drum tangent -> anchor
L0_i    = L_tot / (1 + T_i / EA)                   unstretched length
q_i     = (L0_i - c_i) / s_i                       payout reported by the winch
theta_i = drum_angle(q_i)                          inverse of drum_payout
stepper position (Klipper "mm")  = theta_i * drum_radius
```

* `c_i` per-line offset (unstretched length when the drum is at theta = 0);
  measured by retracting the terminal to its seat, refined by calibration.
* `s_i` per-line drum scale (true payout / reported payout), ~1 +- 0.5 %.
* `drum_payout(theta) = r_d * k_h * theta - (sqrt(D^2 + s^2) - sqrt(D^2 + s0^2))`
  with helix factor `k_h = sqrt(1 + (p / (2 pi r_d))^2)`, fleet offset
  `s = p (theta / 2pi - n_c)`, `s0 = -p n_c`, `D = fleet_distance`,
  `p = groove_pitch`, `n_c = fleet_center_turns`. With `D = 0` the fleet term
  is dropped (self-traversing drum).
* Klipper stepper config: `rotation_distance = 2 * pi * drum_radius`,
  `gear_ratio = 5:1` (motor:drum).

## Yaw map

`psi(x, y)` is a smooth table on a regular grid (anchor frame) built by
`opentether.yawmap.build_yaw_map`: smallest |psi| with a tension margin of at
least 6 N, Gaussian smoothed. Bilinear interpolation, clamped at the edges.
An all-zero map is valid (yaw held at 0).

## Forward kinematics

Gauss-Newton on `l(pose) = l_measured` using the analytic Jacobian above.
Used after calibration and for power-loss recovery (with `c_i` re-solved).

## Calibration model

For pose k and line i the machine records payout `q_ik` (from steps) and
tension `T_ik` (load cell):

```
s_i q_ik = (internal_length + l_i(pose_k; anchors)) / (1 + T_ik / EA) - c_i
```

Unknowns: anchors (BL fixed at the origin, BR on the x axis: 5 numbers),
`c_i`, `s_i`, and every pose. Priors: tape-measured post distances (sets
scale; without them the scale is nearly unobservable, see design.md),
`psi_k ~ 0`, `s_i ~ 1`. Levenberg-Marquardt with an analytic Jacobian and a
Huber weight; numpy only.

## Known model limits

* Line sag is ignored. At 25 N on 3 m of 1.5 mm UHMWPE (about 1.5 g/m) the
  sag is about 0.07 mm and the length error is below 0.001 mm.
* The exit pulley is treated as a fixed-axis vertical pulley; a swivelling
  pulley would need its own model.
* Load-cell readings are used for supervision and calibration, not in the
  real-time step loop.
