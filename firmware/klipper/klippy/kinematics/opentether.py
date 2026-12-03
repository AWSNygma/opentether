# Klipper kinematics for OpenTether (tether-driven portable CNC router)
#
# [printer]
# kinematics: opentether
# machine_file: ~/printer_data/config/opentether_machine.json
#
# One [stepper_<line>] section per line in the machine file (bl_lo, br_lo,
# tr_lo, tl_lo[, bl_hi, ...]) plus a cartesian [stepper_z] with an endstop.
# The line steppers use the C kinematics in chelper/kin_opentether.c; this
# file loads the machine JSON, pushes it into the shared C state, provides
# forward kinematics, move checks and homing rules.
#
# Copyright (C) 2025  OpenTether contributors
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import json, logging, math, os

try:
    import stepper, chelper
except ImportError:     # unit tests outside klippy
    stepper = chelper = None

TAU = 2. * math.pi
CORNERS = ("bl", "br", "tr", "tl")
EVAL_HDR = 8
EVAL_PER_LINE = 18
XY_HOME_MSG = (
    "OpenTether has no X/Y endstops: the pod position comes from the line"
    " lengths. Run TETHER_HOME (or TETHER_RESTORE after a power loss, or"
    " TETHER_TENSION after TETHER_ZERO/TETHER_DEPLOY). G28 Z homes Z only.")


######################################################################
# Machine file model (pure python, no Klipper imports)
######################################################################

class MachineError(Exception):
    pass

class MachineModel:
    """Parsed machine JSON (schema 1, see src/opentether/export.py)."""
    def __init__(self, d, path=None):
        if d.get("schema") != 1:
            raise MachineError("machine file: unsupported schema %r"
                               % (d.get("schema"),))
        self.raw = d
        self.path = path
        self.name = d.get("name", "OpenTether")
        self.variant = d.get("variant", "")
        self.stock_thickness = float(d["stock_thickness"])
        self.exit_radius = float(d["exit_radius"])
        self.wrap_min = float(d["wrap_min"])
        self.wrap_max = float(d["wrap_max"])
        self.EA = float(d["EA"])
        self.internal_length = float(d["internal_length"])
        self.t_min = float(d["t_min"])
        self.t_max = float(d["t_max"])
        self.t_ref = float(d["t_ref"])
        self.rows = [int(r) for r in d["rows"]]
        w = d["winch"]
        self.drum_radius = float(w["drum_radius"])
        self.groove_pitch = float(w["groove_pitch"])
        self.fleet_distance = float(w["fleet_distance"])
        self.fleet_center_turns = float(w["fleet_center_turns"])
        self.gear_ratio = float(w.get("gear_ratio", 5.))
        self.full_steps = int(w.get("full_steps", 200))
        self.microsteps = int(w.get("microsteps", 16))
        self.capacity = float(w.get("capacity", 0.))
        # Post compliance: N/mm per post in xy, None/absent = rigid posts
        k = d.get("anchor_stiffness")
        self.anchor_stiffness = (float(k) if k is not None and float(k) > 0.
                                 and math.isfinite(float(k)) else None)
        self.anchors_xy = {k: (float(v[0]), float(v[1]))
                           for k, v in d["anchors_xy"].items()}
        self.heights = {k: float(v) for k, v in
                        d["anchor_height_above_stock"].items()}
        self.lines = []
        for l in d["lines"]:
            self.lines.append({
                "name": str(l["name"]), "corner": str(l["corner"]),
                "level": str(l["level"]),
                "exit": [float(v) for v in l["exit"]],
                "wrap": int(l["wrap"]), "arrival": float(l["arrival"]),
                "offset": float(l["offset"]), "scale": float(l["scale"]),
                "anchor_json": [float(v) for v in l.get("anchor", [])]})
        self.names = [l["name"] for l in self.lines]
        self.n = len(self.lines)
        # post index per line (lines on one corner post deflect together)
        corners = []
        for l in self.lines:
            if l["corner"] not in corners:
                corners.append(l["corner"])
        self.posts = [corners.index(l["corner"]) for l in self.lines]
        if self.n < 3 or self.n > 8:
            raise MachineError("machine file: need 3..8 lines, got %d"
                               % (self.n,))
        self.yaw_map = d.get("yaw_map")
        self.calibration = d.get("calibration")
        self.sheet_origin = [float(v) for v in d.get("sheet_origin", [0, 0])]
        self.sheet_size = [float(v) for v in d.get("sheet_size", [0, 0])]
    @classmethod
    def load(cls, path):
        with open(path) as fh:
            return cls(json.load(fh), path)
    def anchor(self, i):
        """Anchor point (contract: anchors_xy[corner] at stock + collar)."""
        l = self.lines[i]
        x, y = self.anchors_xy[l["corner"]]
        return (x, y, self.stock_thickness + self.heights[l["level"]])
    def anchor_mismatch(self):
        """Largest difference between the per-line 'anchor' entries and the
        anchors derived from anchors_xy/heights (should be ~0)."""
        worst = 0.
        for i, l in enumerate(self.lines):
            if len(l["anchor_json"]) == 3:
                a = self.anchor(i)
                worst = max(worst, max(abs(p - q) for p, q in
                                       zip(a, l["anchor_json"])))
        return worst
    def bounds(self):
        xs = [a[0] for a in self.anchors_xy.values()]
        ys = [a[1] for a in self.anchors_xy.values()]
        return min(xs), min(ys), max(xs), max(ys)
    def center(self):
        x0, y0, x1, y1 = self.bounds()
        return (.5 * (x0 + x1), .5 * (y0 + y1))
    def rotation_distance(self):
        return TAU * self.drum_radius
    def push(self, ffi, lib, shared, use_yaw_map=True, offsets=None):
        """Copy the model into the shared C struct."""
        rows = ffi.new("int[]", self.rows)
        ret = lib.opentether_set_params(
            shared, self.n, len(self.rows), rows, self.EA,
            self.internal_length, self.t_min, self.t_max, self.t_ref,
            self.exit_radius, self.wrap_min, self.wrap_max,
            self.stock_thickness)
        if ret:
            raise MachineError("invalid machine parameters")
        ret = lib.opentether_set_winch(
            shared, self.drum_radius, self.groove_pitch, self.fleet_distance,
            self.fleet_center_turns)
        if ret:
            raise MachineError("invalid winch parameters")
        for i, l in enumerate(self.lines):
            ax, ay, az = self.anchor(i)
            ex = l["exit"]
            c = l["offset"] if offsets is None else offsets[i]
            ret = lib.opentether_set_line(
                shared, i, ex[0], ex[1], ex[2], l["wrap"], l["arrival"],
                ax, ay, az, c, l["scale"])
            if ret:
                raise MachineError("invalid line %s" % (l["name"],))
        posts = ffi.new("int[]", self.posts)
        k = self.anchor_stiffness
        if lib.opentether_set_posts(shared, self.n, posts,
                                    0. if k is None else k):
            raise MachineError("invalid post / anchor_stiffness data")
        ym = self.yaw_map if use_yaw_map else None
        if ym:
            psi = ffi.new("double[]", [float(v) for v in ym["psi_rad"]])
            ret = lib.opentether_set_yaw_map(
                shared, int(ym["nx"]), int(ym["ny"]), float(ym["x0"]),
                float(ym["y0"]), float(ym["dx"]), float(ym["dy"]), psi)
            if ret:
                raise MachineError("invalid yaw map (max 4096 nodes)")
        else:
            lib.opentether_set_yaw_map(shared, 0, 0, 0., 0., 1., 1.,
                                       ffi.NULL)


######################################################################
# Python view of the C model: evaluation, drum model, forward kinematics
######################################################################

class LineEval:
    __slots__ = ("x", "y", "psi", "valid", "feasible", "wrap_ok",
                 "residual", "length", "free", "wrap", "T", "L0", "q",
                 "theta", "pos", "u", "jac", "defl")

def _solve3(A, b):
    """Solve a 3x3 system (Gaussian elimination, partial pivoting)."""
    M = [list(A[i]) + [b[i]] for i in range(3)]
    for c in range(3):
        p = max(range(c, 3), key=lambda r: abs(M[r][c]))
        if abs(M[p][c]) < 1e-300:
            raise ZeroDivisionError("singular")
        M[c], M[p] = M[p], M[c]
        for r in range(c + 1, 3):
            f = M[r][c] / M[c][c]
            for k in range(c, 4):
                M[r][k] -= f * M[c][k]
    x = [0., 0., 0.]
    for r in (2, 1, 0):
        x[r] = (M[r][3] - sum(M[r][k] * x[k] for k in range(r + 1, 3))) \
            / M[r][r]
    return x

class OTCore:
    """Wraps one `struct opentether_shared` (C) plus the model."""
    def __init__(self, ffi, lib, model, use_yaw_map=True):
        self.ffi, self.lib = ffi, lib
        self.shared = ffi.gc(lib.opentether_shared_alloc(), lib.free)
        self.use_yaw_map = use_yaw_map
        self.set_model(model)
    def set_model(self, model, offsets=None):
        self.model = model
        model.push(self.ffi, self.lib, self.shared, self.use_yaw_map,
                   offsets)
        self.offsets = ([l["offset"] for l in model.lines] if offsets is None
                        else [float(v) for v in offsets])
        self._size = self.lib.opentether_eval_size(model.n)
        self._buf = self.ffi.new("double[]", self._size)
        self._tbuf = self.ffi.new("double[]", model.n)
    def set_offset(self, i, c):
        """Change one line offset in the C state (allowed while moving)."""
        if self.lib.opentether_set_offset(self.shared, i, float(c)):
            raise MachineError("invalid offset for line %d" % (i,))
        self.offsets[i] = float(c)
    # -- evaluation
    def eval(self, x, y, psi=None, tensions=None, t_ref=None):
        """All line states at (x, y) with psi from the yaw map (psi=None)
        or the given psi.  tensions: use these (e.g. measured) instead of
        the planned distribution for stretch and post deflection.  t_ref:
        plan the distribution around this preferred tension."""
        lib, n = self.lib, self.model.n
        use_map = 1 if psi is None else 0
        tb = self.ffi.NULL
        if tensions is not None:
            tb = self._tbuf
            for i in range(n):
                tb[i] = float(tensions[i])
        ret = lib.opentether_eval_ex(self.shared, x, y,
                                     0. if psi is None else psi, use_map,
                                     tb, 0. if t_ref is None else t_ref,
                                     self._buf, self._size)
        b = self._buf
        e = LineEval()
        e.x, e.y, e.psi = b[0], b[1], b[2]
        e.valid = ret == 0
        e.feasible = bool(b[4]) and e.valid
        e.wrap_ok = bool(b[5]) and e.valid
        e.residual = b[6]
        cols = [[b[EVAL_HDR + EVAL_PER_LINE * i + k] for i in range(n)]
                for k in range(EVAL_PER_LINE)]
        (e.length, e.free, e.wrap, e.T, e.L0, e.q, e.theta,
         e.pos) = cols[:8]
        e.u = list(zip(cols[8], cols[9], cols[10]))
        e.jac = list(zip(cols[11], cols[12], cols[13]))
        e.defl = list(zip(cols[16], cols[17]))
        return e
    def yaw(self, x, y):
        return self.lib.opentether_yaw(self.shared, x, y)
    def stats(self):
        out = self.ffi.new("long[]", 6)
        self.lib.opentether_get_stats(self.shared, out)
        keys = ("calls", "cache_hits", "geometry_errors", "wrap_warnings",
                "infeasible", "generation")
        return dict(zip(keys, [int(v) for v in out]))
    def reset_stats(self):
        self.lib.opentether_reset_stats(self.shared)
    def last_errors(self):
        """((x, y) of the last invalid geometry, (x, y) of the last
        infeasible evaluation) inside step generation."""
        out = self.ffi.new("double[]", 4)
        self.lib.opentether_get_last_errors(self.shared, out)
        return (out[0], out[1]), (out[2], out[3])
    # -- drum model
    def drum_payout(self, theta):
        return self.lib.opentether_drum_payout(self.shared, theta)
    def drum_angle(self, payout):
        return self.lib.opentether_drum_angle(self.shared, payout)
    def unstretched_from_position(self, i, pos):
        """Stepper position (mm = theta * drum_radius) -> L0 of line i."""
        l = self.model.lines[i]
        q = self.drum_payout(pos / self.model.drum_radius)
        return self.offsets[i] + l["scale"] * q
    def position_from_unstretched(self, i, L0):
        l = self.model.lines[i]
        q = (L0 - self.offsets[i]) / l["scale"]
        return self.drum_angle(q) * self.model.drum_radius
    def payout_from_position(self, pos):
        return self.drum_payout(pos / self.model.drum_radius)
    # -- forward kinematics
    def forward(self, positions, guess=None, tensions=None, outer=6,
                inner=12, tol=1e-10):
        """Pose (x, y, psi) from stepper positions (mm).

        Inverts drum model, scales and offsets to get unstretched lengths,
        then Gauss-Newton on path lengths.  Line stretch and post
        deflection use `tensions` (measured, N) if given, else the planned
        distribution at the previous estimate (fixed point, `outer`
        passes; the path lengths then come from the same planned
        evaluation as the inverse kinematics, so FK(IK(p)) = p exactly).
        Returns (pose, rms_residual_mm, LineEval_at_pose)."""
        m = self.model
        L0 = [self.unstretched_from_position(i, p)
              for i, p in enumerate(positions)]
        if guess is None:
            gx, gy = m.center()
            guess = (gx, gy, self.yaw(gx, gy))
        x, y, psi = guess[0], guess[1], (guess[2] if len(guess) > 2
                                         else self.yaw(guess[0], guess[1]))
        rms = float("inf")
        ev = None
        prev = None
        for o in range(outer if tensions is None else 1):
            if tensions is None:
                ev = self.eval(x, y)          # planned tensions
                if not ev.valid:
                    raise MachineError("forward kinematics left the valid"
                                       " geometry")
                T = ev.T
            else:
                T = list(tensions)
            target = [L0[i] * (1. + T[i] / m.EA) - m.internal_length
                      for i in range(m.n)]
            for it in range(inner):
                ev = self.eval(x, y, psi, tensions=tensions)
                if not ev.valid:
                    raise MachineError("forward kinematics left the valid"
                                       " geometry")
                r = [ev.length[i] - target[i] for i in range(m.n)]
                J = ev.jac
                A = [[sum(J[i][a] * J[i][b] for i in range(m.n))
                      for b in range(3)] for a in range(3)]
                g = [-sum(J[i][a] * r[i] for i in range(m.n))
                     for a in range(3)]
                dx = _solve3(A, g)
                x += dx[0]
                y += dx[1]
                psi += dx[2]
                if max(abs(dx[0]), abs(dx[1])) < tol and abs(dx[2]) < tol*1e-3:
                    break
            ev = self.eval(x, y, psi, tensions=tensions)
            rms = math.sqrt(sum((ev.length[i] - target[i]) ** 2
                                for i in range(m.n)) / m.n)
            # fixed point on the planned tensions: usually 2-3 passes
            if prev is not None and max(abs(x - prev[0]),
                                        abs(y - prev[1])) < 1e-9:
                break
            prev = (x, y)
        return (x, y, psi), rms, ev
    # -- feasibility grid for move checks
    def build_grid(self, step=20., margin=0.):
        x0, y0, x1, y1 = self.model.bounds()
        nx = int(math.floor((x1 - x0) / step)) + 1
        ny = int(math.floor((y1 - y0) / step)) + 1
        ok = bytearray(nx * ny)
        tmin, tmax = self.model.t_min + margin, self.model.t_max - margin
        for j in range(ny):
            for i in range(nx):
                e = self.eval(x0 + i * step, y0 + j * step)
                good = (e.valid and e.feasible and e.wrap_ok
                        and min(e.T) >= tmin - 1e-6
                        and max(e.T) <= tmax + 1e-6)
                ok[j * nx + i] = 1 if good else 0
        return FeasibilityGrid(x0, y0, step, nx, ny, ok)

class FeasibilityGrid:
    """Coarse map of positions where every line has a valid wrap and a
    tension distribution inside [t_min + margin, t_max - margin].  A point
    is accepted only if all four surrounding nodes are feasible."""
    def __init__(self, x0, y0, step, nx, ny, ok):
        self.x0, self.y0, self.step, self.nx, self.ny = x0, y0, step, nx, ny
        self.ok = ok
    def fraction(self):
        return sum(self.ok) / float(len(self.ok))
    def point_ok(self, x, y):
        fx = (x - self.x0) / self.step
        fy = (y - self.y0) / self.step
        if not (0. <= fx <= self.nx - 1 and 0. <= fy <= self.ny - 1):
            return False
        i = min(int(fx), self.nx - 2)
        j = min(int(fy), self.ny - 2)
        ok, nx = self.ok, self.nx
        return bool(ok[j*nx + i] and ok[j*nx + i + 1]
                    and ok[(j+1)*nx + i] and ok[(j+1)*nx + i + 1])
    def segment_ok(self, p0, p1):
        dx, dy = p1[0] - p0[0], p1[1] - p0[1]
        n = max(1, int(math.ceil(math.hypot(dx, dy) / (.5 * self.step))))
        for k in range(n + 1):
            t = float(k) / n
            if not self.point_ok(p0[0] + dx * t, p0[1] + dy * t):
                return False
        return True
    def to_text(self, max_cols=72):
        """ASCII map (top row = max y) for TETHER_STATUS MAP=1."""
        k = max(1, int(math.ceil(self.nx / float(max_cols))))
        rows = []
        for j in range(self.ny - 1, -1, -k):
            rows.append("".join("#" if self.ok[j*self.nx + i] else "."
                                for i in range(0, self.nx, k)))
        return "\n".join(rows)


######################################################################
# Klipper kinematics class
######################################################################

def resolve_machine_path(printer, path):
    path = os.path.expanduser(path)
    if not os.path.isabs(path):
        cfg = printer.get_start_args().get("config_file", "")
        path = os.path.join(os.path.dirname(os.path.abspath(cfg)), path)
    return path

class OpenTetherKinematics:
    def __init__(self, toolhead, config):
        self.printer = printer = config.get_printer()
        self.toolhead = toolhead
        self.machine_path = resolve_machine_path(
            printer, config.get("machine_file"))
        try:
            model = MachineModel.load(self.machine_path)
        except (OSError, ValueError, KeyError, MachineError) as e:
            raise config.error("opentether: cannot load machine_file '%s':"
                               " %s" % (self.machine_path, e))
        self.use_yaw_map = config.getboolean("use_yaw_map", True)
        self.grid_step = config.getfloat("feasibility_grid_step", 20.,
                                         minval=2.)
        self.tension_margin = config.getfloat("feasibility_margin", 0.,
                                              minval=0.)
        ffi_main, ffi_lib = chelper.get_ffi()
        self.core = OTCore(ffi_main, ffi_lib, model, self.use_yaw_map)
        # Per-line offset trims (TETHER_TRIM): applied on top of the
        # machine-file offsets c_i, kept across reloads, cleared when the
        # drum references are re-established (zero / restore / calibrate)
        self.offset_trim = [0.] * model.n
        if model.anchor_mismatch() > 0.01:
            logging.warning("opentether: per-line 'anchor' entries differ"
                            " from anchors_xy by %.3f mm; using anchors_xy",
                            model.anchor_mismatch())
        # Line steppers
        self.line_steppers = []
        rd = model.rotation_distance()
        for i, name in enumerate(model.names):
            sname = "stepper_" + name
            if not config.has_section(sname):
                raise config.error("opentether: missing [%s] (machine file"
                                   " lists lines %s)"
                                   % (sname, ", ".join(model.names)))
            sconfig = config.getsection(sname)
            s = stepper.PrinterStepper(sconfig)
            rot, steps = s.get_rotation_distance()
            if abs(rot - rd) > 1e-3 * rd:
                raise config.error(
                    "opentether: [%s] rotation_distance must be 2*pi*"
                    "drum_radius = %.4f (machine file); gear_ratio %g:1 goes"
                    " in gear_ratio" % (sname, rd, model.gear_ratio))
            s.setup_itersolve("opentether_stepper_alloc", self.core.shared, i)
            s.set_trapq(toolhead.get_trapq())
            self.line_steppers.append(s)
        # Z (bit height): plain cartesian rail with an endstop
        self.rail_z = stepper.LookupMultiRail(config.getsection("stepper_z"))
        self.rail_z.setup_itersolve("cartesian_stepper_alloc", b"z")
        for s in self.rail_z.get_steppers():
            s.set_trapq(toolhead.get_trapq())
        max_velocity, max_accel = toolhead.get_max_velocity()
        self.max_z_velocity = config.getfloat(
            "max_z_velocity", max_velocity, above=0., maxval=max_velocity)
        self.max_z_accel = config.getfloat(
            "max_z_accel", max_accel, above=0., maxval=max_accel)
        self.z_limits = (1.0, -1.0)
        self.xy_homed = False
        self.pose = None
        self.grid = None
        self._set_bounds()
        self.build_grid()
        printer.register_event_handler("stepper_enable:motor_off",
                                       self._motor_off)
    # -- model management
    def _set_bounds(self):
        x0, y0, x1, y1 = self.core.model.bounds()
        zmin, zmax = self.rail_z.get_range()
        self.axes_min = self.toolhead.Coord([x0, y0, zmin])
        self.axes_max = self.toolhead.Coord([x1, y1, zmax])
    def build_grid(self):
        self.grid = self.core.build_grid(self.grid_step, self.tension_margin)
        logging.info("opentether: feasibility grid %dx%d, %.1f%% usable",
                     self.grid.nx, self.grid.ny, 100. * self.grid.fraction())
    def get_model(self):
        return self.core.model
    def _trimmed_offsets(self, model):
        return [l["offset"] + t for l, t in zip(model.lines, self.offset_trim)]
    def set_offset_trim(self, trim, live=False):
        """Set the per-line offset trims (mm, added to the file offsets).
        live=False: motion must be idle (full push).  live=True: only the
        offsets change, atomically per line (allowed while moving; keep
        each change to about a microstep)."""
        model = self.core.model
        self.offset_trim = [float(v) for v in trim]
        if live:
            for i, c in enumerate(self._trimmed_offsets(model)):
                if c != self.core.offsets[i]:
                    self.core.set_offset(i, c)
            return
        self.toolhead.wait_moves()
        self.core.set_model(model, offsets=self._trimmed_offsets(model))
    def reload_machine(self, path=None, keep_pose=False, reset_trim=False):
        """Re-read the machine file and push it into the C state without a
        restart.  The steppers do not move; the pose is re-derived from the
        current stepper positions with the new model (unless keep_pose).
        reset_trim: drop the TETHER_TRIM offsets (after a calibration)."""
        self.toolhead.wait_moves()
        path = self.machine_path if path is None else path
        model = MachineModel.load(path)
        positions = self.get_line_positions()
        old_pose = self.current_pose() or self.pose
        self.machine_path = path
        if reset_trim or len(self.offset_trim) != model.n:
            self.offset_trim = [0.] * model.n
        self.core.set_model(model, offsets=self._trimmed_offsets(model))
        self._set_bounds()
        self.build_grid()
        if self.xy_homed and old_pose is not None and not keep_pose:
            pose, rms, ev = self.core.forward(positions, guess=old_pose)
            self.pose = pose
            curpos = self.toolhead.get_position()
            self.toolhead.set_position([pose[0], pose[1], curpos[2]])
        return self.pose
    # -- Klipper kinematics API
    def get_steppers(self):
        return list(self.line_steppers) + self.rail_z.get_steppers()
    def current_pose(self):
        """Commanded pod pose (x, y, psi) or None if XY is not located."""
        if not self.xy_homed:
            return None
        x, y = self.toolhead.get_position()[:2]
        psi = self.core.yaw(x, y) if self.use_yaw_map else 0.
        return (x, y, psi)
    def get_line_positions(self):
        return [s.get_commanded_position() for s in self.line_steppers]
    def calc_position(self, stepper_positions):
        pos = [stepper_positions[s.get_name()] for s in self.line_steppers]
        z = stepper_positions[self.rail_z.get_name()]
        try:
            pose, rms, ev = self.core.forward(
                pos, guess=self.current_pose() or self.pose)
        except (MachineError, ZeroDivisionError):
            logging.exception("opentether: forward kinematics failed")
            p = self.pose or (self.core.model.center() + (0.,))
            return [p[0], p[1], z]
        return [pose[0], pose[1], z]
    def set_position(self, newpos, homing_axes):
        for s in self.line_steppers:
            s.set_position(newpos)
        self.rail_z.set_position(newpos)
        psi = self.core.yaw(newpos[0], newpos[1]) if self.use_yaw_map else 0.
        self.pose = (newpos[0], newpos[1], psi)
        if "x" in homing_axes or "y" in homing_axes:
            self.xy_homed = True
        if "z" in homing_axes:
            self.z_limits = self.rail_z.get_range()
    def clear_homing_state(self, clear_axes):
        if "x" in clear_axes or "y" in clear_axes:
            self.xy_homed = False
        if "z" in clear_axes:
            self.z_limits = (1.0, -1.0)
    def _motor_off(self):
        # Lines are no longer held: position is lost
        self.xy_homed = False
        self.z_limits = (1.0, -1.0)
        if any(self.offset_trim):
            self.offset_trim = [0.] * len(self.offset_trim)
            model = self.core.model
            self.core.set_model(model)
    def home(self, homing_state):
        axes = homing_state.get_axes()
        if 2 in axes:
            rail = self.rail_z
            position_min, position_max = rail.get_range()
            hi = rail.get_homing_info()
            homepos = [None, None, hi.position_endstop, None]
            forcepos = list(homepos)
            if hi.positive_dir:
                forcepos[2] -= 1.5 * (hi.position_endstop - position_min)
            else:
                forcepos[2] += 1.5 * (position_max - hi.position_endstop)
            homing_state.home_rails([rail], forcepos, homepos)
        if 0 in axes or 1 in axes:
            if not self.xy_homed:
                raise self.printer.command_error(XY_HOME_MSG)
            # Already located by the tether procedures: nothing to do
    def check_move(self, move):
        ep, sp = move.end_pos, move.start_pos
        if move.axes_d[0] or move.axes_d[1]:
            if not self.xy_homed:
                raise move.move_error("Pod position unknown: run TETHER_HOME"
                                      " / TETHER_TENSION first")
            if not self.grid.segment_ok(sp, ep):
                raise move.move_error(
                    "Move leaves the tether workspace (line wrap or tension"
                    " limits)")
        if move.axes_d[2]:
            zl = self.z_limits
            if ep[2] < zl[0] or ep[2] > zl[1]:
                if zl[0] > zl[1]:
                    raise move.move_error("Must home Z first")
                raise move.move_error()
            z_ratio = move.move_d / abs(move.axes_d[2])
            move.limit_speed(self.max_z_velocity * z_ratio,
                             self.max_z_accel * z_ratio)
    def get_status(self, eventtime):
        axes = ("xy" if self.xy_homed else "") + (
            "z" if self.z_limits[0] <= self.z_limits[1] else "")
        p = self.current_pose()
        return {
            "homed_axes": axes,
            "axis_minimum": self.axes_min,
            "axis_maximum": self.axes_max,
            "pose": None if p is None else [round(p[0], 4), round(p[1], 4),
                                            round(math.degrees(p[2]), 5)],
            "machine": self.core.model.name,
            "machine_file": self.machine_path,
            "workspace_fraction": round(self.grid.fraction(), 4),
            "kinematics_errors": self.core.stats(),
            "anchor_stiffness": self.core.model.anchor_stiffness,
            "offset_trim": [round(v, 4) for v in self.offset_trim],
        }

def load_kinematics(toolhead, config):
    return OpenTetherKinematics(toolhead, config)
