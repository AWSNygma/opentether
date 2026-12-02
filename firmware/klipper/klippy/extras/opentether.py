# OpenTether machine procedures: zeroing, deploying, tensioning, tape
# entry, self-calibration, power-loss recovery and the load-cell watchdog.
#
# [opentether]
# (see firmware/klipper/README.md for all options)
#
# Requires `kinematics: opentether` in [printer] and one [load_cell <line>]
# per line (HX711 on the secondary MCU).
#
# Copyright (C) 2025  OpenTether contributors
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import collections, importlib, json, logging, math, os, shutil, subprocess
import sys, time

try:
    import chelper
except ImportError:     # unit tests outside klippy
    chelper = None

GRAVITY = 9.80665
TAPE_KEYS = (("BL_BR", ("bl", "br")), ("BR_TR", ("br", "tr")),
             ("TR_TL", ("tr", "tl")), ("TL_BL", ("tl", "bl")),
             ("BL_TR", ("bl", "tr")), ("BR_TL", ("br", "tl")))
XY_HOME_MSG = (
    "OpenTether has no X/Y endstops: the pod position comes from the line"
    " lengths. Run TETHER_HOME (or TETHER_RESTORE after a power loss, or"
    " TETHER_TENSION after TETHER_ZERO/TETHER_DEPLOY). G28 Z homes Z only.")


######################################################################
# Pure helpers (unit tested without Klipper)
######################################################################

def anchors_from_tape_local(tape):
    """Same closed form as opentether.calibration.anchors_from_tape (kept
    here so TETHER_TAPE works without the host package).  tape is keyed by
    corner pairs, e.g. {("bl", "br"): mm}.  Gauge: BL = (0,0), BR on +x."""
    b = tape[("bl", "br")]
    d_bltr = tape[("bl", "tr")]
    brtr = tape[("br", "tr")]
    tl_bl = tape[("tl", "bl")]
    trtl = tape[("tr", "tl")]
    x = (d_bltr ** 2 - brtr ** 2 + b ** 2) / (2 * b)
    y = math.sqrt(max(d_bltr ** 2 - x ** 2, 0.0))
    d = math.hypot(x, y)
    a_ = (tl_bl ** 2 - trtl ** 2 + d ** 2) / (2 * d)
    h = math.sqrt(max(tl_bl ** 2 - a_ ** 2, 0.0))
    ex = (x / d, y / d)
    ey = (-ex[1], ex[0])
    tl = (a_ * ex[0] + h * ey[0], a_ * ex[1] + h * ey[1])
    return {"bl": (0.0, 0.0), "br": (b, 0.0), "tr": (x, y), "tl": tl}

def anchors_from_tape(tape):
    """Host package version when importable, else the local copy."""
    try:
        from opentether.calibration import anchors_from_tape as host
    except Exception:
        host = None
    if host is not None:
        res = host(dict(tape))
        return {k: (float(v[0]), float(v[1])) for k, v in res.items()}, "opentether"
    return anchors_from_tape_local(tape), "local"

def tape_check(tape, anchors):
    """Residual of the optional second diagonal (BR-TL), mm."""
    if ("br", "tl") not in tape:
        return None
    br, tl = anchors["br"], anchors["tl"]
    return math.hypot(tl[0] - br[0], tl[1] - br[1]) - tape[("br", "tl")]

def plan_poses_local(model, nx=7, ny=4, fraction=0.7):
    """Same serpentine grid as opentether.calibration.plan_poses."""
    x0, y0, x1, y1 = model.bounds()
    cx, cy = .5 * (x0 + x1), .5 * (y0 + y1)
    hx, hy = .5 * (x1 - x0) * fraction, .5 * (y1 - y0) * fraction
    xs = [cx - hx + 2. * hx * i / (nx - 1) if nx > 1 else cx
          for i in range(nx)]
    ys = [cy - hy + 2. * hy * j / (ny - 1) if ny > 1 else cy
          for j in range(ny)]
    out = []
    for j, y in enumerate(ys):
        row = xs if j % 2 == 0 else xs[::-1]
        out += [(x, y, 0.) for x in row]
    return out

def _solve_dense(A, b):
    """Gaussian elimination with partial pivoting (small systems)."""
    n = len(b)
    M = [list(A[i]) + [b[i]] for i in range(n)]
    for c in range(n):
        p = max(range(c, n), key=lambda r: abs(M[r][c]))
        if abs(M[p][c]) < 1e-300:
            raise ZeroDivisionError("singular system")
        M[c], M[p] = M[p], M[c]
        piv = M[c][c]
        for r in range(c + 1, n):
            f = M[r][c] / piv
            if f:
                Mr, Mc = M[r], M[c]
                for k in range(c, n + 1):
                    Mr[k] -= f * Mc[k]
    x = [0.] * n
    for r in range(n - 1, -1, -1):
        x[r] = (M[r][n] - sum(M[r][k] * x[k] for k in range(r + 1, n))) \
            / M[r][r]
    return x

def solve_offsets(core, poses_guess, q, T, sigma_q=0.05, sigma_pose=50.,
                  sigma_psi=math.radians(2.), iters=40):
    """Power-loss recovery solve: line offsets c_i and the poses, with the
    anchors and drum scales known (from the machine file).

    Model (docs/kinematics.md): s_i q_ik = (L_int + l_i(pose_k)) /
    (1 + T_ik/EA) - c_i.  Weak priors keep the poses near the commanded
    ones and psi near the yaw map.  Levenberg-Marquardt, dense normal
    equations (n + 3K <= 35 unknowns).  Returns (offsets, poses, rms_mm)."""
    m = core.model
    n, K = m.n, len(poses_guess)
    nu = n + 3 * K

    def residuals(c, poses, want_jac):
        rows, res = [], []
        for k in range(K):
            x, y, psi = poses[k]
            e = core.eval(x, y, psi)
            if not e.valid:
                return None, None
            base = n + 3 * k
            for i in range(n):
                f = 1. / (1. + T[k][i] / m.EA)
                r = ((m.internal_length + e.length[i]) * f - c[i]
                     - m.lines[i]["scale"] * q[k][i]) / sigma_q
                res.append(r)
                if want_jac:
                    j = e.jac[i]
                    w = f / sigma_q
                    rows.append([(i, -1. / sigma_q), (base, j[0] * w),
                                 (base + 1, j[1] * w), (base + 2, j[2] * w)])
            pg = poses_guess[k]
            res.append((x - pg[0]) / sigma_pose)
            res.append((y - pg[1]) / sigma_pose)
            res.append((psi - core.yaw(x, y)) / sigma_psi)
            if want_jac:
                rows.append([(base, 1. / sigma_pose)])
                rows.append([(base + 1, 1. / sigma_pose)])
                rows.append([(base + 2, 1. / sigma_psi)])
        return res, rows

    poses = [list(p) for p in poses_guess]
    c = []
    for i in range(n):
        vals = []
        for k in range(K):
            e = core.eval(poses[k][0], poses[k][1], poses[k][2])
            f = 1. / (1. + T[k][i] / m.EA)
            vals.append((m.internal_length + e.length[i]) * f
                        - m.lines[i]["scale"] * q[k][i])
        vals.sort()
        c.append(vals[len(vals) // 2])
    res, rows = residuals(c, poses, True)
    if res is None:
        raise ValueError("restore poses outside the valid geometry")
    cost = sum(r * r for r in res)
    lam = 1e-3
    for it in range(iters):
        H = [[0.] * nu for _ in range(nu)]
        g = [0.] * nu
        for row, r in zip(rows, res):
            for a, va in row:
                g[a] += va * r
                Ha = H[a]
                for b_, vb in row:
                    Ha[b_] += va * vb
        improved = False
        while lam < 1e10:
            A = [list(H[a]) for a in range(nu)]
            for a in range(nu):
                A[a][a] += lam * (H[a][a] + 1e-9)
            dx = _solve_dense(A, [-v for v in g])
            c_new = [c[i] + dx[i] for i in range(n)]
            p_new = [[poses[k][a] + dx[n + 3 * k + a] for a in range(3)]
                     for k in range(K)]
            r_new, _ = residuals(c_new, p_new, False)
            if r_new is not None:
                cost_new = sum(r * r for r in r_new)
                if cost_new < cost:
                    improved = True
                    break
            lam *= 10.
        if not improved:
            break
        rel = (cost - cost_new) / max(cost, 1e-30)
        c, poses, cost = c_new, p_new, cost_new
        lam = max(lam / 10., 1e-9)
        res, rows = residuals(c, poses, True)
        if rel < 1e-12 or max(abs(v) for v in dx) < 1e-7:
            break
    data = [r * sigma_q for k in range(K)
            for r in res[k * (n + 3):k * (n + 3) + n]]
    return c, [tuple(p) for p in poses], math.sqrt(
        sum(v * v for v in data) / len(data))

def write_json_atomic(path, data, backup=True):
    if backup and os.path.exists(path):
        shutil.copy2(path, path + ".bak")
    tmp = path + ".tmp"
    with open(tmp, "w") as fh:
        json.dump(data, fh, indent=1)
    os.replace(tmp, path)

def update_machine_anchors(d, anchors_xy):
    """Return a copy of machine dict d with new anchors_xy and per-line
    anchors (z from stock thickness + collar height)."""
    d = json.loads(json.dumps(d))
    d["anchors_xy"] = {k: [float(v[0]), float(v[1])]
                       for k, v in anchors_xy.items()}
    st = float(d["stock_thickness"])
    for l in d["lines"]:
        a = anchors_xy[l["corner"]]
        z = st + float(d["anchor_height_above_stock"][l["level"]])
        l["anchor"] = [float(a[0]), float(a[1]), z]
    return d

def update_machine_stock(d, thickness):
    """Stock thickness change: the pod rides on the stock and the post
    collars are set at fixed heights above the stock top, so every anchor
    z moves with the stock."""
    d = json.loads(json.dumps(d))
    d["stock_thickness"] = float(thickness)
    for l in d["lines"]:
        l["anchor"][2] = float(thickness) + float(
            d["anchor_height_above_stock"][l["level"]])
    return d


######################################################################
# Load cells and safety watchdog
######################################################################

class TensionMonitor:
    """Collects line tensions from Klipper [load_cell <name>] objects
    (load_cell.add_client callbacks: rows [time, grams, counts, tare])."""
    def __init__(self, names, scale=1.0, window=0.5):
        self.names = list(names)
        self.scale = scale
        self.samples = [collections.deque() for _ in names]
        self.window = window
        self.listeners = []         # fn(index, time, tension)
        self.errors = 0
    def on_samples(self, i, msg):
        data = msg.get("data") or []
        dq = self.samples[i]
        for row in data:
            t, grams = row[0], row[1]
            if grams is None:       # load cell not calibrated / tared
                continue
            tension = grams * GRAVITY * 1e-3 * self.scale
            dq.append((t, tension))
            for fn in self.listeners:
                fn(i, t, tension)
        if dq:
            tmax = dq[-1][0]
            while dq and dq[0][0] < tmax - self.window:
                dq.popleft()
        if msg.get("errors"):
            self.errors += 1
        return True
    def latest_time(self, i):
        dq = self.samples[i]
        return dq[-1][0] if dq else None
    def tension(self, i, avg_time=0.1, since=None):
        dq = self.samples[i]
        if not dq:
            return None
        tmax = dq[-1][0]
        lo = tmax - avg_time
        if since is not None:
            lo = max(lo, since)
        vals = [v for t, v in dq if t >= lo]
        if not vals:
            return None
        return sum(vals) / len(vals)
    def tensions(self, avg_time=0.1, since=None):
        return [self.tension(i, avg_time, since)
                for i in range(len(self.names))]

class SafetyWatchdog:
    """Trips when a measured tension stays below low (slack / unhooked /
    cut line) or above high for longer than hold_time while the machine is
    moving.  Evaluated on every load-cell sample."""
    def __init__(self, n, low, high, hold_time, trip_cb):
        self.low, self.high, self.hold_time = low, high, hold_time
        self.trip_cb = trip_cb
        self.bad_since = [None] * n
        self.enabled = True
        self.moving = False
        self.check_low = True       # off during zero/deploy procedures
        self.tripped = None
    def reset(self):
        self.bad_since = [None] * len(self.bad_since)
        self.tripped = None
    def on_sample(self, i, t, tension):
        if not self.enabled or self.tripped:
            return
        low = self.check_low and tension < self.low
        bad = low or tension > self.high
        if not (bad and self.moving):
            self.bad_since[i] = None
            return
        if self.bad_since[i] is None:
            self.bad_since[i] = t
        elif t - self.bad_since[i] >= self.hold_time:
            kind = "slack" if low else "overload"
            self.tripped = (i, kind, tension, t)
            self.trip_cb(i, kind, tension)


######################################################################
# Single-line moves (force_move style, several lines at once)
######################################################################

def calc_move_time(dist, speed, accel):
    axis_r = 1.
    if dist < 0.:
        axis_r = -1.
        dist = -dist
    if not accel or not dist:
        return axis_r, 0., dist / speed, speed
    max_cruise_v2 = dist * accel
    if max_cruise_v2 < speed ** 2:
        speed = math.sqrt(max_cruise_v2)
    accel_t = speed / accel
    accel_decel_d = accel_t * speed
    cruise_t = (dist - accel_decel_d) / speed
    return axis_r, accel_t, cruise_t, speed

class LineMover:
    """Moves line steppers independently of the kinematics (like
    force_move.manual_move, but for several lines at once): each line gets
    its own trapq and a cartesian 'x' stepper kinematics for the duration
    of a session.  MCU step positions are preserved, so the absolute drum
    references stay valid; the toolhead pose must be re-synced after."""
    def __init__(self, printer, steppers):
        self.printer = printer
        self.steppers = steppers
        self.motion_queuing = printer.lookup_object("motion_queuing")
        ffi_main, ffi_lib = chelper.get_ffi()
        self.trapq_append = self.motion_queuing.lookup_trapq_append()
        self.trapqs = [self.motion_queuing.allocate_trapq() for _ in steppers]
        self.sks = [ffi_main.gc(ffi_lib.cartesian_stepper_alloc(b"x"),
                                ffi_lib.free) for _ in steppers]
        self.active = None
        self.cum = [0.] * len(steppers)
    def begin(self, idxs):
        toolhead = self.printer.lookup_object("toolhead")
        toolhead.flush_step_generation()
        se = self.printer.lookup_object("stepper_enable")
        se.set_motors_enable([self.steppers[i].get_name() for i in idxs],
                             True)
        self.active = {}
        for i in idxs:
            s = self.steppers[i]
            prev_sk = s.set_stepper_kinematics(self.sks[i])
            prev_tq = s.set_trapq(self.trapqs[i])
            s.set_position((0., 0., 0.))
            self.active[i] = (prev_sk, prev_tq)
            self.cum[i] = 0.
    def queue(self, deltas, speed, accel=0.):
        """deltas: {line index: stepper mm}.  Returns the duration."""
        toolhead = self.printer.lookup_object("toolhead")
        print_time = toolhead.get_last_move_time()
        dur = 0.
        for i, d in deltas.items():
            if i not in self.active or abs(d) < 1e-9:
                continue
            axis_r, accel_t, cruise_t, cruise_v = calc_move_time(
                d, speed, accel)
            self.trapq_append(self.trapqs[i], print_time, accel_t, cruise_t,
                              accel_t, self.cum[i], 0., 0., axis_r, 0., 0.,
                              0., cruise_v, accel)
            self.cum[i] += d
            dur = max(dur, 2. * accel_t + cruise_t)
        if dur:
            self.motion_queuing.note_mcu_movequeue_activity(print_time + dur)
            toolhead.dwell(dur)
        return dur
    def end(self):
        if self.active is None:
            return
        toolhead = self.printer.lookup_object("toolhead")
        toolhead.flush_step_generation()
        for i, (prev_sk, prev_tq) in self.active.items():
            s = self.steppers[i]
            s.set_trapq(prev_tq)
            s.set_stepper_kinematics(prev_sk)
            self.motion_queuing.wipe_trapq(self.trapqs[i])
        self.active = None
    def move(self, deltas, speed, accel=0.):
        idxs = [i for i, d in deltas.items() if abs(d) >= 1e-9]
        if not idxs:
            return
        self.begin(idxs)
        try:
            self.queue(deltas, speed, accel)
            self.printer.lookup_object("toolhead").wait_moves()
        finally:
            self.end()


######################################################################
# [opentether] printer object
######################################################################

class OpenTether:
    def __init__(self, config):
        self.printer = printer = config.get_printer()
        self.reactor = printer.get_reactor()
        self.name = "opentether"
        self.load_cell_prefix = config.get("load_cell_prefix", "load_cell")
        self.tension_scale = config.getfloat("tension_scale", 1.0, above=0.)
        self.zero_threshold = config.getfloat("zero_threshold", 4.0, above=0.)
        self.zero_speed = config.getfloat("zero_speed", 8.0, above=0.)
        self.zero_max_travel = config.getfloat("zero_max_travel", 3500.,
                                               above=0.)
        self.deploy_speed = config.getfloat("deploy_speed", 40., above=0.)
        self.pull_threshold = config.getfloat("pull_threshold", 6.0, above=0.)
        self.pull_rate = config.getfloat("pull_rate", 20., above=1.)
        self.pull_speed = config.getfloat("pull_speed", 60., above=0.)
        self.pull_release_time = config.getfloat("pull_release_time", 2.0,
                                                 above=0.)
        self.tension_tolerance = config.getfloat("tension_tolerance", 1.5,
                                                 above=0.)
        self.tension_speed = config.getfloat("tension_speed", 10., above=0.)
        self.slack_threshold = config.getfloat("slack_threshold", 2.0,
                                               minval=0.)
        self.settle_time = config.getfloat("settle_time", 0.4, minval=0.)
        self.move_speed = config.getfloat("move_speed", 40., above=0.)
        self.max_rebalance = config.getfloat("max_rebalance", 15., above=0.)
        self.restore_spread = config.getfloat("restore_spread", 120., above=0.)
        self.data_dir = config.get("data_dir", None)
        self.solver_python = config.get("solver_python", sys.executable)
        self.solver_timeout = config.getfloat("solver_timeout", 600., above=1.)
        self.safety_enable = config.getboolean("safety_enable", True)
        self.safety_action = config.getchoice(
            "safety_action", {"pause": "pause", "shutdown": "shutdown"},
            "pause")
        self.safety_low_factor = config.getfloat("safety_low_factor", 0.5)
        self.safety_high_factor = config.getfloat("safety_high_factor", 1.2)
        self.safety_time = config.getfloat("safety_time", 0.1, above=0.)
        self.stale_time = config.getfloat("safety_stale_time", 0.5, above=0.)
        self.kin = self.toolhead = None
        self.monitor = self.watchdog = self.mover = None
        self.ref_mcu = []           # MCU step count at drum theta = 0
        self.ref_source = []        # "zero" | "restore" | None
        self.tape = {}
        self.last_cal = None
        self.state = "startup"
        self.busy = False
        self.missing_cells = []
        self.ready_time = 0.
        printer.load_object(config, "homing")
        self.gcode = gcode = printer.lookup_object("gcode")
        self.prev_G28 = gcode.register_command("G28", None)
        gcode.register_command("G28", self.cmd_G28)
        for cmd in ("STATUS", "ZERO", "DEPLOY", "TENSION", "TAPE",
                    "CALIBRATE", "HOME", "RESTORE", "SET_STOCK", "SAFETY",
                    "RELOAD", "SAVE_STATE", "RELEASE"):
            func = getattr(self, "cmd_TETHER_" + cmd)
            gcode.register_command("TETHER_" + cmd, func,
                                   desc=getattr(func, "__doc__", None))
        printer.register_event_handler("klippy:connect", self._handle_connect)
        printer.register_event_handler("klippy:ready", self._handle_ready)
        printer.register_event_handler("stepper_enable:motor_off",
                                       self._handle_motor_off)
        printer.register_event_handler("idle_timeout:idle",
                                       self._handle_idle)
    # -- setup
    def _handle_connect(self):
        self.toolhead = self.printer.lookup_object("toolhead")
        self.kin = self.toolhead.get_kinematics()
        if not hasattr(self.kin, "core"):
            raise self.printer.config_error(
                "[opentether] requires 'kinematics: opentether'")
        names = self.kin.get_model().names
        n = len(names)
        self.ref_mcu = [None] * n
        self.ref_source = [None] * n
        self.monitor = TensionMonitor(names, self.tension_scale)
        m = self.kin.get_model()
        self.watchdog = SafetyWatchdog(
            n, m.t_min * self.safety_low_factor,
            m.t_max * self.safety_high_factor, self.safety_time,
            self._safety_trip)
        self.watchdog.enabled = self.safety_enable
        self.monitor.listeners.append(self.watchdog.on_sample)
        self.mover = LineMover(self.printer, self.kin.line_steppers)
        sv = self.printer.lookup_object("save_variables", None)
        if sv is not None:
            v = sv.allVariables
            tape = v.get("opentether_tape")
            if isinstance(tape, dict):
                self.tape = {tuple(k.split("-")): float(val)
                             for k, val in tape.items()}
    def _handle_ready(self):
        missing = []
        for i, name in enumerate(self.monitor.names):
            obj = self.printer.lookup_object(
                "%s %s" % (self.load_cell_prefix, name), None)
            if obj is None:
                missing.append(name)
                continue
            obj.add_client(lambda msg, i=i: self.monitor.on_samples(i, msg))
        if missing:
            logging.warning("opentether: no [%s <line>] for %s; tension"
                            " feedback and the watchdog are disabled for"
                            " these lines", self.load_cell_prefix,
                            ", ".join(missing))
        self.missing_cells = missing
        self.ready_time = self._mcu_time(self.reactor.monotonic())
        self.reactor.register_timer(self._supervise, self.reactor.NOW)
        self.state = "ready"
    def _mcu_time(self, eventtime):
        return self.printer.lookup_object("mcu").estimated_print_time(
            eventtime)
    def _supervise(self, eventtime):
        # 20 Hz: track whether the toolhead is moving, check data freshness
        try:
            print_time, est, lookahead_empty = self.toolhead.check_busy(
                eventtime)
            moving = est < print_time or not lookahead_empty
        except Exception:
            moving = False
        self.watchdog.moving = moving
        if (moving and self.watchdog.enabled and not self.watchdog.tripped
                and self.kin.xy_homed and not self.busy):
            now = self._mcu_time(eventtime)
            for i, name in enumerate(self.monitor.names):
                if name in getattr(self, "missing_cells", []):
                    continue
                lt = self.monitor.latest_time(i)
                if lt is None:
                    lt = self.ready_time    # never reported since start
                if now - lt > self.stale_time:
                    self.watchdog.tripped = (i, "stale", None, now)
                    self._safety_trip(i, "stale", None)
                    break
        return eventtime + 0.05
    def _safety_trip(self, i, kind, tension):
        name = self.monitor.names[i]
        if kind == "stale":
            msg = "load cell data for line %s stopped" % (name,)
        else:
            msg = ("line %s %s: %.1f N (limits %.1f..%.1f N for > %.0f ms)"
                   % (name, kind, tension, self.watchdog.low,
                      self.watchdog.high, 1000. * self.safety_time))
        logging.error("opentether safety: %s", msg)
        if self.safety_action == "shutdown":
            self.printer.invoke_shutdown("OpenTether safety: " + msg)
            return
        # Called from a load-cell callback: do the pause from the reactor
        def do_pause(eventtime):
            try:
                pr = self.printer.lookup_object("pause_resume", None)
                if pr is not None:
                    pr.send_pause_command()
                self.gcode.respond_raw("!! OpenTether safety: %s" % (msg,))
                self.gcode.run_script("PAUSE")
            except Exception:
                logging.exception("opentether: PAUSE failed")
        self.reactor.register_callback(do_pause)
    def _handle_motor_off(self):
        self.ref_mcu = [None] * len(self.ref_mcu)
        self.ref_source = [None] * len(self.ref_source)
        self.state = "motors off (position lost)"
    def _handle_idle(self, print_time):
        if self.kin is not None and self.kin.xy_homed:
            self.reactor.register_callback(
                lambda e: self._save_state(from_command=False))
    # -- helpers
    def _model(self):
        return self.kin.get_model()
    def _lines_arg(self, gcmd, default="ALL"):
        names = self._model().names
        arg = gcmd.get("LINE", default)
        if arg.upper() == "ALL":
            return list(range(len(names)))
        out = []
        for a in arg.split(","):
            a = a.strip().lower()
            if a not in names:
                raise gcmd.error("Unknown line '%s' (lines: %s)"
                                 % (a, ", ".join(names)))
            out.append(names.index(a))
        return out
    def _require_cells(self, gcmd, idxs):
        miss = [self.monitor.names[i] for i in idxs
                if self.monitor.names[i] in getattr(self, "missing_cells", [])]
        if miss:
            raise gcmd.error("No load cell for line(s) %s" % ", ".join(miss))
    def _settle(self, delay=None):
        """Wait for the motion to finish plus delay, then for fresh
        load-cell samples taken after that point."""
        self.toolhead.wait_moves()
        delay = self.settle_time if delay is None else delay
        now = self.reactor.monotonic()
        t0 = self._mcu_time(now)
        self.reactor.pause(now + delay)
        deadline = self.reactor.monotonic() + 2.
        while True:
            lt = [self.monitor.latest_time(i)
                  for i in range(len(self.monitor.names))
                  if self.monitor.names[i] not in self.missing_cells]
            if all(t is not None and t >= t0 + delay for t in lt):
                return t0 + .5 * delay
            if self.reactor.monotonic() > deadline:
                raise self.printer.command_error(
                    "OpenTether: no fresh load-cell data")
            self.reactor.pause(self.reactor.monotonic() + 0.05)
    def _measured(self, since=None, avg=0.2):
        return self.monitor.tensions(avg, since)
    def _abs_positions(self, allow_commanded=False):
        out = []
        for i, s in enumerate(self.kin.line_steppers):
            if self.ref_mcu[i] is None:
                if allow_commanded:
                    out.append(s.get_commanded_position())
                    continue
                raise self.printer.command_error(
                    "Line %s has no drum reference: run TETHER_ZERO (lines"
                    " unhooked) or TETHER_RESTORE" % (self.monitor.names[i],))
            out.append((s.get_mcu_position() - self.ref_mcu[i])
                       * s.get_step_dist())
        return out
    def _line_stiffness(self, i, pos):
        m = self._model()
        L0 = self.kin.core.unstretched_from_position(i, pos)
        return m.EA / max(L0, 50.)
    def _set_pose(self, pose, homed=True):
        z = self.toolhead.get_position()[2]
        self.toolhead.set_position([pose[0], pose[1], z],
                                   homing_axes="xy" if homed else "")
    def _rebalance_to_plan(self, pose):
        """Move every line to the IK position for pose (planned tension
        distribution) and declare that pose."""
        ev = self.kin.core.eval(pose[0], pose[1])
        if not ev.valid:
            raise self.printer.command_error("pose outside valid geometry")
        cur = self._abs_positions()
        deltas = {i: ev.pos[i] - cur[i] for i in range(len(cur))}
        worst = max(abs(v) for v in deltas.values())
        if worst > self.max_rebalance:
            raise self.printer.command_error(
                "OpenTether: rebalancing would move a line %.1f mm (limit"
                " %.1f): model and machine disagree" % (worst,
                                                        self.max_rebalance))
        self.mover.move(deltas, self.tension_speed)
        self._set_pose((pose[0], pose[1]))
        return worst
    def _save_state(self, from_command=True):
        """Persist the pose (save_variables).  from_command: called from a
        G-code handler (the gcode mutex is held, so run_script would
        deadlock); False from reactor callbacks."""
        p = None if self.kin is None else self.kin.current_pose()
        sv = self.printer.lookup_object("save_variables", None)
        if p is None or sv is None:
            return
        val = [round(p[0], 3), round(p[1], 3), round(p[2], 6)]
        script = "SAVE_VARIABLE VARIABLE=opentether_pose VALUE=\"%s\"" % (val,)
        try:
            if from_command:
                self.gcode.run_script_from_command(script)
            else:
                self.gcode.run_script(script)
        except Exception:
            logging.exception("opentether: save state failed")
    def _saved_pose(self):
        sv = self.printer.lookup_object("save_variables", None)
        if sv is None:
            return None
        p = sv.allVariables.get("opentether_pose")
        if isinstance(p, (list, tuple)) and len(p) == 3:
            return tuple(float(v) for v in p)
        return None
    def _config_dir(self):
        if self.data_dir:
            return os.path.expanduser(self.data_dir)
        cfg = self.printer.get_start_args().get("config_file", "")
        return os.path.dirname(os.path.abspath(cfg))
    def _wait_idle_before_model_change(self):
        self.toolhead.wait_moves()
    def _reload(self):
        self._wait_idle_before_model_change()
        return self.kin.reload_machine()
    def _procedure(self, gcmd, check_low=False):
        if self.busy:
            raise gcmd.error("Another TETHER_ procedure is running")
        return _Procedure(self, check_low)
    # -- G28 wrapper
    def cmd_G28(self, gcmd):
        if gcmd.get("X", None) is not None or gcmd.get("Y", None) is not None:
            raise gcmd.error(XY_HOME_MSG)
        if gcmd.get("Z", None) is None:
            gcmd.respond_info("G28: homing Z only. " + XY_HOME_MSG)
            gcmd = self.gcode.create_gcode_command("G28", "G28 Z", {"Z": "0"})
        self.prev_G28(gcmd)
    # -- commands
    def cmd_TETHER_STATUS(self, gcmd):
        """Report line payouts, planned/measured tensions, wraps and pose"""
        m = self._model()
        kin = self.kin
        pose = kin.current_pose()
        ev = kin.core.eval(pose[0], pose[1]) if pose else None
        meas = self._measured()
        pos = self._abs_positions(allow_commanded=True)
        lines = ["%-7s %9s %8s %8s %7s %6s" % ("line", "payout", "T_plan",
                                                "T_meas", "wrap", "ref")]
        for i, name in enumerate(m.names):
            q = kin.core.payout_from_position(pos[i])
            tp = ("%8.1f" % ev.T[i]) if ev and ev.valid else "       -"
            tm = ("%8.1f" % meas[i]) if meas[i] is not None else "       -"
            wr = (("%6.1f" % math.degrees(ev.wrap[i])) + "d"
                  if ev and ev.valid else "      -")
            ref = self.ref_source[i] or "-"
            lines.append("%-7s %9.2f %s %s %s %6s" % (name, q, tp, tm, wr,
                                                       ref))
        if pose:
            lines.append("pose x=%.3f y=%.3f yaw=%.3fdeg (%s)" % (
                pose[0], pose[1], math.degrees(pose[2]),
                "homed" if kin.xy_homed else "NOT homed"))
        else:
            lines.append("pose unknown (run TETHER_HOME)")
        cal = m.calibration
        if cal:
            lines.append("calibration: %s rms=%.3f mm (%s)" % (
                cal.get("method", "?"), float(cal.get("rms_mm", float("nan"))),
                cal.get("timestamp", "")))
        else:
            lines.append("calibration: none (nominal anchors)")
        if self.tape:
            lines.append("tape: " + " ".join(
                "%s-%s=%.1f" % (a, b, v) for (a, b), v in self.tape.items()))
        st = kin.core.stats()
        lines.append("kinematics: %d geometry errors, %d wrap warnings,"
                     " %d infeasible evaluations" % (
                         st["geometry_errors"], st["wrap_warnings"],
                         st["infeasible"]))
        wd = self.watchdog
        lines.append("safety: %s, action=%s, limits %.1f..%.1f N%s" % (
            "on" if wd.enabled else "OFF", self.safety_action, wd.low,
            wd.high, (" TRIPPED (%s %s)" % (m.names[wd.tripped[0]],
                                            wd.tripped[1]))
            if wd.tripped else ""))
        if gcmd.get_int("MAP", 0):
            lines.append("workspace (top = +y):\n" + kin.grid.to_text())
        gcmd.respond_info("\n".join(lines))
    def cmd_TETHER_ZERO(self, gcmd):
        """Retract lines until the terminals seat; sets drum theta = 0"""
        idxs = self._lines_arg(gcmd)
        self._require_cells(gcmd, idxs)
        speed = gcmd.get_float("SPEED", self.zero_speed, above=0.)
        thr = gcmd.get_float("THRESHOLD", self.zero_threshold, above=0.)
        with self._procedure(gcmd, check_low=False):
            self.kin.clear_homing_state("xy")
            for chunk, phase in ((2.0, "coarse"), (0.2, "fine")):
                todo = list(idxs)
                travel = 0.
                while todo:
                    self.mover.move({i: -chunk for i in todo}, speed)
                    travel += chunk
                    since = self._settle(0.15)
                    meas = self._measured(since, avg=0.1)
                    seated = [i for i in todo
                              if meas[i] is not None and meas[i] > thr]
                    for i in seated:
                        todo.remove(i)
                    if travel > self.zero_max_travel:
                        raise gcmd.error(
                            "TETHER_ZERO: lines %s did not seat after %.0f mm"
                            % (", ".join(self.monitor.names[i] for i in todo),
                               travel))
                if phase == "coarse":
                    # back off and re-approach slowly
                    self.mover.move({i: 3.0 for i in idxs}, speed)
                    self._settle(0.15)
            # The seat is detected up to one fine chunk past the contact
            # point.  With the terminal against its seat only the internal
            # run (drum -> exit) stretches, k = EA / internal_length, so
            # contact (theta = 0) was T/k before the current position.
            since = self._settle(0.15)
            meas = self._measured(since, avg=0.1)
            m = self._model()
            k_seat = m.EA / max(m.internal_length, 1.)
            for i in idxs:
                s = self.kin.line_steppers[i]
                back = max(meas[i], 0.) / k_seat
                self.ref_mcu[i] = s.get_mcu_position() + back / s.get_step_dist()
                self.ref_source[i] = "zero"
            self.state = "zeroed"
        gcmd.respond_info("TETHER_ZERO: %s seated, drum references set" %
                          ", ".join(self.monitor.names[i] for i in idxs))
    def cmd_TETHER_DEPLOY(self, gcmd):
        """Pay out line for hooking (LENGTH=mm or PULL_TO_EXTEND=1)"""
        idxs = self._lines_arg(gcmd)
        length = gcmd.get_float("LENGTH", None, minval=0.)
        pull = gcmd.get_int("PULL_TO_EXTEND", 0)
        speed = gcmd.get_float("SPEED", self.deploy_speed, above=0.)
        if not pull and length is None:
            raise gcmd.error("TETHER_DEPLOY needs LENGTH=<mm> or"
                             " PULL_TO_EXTEND=1")
        if self.kin.xy_homed:
            gcmd.respond_info("TETHER_DEPLOY: pod position cleared")
        with self._procedure(gcmd, check_low=False):
            self.kin.clear_homing_state("xy")
            if not pull:
                self.mover.move({i: length for i in idxs}, speed)
                gcmd.respond_info("TETHER_DEPLOY: paid out %.1f mm on %s" % (
                    length, ", ".join(self.monitor.names[i] for i in idxs)))
                return
            self._require_cells(gcmd, idxs)
            limit = length if length is not None else self.zero_max_travel
            paid = self._pull_to_extend(gcmd, idxs, limit)
        gcmd.respond_info("TETHER_DEPLOY: " + ", ".join(
            "%s +%.1f mm" % (self.monitor.names[i], paid[i]) for i in idxs))
    def _pull_to_extend(self, gcmd, idxs, limit):
        period = 1. / self.pull_rate
        chunk = self.pull_speed * period
        paid = {i: 0. for i in idxs}
        last_pull = {i: None for i in idxs}
        gcmd.respond_info("Pull the line(s) to extend; release for %.0f s"
                          " to finish" % (self.pull_release_time,))
        start = self.reactor.monotonic()
        self.mover.begin(idxs)
        try:
            while True:
                now = self.reactor.monotonic()
                meas = self.monitor.tensions(avg_time=period)
                pulled = [i for i in idxs if meas[i] is not None
                          and meas[i] > self.pull_threshold
                          and paid[i] + chunk <= limit]
                for i in pulled:
                    last_pull[i] = now
                ahead = (self.toolhead.get_last_move_time()
                         - self._mcu_time(now))
                if pulled and ahead < 3. * period + 0.25:
                    self.mover.queue({i: chunk for i in pulled},
                                     self.pull_speed)
                    for i in pulled:
                        paid[i] += chunk
                seen = [t for t in last_pull.values() if t is not None]
                if seen and not pulled and \
                        now - max(seen) > self.pull_release_time:
                    break
                if not seen and now - start > 30.:
                    break
                self.reactor.pause(now + period)
        finally:
            self.mover.end()
        return paid
    def _tension_loop(self, gcmd, idxs, positions=None, max_iter=60):
        """Take up slack, then pretension.

        A free pod cannot hold every line at exactly t_ref: the tensions
        must balance (W T = 0), which leaves one internal-tension mode for
        4 lines (more for 8).  So: (1) reel in every line that reads below
        slack_threshold, (2) reel all lines in together (moves the
        internal mode, hardly the pod) until the mean tension is t_ref +-
        tolerance and none is slack.  The exact planned distribution is
        set afterwards by _rebalance_to_plan once the pose is known.
        positions: absolute stepper positions for stiffness estimates."""
        m = self._model()
        tol = gcmd.get_float("TOLERANCE", self.tension_tolerance, above=0.)
        for it in range(max_iter):
            since = self._settle()
            meas = self._measured(since)
            if any(meas[i] is None for i in idxs):
                raise gcmd.error("TETHER_TENSION: missing load-cell data")
            slack = [i for i in idxs if meas[i] < self.slack_threshold]
            if slack:
                self.mover.move({i: -5.0 for i in slack}, self.tension_speed)
            else:
                mean = sum(meas[i] for i in idxs) / len(idxs)
                if abs(mean - m.t_ref) <= tol:
                    return meas, it
                # all lines share the correction; stiffness of the line
                # system for a uniform reel-in ~ mean line stiffness
                ks = [self._line_stiffness(i, positions[i] if positions
                                           else 1500.) for i in idxs]
                d = -0.7 * (m.t_ref - mean) / (sum(ks) / len(ks))
                d = max(-5., min(5., d))
                self.mover.move({i: d for i in idxs}, self.tension_speed)
            if positions:
                positions = self._abs_positions(allow_commanded=True)
        raise gcmd.error("TETHER_TENSION: did not converge")
    def cmd_TETHER_TENSION(self, gcmd):
        """Take up slack to t_ref, locate the pod by forward kinematics"""
        n = len(self._model().names)
        idxs = list(range(n))
        self._require_cells(gcmd, idxs)
        if any(r is None for r in self.ref_mcu):
            raise gcmd.error("TETHER_TENSION needs drum references: run"
                             " TETHER_ZERO first (or TETHER_RESTORE)")
        with self._procedure(gcmd, check_low=False):
            pose, rms = self._tension_and_locate(gcmd, idxs)
        gcmd.respond_info("TETHER_TENSION: pod at x=%.2f y=%.2f yaw=%.2fdeg"
                          " (FK rms %.3f mm)" % (pose[0], pose[1],
                                                 math.degrees(pose[2]), rms))
    def _tension_and_locate(self, gcmd, idxs, guess=None):
        meas, it = self._tension_loop(gcmd, idxs,
                                      self._abs_positions(True))
        pos = self._abs_positions()
        guess = guess or self.kin.current_pose() or self._saved_pose()
        pose, rms, ev = self.kin.core.forward(pos, guess=guess, tensions=meas)
        if not self.kin.grid.point_ok(pose[0], pose[1]):
            gcmd.respond_info("warning: pod is outside the feasible"
                              " workspace at x=%.1f y=%.1f" % pose[:2])
        self._rebalance_to_plan(pose)
        self._save_state()
        return self.kin.current_pose(), rms
    def cmd_TETHER_TAPE(self, gcmd):
        """Store tape measurements between posts and set anchors"""
        tape = {}
        for key, pair in TAPE_KEYS:
            v = gcmd.get_float(key, None, above=0.)
            if v is not None:
                tape[pair] = v
        need = [k for k, p in TAPE_KEYS[:5] if p not in tape]
        if need:
            raise gcmd.error("TETHER_TAPE needs %s" % (", ".join(need),))
        anchors, src = anchors_from_tape(tape)
        chk = tape_check(tape, anchors)
        self.tape = tape
        path = self.kin.machine_path
        with open(path) as fh:
            d = json.load(fh)
        d = update_machine_anchors(d, anchors)
        cal = d.get("calibration") or {}
        cal = dict(cal, tape={"%s-%s" % k: v for k, v in tape.items()},
                   anchors_from="tape")
        d["calibration"] = cal
        self._wait_idle_before_model_change()
        write_json_atomic(path, d)
        self._reload()
        sv = self.printer.lookup_object("save_variables", None)
        if sv is not None:
            val = {"%s-%s" % k: v for k, v in tape.items()}
            self.gcode.run_script_from_command(
                "SAVE_VARIABLE VARIABLE=opentether_tape VALUE=\"%s\"" % (val,))
        msg = ["TETHER_TAPE (%s): anchors" % (src,)]
        for c in ("bl", "br", "tr", "tl"):
            msg.append("  %s = (%.1f, %.1f)" % (c, anchors[c][0], anchors[c][1]))
        if chk is not None:
            msg.append("  BR-TL check: %+.1f mm%s" % (
                chk, "  <-- re-measure" if abs(chk) > 5. else ""))
        gcmd.respond_info("\n".join(msg))
    def cmd_TETHER_CALIBRATE(self, gcmd):
        """Self-calibration: measure poses, run solver, reload machine"""
        if not self.kin.xy_homed:
            raise gcmd.error("TETHER_CALIBRATE: run TETHER_TENSION first")
        nx = gcmd.get_int("NX", 7, minval=2)
        ny = gcmd.get_int("NY", 4, minval=2)
        frac = gcmd.get_float("FRACTION", 0.7, above=0., maxval=0.95)
        speed = gcmd.get_float("SPEED", self.move_speed, above=0.)
        solve = gcmd.get_int("SOLVE", 1)
        m = self._model()
        self._require_cells(gcmd, list(range(m.n)))
        poses = plan_poses_local(m, nx, ny, frac)
        rec = {"poses_guess": [], "q": [], "T": []}
        z = self.toolhead.get_position()[2]
        with self._procedure(gcmd, check_low=True):
            for k, (x, y, _) in enumerate(poses):
                if not self.kin.grid.point_ok(x, y):
                    gcmd.respond_info("skip pose %d (%.0f, %.0f): outside"
                                      " workspace" % (k, x, y))
                    continue
                self.toolhead.manual_move([x, y, z], speed)
                T, it = self._balance_at(gcmd, x, y)
                pos = self._abs_positions()
                q = [self.kin.core.payout_from_position(p) for p in pos]
                psi = self.kin.core.yaw(x, y)
                rec["poses_guess"].append([x, y, psi])
                rec["q"].append(q)
                rec["T"].append(T)
                gcmd.respond_info("pose %d/%d (%.0f, %.0f): %d corrections,"
                                  " T %.1f..%.1f N" % (k + 1, len(poses), x, y,
                                                       it, min(T), max(T)))
            # back to the centre
            cx, cy = m.center()
            self.toolhead.manual_move([cx, cy, z], speed)
            self.toolhead.wait_moves()
        data = {"schema": 1, "machine_file": self.kin.machine_path,
                "names": m.names,
                "poses_guess": rec["poses_guess"], "q": rec["q"],
                "T": rec["T"],
                "tape": {"%s-%s" % k: v for k, v in self.tape.items()},
                "timestamp": time.strftime("%Y-%m-%dT%H:%M:%S")}
        path = os.path.join(self._config_dir(), "opentether_caldata_%s.json"
                            % time.strftime("%Y%m%d-%H%M%S"))
        write_json_atomic(path, data, backup=False)
        gcmd.respond_info("TETHER_CALIBRATE: %d poses written to %s"
                          % (len(rec["q"]), path))
        if not solve:
            return
        self._run_solver(gcmd, path)
    def _balance_at(self, gcmd, x, y, max_iter=4):
        """Small per-line corrections toward the planned tensions."""
        tol = self.tension_tolerance
        planned = self.kin.core.eval(x, y).T
        it = 0
        for it in range(max_iter):
            since = self._settle()
            meas = self._measured(since)
            err = [meas[i] - planned[i] for i in range(len(planned))]
            if max(abs(e) for e in err) <= tol:
                return meas, it
            pos = self._abs_positions()
            deltas = {}
            for i, e in enumerate(err):
                if abs(e) > tol:
                    d = 0.6 * e / self._line_stiffness(i, pos[i])
                    deltas[i] = max(-2., min(2., d))
            self.mover.move(deltas, self.tension_speed)
        since = self._settle()
        return self._measured(since), it + 1
    def _solver_cmd(self, data_path):
        mp = self.kin.machine_path
        return [self.solver_python, "-m", "opentether.cli", "solve-cal",
                data_path, "--machine", mp, "-o", mp]
    def _solver_available(self):
        try:
            r = subprocess.run([self.solver_python, "-c",
                                "import opentether.cli"],
                               capture_output=True, timeout=30)
            return r.returncode == 0
        except Exception:
            return False
    def _run_solver(self, gcmd, data_path):
        cmd = self._solver_cmd(data_path)
        if not self._solver_available():
            gcmd.respond_info(
                "Calibration solver (opentether.cli) is not installed for %s."
                "\nRun on the host:\n  %s\nthen TETHER_RELOAD" % (
                    self.solver_python, " ".join(cmd)))
            return
        mp = self.kin.machine_path
        shutil.copy2(mp, mp + ".precal")
        gcmd.respond_info("Running: " + " ".join(cmd))
        proc = subprocess.Popen(cmd, stdout=subprocess.PIPE,
                                stderr=subprocess.STDOUT)
        start = self.reactor.monotonic()
        while proc.poll() is None:
            if self.reactor.monotonic() - start > self.solver_timeout:
                proc.kill()
                raise gcmd.error("calibration solver timed out")
            self.reactor.pause(self.reactor.monotonic() + 0.5)
        out = proc.stdout.read().decode(errors="replace")
        if proc.returncode:
            shutil.copy2(mp + ".precal", mp)
            raise gcmd.error("calibration solver failed (%d):\n%s" % (
                proc.returncode, out[-2000:]))
        self._reload()
        cal = self._model().calibration or {}
        sig = cal.get("anchor_sigma_mm", {})
        lines = ["TETHER_CALIBRATE: rms %.3f mm, converged=%s" % (
            float(cal.get("rms_mm", float("nan"))), cal.get("converged"))]
        for c in ("br", "tr", "tl"):
            if c in sig:
                lines.append("  sigma %s = %s mm" % (
                    c, ", ".join("%.2f" % v for v in sig[c])))
        if out.strip():
            lines.append(out.strip()[-1000:])
        self.last_cal = cal
        gcmd.respond_info("\n".join(lines))
    def cmd_TETHER_HOME(self, gcmd):
        """Locate the pod: re-tension + FK, or TETHER_RESTORE if needed"""
        if all(r is not None for r in self.ref_mcu):
            return self.cmd_TETHER_TENSION(gcmd)
        gcmd.respond_info("TETHER_HOME: no drum references (power loss or"
                          " restart) -> TETHER_RESTORE")
        return self.cmd_TETHER_RESTORE(gcmd)
    def cmd_TETHER_RESTORE(self, gcmd):
        """Power-loss recovery: re-tension, small poses, solve offsets"""
        m = self._model()
        n = m.n
        idxs = list(range(n))
        self._require_cells(gcmd, idxs)
        npose = gcmd.get_int("POSES", 5, minval=4, maxval=9)
        spread = gcmd.get_float("SPREAD", self.restore_spread, above=5.)
        speed = gcmd.get_float("SPEED", self.move_speed, above=0.)
        saved = self._saved_pose()
        gx = gcmd.get_float("X", saved[0] if saved else m.center()[0])
        gy = gcmd.get_float("Y", saved[1] if saved else m.center()[1])
        z = self.toolhead.get_position()[2]
        with self._procedure(gcmd, check_low=False):
            # 1. take up slack (no position knowledge needed)
            meas, _ = self._tension_loop(gcmd, idxs, None)
            # 2. provisional drum references from the guessed pose
            ev = self.kin.core.eval(gx, gy)
            if not ev.valid:
                raise gcmd.error("restore guess outside valid geometry")
            for i, s in enumerate(self.kin.line_steppers):
                # stretch at the measured tension, not the planned one
                L0 = (m.internal_length + ev.length[i]) / (1. + meas[i] / m.EA)
                p = self.kin.core.position_from_unstretched(i, L0)
                self.ref_mcu[i] = s.get_mcu_position() - p / s.get_step_dist()
                self.ref_source[i] = "provisional"
            self._set_pose((gx, gy))
            # 3. small poses
            pat = [(0, 0), (1, 0), (-1, 0), (0, 1), (0, -1), (1, 1),
                   (-1, -1), (1, -1), (-1, 1)][:npose]
            pg, Q, TT = [], [], []
            for dx, dy in pat:
                x, y = gx + dx * spread, gy + dy * spread
                if not self.kin.grid.point_ok(x, y):
                    continue
                self.toolhead.manual_move([x, y, z], speed)
                # keep the lines in range: a wrong provisional model
                # over- or under-tensions them along the way
                T, _ = self._tension_loop(gcmd, idxs, None)
                pos = self._abs_positions()
                pg.append((x, y, self.kin.core.yaw(x, y)))
                Q.append([self.kin.core.payout_from_position(p) for p in pos])
                TT.append(T)
            if len(pg) < 4:
                raise gcmd.error("TETHER_RESTORE: too few reachable poses")
            # 4. solve offsets with anchors and scales fixed
            c, poses, rms = solve_offsets(self.kin.core, pg, Q, TT)
            worst = max(math.hypot(p[0] - g[0], p[1] - g[1])
                        for p, g in zip(poses, pg))
            if rms > 1.0 or worst > 3. * spread or max(
                    abs(p[2]) for p in poses) > 0.2:
                self.ref_mcu = [None] * n
                self.ref_source = [None] * n
                self.kin.clear_homing_state("xy")
                raise gcmd.error(
                    "TETHER_RESTORE: offset fit failed (rms %.2f mm, pose"
                    " shift %.0f mm). Give a better X= Y= guess or re-zero"
                    " (TETHER_ZERO)" % (rms, worst))
            # 5. fold the offset change into the drum references so the
            #    machine-file offsets (seat references) stay authoritative
            cur = self._abs_positions()
            for i, s in enumerate(self.kin.line_steppers):
                l = m.lines[i]
                q = self.kin.core.payout_from_position(cur[i])
                q_true = q + (c[i] - l["offset"]) / l["scale"]
                p_true = self.kin.core.drum_angle(q_true) * m.drum_radius
                self.ref_mcu[i] = s.get_mcu_position() - p_true / s.get_step_dist()
                self.ref_source[i] = "restore"
            # 6. locate and declare
            since = self._settle()
            T = self._measured(since)
            pose, fk_rms, _ = self.kin.core.forward(
                self._abs_positions(), guess=poses[-1], tensions=T)
            self._rebalance_to_plan(pose)
            self._save_state()
        gcmd.respond_info(
            "TETHER_RESTORE: %d poses, offset fit rms %.3f mm; pod at"
            " x=%.2f y=%.2f" % (len(pg), rms, pose[0], pose[1]))
    def cmd_TETHER_SET_STOCK(self, gcmd):
        """Set stock thickness (moves anchor z with the collars)"""
        th = gcmd.get_float("THICKNESS", minval=0., maxval=200.)
        path = self.kin.machine_path
        with open(path) as fh:
            d = json.load(fh)
        d = update_machine_stock(d, th)
        self._wait_idle_before_model_change()
        write_json_atomic(path, d)
        self._reload()
        gcmd.respond_info("TETHER_SET_STOCK: stock %.2f mm, anchors z"
                          " updated" % (th,))
    def cmd_TETHER_SAFETY(self, gcmd):
        """Query/enable the load-cell watchdog (ENABLE=0|1 ACTION=...)"""
        en = gcmd.get_int("ENABLE", None)
        act = gcmd.get("ACTION", None)
        if en is not None:
            self.watchdog.enabled = bool(en)
        if act is not None:
            if act.lower() not in ("pause", "shutdown"):
                raise gcmd.error("ACTION must be pause or shutdown")
            self.safety_action = act.lower()
        if gcmd.get_int("RESET", 1 if en else 0):
            self.watchdog.reset()
        wd = self.watchdog
        gcmd.respond_info(
            "TETHER_SAFETY: %s, action=%s, slack < %.1f N, overload > %.1f N,"
            " hold %.0f ms%s" % ("enabled" if wd.enabled else "DISABLED",
                                 self.safety_action, wd.low, wd.high,
                                 1000. * wd.hold_time,
                                 ", tripped" if wd.tripped else ""))
    def cmd_TETHER_RELOAD(self, gcmd):
        """Re-read the machine file (after an external calibration)"""
        self._reload()
        gcmd.respond_info("TETHER_RELOAD: %s loaded" % (self.kin.machine_path,))
    def cmd_TETHER_SAVE_STATE(self, gcmd):
        """Save the current pose for power-loss recovery"""
        self._save_state()
    def cmd_TETHER_RELEASE(self, gcmd):
        """Disable all line motors (CONFIRM=1); position is lost"""
        if not gcmd.get_int("CONFIRM", 0):
            raise gcmd.error("TETHER_RELEASE drops line tension; use CONFIRM=1")
        self.printer.lookup_object("stepper_enable").motor_off()
    def get_status(self, eventtime):
        m = self.kin.get_model() if self.kin else None
        out = {"state": self.state, "busy": self.busy,
               "safety_tripped": bool(self.watchdog and self.watchdog.tripped)}
        if m is None or self.monitor is None:
            return out
        meas = self.monitor.tensions()
        out["lines"] = {name: {"measured_N": None if meas[i] is None
                               else round(meas[i], 2),
                               "ref": self.ref_source[i]}
                        for i, name in enumerate(m.names)}
        out["calibrated"] = bool(m.calibration and m.calibration.get("rms_mm")
                                 is not None)
        return out

class _Procedure:
    """Context manager: marks the module busy and relaxes the slack check
    of the watchdog (lines are deliberately slack while zeroing)."""
    def __init__(self, ot, check_low):
        self.ot, self.check_low = ot, check_low
    def __enter__(self):
        self.ot.busy = True
        self.prev = self.ot.watchdog.check_low
        self.ot.watchdog.check_low = self.check_low
        return self
    def __exit__(self, *exc):
        self.ot.busy = False
        self.ot.watchdog.check_low = self.prev
        return False

def load_config(config):
    return OpenTether(config)
