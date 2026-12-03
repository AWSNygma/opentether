# OpenTether machine procedures: zeroing, deploying, tensioning, tape
# entry, self-calibration, tension trim, power-loss recovery and job
# resume, the E-stop input and the load-cell watchdog.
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
import collections, json, logging, math, os, shutil, subprocess, sys, time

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
            e = core.eval(x, y, psi, tensions=T[k])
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
            e = core.eval(poses[k][0], poses[k][1], poses[k][2],
                          tensions=T[k])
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


def parse_float_list(text):
    """"15, 45" -> [15.0, 45.0]"""
    return [float(v) for v in str(text).replace(";", ",").split(",")
            if v.strip()]

def trim_update(err, stiffness, sigma_T=1.0, sigma_c=0.2, max_step=0.3,
                done=None):
    """Damped least-squares length correction for TETHER_TRIM.

    err[i] = measured - planned tension (N), stiffness[i] = dT/dL0 of line
    i with the pod held by friction (N/mm, line in series with its post).
    Minimises sum (err - k d)^2 / sigma_T^2 + sum d^2 / sigma_c^2, i.e.
    d_i = k_i err_i / (k_i^2 + (sigma_T / sigma_c)^2): lengthen line i by
    d_i (mm of unstretched line).  The prior keeps load-cell noise and bias
    (sigma_T) from turning into large offset changes.  done[i]: what this
    call already applied; |done + d| is kept <= max_step."""
    lam = (sigma_T / sigma_c) ** 2
    out = []
    for i, (e, k) in enumerate(zip(err, stiffness)):
        d = k * e / (k * k + lam)
        prev = 0. if done is None else done[i]
        d = max(-max_step - prev, min(max_step - prev, d))
        out.append(d)
    return out

_GWORD = None

def _gcode_words(line):
    """'G1 X10 Y-2.5 F600 ; cut' -> [('G', 1.0), ('X', 10.0), ...].
    Comments ('; ...' and '( ... )') are dropped."""
    global _GWORD
    if _GWORD is None:
        import re
        _GWORD = re.compile(r"([A-Za-z])\s*([-+]?[0-9]*\.?[0-9]+)")
    line = line.split(";", 1)[0]
    while "(" in line and ")" in line:
        a = line.index("(")
        b = line.index(")", a)
        line = line[:a] + " " + line[b + 1:]
    tok = line.strip()[:2]
    if len(tok) < 2 or not tok[0].isalpha() or not (
            tok[1].isdigit() or tok[1] in "+-. "):
        return []               # empty, or an extended command (TETHER_...)
    return [(w.upper(), float(v)) for w, v in _GWORD.findall(line)]

def scan_gcode_state(lines, position=None, line_no=None):
    """Modal state of a G-code program just before byte offset `position`
    (or before 1-based line `line_no`): what TETHER_RESUME_JOB needs to
    re-enter the program there.

    lines: iterable of text lines without line ends (file order).  Returns
    a dict: position (byte offset of the resume line), line (1-based),
    x, y, z (last programmed work coordinates, None if never set),
    absolute (G90/G91), feed (mm/min), spindle (M3/M4 on), s, dust
    (M7/M8), inch (G20 seen and active), text (the resume line)."""
    st = {"x": None, "y": None, "z": None, "absolute": True, "feed": None,
          "spindle": False, "s": None, "dust": False, "inch": False}
    pos = 0
    n = 0
    for line in lines:
        n += 1
        if (position is not None and pos >= position) or (
                line_no is not None and n >= line_no):
            st.update(position=pos, line=n, text=line)
            return st
        words = _gcode_words(line)
        g = [v for w, v in words if w == "G"]
        mc = [v for w, v in words if w == "M"]
        vals = dict((w, v) for w, v in words if w not in ("G", "M"))
        for v in g:
            if v == 90:
                st["absolute"] = True
            elif v == 91:
                st["absolute"] = False
            elif v == 20:
                st["inch"] = True
            elif v == 21:
                st["inch"] = False
        # motion: G0-G3, or axis words alone (modal motion)
        motion = any(v in (0, 1, 2, 3) for v in g) or (
            not g and not mc and any(a in vals for a in "XYZ"))
        if "F" in vals:
            st["feed"] = vals["F"]
        if 92 in g:                 # G92: the axes given now read these
            for a in "xyz":
                if a.upper() in vals:
                    st[a] = vals[a.upper()]
        elif motion:
            for a in "xyz":
                A = a.upper()
                if A in vals:
                    if st["absolute"] or st[a] is None:
                        st[a] = vals[A]
                    else:
                        st[a] += vals[A]
        for v in mc:
            if v in (3, 4):
                st["spindle"] = True
                if "S" in vals:
                    st["s"] = vals["S"]
            elif v == 5:
                st["spindle"] = False
            elif v in (7, 8):
                st["dust"] = True
            elif v == 9:
                st["dust"] = False
        pos += len(line.encode()) + 1
    st.update(position=pos, line=n + 1, text="")
    return st


######################################################################
# Load cells and safety watchdog
######################################################################

HX711_SAT = (1 << 23) - 1       # raw count of a saturated HX711

class TensionMonitor:
    """Collects line tensions from Klipper [load_cell <name>] objects
    (load_cell.add_client callbacks: rows [time, grams, counts, tare]).
    listeners: fn(index, time, tension, counts) per sample;
    error_listeners: fn(index, errors, overflows) per batch."""
    def __init__(self, names, scale=1.0, window=1.0):
        self.names = list(names)
        self.scale = scale
        self.samples = [collections.deque() for _ in names]
        self.window = window
        self.listeners = []
        self.error_listeners = []
        self.errors = 0
        self.uncalibrated = set()   # lines whose cell reports no force yet
    def on_samples(self, i, msg):
        data = msg.get("data") or []
        dq = self.samples[i]
        for row in data:
            t, grams = row[0], row[1]
            if grams is None:       # load cell not calibrated / tared
                self.uncalibrated.add(i)
                continue
            self.uncalibrated.discard(i)
            counts = row[2] if len(row) > 2 else None
            tension = grams * GRAVITY * 1e-3 * self.scale
            dq.append((t, tension))
            for fn in self.listeners:
                fn(i, t, tension, counts)
        if dq:
            tmax = dq[-1][0]
            while dq and dq[0][0] < tmax - self.window:
                dq.popleft()
        errs, ovf = msg.get("errors"), msg.get("overflows")
        if errs is not None or ovf is not None:
            for fn in self.error_listeners:
                fn(i, errs or 0, ovf or 0)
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
    """Per-sample checks of every line's load cell.

    Limits (trip after hold_time): slack below `low` while moving (only if
    check_low), overload above `high` (always).  Sensor integrity (always
    armed): raw counts stuck for `stuck_samples` samples, a saturated
    HX711, sample-to-sample jumps faster than max_rate (`glitch_count`
    within `glitch_window` trips), dropouts (gaps longer than four sample
    periods) and HX711 overflow increments (`dropout_count` within
    `dropout_window` trips), and any increase of the reported HX711 error
    counter.  The stale-data and plausibility checks run in the
    [opentether] supervisor and trip through trip()."""
    def __init__(self, n, low, high, hold_time, trip_cb, max_rate=2000.,
                 glitch_count=4, glitch_window=1.0, stuck_samples=40,
                 sample_period=1. / 80., dropout_count=3,
                 dropout_window=2.0):
        self.n = n
        self.low, self.high, self.hold_time = low, high, hold_time
        self.trip_cb = trip_cb
        self.max_rate = max_rate
        self.glitch_count, self.glitch_window = glitch_count, glitch_window
        self.stuck_samples = stuck_samples
        self.sample_period = sample_period
        self.dropout_count, self.dropout_window = dropout_count, dropout_window
        self.enabled = True
        self.moving = False
        self.check_low = True       # off during zero/deploy procedures
        self.tripped = None
        self.events = collections.Counter()
        self.reset()
    def reset(self):
        n = self.n
        self.bad_since = [None] * n
        self.last = [None] * n          # (time, tension, counts)
        self.same = [0] * n
        self.glitches = [collections.deque() for _ in range(n)]
        self.dropouts = [collections.deque() for _ in range(n)]
        self.err_seen = [None] * n
        self.ovf_seen = [None] * n
        self.tripped = None
    def trip(self, i, kind, value, t):
        if self.tripped:
            return
        self.tripped = (i, kind, value, t)
        self.trip_cb(i, kind, value)
    def _event(self, dq, t, window, count, i, kind, value):
        dq.append(t)
        while dq and dq[0] < t - window:
            dq.popleft()
        self.events[kind] += 1
        if len(dq) >= count:
            self.trip(i, kind, value, t)
    def on_errors(self, i, errors, overflows, t=None):
        if not self.enabled or self.tripped:
            return
        if self.err_seen[i] is not None and errors > self.err_seen[i]:
            self.err_seen[i] = errors
            self.trip(i, "sensor error", errors, t)
            return
        self.err_seen[i] = errors
        if self.ovf_seen[i] is not None and overflows > self.ovf_seen[i]:
            tt = t if t is not None else (self.last[i] or (0.,))[0]
            self._event(self.dropouts[i], tt, self.dropout_window,
                        self.dropout_count, i, "dropouts", overflows)
        self.ovf_seen[i] = overflows
    def on_sample(self, i, t, tension, counts=None):
        if not self.enabled or self.tripped:
            return
        prev = self.last[i]
        self.last[i] = (t, tension, counts)
        # sensor integrity
        if counts is not None:
            if counts >= HX711_SAT or counts <= -HX711_SAT - 1:
                self.trip(i, "saturated", tension, t)
                return
            if prev is not None and prev[2] == counts:
                self.same[i] += 1
                if self.same[i] >= self.stuck_samples:
                    self.trip(i, "stuck", tension, t)
                    return
            else:
                self.same[i] = 0
        if prev is not None:
            dt = t - prev[0]
            if dt > 4. * self.sample_period:
                self._event(self.dropouts[i], t, self.dropout_window,
                            self.dropout_count, i, "dropouts", dt)
            if abs(tension - prev[1]) > self.max_rate * max(
                    dt, self.sample_period):
                self._event(self.glitches[i], t, self.glitch_window,
                            self.glitch_count, i, "erratic", tension)
            if self.tripped:
                return
        # tension limits
        low = self.check_low and self.moving and tension < self.low
        high = tension > self.high
        if not (low or high):
            self.bad_since[i] = None
            return
        if self.bad_since[i] is None:
            self.bad_since[i] = t
        elif t - self.bad_since[i] >= self.hold_time:
            self.trip(i, "slack" if low else "overload", tension, t)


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

SAFETY_ACTIONS = {"auto": "auto", "pause": "pause", "shutdown": "shutdown"}
TMC_DRIVERS = ("tmc2209", "tmc2208", "tmc2130", "tmc2240", "tmc5160",
               "tmc2660")
SPINDLE_OBJECTS = ("pwm_tool", "output_pin")

class OpenTether:
    def __init__(self, config):
        self.printer = printer = config.get_printer()
        self.reactor = printer.get_reactor()
        self.name = "opentether"
        self.load_cell_prefix = config.get("load_cell_prefix", "load_cell")
        self.tension_scale = config.getfloat("tension_scale", 1.0, above=0.)
        # TETHER_ZERO (force limited: reduced motor current, small steps)
        self.zero_threshold = config.getfloat("zero_threshold", 4.0, above=0.)
        self.zero_speed = config.getfloat("zero_speed", 8.0, above=0.)
        self.zero_max_travel = config.getfloat("zero_max_travel", 3500.,
                                               above=0.)
        self.zero_current = config.getfloat("zero_current", 0.4, minval=0.)
        self.zero_fine_step = config.getfloat("zero_fine_step", 0.02,
                                              above=0., maxval=0.05)
        self.zero_backoff = config.getfloat("zero_backoff", 0.3, above=0.)
        self.seat_stiffness = config.getfloat("seat_stiffness", None,
                                              above=0.)
        self.seat_check = config.getboolean("seat_check", True)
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
        self.slack_step = config.getfloat("slack_step", 1.0, above=0.,
                                          maxval=5.)
        self.slack_max_travel = config.getfloat("slack_max_travel", 500.,
                                                above=0.)
        self.settle_time = config.getfloat("settle_time", 0.4, minval=0.)
        self.cal_avg_time = config.getfloat("cal_avg_time", 1.0, minval=0.05)
        self.move_speed = config.getfloat("move_speed", 40., above=0.)
        self.travel_segment = config.getfloat("travel_segment", 50., above=1.)
        self.max_rebalance = config.getfloat("max_rebalance", 15., above=0.)
        self.restore_spread = config.getfloat("restore_spread", 120., above=0.)
        self.restore_safe_z = config.getfloat("restore_safe_z", None)
        self.release_tension = config.getfloat("release_tension", 3.0,
                                               above=0.)
        # calibration
        self.cal_t_refs = parse_float_list(config.get("cal_t_refs", "15, 45"))
        self.data_dir = config.get("data_dir", None)
        self.solver_python = config.get("solver_python", sys.executable)
        self.solver_timeout = config.getfloat("solver_timeout", 600., above=1.)
        # TETHER_TRIM and the optional continuous trim
        self.trim_time = config.getfloat("trim_time", 0.5, above=0.)
        self.trim_max_step = config.getfloat("trim_max_step", 0.3, above=0.)
        self.trim_max_total = config.getfloat("trim_max_total", 2.0, above=0.)
        self.trim_sigma_T = config.getfloat("trim_sigma_tension", 1.0,
                                            above=0.)
        self.trim_sigma_c = config.getfloat("trim_sigma_offset", 0.2,
                                            above=0.)
        self.trim_passes = config.getint("trim_passes", 2, minval=1)
        self.trim_tolerance = config.getfloat("trim_tolerance", 1.0, above=0.)
        self.ctrim_enable = config.getboolean("continuous_trim", False)
        self.ctrim_deadband = config.getfloat("continuous_trim_deadband", 3.0,
                                              above=0.)
        self.ctrim_limit = config.getfloat("continuous_trim_limit", 0.5,
                                           above=0.)
        self.ctrim_interval = config.getfloat("continuous_trim_interval", 0.1,
                                              minval=0.1)
        self.ctrim_tau = config.getfloat("continuous_trim_filter", 2.0,
                                         above=0.)
        # safety
        self.safety_enable = config.getboolean("safety_enable", True)
        self.safety_action = config.getchoice("safety_action", SAFETY_ACTIONS,
                                              "auto")
        self.safety_low_factor = config.getfloat("safety_low_factor", 0.5)
        self.safety_overload = config.getfloat("safety_overload_force", 95.,
                                               above=0.)
        self.safety_time = config.getfloat("safety_time", 0.1, above=0.)
        self.stale_time = config.getfloat("safety_stale_time", 0.5, above=0.)
        self.safety_max_rate = config.getfloat("safety_max_rate", 2000.,
                                               above=0.)
        self.safety_stuck = config.getint("safety_stuck_samples", 40,
                                          minval=2)
        self.safety_sum_frac = config.getfloat("safety_sum_tolerance", 0.35,
                                               minval=0.)
        self.safety_sum_min = config.getfloat("safety_sum_min", 25., minval=0.)
        self.safety_line_tol = config.getfloat("safety_line_tolerance", 0.,
                                               minval=0.)
        self.safety_plaus_time = config.getfloat("safety_plausible_time", 0.5,
                                                 above=0.)
        self.router_pins = [v.strip() for v in config.get(
            "router_pins", "router, laser_pwm").split(",") if v.strip()]
        self.router_off_margin = config.getfloat("router_off_margin", 0.05,
                                                 minval=0.)
        # job checkpoint / resume
        self.checkpoint_interval = config.getfloat("checkpoint_interval", 2.,
                                                   above=0.)
        self.job_file = config.get("job_file", "opentether_job.json")
        self.resume_plunge_feed = config.getfloat("resume_plunge_feed", 300.,
                                                  above=0.)
        self.resume_travel_feed = config.getfloat("resume_travel_feed", 1500.,
                                                  above=0.)
        # state
        self.kin = self.toolhead = None
        self.monitor = self.watchdog = self.mover = None
        self.ref_mcu = []           # MCU step count at drum theta = 0
        self.ref_source = []        # "zero" | "restore" | None
        self.tape = {}
        self.last_cal = None
        self.state = "startup"
        self.busy = False
        self.abort_msg = None
        self.trip_msg = None
        self.missing_cells = []
        self.ready_time = 0.
        self.estop_pressed = None
        self._plaus_since = None
        self._ctrim_next = 0.
        self._ctrim_err = None
        self._cp_next = 0.
        self._cp_pending = []
        self._kin_log_next = 0.
        self._kin_log_seen = {}
        self.checkpoint = None
        printer.load_object(config, "homing")
        printer.load_object(config, "stepper_enable")
        self.gcode = gcode = printer.lookup_object("gcode")
        self.prev_G28 = gcode.register_command("G28", None)
        gcode.register_command("G28", self.cmd_G28)
        self.prev_restart = {}
        for cmd in ("RESTART", "FIRMWARE_RESTART", "SAVE_CONFIG"):
            prev = gcode.register_command(cmd, None)
            if prev is None:
                continue
            self.prev_restart[cmd] = prev
            gcode.register_command(
                cmd, (lambda g, c=cmd: self._cmd_guarded_restart(c, g)),
                when_not_ready=(cmd != "SAVE_CONFIG"),
                desc="Restart (refused while the lines may be tensioned;"
                " CONFIRM=1 overrides)")
        self.prev_stepper_enable = None
        for cmd in ("STATUS", "ZERO", "DEPLOY", "TENSION", "TAPE",
                    "CALIBRATE", "HOME", "RESTORE", "SET_STOCK", "SAFETY",
                    "RELOAD", "SAVE_STATE", "RELEASE", "TRIM", "RESUME_JOB"):
            func = getattr(self, "cmd_TETHER_" + cmd)
            gcode.register_command("TETHER_" + cmd, func,
                                   desc=getattr(func, "__doc__", None))
        # E-stop: second NC contact to an MCU input (NC to GND, pull-up:
        # pressed or a broken wire reads 1).  Handled here instead of a
        # [gcode_button] with M112: a gcode_button runs its script through
        # the G-code mutex, which a running TETHER_ procedure holds.
        self.estop_pin = config.get("estop_pin", None)
        if self.estop_pin:
            buttons = printer.load_object(config, "buttons")
            buttons.register_buttons([self.estop_pin], self._estop_cb)
        printer.register_event_handler("klippy:connect", self._handle_connect)
        printer.register_event_handler("klippy:ready", self._handle_ready)
        printer.register_event_handler("klippy:shutdown",
                                       self._handle_shutdown)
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
        self.monitor = TensionMonitor(names, self.tension_scale,
                                      window=max(1.0, self.trim_time + 0.5))
        m = self.kin.get_model()
        if self.safety_overload <= m.t_max:
            raise self.printer.config_error(
                "[opentether] safety_overload_force (%.1f N) must be above"
                " the machine file's t_max (%.1f N)" % (self.safety_overload,
                                                       m.t_max))
        self.watchdog = SafetyWatchdog(
            n, m.t_min * self.safety_low_factor, self.safety_overload,
            self.safety_time, self._safety_trip,
            max_rate=self.safety_max_rate, stuck_samples=self.safety_stuck)
        self.watchdog.enabled = self.safety_enable
        self.monitor.listeners.append(self.watchdog.on_sample)
        self.monitor.error_listeners.append(
            lambda i, e, o: self.watchdog.on_errors(i, e, o,
                                                    self.monitor.latest_time(i)))
        self.mover = LineMover(self.printer, self.kin.line_steppers)
        sv = self.printer.lookup_object("save_variables", None)
        if sv is not None:
            v = sv.allVariables
            tape = v.get("opentether_tape")
            if isinstance(tape, dict):
                self.tape = {tuple(k.split("-")): float(val)
                             for k, val in tape.items()}
        # Never let SET_STEPPER_ENABLE release a tensioned line
        prev = self.gcode.register_command("SET_STEPPER_ENABLE", None)
        if prev is not None:
            self.prev_stepper_enable = prev
            self.gcode.register_command(
                "SET_STEPPER_ENABLE", self._cmd_set_stepper_enable,
                desc="Enable/disable a stepper (line steppers only with"
                " CONFIRM=1 while the lines may be tensioned)")
        self.checkpoint = self._load_job_state()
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
    def _handle_shutdown(self):
        # Motors are disabled on an MCU shutdown: the lines backdrive to
        # roughly the detent force and the drum references are void.
        self.ref_mcu = [None] * len(self.ref_mcu)
        self.ref_source = [None] * len(self.ref_source)
        self.state = "shutdown (position lost: FIRMWARE_RESTART, then" \
            " TETHER_RESTORE)"
        self._write_job_state("shutdown")
    def _mcu_time(self, eventtime):
        return self.printer.lookup_object("mcu").estimated_print_time(
            eventtime)
    def _cells(self):
        return [i for i, name in enumerate(self.monitor.names)
                if name not in self.missing_cells]
    def _lines_may_be_tensioned(self):
        return bool(self.kin is not None and (
            self.kin.xy_homed or any(r is not None for r in self.ref_mcu)))
    # -- supervisor (20 Hz)
    def _supervise(self, eventtime):
        try:
            print_time, est, lookahead_empty = self.toolhead.check_busy(
                eventtime)
            moving = est < print_time or not lookahead_empty
        except Exception:
            moving = False
        wd = self.watchdog
        wd.moving = moving
        now = self._mcu_time(eventtime)
        if wd.enabled and not wd.tripped:
            # stale data: always armed (procedures depend on the cells)
            for i in self._cells():
                lt = self.monitor.latest_time(i)
                if lt is None:
                    lt = self.ready_time    # never reported since start
                if now - lt > self.stale_time:
                    wd.trip(i, "stale", now - lt, now)
                    break
        if (moving and wd.enabled and not wd.tripped and self.kin.xy_homed
                and not self.busy):
            self._check_plausibility(now)
        else:
            self._plaus_since = None
        if self.ctrim_enable and now >= self._ctrim_next:
            self._ctrim_next = now + self.ctrim_interval
            self._continuous_trim(now, moving)
        self._checkpoint_tick(eventtime, now)
        if eventtime >= self._kin_log_next:
            self._kin_log_next = eventtime + 5.
            self._log_kinematics_errors()
        return eventtime + 0.05
    def _log_kinematics_errors(self):
        """Log (at most every 5 s) when step generation hit an invalid
        geometry or an infeasible tension distribution (review F-9)."""
        st = self.kin.core.stats()
        (gx, gy), (ix, iy) = self.kin.core.last_errors()
        for key, xy in (("geometry_errors", (gx, gy)), ("infeasible", (ix, iy))):
            n = st[key]
            if n > self._kin_log_seen.get(key, 0):
                logging.warning("opentether: %d new %s in step generation, last"
                                " at x=%.1f y=%.1f", n - self._kin_log_seen.get(
                                    key, 0), key.replace("_", " "), xy[0], xy[1])
            self._kin_log_seen[key] = n
    def _live_xy(self, print_time, moving=True):
        """Commanded pod position at print_time (from the toolhead trapq,
        as motion_report computes live_position)."""
        mr = self.printer.lookup_object("motion_report", None)
        dtq = None if mr is None else getattr(mr, "trapqs", {}).get("toolhead")
        if dtq is not None:
            try:
                pos, _ = dtq.get_trapq_position(print_time)
            except Exception:
                pos = None
            if pos is not None:
                return pos[0], pos[1]
        if not moving:
            p = self.toolhead.get_position()
            return p[0], p[1]
        return None
    def _check_plausibility(self, now):
        """Measured vs planned tensions at the live pose: the sum over the
        lines (and, if safety_line_tolerance > 0, each line) must stay
        within tolerance; persistent violations trip ("implausible")."""
        cells = self._cells()
        lts = [self.monitor.latest_time(i) for i in cells]
        if not cells or any(t is None for t in lts):
            return
        meas = self.monitor.tensions(avg_time=0.1)
        xy = self._live_xy(min(lts) - 0.05)
        if xy is None:
            self._plaus_since = None
            return
        ev = self.kin.core.eval(xy[0], xy[1])
        if not ev.valid:
            return
        sm = sum(meas[i] for i in cells)
        sp = sum(ev.T[i] for i in cells)
        bad = abs(sm - sp) > max(self.safety_sum_min, self.safety_sum_frac * sp)
        worst, wv = cells[0], 0.
        for i in cells:
            d = abs(meas[i] - ev.T[i])
            if d > wv:
                worst, wv = i, d
        if self.safety_line_tol > 0. and wv > self.safety_line_tol:
            bad = True
        if not bad:
            self._plaus_since = None
            return
        if self._plaus_since is None:
            self._plaus_since = now
        elif now - self._plaus_since >= self.safety_plaus_time:
            self.watchdog.trip(worst, "implausible", sm - sp, now)
    # -- safety actions
    def _spindle_objects(self):
        out = []
        for name in self.router_pins:
            for kind in SPINDLE_OBJECTS:
                obj = self.printer.lookup_object("%s %s" % (kind, name), None)
                if obj is not None:
                    out.append((kind, name, obj))
                    break
        return out
    def _spindle_on(self):
        for kind, name, obj in self._spindle_objects():
            try:
                if float(obj.get_status(None).get("value", 0.)) > 0.:
                    return True
            except Exception:
                return True             # unknown state: assume on
        return False
    def _spindle_off_now(self):
        """Router / laser off without waiting for the motion queue: the
        update is scheduled at the estimated print time + router_off_margin
        (an update queued for a later time cannot be overtaken; the MCU
        shutdown that follows in that case clears it)."""
        for kind, name, obj in self._spindle_objects():
            try:
                if not float(obj.get_status(None).get("value", 0.)) > 0.:
                    continue
                if kind != "pwm_tool":
                    logging.warning("opentether: [output_pin %s] cannot be"
                                    " switched off outside the motion queue;"
                                    " use [pwm_tool %s]", name, name)
                    continue
                mcu = obj.mcu_pin.get_mcu()
                pt = mcu.estimated_print_time(self.reactor.monotonic()) \
                    + self.router_off_margin
                obj.mcu_pin.set_pwm(pt, 0.)
                obj.last_value = 0.
                obj.last_print_time = max(obj.last_print_time, pt)
            except Exception:
                logging.exception("opentether: switching %s off failed", name)
    def _shutdown(self, msg):
        self.printer.invoke_shutdown(msg)
    def _estop_cb(self, eventtime, state):
        self.estop_pressed = bool(state)
        if not state:
            logging.info("opentether: E-stop released")
            return
        logging.error("opentether: E-stop pressed")
        self._spindle_off_now()
        self._shutdown("E-stop pressed (OpenTether estop_pin %s)"
                       % (self.estop_pin,))
    def _safety_trip(self, i, kind, value):
        name = self.monitor.names[i]
        wd = self.watchdog
        if kind == "stale":
            msg = "load cell data for line %s stopped (%.2f s)%s" % (
                name, value, " - cell not calibrated? (LOAD_CELL_CALIBRATE)"
                if i in self.monitor.uncalibrated else "")
        elif kind in ("slack", "overload"):
            msg = ("line %s %s: %.1f N (limits %.1f..%.1f N for > %.0f ms)"
                   % (name, kind, value, wd.low, wd.high,
                      1000. * self.safety_time))
        elif kind == "implausible":
            msg = ("measured tensions do not match the plan (sum off by"
                   " %+.1f N, worst line %s)" % (value, name))
        else:
            msg = "load cell %s: %s (%s)" % (name, kind, value)
        self.trip_msg = msg
        logging.error("opentether safety: %s", msg)
        spindle = self._spindle_on()
        self._spindle_off_now()
        if self.safety_action == "shutdown" or (
                self.safety_action == "auto" and spindle):
            self._shutdown("OpenTether safety: " + msg)
            return
        if self.busy:
            # a TETHER_ procedure holds the G-code mutex: it checks
            # abort_msg between its steps and stops with an error
            self.abort_msg = msg
            self.reactor.register_callback(lambda e: self.gcode.respond_raw(
                "!! OpenTether safety: %s (procedure aborted)" % (msg,)))
            return
        if not (self._printing() or (self.safety_action == "pause"
                                     and wd.moving)):
            self.reactor.register_callback(lambda e: self.gcode.respond_raw(
                "!! OpenTether safety: %s (TETHER_SAFETY RESET=1 after"
                " fixing the cause)" % (msg,)))
            return
        def do_pause(eventtime):
            try:
                pr = self.printer.lookup_object("pause_resume", None)
                if pr is not None:
                    pr.send_pause_command()
                self.gcode.respond_raw("!! OpenTether safety: %s" % (msg,))
                self._write_job_state("trip")
                self.gcode.run_script("PAUSE")
            except Exception:
                logging.exception("opentether: PAUSE failed")
        self.reactor.register_callback(do_pause)
    def _printing(self):
        sd = self.printer.lookup_object("virtual_sdcard", None)
        try:
            return bool(sd is not None and sd.is_active())
        except Exception:
            return False
    def _check_abort(self):
        if self.abort_msg:
            msg, self.abort_msg = self.abort_msg, None
            raise self.printer.command_error(
                "OpenTether safety: %s. Procedure aborted; fix the cause,"
                " then TETHER_SAFETY RESET=1" % (msg,))
    def _handle_motor_off(self):
        self.ref_mcu = [None] * len(self.ref_mcu)
        self.ref_source = [None] * len(self.ref_source)
        self.state = "motors off (position lost)"
    def _handle_idle(self, print_time):
        if self.kin is not None and self.kin.xy_homed:
            self.reactor.register_callback(
                lambda e: self._save_state(from_command=False))
    # -- guarded Klipper commands
    def _cmd_guarded_restart(self, cmd, gcmd):
        if (not self.printer.is_shutdown() and self._lines_may_be_tensioned()
                and not gcmd.get_int("CONFIRM", 0)):
            raise gcmd.error(
                "%s would disable the line motors while the lines may be"
                " tensioned (they backdrive and the position is lost). Run"
                " TETHER_RELEASE CONFIRM=1 first, or %s CONFIRM=1" % (cmd, cmd))
        return self.prev_restart[cmd](gcmd)
    def _cmd_set_stepper_enable(self, gcmd):
        name = gcmd.get("STEPPER", "")
        lines = [s.get_name() for s in self.kin.line_steppers]
        if (name in lines and not gcmd.get_int("ENABLE", 1)
                and self._lines_may_be_tensioned()
                and not gcmd.get_int("CONFIRM", 0)):
            raise gcmd.error(
                "SET_STEPPER_ENABLE: %s holds a line; disabling it drops the"
                " tension and the position. Use TETHER_RELEASE CONFIRM=1 (or"
                " CONFIRM=1 here)" % (name,))
        return self.prev_stepper_enable(gcmd)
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
        self._check_abort()
        delay = self.settle_time if delay is None else delay
        now = self.reactor.monotonic()
        t0 = self._mcu_time(now)
        self.reactor.pause(now + delay)
        deadline = self.reactor.monotonic() + 2.
        while True:
            self._check_abort()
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
    def _rest_average(self, avg):
        """Mean tension per line over the last `avg` seconds, all of them
        at least settle_time after the motion ended."""
        self._settle(self.settle_time + avg)
        return self.monitor.tensions(avg)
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
    def _series_stiffness(self, ev):
        """dT/dL0 per line at a pose, pod held: line (EA / L0) in series
        with its post (machine anchor_stiffness)."""
        m = self._model()
        out = []
        for i in range(m.n):
            c = max(ev.L0[i], 50.) / m.EA
            if m.anchor_stiffness:
                c += 1. / m.anchor_stiffness
            out.append(1. / c)
        return out
    def _set_pose(self, pose, homed=True):
        z = self.toolhead.get_position()[2]
        self.toolhead.set_position([pose[0], pose[1], z],
                                   homing_axes="xy" if homed else "")
    def _move_lines(self, deltas, speed):
        self._check_abort()
        self.mover.move(deltas, speed)
        self._check_abort()
    def _travel(self, x, y, speed, retension=None):
        """XY move of the pod in segments of at most travel_segment mm,
        checking for a watchdog abort between them (a queued move cannot
        be cancelled without an MCU shutdown).  retension=(gcmd, idxs):
        after every segment re-run the tension loop if a line left
        [t_min, 0.85 t_max] (TETHER_RESTORE moves with a provisional
        model whose errors grow with the distance travelled)."""
        p = self.toolhead.get_position()
        dx, dy = x - p[0], y - p[1]
        seg = self.travel_segment if retension is None else min(
            self.travel_segment, 25.)
        nseg = max(1, int(math.ceil(math.hypot(dx, dy) / seg)))
        m = self._model()
        for k in range(1, nseg + 1):
            self._check_abort()
            self.toolhead.manual_move([p[0] + dx * k / nseg,
                                       p[1] + dy * k / nseg, None], speed)
            if nseg > 1 or retension is not None:
                self.toolhead.wait_moves()
            if retension is not None:
                since = self._settle(0.15)
                meas = self._measured(since, avg=0.1)
                idxs = retension[1]
                if any(meas[i] < m.t_min or meas[i] > 0.85 * m.t_max
                       for i in idxs):
                    self._tension_loop(retension[0], idxs, None)
        self._check_abort()
    def _move_to_plan(self, pose, t_ref=None):
        """Move every line to its IK position for pose (planned tension
        distribution around t_ref) without declaring the pose."""
        ev = self.kin.core.eval(pose[0], pose[1], t_ref=t_ref)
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
        self._move_lines(deltas, self.tension_speed)
        return worst, ev
    def _rebalance_to_plan(self, pose):
        """Move every line to the IK position for pose (planned tension
        distribution) and declare that pose."""
        worst, _ = self._move_to_plan(pose)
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
    def _reload(self, reset_trim=False):
        self._wait_idle_before_model_change()
        return self.kin.reload_machine(reset_trim=reset_trim)
    def _reset_trim(self):
        if any(self.kin.offset_trim):
            self.kin.set_offset_trim([0.] * len(self.kin.offset_trim))
    def _procedure(self, gcmd, check_low=False):
        if self.busy:
            raise gcmd.error("Another TETHER_ procedure is running")
        if self.watchdog.tripped:
            raise gcmd.error(
                "OpenTether safety watchdog tripped (%s). Fix the cause, then"
                " TETHER_SAFETY RESET=1" % (self.trip_msg or "?",))
        if self._spindle_on():
            raise gcmd.error("Router / laser is on: M5 first")
        return _Procedure(self, check_low)
    def _z_homed(self):
        zl = self.kin.z_limits
        return zl[0] <= zl[1]
    # -- motor current (force-limited zeroing)
    def _tmc(self, i):
        sname = self.kin.line_steppers[i].get_name()
        for drv in TMC_DRIVERS:
            obj = self.printer.lookup_object("%s %s" % (drv, sname), None)
            if obj is not None:
                return sname, obj
        return sname, None
    def _set_line_currents(self, idxs, current):
        """SET_TMC_CURRENT on the given lines; returns {i: previous run
        current} for the lines that have a TMC driver."""
        prev = {}
        for i in idxs:
            sname, tmc = self._tmc(i)
            if tmc is None:
                continue
            try:
                cur = tmc.get_status(self.reactor.monotonic())["run_current"]
            except Exception:
                continue
            prev[i] = cur
            self.gcode.run_script_from_command(
                "SET_TMC_CURRENT STEPPER=%s CURRENT=%.3f" % (
                    sname, current if current is not None else cur))
        return prev
    def _restore_line_currents(self, prev):
        for i, cur in prev.items():
            sname, _ = self._tmc(i)
            self.gcode.run_script_from_command(
                "SET_TMC_CURRENT STEPPER=%s CURRENT=%.3f" % (sname, cur))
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
        lines = ["%-7s %9s %8s %8s %7s %6s %6s %6s" % (
            "line", "payout", "T_plan", "T_meas", "wrap", "post", "trim",
            "ref")]
        for i, name in enumerate(m.names):
            q = kin.core.payout_from_position(pos[i])
            tp = ("%8.1f" % ev.T[i]) if ev and ev.valid else "       -"
            tm = ("%8.1f" % meas[i]) if meas[i] is not None else "       -"
            wr = (("%6.1f" % math.degrees(ev.wrap[i])) + "d"
                  if ev and ev.valid else "      -")
            dfl = ("%6.2f" % math.hypot(*ev.defl[i])) if ev and ev.valid \
                else "     -"
            ref = self.ref_source[i] or "-"
            lines.append("%-7s %9.2f %s %s %s %s %+6.3f %6s" % (
                name, q, tp, tm, wr, dfl, kin.offset_trim[i], ref))
        if pose:
            lines.append("pose x=%.3f y=%.3f yaw=%.3fdeg (%s)" % (
                pose[0], pose[1], math.degrees(pose[2]),
                "homed" if kin.xy_homed else "NOT homed"))
        else:
            lines.append("pose unknown (run TETHER_HOME)")
        lines.append("posts: %s" % (
            "rigid" if not m.anchor_stiffness else
            "%.0f N/mm (column 'post' = anchor deflection, mm)"
            % (m.anchor_stiffness,)))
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
        (gx, gy), (ix, iy) = kin.core.last_errors()
        lines.append("kinematics: %d geometry errors%s, %d wrap warnings,"
                     " %d infeasible evaluations%s" % (
                         st["geometry_errors"],
                         " (last at %.0f, %.0f)" % (gx, gy)
                         if st["geometry_errors"] else "",
                         st["wrap_warnings"], st["infeasible"],
                         " (last at %.0f, %.0f)" % (ix, iy)
                         if st["infeasible"] else ""))
        wd = self.watchdog
        lines.append("safety: %s, action=%s, limits %.1f..%.1f N%s" % (
            "on" if wd.enabled else "OFF", self.safety_action, wd.low,
            wd.high, (" TRIPPED (%s %s)" % (m.names[wd.tripped[0]],
                                            wd.tripped[1]))
            if wd.tripped else ""))
        if wd.events:
            lines.append("sensor events: " + ", ".join(
                "%s %d" % kv for kv in sorted(wd.events.items())))
        if self.estop_pin:
            lines.append("E-stop (%s): %s" % (
                self.estop_pin, {None: "no report yet", True: "PRESSED",
                                 False: "released"}[self.estop_pressed]))
        else:
            lines.append("E-stop: no estop_pin configured (WARNING)")
        if self.checkpoint:
            cp = self.checkpoint
            lines.append("job checkpoint: %s byte %s (%s)" % (
                cp.get("file"), cp.get("position"), cp.get("reason")))
        if gcmd.get_int("MAP", 0):
            lines.append("workspace (top = +y):\n" + kin.grid.to_text())
        gcmd.respond_info("\n".join(lines))
    def cmd_TETHER_ZERO(self, gcmd):
        """Retract lines (unhooked) until the terminals seat; force limited;
        sets drum theta = 0"""
        idxs = self._lines_arg(gcmd)
        self._require_cells(gcmd, idxs)
        speed = gcmd.get_float("SPEED", self.zero_speed, above=0.)
        thr = gcmd.get_float("THRESHOLD", self.zero_threshold, above=0.)
        m = self._model()
        k_seat = self.seat_stiffness or m.EA / max(m.internal_length, 1.)
        fine = self.zero_fine_step
        names = self.monitor.names
        with self._procedure(gcmd, check_low=False):
            self.kin.clear_homing_state("xy")
            self._reset_trim()
            prev_cur = {}
            if self.zero_current > 0.:
                prev_cur = self._set_line_currents(idxs, self.zero_current)
                if len(prev_cur) < len(idxs):
                    gcmd.respond_info(
                        "TETHER_ZERO: no TMC driver found for some lines;"
                        " they zero at full current")
            try:
                # coarse (2 mm) and medium (0.2 mm) approach: the reduced
                # current limits the force when a chunk overshoots the seat
                self._zero_approach(gcmd, idxs, 2.0, speed, thr,
                                    self.zero_max_travel)
                self._move_lines({i: 1.0 for i in idxs}, speed)
                self._zero_approach(gcmd, idxs, 0.2, speed, thr, 5.0)
                # fine: steps of zero_fine_step (<= 9 N each at 450 N/mm),
                # load cells read between steps
                self._move_lines({i: self.zero_backoff for i in idxs}, speed)
                self._zero_approach(gcmd, idxs, fine, speed, thr,
                                    3. * self.zero_backoff + 1.0)
                since = self._settle(0.15)
                T0 = self._measured(since, avg=0.1)
                # stiffness signature: one more step must raise the tension
                # by about k_seat * step (a line still hooked to its post,
                # or snagged, is ~15x softer)
                self._move_lines({i: -fine for i in idxs}, speed)
                since = self._settle(0.15)
                T1 = self._measured(since, avg=0.1)
                k_est = {i: (T1[i] - T0[i]) / fine for i in idxs}
                soft = [i for i in idxs if k_est[i] < 0.4 * k_seat]
                if self.seat_check and soft:
                    self._move_lines({i: 1.0 for i in idxs}, speed)
                    raise gcmd.error(
                        "TETHER_ZERO: %s did not seat: stiffness %s N/mm,"
                        " expected ~%.0f. Unhook the terminal(s) from the"
                        " posts and clear any snag, then run TETHER_ZERO again"
                        % (", ".join(names[i] for i in soft),
                           ", ".join("%.0f" % k_est[i] for i in soft), k_seat))
                # contact (theta = 0) was T/k_seat before this position;
                # then unload the seat (0.05 mm of payout past contact)
                for i in idxs:
                    s = self.kin.line_steppers[i]
                    back = max(T1[i], 0.) / k_seat
                    old = self.ref_mcu[i]
                    self.ref_mcu[i] = s.get_mcu_position() \
                        + back / s.get_step_dist()
                    self.ref_source[i] = "zero"
                    if old is not None:
                        jump = (self.ref_mcu[i] - old) * s.get_step_dist()
                        if abs(jump) > 20.:
                            gcmd.respond_info(
                                "warning: %s seat is %.1f mm from the previous"
                                " reference (re-zeroed after a slip?)"
                                % (names[i], jump))
                self._move_lines({i: max(T1[i], 0.) / k_seat + 0.05
                                  for i in idxs}, speed)
            finally:
                if prev_cur:
                    self._restore_line_currents(prev_cur)
            self.state = "zeroed"
        gcmd.respond_info(
            "TETHER_ZERO: %s seated (seat stiffness %s N/mm), drum references"
            " set" % (", ".join(names[i] for i in idxs),
                      ", ".join("%.0f" % k_est[i] for i in idxs)))
    def _zero_approach(self, gcmd, idxs, chunk, speed, thr, max_travel):
        todo = list(idxs)
        travel = 0.
        while todo:
            self._move_lines({i: -chunk for i in todo}, speed)
            travel += chunk
            since = self._settle(0.15)
            meas = self._measured(since, avg=0.1)
            for i in [i for i in todo if meas[i] is not None
                      and meas[i] > thr]:
                todo.remove(i)
            if todo and travel > max_travel:
                raise gcmd.error(
                    "TETHER_ZERO: lines %s did not seat after %.1f mm"
                    % (", ".join(self.monitor.names[i] for i in todo),
                       travel))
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
                self._move_lines({i: length for i in idxs}, speed)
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
                self._check_abort()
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
        # (1) slack take-up in slack_step chunks: a line that turns taut
        # inside a chunk overshoots by at most k_line * slack_step
        # (~30-45 N per mm), well below the overload trip
        step = self.slack_step
        for it in range(int(self.slack_max_travel / step) + 2):
            since = self._settle(0.15)
            meas = self._measured(since, avg=0.1)
            if any(meas[i] is None for i in idxs):
                raise gcmd.error("TETHER_TENSION: missing load-cell data")
            slack = [i for i in idxs if meas[i] < self.slack_threshold]
            if not slack:
                break
            self._move_lines({i: -step for i in slack}, self.tension_speed)
        else:
            raise gcmd.error("TETHER_TENSION: %s still slack after %.0f mm"
                             % (", ".join(self.monitor.names[i] for i in slack),
                                self.slack_max_travel))
        # (2) common pretension
        for it in range(max_iter):
            since = self._settle()
            meas = self._measured(since)
            if any(meas[i] is None for i in idxs):
                raise gcmd.error("TETHER_TENSION: missing load-cell data")
            slack = [i for i in idxs if meas[i] < self.slack_threshold]
            if slack:
                self._move_lines({i: -step for i in slack}, self.tension_speed)
            else:
                mean = sum(meas[i] for i in idxs) / len(idxs)
                if abs(mean - m.t_ref) <= tol:
                    return meas, it
                # all lines share the correction; stiffness of the line
                # system for a uniform reel-in ~ mean line stiffness
                ks = [self._line_stiffness(i, positions[i] if positions
                                           else 1500.) for i in idxs]
                d = -0.7 * (m.t_ref - mean) / (sum(ks) / len(ks))
                d = max(-2., min(2., d))
                self._move_lines({i: d for i in idxs}, self.tension_speed)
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
        """Self-calibration: poses at two pretension levels, solver, reload"""
        if not self.kin.xy_homed:
            raise gcmd.error("TETHER_CALIBRATE: run TETHER_TENSION first")
        nx = gcmd.get_int("NX", 7, minval=2)
        ny = gcmd.get_int("NY", 4, minval=2)
        frac = gcmd.get_float("FRACTION", 0.7, above=0., maxval=0.95)
        speed = gcmd.get_float("SPEED", self.move_speed, above=0.)
        solve = gcmd.get_int("SOLVE", 1)
        m = self._model()
        levels = parse_float_list(gcmd.get("LEVELS", ",".join(
            "%g" % v for v in self.cal_t_refs)))
        bad = [v for v in levels if not (m.t_min <= v <= m.t_max)]
        if not levels or bad:
            raise gcmd.error("TETHER_CALIBRATE: LEVELS must lie in [t_min,"
                             " t_max] = [%.0f, %.0f] N" % (m.t_min, m.t_max))
        self._require_cells(gcmd, list(range(m.n)))
        poses = plan_poses_local(m, nx, ny, frac)
        rec = {"poses_guess": [], "q": [], "T": [], "t_ref": []}
        with self._procedure(gcmd, check_low=True):
            for k, (x, y, _) in enumerate(poses):
                if not self.kin.grid.point_ok(x, y):
                    gcmd.respond_info("skip pose %d (%.0f, %.0f): outside"
                                      " workspace" % (k, x, y))
                    continue
                self._travel(x, y, speed)
                psi = self.kin.core.yaw(x, y)
                info = []
                for lvl in levels:
                    ev = self.kin.core.eval(x, y, t_ref=lvl)
                    if not ev.feasible:
                        info.append("%g N: infeasible, skipped" % (lvl,))
                        continue
                    # same pose, internal pretension around lvl: the lines
                    # move by the stretch difference, the pod stays
                    self._move_to_plan((x, y), t_ref=lvl)
                    T, it = self._balance_at(gcmd, x, y, planned=ev.T)
                    pos = self._abs_positions()
                    rec["poses_guess"].append([x, y, psi])
                    rec["q"].append([self.kin.core.payout_from_position(p)
                                     for p in pos])
                    rec["T"].append(T)
                    rec["t_ref"].append(lvl)
                    info.append("%g N: %d corrections, T %.1f..%.1f N"
                                % (lvl, it, min(T), max(T)))
                self._rebalance_to_plan((x, y))
                gcmd.respond_info("pose %d/%d (%.0f, %.0f): %s" % (
                    k + 1, len(poses), x, y, "; ".join(info)))
            # back to the centre
            cx, cy = m.center()
            self._travel(cx, cy, speed)
            self.toolhead.wait_moves()
        data = {"schema": 1, "machine_file": self.kin.machine_path,
                "names": m.names,
                "poses_guess": rec["poses_guess"], "q": rec["q"],
                "T": rec["T"], "t_ref": rec["t_ref"],
                "t_ref_levels": levels,
                "tape": {"%s-%s" % k: v for k, v in self.tape.items()},
                "timestamp": time.strftime("%Y-%m-%dT%H:%M:%S")}
        path = os.path.join(self._config_dir(), "opentether_caldata_%s.json"
                            % time.strftime("%Y%m%d-%H%M%S"))
        write_json_atomic(path, data, backup=False)
        gcmd.respond_info("TETHER_CALIBRATE: %d samples (%d levels) written"
                          " to %s" % (len(rec["q"]), len(levels), path))
        if not solve:
            return
        self._run_solver(gcmd, path, n_levels=len(set(rec["t_ref"])))
    def _balance_at(self, gcmd, x, y, max_iter=4, planned=None):
        """Small per-line corrections toward the planned tensions."""
        tol = self.tension_tolerance
        if planned is None:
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
            self._move_lines(deltas, self.tension_speed)
        # the recorded sample: average over cal_avg_time (HX711 at 80 SPS ->
        # 1 s averages ~80 readings; the solver's EA estimate is biased by
        # tension noise, see docs/simulation.md)
        return self._rest_average(self.cal_avg_time), it + 1
    # -- calibration solver (subprocess, never blocks the reactor)
    def _solver_cmd(self, data_path, flags=()):
        mp = self.kin.machine_path
        return [self.solver_python, "-m", "opentether.cli", "solve-cal",
                data_path, "--machine", mp, "-o", mp] + list(flags)
    def _nice(self, cmd):
        nice = shutil.which("nice")
        return [nice, "-n", "10"] + cmd if nice else cmd
    def _run_subprocess(self, cmd, timeout):
        """Run cmd while the reactor keeps running; returns (rc, output)."""
        proc = subprocess.Popen(self._nice(cmd), stdout=subprocess.PIPE,
                                stderr=subprocess.STDOUT)
        start = self.reactor.monotonic()
        while proc.poll() is None:
            if self.reactor.monotonic() - start > timeout:
                proc.kill()
                proc.wait()
                return None, "timed out after %.0f s" % (timeout,)
            self.reactor.pause(self.reactor.monotonic() + 0.2)
        return proc.returncode, proc.stdout.read().decode(errors="replace")
    def _solver_support(self):
        """(available, flags supported).  Checks that everything solve-cal
        imports loads (numpy, and scipy through the yaw map) and which of
        --fit-ea / --fit-post the installed solve-cal accepts."""
        try:
            rc, out = self._run_subprocess(
                [self.solver_python, "-c",
                 "import opentether.cli, opentether.calibration,"
                 " opentether.export, opentether.yawmap"], 60.)
            if rc != 0:
                return False, set(), out
            rc, out = self._run_subprocess(
                [self.solver_python, "-m", "opentether.cli", "solve-cal",
                 "--help"], 60.)
        except Exception as e:
            return False, set(), str(e)
        if rc != 0:
            return False, set(), out
        return True, set(f for f in ("--fit-ea", "--fit-post") if f in out), ""
    def _run_solver(self, gcmd, data_path, n_levels=1):
        ok, supported, why = self._solver_support()
        # EA and post compliance are only observable with two or more
        # pretension levels per pose; with one level leave them to the
        # solver's default (not fitted)
        want = ["--fit-ea", "--fit-post"] if n_levels >= 2 else []
        flags = [f for f in want if f in supported]
        cmd = self._solver_cmd(data_path, flags)
        if not ok:
            gcmd.respond_info(
                "Calibration solver (opentether.cli solve-cal) does not run"
                " with %s:\n%s\nRun on a host with the opentether package"
                " (numpy, scipy):\n  %s\nthen TETHER_RELOAD" % (
                    self.solver_python, why.strip()[-500:], " ".join(cmd)))
            return
        missing = [f for f in want if f not in supported]
        if missing:
            gcmd.respond_info(
                "note: this solve-cal has no %s: %s not fitted (update the"
                " opentether package)" % (" / ".join(missing), " and ".join(
                    {"--fit-ea": "line EA", "--fit-post": "post compliance"}[f]
                    for f in missing)))
        mp = self.kin.machine_path
        shutil.copy2(mp, mp + ".precal")
        gcmd.respond_info("Running: " + " ".join(cmd))
        rc, out = self._run_subprocess(cmd, self.solver_timeout)
        if rc is None:
            shutil.copy2(mp + ".precal", mp)
            raise gcmd.error("calibration solver %s" % (out,))
        if rc:
            shutil.copy2(mp + ".precal", mp)
            raise gcmd.error("calibration solver failed (%d):\n%s" % (
                rc, out[-2000:]))
        self._reload(reset_trim=True)
        m = self._model()
        cal = m.calibration or {}
        sig = cal.get("anchor_sigma_mm", {})
        lines = ["TETHER_CALIBRATE: rms %.3f mm, converged=%s" % (
            float(cal.get("rms_mm", float("nan"))), cal.get("converged"))]
        lines.append("  EA %.0f N, posts %s" % (
            m.EA, "rigid" if not m.anchor_stiffness
            else "%.0f N/mm" % (m.anchor_stiffness,)))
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
    def _raise_for_restore(self, gcmd):
        """Z homed and at the safe height before anything can pull the pod
        sideways (the bit is usually still in the cut after a power loss)."""
        if not self._z_homed():
            if not gcmd.get_int("HOME_Z", 0):
                raise gcmd.error(
                    "TETHER_RESTORE: Z is not homed. The bit may still be in"
                    " the cut: home Z first (G28 Z lifts the bit straight"
                    " up), or run TETHER_RESTORE HOME_Z=1")
            self.gcode.run_script_from_command("G28 Z")
            if not self._z_homed():
                raise gcmd.error("TETHER_RESTORE: Z homing failed")
        zmin, zmax = self.kin.rail_z.get_range()
        safe = self.restore_safe_z if self.restore_safe_z is not None \
            else zmax - 1.0
        safe = max(zmin, min(zmax, safe))
        z = self.toolhead.get_position()[2]
        if z < safe - 1e-3:
            self.toolhead.manual_move([None, None, safe],
                                      self.kin.max_z_velocity)
        self.toolhead.wait_moves()
        return safe
    def cmd_TETHER_RESTORE(self, gcmd):
        """Power-loss recovery: Z up, re-tension, small poses, solve offsets"""
        m = self._model()
        n = m.n
        idxs = list(range(n))
        self._require_cells(gcmd, idxs)
        npose = gcmd.get_int("POSES", 5, minval=4, maxval=9)
        spread = gcmd.get_float("SPREAD", self.restore_spread, above=5.)
        speed = gcmd.get_float("SPEED", self.move_speed, above=0.)
        saved = self._saved_pose()
        cp = self.checkpoint or {}
        if saved is None and cp.get("pose"):
            saved = tuple(cp["pose"])
        gx = gcmd.get_float("X", saved[0] if saved else m.center()[0])
        gy = gcmd.get_float("Y", saved[1] if saved else m.center()[1])
        with self._procedure(gcmd, check_low=False):
            # 0. bit out of the work, router off (checked by _procedure)
            self._raise_for_restore(gcmd)
            self._reset_trim()
            # 1. take up slack (no position knowledge needed)
            meas, _ = self._tension_loop(gcmd, idxs, None)
            # 2. provisional drum references from the guessed pose
            ev = self.kin.core.eval(gx, gy, tensions=meas)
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
                self._travel(x, y, speed, retension=(gcmd, idxs))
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
            " x=%.2f y=%.2f. Expect up to ~1 mm XY error: re-touch Z and"
            " re-check the work origin before cutting, or TETHER_RESUME_JOB"
            % (len(pg), rms, pose[0], pose[1]))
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
        """Watchdog status/control: ENABLE=0|1 ACTION=auto|pause|shutdown
        RESET=1"""
        en = gcmd.get_int("ENABLE", None)
        act = gcmd.get("ACTION", None)
        if en is not None:
            self.watchdog.enabled = bool(en)
        if act is not None:
            if act.lower() not in SAFETY_ACTIONS:
                raise gcmd.error("ACTION must be auto, pause or shutdown")
            self.safety_action = act.lower()
        if gcmd.get_int("RESET", 0):
            self.watchdog.reset()
            self.trip_msg = self.abort_msg = None
            self._plaus_since = None
        wd = self.watchdog
        gcmd.respond_info(
            "TETHER_SAFETY: %s, action=%s, slack < %.1f N, overload > %.1f N,"
            " hold %.0f ms%s" % ("enabled" if wd.enabled else "DISABLED",
                                 self.safety_action, wd.low, wd.high,
                                 1000. * wd.hold_time,
                                 ", TRIPPED: %s" % (self.trip_msg,)
                                 if wd.tripped else ""))
    def cmd_TETHER_RELOAD(self, gcmd):
        """Re-read the machine file (after an external calibration)"""
        self._reload()
        gcmd.respond_info("TETHER_RELOAD: %s loaded" % (self.kin.machine_path,))
    def cmd_TETHER_SAVE_STATE(self, gcmd):
        """Save the current pose for power-loss recovery"""
        self._save_state()
    def cmd_TETHER_RELEASE(self, gcmd):
        """Slacken all lines, then disable the line motors (CONFIRM=1)"""
        if not gcmd.get_int("CONFIRM", 0):
            raise gcmd.error("TETHER_RELEASE pays out every line until it is"
                             " slack and then disables the motors (position"
                             " lost); use CONFIRM=1")
        m = self._model()
        cells = self._cells()
        if len(cells) == m.n:
            with self._procedure(gcmd, check_low=False):
                self.kin.clear_homing_state("xy")
                for it in range(40):
                    since = self._settle(0.2)
                    meas = self._measured(since, avg=0.1)
                    tight = [i for i in cells if meas[i] is not None
                             and meas[i] > self.release_tension]
                    if not tight:
                        break
                    self._move_lines({i: 2.0 for i in tight},
                                     self.tension_speed)
                else:
                    if not gcmd.get_int("FORCE", 0):
                        raise gcmd.error(
                            "TETHER_RELEASE: lines %s still above %.1f N"
                            " after 80 mm; FORCE=1 to disable anyway" % (
                                ", ".join(m.names[i] for i in tight),
                                self.release_tension))
        elif not gcmd.get_int("FORCE", 0):
            raise gcmd.error("TETHER_RELEASE: no load cells to confirm the"
                             " lines are slack; FORCE=1 disables the motors"
                             " anyway (tensioned lines backdrive)")
        self.printer.lookup_object("stepper_enable").motor_off()
        gcmd.respond_info("TETHER_RELEASE: lines slack, motors off")
    # -- tension trim
    def cmd_TETHER_TRIM(self, gcmd):
        """At rest: adjust line offsets so measured tensions match the plan"""
        if not self.kin.xy_homed:
            raise gcmd.error("TETHER_TRIM: pod not located (TETHER_HOME)")
        m = self._model()
        self._require_cells(gcmd, list(range(m.n)))
        passes = gcmd.get_int("PASSES", self.trim_passes, minval=1)
        max_step = gcmd.get_float("MAX_STEP", self.trim_max_step, above=0.,
                                  maxval=1.0)
        avg = gcmd.get_float("AVG", self.trim_time, above=0.)
        dry = gcmd.get_int("DRY_RUN", 0)
        self._abs_positions()       # drum references required
        pose = self.kin.current_pose()
        done = [0.] * m.n
        report = []
        with self._procedure(gcmd, check_low=True):
            err = None
            for p in range(passes):
                ev = self.kin.core.eval(pose[0], pose[1])
                meas = self._rest_average(avg)
                err = [meas[i] - ev.T[i] for i in range(m.n)]
                report.append(max(abs(e) for e in err))
                if report[-1] <= self.trim_tolerance or dry:
                    break
                d = trim_update(err, self._series_stiffness(ev),
                                self.trim_sigma_T, self.trim_sigma_c,
                                max_step, done)
                if max(abs(v) for v in d) < 1e-4:
                    break
                # lengthen line i by d_i: offset c_i - d_i, then move the
                # lines to the new IK positions at the same pose
                trim = [t - di for t, di in zip(self.kin.offset_trim, d)]
                self.kin.set_offset_trim(trim)
                self._rebalance_to_plan(pose)
                done = [a + b for a, b in zip(done, d)]
            else:
                ev = self.kin.core.eval(pose[0], pose[1])
                meas = self._rest_average(avg)
                err = [meas[i] - ev.T[i] for i in range(m.n)]
                report.append(max(abs(e) for e in err))
        msg = ["TETHER_TRIM%s: max |T_meas - T_plan| %s N" % (
            " (dry run)" if dry else "", " -> ".join(
                "%.1f" % v for v in report))]
        msg.append("  " + "  ".join("%s %+.3f" % (name, -t) for name, t in
                                    zip(m.names, self.kin.offset_trim))
                   + "  (mm of line, + paid out / - reeled in, total)")
        if any(abs(t) > self.trim_max_total for t in self.kin.offset_trim):
            msg.append("  WARNING: total trim above %.1f mm: the model and"
                       " the machine disagree (EA, drum scale, posts):"
                       " recalibrate (TETHER_CALIBRATE)" % (
                           self.trim_max_total,))
        gcmd.respond_info("\n".join(msg))
    def _continuous_trim(self, now, moving):
        """EXPERIMENTAL (continuous_trim: True).  While cutting, nudge a line
        offset by one microstep when its filtered tension error stays above
        the deadband; at most one microstep per line per interval, total
        bounded by continuous_trim_limit."""
        if (not moving or self.busy or not self.kin.xy_homed
                or self.watchdog.tripped):
            self._ctrim_err = None
            return
        cells = self._cells()
        if len(cells) != self._model().n:
            return
        lts = [self.monitor.latest_time(i) for i in cells]
        if any(t is None for t in lts):
            return
        xy = self._live_xy(min(lts) - 0.05)
        if xy is None:
            return
        ev = self.kin.core.eval(xy[0], xy[1])
        if not ev.valid:
            return
        meas = self.monitor.tensions(avg_time=self.ctrim_interval)
        a = min(1., self.ctrim_interval / self.ctrim_tau)
        err = [meas[i] - ev.T[i] for i in cells]
        if self._ctrim_err is None:
            self._ctrim_err = err
            return
        self._ctrim_err = [e0 + a * (e - e0)
                           for e0, e in zip(self._ctrim_err, err)]
        trim = list(self.kin.offset_trim)
        changed = False
        for i, e in enumerate(self._ctrim_err):
            if abs(e) <= self.ctrim_deadband:
                continue
            step = self.kin.line_steppers[i].get_step_dist()
            new = trim[i] - step * (1. if e > 0. else -1.)
            if abs(new) > self.ctrim_limit:
                continue
            trim[i] = new
            changed = True
        if changed:
            self.kin.set_offset_trim(trim, live=True)
    # -- job checkpoints and resume
    def _job_path(self):
        return os.path.join(self._config_dir(), self.job_file)
    def _load_job_state(self):
        try:
            with open(self._job_path()) as fh:
                d = json.load(fh)
            return d if isinstance(d, dict) else None
        except (OSError, ValueError):
            return None
    def _write_job_state(self, reason):
        cp = self.checkpoint
        if not cp:
            return
        cp = dict(cp, reason=reason,
                  written=time.strftime("%Y-%m-%dT%H:%M:%S"))
        self.checkpoint = cp
        try:
            write_json_atomic(self._job_path(), cp, backup=False)
        except Exception:
            logging.exception("opentether: writing the job checkpoint failed")
    def _checkpoint_tick(self, eventtime, now):
        """While a virtual_sdcard print runs: every checkpoint_interval tag
        the current file position with a lookahead callback; once the
        machine has executed everything queued before it (print time
        reached), it becomes the checkpoint (resume restarts there and
        re-cuts at most the line that was in progress)."""
        done = [c for c in self._cp_pending if c[0] is not None
                and c[0] <= now]
        if done:
            self._cp_pending = [c for c in self._cp_pending if c not in done]
            self.checkpoint = done[-1][1]
            self._write_job_state("periodic")
        sd = self.printer.lookup_object("virtual_sdcard", None)
        if sd is None or not self._printing() or eventtime < self._cp_next:
            return
        self._cp_next = eventtime + self.checkpoint_interval
        try:
            gm = self.printer.lookup_object("gcode_move").get_status(eventtime)
            pos, gpos = gm["position"], gm["gcode_position"]
            rec = {"file": sd.file_path(), "position": sd.file_position,
                   "work_offset": [pos[a] - gpos[a] for a in range(3)],
                   "pose": list(self.kin.current_pose() or ()),
                   "time": time.time()}
        except Exception:
            logging.exception("opentether: checkpoint")
            return
        entry = [None, rec]
        self._cp_pending.append(entry)
        def cb(print_time, entry=entry):
            entry[0] = print_time
        self.toolhead.register_lookahead_callback(cb)
    def cmd_TETHER_RESUME_JOB(self, gcmd):
        """Resume a virtual_sdcard job at a checkpoint or LINE= / POSITION=
        (after TETHER_RESTORE, G28 Z); CONFIRM=1 to run"""
        cp = self.checkpoint or {}
        path = gcmd.get("FILE", cp.get("file"))
        if not path:
            raise gcmd.error("TETHER_RESUME_JOB: no checkpoint; give FILE="
                             " and LINE= (or POSITION=)")
        sd = self.printer.lookup_object("virtual_sdcard", None)
        if sd is None:
            raise gcmd.error("TETHER_RESUME_JOB needs [virtual_sdcard]")
        full = path if os.path.isabs(path) else os.path.join(
            sd.sdcard_dirname, path)
        line_no = gcmd.get_int("LINE", None, minval=1)
        position = gcmd.get_int("POSITION", None, minval=0)
        if line_no is None and position is None:
            position = cp.get("position") if gcmd.get("FILE", None) is None \
                else None
            if position is None:
                raise gcmd.error("TETHER_RESUME_JOB: give LINE= or POSITION=")
        try:
            with open(full) as fh:
                st = scan_gcode_state((l.rstrip("\r\n") for l in fh),
                                      position=position, line_no=line_no)
        except OSError as e:
            raise gcmd.error("TETHER_RESUME_JOB: cannot read %s: %s"
                             % (full, e))
        if st["inch"]:
            raise gcmd.error("TETHER_RESUME_JOB: program is in inch mode"
                             " (G20); OpenTether runs mm only")
        offset = cp.get("work_offset") if gcmd.get_int(
            "KEEP_OFFSET", 0) == 0 and gcmd.get("FILE", None) is None else None
        plan = ("resume %s at line %d (byte %d): %r\n  start X%s Y%s Z%s"
                " F%s, spindle %s%s, dust %s, %s, work offset %s" % (
                    path, st["line"], st["position"], st["text"][:60],
                    st["x"], st["y"], st["z"], st["feed"],
                    "on" if st["spindle"] else "off",
                    (" S%g" % st["s"]) if st["s"] is not None else "",
                    "on" if st["dust"] else "off",
                    "G90" if st["absolute"] else "G91",
                    "from checkpoint %s" % ([round(v, 3) for v in offset],)
                    if offset else "unchanged (current G92)"))
        if not gcmd.get_int("CONFIRM", 0):
            gcmd.respond_info(
                "TETHER_RESUME_JOB (dry run): %s\nThe pod position after"
                " TETHER_RESTORE is good to ~1 mm, so expect a step of up to"
                " ~1 mm where the cut resumes. Re-run with CONFIRM=1." % (plan,))
            return
        if not self.kin.xy_homed:
            raise gcmd.error("TETHER_RESUME_JOB: pod not located (TETHER_HOME"
                             " / TETHER_RESTORE)")
        if not self._z_homed():
            raise gcmd.error("TETHER_RESUME_JOB: home Z first (G28 Z)")
        if self._printing():
            raise gcmd.error("TETHER_RESUME_JOB: a print is running")
        if self.watchdog.tripped:
            raise gcmd.error("TETHER_RESUME_JOB: watchdog tripped"
                             " (TETHER_SAFETY RESET=1)")
        if st["x"] is None or st["y"] is None:
            raise gcmd.error("TETHER_RESUME_JOB: no XY position programmed"
                             " before that line: resume from the start")
        run = self.gcode.run_script_from_command
        mpos = self.toolhead.get_position()
        script = ["G90", "G21"]
        if offset:
            script.append("G92 X%.4f Y%.4f Z%.4f" % (
                mpos[0] - offset[0], mpos[1] - offset[1], mpos[2] - offset[2]))
        script.append("_OT_RAISE")
        script.append("G0 X%.4f Y%.4f F%.0f" % (st["x"], st["y"],
                                               self.resume_travel_feed))
        if st["dust"]:
            script.append("M8")
        if st["spindle"]:
            script.append("M3" + (" S%g" % st["s"] if st["s"] is not None
                                  else ""))
        if st["z"] is not None:
            script.append("G1 Z%.4f F%.0f" % (st["z"], self.resume_plunge_feed))
        if st["feed"] is not None:
            script.append("G1 F%.1f" % (st["feed"],))
        if not st["absolute"]:
            script.append("G91")
        rel = os.path.relpath(full, sd.sdcard_dirname)
        script += ["M23 %s" % (rel,), "M26 S%d" % (st["position"],), "M24"]
        gcmd.respond_info("TETHER_RESUME_JOB: %s" % (plan,))
        for line in script:
            run(line)
    def get_status(self, eventtime):
        m = self.kin.get_model() if self.kin else None
        wd = self.watchdog
        out = {"state": self.state, "busy": self.busy,
               "safety_tripped": bool(wd and wd.tripped),
               "safety_message": self.trip_msg,
               "estop_pressed": self.estop_pressed}
        if m is None or self.monitor is None:
            return out
        meas = self.monitor.tensions()
        out["lines"] = {name: {"measured_N": None if meas[i] is None
                               else round(meas[i], 2),
                               "ref": self.ref_source[i],
                               "trim_mm": round(self.kin.offset_trim[i], 4)}
                        for i, name in enumerate(m.names)}
        out["calibrated"] = bool(m.calibration and m.calibration.get("rms_mm")
                                 is not None)
        out["checkpoint"] = None if not self.checkpoint else {
            k: self.checkpoint.get(k) for k in ("file", "position", "reason")}
        return out

class _Procedure:
    """Context manager: marks the module busy (watchdog trips then abort
    the procedure instead of pausing a print) and relaxes the slack check
    while lines are deliberately slack (zeroing, deploying)."""
    def __init__(self, ot, check_low):
        self.ot, self.check_low = ot, check_low
    def __enter__(self):
        self.ot.busy = True
        self.ot.abort_msg = None
        self.prev = self.ot.watchdog.check_low
        self.ot.watchdog.check_low = self.check_low
        return self
    def __exit__(self, *exc):
        self.ot.busy = False
        self.ot.abort_msg = None
        self.ot.watchdog.check_low = self.prev
        return False

def load_config(config):
    return OpenTether(config)
