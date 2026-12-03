"""G-code parser and interpreter for hobby CAM output.

Reads the RS274/grbl dialects written by Fusion 360 (grbl / generic posts),
VCarve ("GRBL (mm)" / "GRBL (inch)"), Estlcam, FreeCAD Path (grbl), Carbide
Create and Kiri:Moto, and turns them into a flat list of motion primitives
(straight segments, arcs linearised to a chord tolerance) plus the
non-motion actions (spindle, tool change, dwell, coolant, pause) in program
order.

Coordinates of the output are millimetres in the *work frame* the program
starts in (the frame the user zeroed with G92 on the machine). A G92 inside
the program shifts the program frame relative to that; the interpreter keeps
track and still reports the start-of-program frame.

Supported:
    comments ( ... ) and ; ..., line numbers N, checksums *nn, % lines
    G0 G1 G2 G3 (IJK incremental G91.1 or absolute G90.1, or R; P = turns)
    G4 (P/S seconds by default), G17 (G18/G19 only without arcs)
    G20 G21 G90 G91 G92 G92.1 G94 G40 G49 G80 G61 G64 G43 (ignored, warning)
    G53 (warning, Z-only moves go to options.safe_z), G54-G59 (single frame)
    G28 G30 (dropped with a warning), F S T, M0 M1 M2 M30 M3 M4 M5 M6 M7 M8 M9
Errors (GCodeError): G93/G95 feed modes, arcs outside G17, G41/G42 cutter
compensation, canned cycles G81-G89, G1/G2/G3 without a feed rate, bad arcs.
Everything else unknown goes to the warning list and is ignored.
"""
from __future__ import annotations

import math
import re
import sys
from dataclasses import dataclass, field

import numpy as np

INCH = 25.4


class GCodeError(ValueError):
    def __init__(self, errors):
        self.errors = list(errors)
        msg = "; ".join(f"line {ln}: {m}" for ln, m in self.errors[:10])
        if len(self.errors) > 10:
            msg += f"; ... ({len(self.errors)} errors)"
        super().__init__(msg)


# slots (memory, speed) need Python >= 3.10; the Klipper host image has 3.9
_SLOTS = {"slots": True} if sys.version_info >= (3, 10) else {}


@dataclass(**_SLOTS)
class Move:
    """One straight motion primitive (arcs are split into several)."""
    start: np.ndarray        # (3,) mm, work frame
    end: np.ndarray          # (3,) mm, work frame
    feed: float              # mm/s (rapids: ParseOptions.rapid_feed)
    rapid: bool
    line: int                # 1-based source line
    spindle: bool = False
    rpm: float = 0.0
    tool: int = 0
    arc: bool = False        # chord of a linearised arc
    known: int = 7           # bitmask x=1, y=2, z=4: end coordinates programmed so far
    start_known: bool = True # start XY is a programmed position (not the assumed start)

    @property
    def z(self) -> float:
        return float(self.end[2])

    @property
    def xy_length(self) -> float:
        return math.hypot(self.end[0] - self.start[0], self.end[1] - self.start[1])

    @property
    def length(self) -> float:
        return float(np.linalg.norm(self.end - self.start))


@dataclass(**_SLOTS)
class Action:
    """Non-motion command in program order.

    kind: 'spindle' {on, rpm, dir}, 'tool' {tool}, 'dwell' {seconds},
    'coolant' {mode: 'mist'|'flood'|'off'}, 'pause' {optional}, 'end' {code}
    """
    kind: str
    line: int
    params: dict


@dataclass
class ParseOptions:
    chord_tol: float = 0.01          # mm, max deviation of arc chords
    rapid_feed: float = 50.0         # mm/s used for G0 moves (3000 mm/min)
    safe_z: float = 15.0             # mm (work), target of G53 Z moves
    dwell_units: str = "s"           # G4 P units: "s" (grbl/LinuxCNC) or "ms" (Marlin)
    start: tuple = (0.0, 0.0, 0.0)   # assumed position before the first move
    arc_radius_tol: float = 0.05     # mm, warn above this start/end radius mismatch
    strict: bool = True              # raise GCodeError on errors


@dataclass
class Program:
    items: list                      # Move | Action, in program order
    warnings: list                   # [(line, message)]
    errors: list                     # [(line, message)]
    comments: list                   # [(line, text)]
    units: set = field(default_factory=set)        # {"mm", "inch"}
    work_offsets: set = field(default_factory=set)  # {"G54", ...}
    n_lines: int = 0
    tools: set = field(default_factory=set)        # every T number seen (with or without M6)

    @property
    def moves(self) -> list:
        return [it for it in self.items if isinstance(it, Move)]

    @property
    def actions(self) -> list:
        return [it for it in self.items if isinstance(it, Action)]

    def warning_summary(self, limit=8) -> list:
        """Warnings grouped by message: ['msg (lines 3, 9, ... ; 12x)']."""
        groups: dict = {}
        for ln, msg in self.warnings:
            groups.setdefault(msg, []).append(ln)
        out = []
        for msg, lns in groups.items():
            shown = ", ".join(str(x) for x in lns[:limit])
            more = f", ... ({len(lns)}x)" if len(lns) > limit else ""
            out.append(f"{msg} (line{'s' if len(lns) > 1 else ''} {shown}{more})")
        return out

    def bounds(self, cutting_only=False, surface_z=0.0):
        pts = []
        for mv in self.moves:
            if cutting_only and (mv.rapid or min(mv.start[2], mv.end[2]) >= surface_z):
                continue
            pts.append(mv.start)
            pts.append(mv.end)
        if not pts:
            return None
        P = np.array(pts)
        return P.min(0), P.max(0)


# ------------------------------------------------------------------ lexer
_WORD = re.compile(r"([A-Z])\s*([+-]?(?:\d+\.?\d*|\.\d+))")
_FULL = re.compile(r"(?:\s*[A-Z]\s*[+-]?(?:\d+\.?\d*|\.\d+))*\s*")


def _strip_comments(s: str, comments: list, ln: int) -> str:
    """Remove ( ... ) comments (nested parentheses allowed, as VCarve writes
    '(1 = End Mill (0.25 inch))') and ; comments."""
    if "(" not in s and ";" not in s:
        return s
    out = []
    depth = 0
    buf = []
    for i, c in enumerate(s):
        if depth:
            if c == "(":
                depth += 1
            elif c == ")":
                depth -= 1
                if depth == 0:
                    comments.append((ln, "".join(buf).strip()))
                    buf = []
                    continue
            buf.append(c)
            continue
        if c == "(":
            depth = 1
            continue
        if c == ";":
            comments.append((ln, s[i + 1:].strip()))
            break
        out.append(c)
    if depth and buf:
        comments.append((ln, "".join(buf).strip()))
    return "".join(out)


def _code(v: float) -> int:
    """G/M number as an integer key: G90.1 -> 901, G1 -> 10."""
    return int(round(v * 10))


# G-code keys grouped by what the interpreter does with them
_MOTION = {0: 0, 10: 1, 20: 2, 30: 3}
_IGNORED_G = {400: "G40", 490: "G49", 940: "G94", 610: "G61", 611: "G61.1", 640: "G64",
              150: "G15", 690: "G69", 970: "G97", 980: "G98", 990: "G99", 500: "G50"}
_WCS = {540: "G54", 550: "G55", 560: "G56", 570: "G57", 580: "G58", 590: "G59",
        541: "G54.1", 591: "G59.1", 592: "G59.2", 593: "G59.3"}


class _Interp:
    def __init__(self, opt: ParseOptions):
        self.o = opt
        self.items = []
        self.warnings = []
        self.errors = []
        self.comments = []
        self.units_seen = set()
        self.wcs = set()
        self.tools_seen = set()
        # axes whose position is programmed (absolute word seen); before that the
        # position is the assumed ParseOptions.start and must not be emitted
        self.known = 0
        self.pending_known = 0
        self.pos = np.array(opt.start, float)
        self.g92 = np.zeros(3)
        self.unit = 1.0
        self.absolute = True
        self.arc_abs = False
        self.plane = 17
        self.motion = 0
        self.feed = None             # mm/s
        self.rpm = 0.0
        self.spindle = False
        self.tool = 0
        self.next_tool = None
        self.ended = False
        self.arcs_seen_offplane = False

    def warn(self, ln, msg):
        self.warnings.append((ln, msg))

    def err(self, ln, msg):
        self.errors.append((ln, msg))

    # ------------------------------------------------------------ one block
    def block(self, raw: str, ln: int):
        s = raw.strip()
        if not s:
            return
        if s[0] == "%":
            return
        s = _strip_comments(s, self.comments, ln)
        if "*" in s:
            s = s[:s.index("*")]
        s = s.strip().upper()
        if not s:
            return
        if s[0] == "/":
            self.warn(ln, "block delete '/' ignored (block executed)")
            s = s[1:]
        if self.ended:
            self.warn(ln, "content after program end (M2/M30) ignored")
            return
        words = _WORD.findall(s)
        if not _FULL.fullmatch(s):
            leftover = _WORD.sub("", s).strip()
            if any(ch in leftover for ch in "#[]"):
                self.err(ln, f"parameters/expressions are not supported: {leftover!r}")
                return
            self.warn(ln, f"unparsed text ignored: {leftover!r}")
        gs, ms, w = [], [], {}
        for letter, num in words:
            v = float(num)
            if letter == "G":
                gs.append(_code(v))
            elif letter == "M":
                ms.append(_code(v))
            elif letter == "N":
                continue
            elif letter == "O":
                self.err(ln, "O-word subroutines are not supported")
                return
            else:
                if letter in w:
                    self.warn(ln, f"duplicate {letter} word, last one used")
                w[letter] = v
        self._execute(gs, ms, w, ln)

    def _execute(self, gs, ms, w, ln):
        gset = set(gs)
        # 1. feed mode
        if 930 in gset:
            self.err(ln, "G93 inverse-time feed is not supported (use units/min feeds)")
            return
        if 950 in gset:
            self.err(ln, "G95 feed per revolution is not supported")
            return
        # 2. units (before F so 'G20 F30' is inches/min)
        if 200 in gset:
            self.unit = INCH
            self.units_seen.add("inch")
        if 210 in gset:
            self.unit = 1.0
            self.units_seen.add("mm")
        # 3. F S T
        if "F" in w:
            if w["F"] <= 0:
                self.err(ln, "feed rate must be positive")
            else:
                self.feed = w["F"] * self.unit / 60.0
        if "S" in w and 40 not in gset:
            changed = w["S"] != self.rpm
            self.rpm = w["S"]
            if self.spindle and changed and not (set(ms) & {30, 40, 50}):
                self.items.append(Action("spindle", ln, {"on": True, "rpm": self.rpm, "dir": "cw"}))
        if "T" in w:
            self.next_tool = int(round(w["T"]))
            self.tools_seen.add(self.next_tool)
        # 4. M6
        if 60 in ms:
            t = self.next_tool if self.next_tool is not None else self.tool
            self.tool = t
            self.items.append(Action("tool", ln, {"tool": t}))
        # 5. spindle
        for code in ms:
            if code in (30, 40):
                if code == 40:
                    self.warn(ln, "M4 (CCW) treated as M3: the router turns one way")
                self.spindle = True
                self.items.append(Action("spindle", ln, {"on": True, "rpm": self.rpm, "dir": "cw"}))
            elif code == 50:
                self.spindle = False
                self.items.append(Action("spindle", ln, {"on": False, "rpm": self.rpm}))
        # 6. coolant
        for code in ms:
            if code in (70, 80, 90):
                mode = {70: "mist", 80: "flood", 90: "off"}[code]
                self.items.append(Action("coolant", ln, {"mode": mode}))
        known_m = {0, 10, 20, 300, 30, 40, 50, 60, 70, 80, 90}
        for code in ms:
            if code not in known_m:
                self.warn(ln, f"unknown M{code / 10:g} ignored")
        # 7. dwell
        if 40 in gset:
            secs = 0.0
            if "P" in w:
                secs = w["P"] / 1000.0 if self.o.dwell_units == "ms" else w["P"]
            elif "S" in w:
                secs = w["S"]
            elif "X" in w:
                secs = w["X"]
            self.items.append(Action("dwell", ln, {"seconds": float(secs)}))
        # 8. plane
        for p in (170, 180, 190):
            if p in gset:
                self.plane = p // 10
        # 9. cutter compensation, canned cycles
        if 410 in gset or 420 in gset:
            self.err(ln, "cutter radius compensation G41/G42 is not supported (compensate in CAM)")
            return
        canned = [g for g in gs if 810 <= g <= 890]
        if canned:
            self.err(ln, f"canned cycle G{canned[0] / 10:g} is not supported (expand drilling cycles in the CAM post)")
            return
        # 10. tool length offset
        if 430 in gset:
            self.warn(ln, "G43 tool length offset ignored (touch off each tool instead)")
        # 11. work coordinate systems
        for g in gs:
            if g in _WCS:
                self.wcs.add(_WCS[g])
                if len(self.wcs) == 2:
                    self.warn(ln, "more than one work coordinate system used; all are treated as one frame")
        # 12. distance modes
        if 900 in gset:
            self.absolute = True
        if 910 in gset:
            self.absolute = False
        if 901 in gset:
            self.arc_abs = True
        if 911 in gset:
            self.arc_abs = False
        # unknown G codes
        handled = {0, 10, 20, 30, 40, 170, 180, 190, 200, 210, 280, 281, 300, 301, 430, 530,
                   800, 900, 910, 901, 911, 920, 921, 922, 923, 100}
        for g in gs:
            if g not in handled and g not in _IGNORED_G and g not in _WCS:
                self.warn(ln, f"unknown G{g / 10:g} ignored")
        axes = {a: w[a] for a in "XYZ" if a in w}
        for a in "ABC":
            if a in w:
                self.warn(ln, f"rotary axis {a} ignored")
        # 13. non-modal: G92, G28/G30, G10, G53
        if 920 in gset:
            for i, a in enumerate("XYZ"):
                if a in axes:
                    self.g92[i] = self.pos[i] - axes[a] * self.unit
                    self.known |= 1 << i
            if not axes:
                self.g92[:] = 0.0
            self.warn(ln, "G92 inside the program shifts the work frame")
            axes = {}
        if gset & {921, 922}:
            self.g92[:] = 0.0
        if gset & {280, 300, 281, 301}:
            self.warn(ln, "G28/G30 return-to-reference dropped")
            axes = {}
        if 100 in gset:
            self.warn(ln, "G10 (set offsets) ignored")
            axes = {}
        g53 = 530 in gset
        # 14. motion
        mcodes = [_MOTION[g] for g in gs if g in _MOTION]
        if len(mcodes) > 1:
            self.warn(ln, "several motion codes in one block; last one used")
        if 800 in gset:
            self.motion = None
        if mcodes:
            self.motion = mcodes[-1]
        has_arc_words = any(k in w for k in "IJR")
        if axes or (mcodes and self.motion in (2, 3) and has_arc_words):
            if self.motion is None:
                self.warn(ln, "axis words without an active motion mode ignored")
            elif g53:
                self._g53(axes, ln)
            else:
                self._motion(axes, w, ln)
        # 15. program stops
        for code in ms:
            if code in (0, 10):
                self.items.append(Action("pause", ln, {"optional": code == 10}))
            elif code in (20, 300):
                self.items.append(Action("end", ln, {"code": "M2" if code == 20 else "M30"}))
                self.ended = True

    # ------------------------------------------------------------- motion
    def _target(self, axes):
        tgt = self.pos.copy()
        for i, a in enumerate("XYZ"):
            if a in axes:
                v = axes[a] * self.unit
                tgt[i] = v + self.g92[i] if self.absolute else self.pos[i] + v
                if self.absolute:
                    self.pending_known |= 1 << i
        return tgt

    def _g53(self, axes, ln):
        self.warn(ln, f"G53 machine-coordinate move: XY dropped, Z goes to safe_z={self.o.safe_z:g} mm")
        if "Z" in axes:
            tgt = self.pos.copy()
            tgt[2] = self.o.safe_z
            self.pending_known |= 4
            self._add_line(tgt, True, ln)

    def _add_line(self, tgt, rapid, ln, arc=False):
        start_known = (self.known & 3) == 3
        new_known = self.known | self.pending_known
        if np.array_equal(tgt, self.pos) and new_known == self.known:
            return
        self.known = new_known
        feed = self.o.rapid_feed if rapid else self.feed
        self.items.append(Move(self.pos.copy(), tgt.copy(), float(feed), rapid, ln,
                               self.spindle, self.rpm, self.tool, arc, new_known, start_known))
        self.pos = tgt

    def _motion(self, axes, w, ln):
        mode = self.motion
        if mode != 0 and self.feed is None:
            self.err(ln, f"G{mode} without a feed rate (no F word so far)")
            return
        tgt = self._target(axes)
        if mode in (0, 1):
            self._add_line(tgt, mode == 0, ln)
            return
        if self.plane != 17:
            self.err(ln, f"arcs in plane G{self.plane} are not supported (only G17/XY)")
            return
        self._arc(tgt, w, ln, cw=(mode == 2))

    def _arc(self, tgt, w, ln, cw):
        p0 = self.pos
        u = self.unit
        if "K" in w and w["K"] != 0:
            self.warn(ln, "K word ignored in G17 arc")
        if "R" in w and not ("I" in w or "J" in w):
            r = w["R"] * u
            d = tgt[:2] - p0[:2]
            ch = math.hypot(*d)
            if ch < 1e-9:
                self.err(ln, "R-format arc with identical start and end (full circle needs I/J)")
                return
            h2 = r * r - (ch / 2) ** 2
            if h2 < 0:
                if -h2 > (0.002 * abs(r) + 0.01) ** 2 + 0.01 * abs(r):
                    self.err(ln, f"arc radius R={abs(r):.4f} mm smaller than half the chord {ch / 2:.4f} mm")
                    return
                h2 = 0.0
            h = math.sqrt(h2) * (1 if r > 0 else -1) * (1 if cw else -1)
            mid = (p0[:2] + tgt[:2]) / 2
            c = mid + h * np.array([d[1], -d[0]]) / ch
        else:
            if self.arc_abs:
                c = np.array([w.get("I", 0.0) * u + self.g92[0], w.get("J", 0.0) * u + self.g92[1]])
            else:
                c = p0[:2] + np.array([w.get("I", 0.0) * u, w.get("J", 0.0) * u])
        r0 = math.hypot(*(p0[:2] - c))
        r1 = math.hypot(*(tgt[:2] - c))
        if r0 < 1e-9 or r1 < 1e-9:
            self.err(ln, "degenerate arc (zero radius)")
            return
        if abs(r0 - r1) > max(self.o.arc_radius_tol, 0.001 * r0):
            if abs(r0 - r1) > max(0.5, 0.05 * r0):
                self.err(ln, f"arc end point not on the circle (radius {r0:.3f} vs {r1:.3f} mm)")
                return
            self.warn(ln, "arc start/end radius mismatch, interpolated as a spiral")
        a0 = math.atan2(p0[1] - c[1], p0[0] - c[0])
        a1 = math.atan2(tgt[1] - c[1], tgt[0] - c[0])
        full = (not ("R" in w and not ("I" in w or "J" in w))) and \
            math.hypot(*(tgt[:2] - p0[:2])) < 2e-3
        if cw:
            sweep = -2 * math.pi if full else -((a0 - a1) % (2 * math.pi))
        else:
            sweep = 2 * math.pi if full else (a1 - a0) % (2 * math.pi)
        turns = int(w.get("P", 1)) if "P" in w else 1
        if turns > 1:
            sweep += math.copysign(2 * math.pi * (turns - 1), sweep)
        if abs(sweep) < 1e-12:
            self._add_line(tgt, False, ln)
            return
        rmax = max(r0, r1)
        tol = self.o.chord_tol
        if rmax <= tol:
            n = 1
        else:
            dth = 2 * math.acos(max(1 - tol / rmax, -1.0))
            n = max(1, int(math.ceil(abs(sweep) / dth - 1e-9)))
        f = np.arange(1, n + 1) / n
        ang = a0 + sweep * f
        rr = r0 + (r1 - r0) * f
        pts = np.column_stack([c[0] + rr * np.cos(ang), c[1] + rr * np.sin(ang),
                               p0[2] + (tgt[2] - p0[2]) * f])
        pts[-1] = tgt
        for p in pts:
            self._add_line(p, False, ln, arc=True)


def parse(source, options: ParseOptions | None = None) -> Program:
    """Parse G-code (a text string, a file path-like object with .read, or
    an iterable of lines) into a Program."""
    opt = options or ParseOptions()
    if isinstance(source, str):
        lines = source.splitlines()
    elif hasattr(source, "read"):
        lines = source.read().splitlines()
    else:
        lines = list(source)
    it = _Interp(opt)
    for ln, raw in enumerate(lines, 1):
        it.block(raw, ln)
    # G18/G19 is only an error if an arc was used in it (checked per arc)
    prog = Program(it.items, it.warnings, it.errors, it.comments, it.units_seen, it.wcs, len(lines),
                   it.tools_seen)
    if it.errors and opt.strict:
        raise GCodeError(it.errors)
    return prog


def parse_file(path, options: ParseOptions | None = None) -> Program:
    with open(path, encoding="utf-8", errors="replace") as fh:
        return parse(fh.read(), options)
