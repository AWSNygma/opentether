"""Run real Klipper (klippy batch mode) with the OpenTether module.

Batch mode (docs/Debugging.md in Klipper) needs an MCU data dictionary:
we compile Klipper's MCU sources for an STM32H723 (BTT Manta M8P v2.0)
far enough to produce out/klipper.dict.  On macOS two shims are needed:

* Homebrew's arm-none-eabi-gcc has no newlib -> arm_libc_shim/ provides
  the few libc declarations the sources include (objects are never linked).
* klippy/chelper uses Linux-only headers (sys/prctl.h, linux/can.h) ->
  macos_host_shim/; the C helper is prebuilt with clang so klippy does not
  try its gcc-only -flto -fwhole-program build.

Used by tests/test_klipper_batch.py.  Everything is built under
third_party/klipper-batch (a copy of third_party/klipper with install.sh
applied) and firmware/klipper/test/build/.
"""
from __future__ import annotations

import os
import re
import shutil
import subprocess
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
FW = HERE.parent
REPO = FW.parents[1]
SRC_KLIPPER = REPO / "third_party" / "klipper"
KDIR = REPO / "third_party" / "klipper-batch"
BUILD = HERE / "build"
CHELPER_SOURCES = [
    'pyhelper.c', 'serialqueue.c', 'stepcompress.c', 'steppersync.c',
    'itersolve.c', 'trapq.c', 'pollreactor.c', 'msgblock.c', 'trdispatch.c',
    'kin_cartesian.c', 'kin_corexy.c', 'kin_corexz.c', 'kin_delta.c',
    'kin_deltesian.c', 'kin_polar.c', 'kin_rotary_delta.c', 'kin_winch.c',
    'kin_extruder.c', 'kin_shaper.c', 'kin_idex.c', 'kin_generic.c',
    'kin_opentether.c']


class Unavailable(Exception):
    pass


def _run(cmd, **kw):
    r = subprocess.run(cmd, capture_output=True, text=True, **kw)
    if r.returncode:
        raise RuntimeError("%s failed (%d):\n%s\n%s" % (cmd if isinstance(cmd, str) else " ".join(map(str, cmd)),
                                                       r.returncode, r.stdout[-3000:], r.stderr[-3000:]))
    return r


def check_prereqs():
    if not (SRC_KLIPPER / "klippy" / "klippy.py").exists():
        raise Unavailable("third_party/klipper not cloned")
    for mod in ("cffi", "greenlet", "jinja2", "serial"):
        try:
            __import__(mod)
        except ImportError:
            raise Unavailable("python module %s missing (klippy requirement)" % mod)
    if shutil.which("arm-none-eabi-gcc") is None:
        raise Unavailable("arm-none-eabi-gcc not found (needed for the MCU data dictionary)")
    if shutil.which("make") is None:
        raise Unavailable("make not found")


def prepare_klipper():
    """Copy third_party/klipper (without .git) and apply install.sh."""
    if not (KDIR / "klippy" / "klippy.py").exists():
        shutil.copytree(SRC_KLIPPER, KDIR, symlinks=True,
                        ignore=shutil.ignore_patterns(".git", "docs"))
    _run(["bash", str(FW / "install.sh"), str(KDIR), "-"])
    return KDIR


def build_host_chelper(kdir=KDIR):
    chelper = kdir / "klippy" / "chelper"
    dest = chelper / "c_helper.so"
    if sys.platform != "darwin":
        return None          # Linux: klippy builds it itself with gcc
    srcs = [chelper / f for f in CHELPER_SOURCES]
    deps = srcs + list(chelper.glob("*.h")) + [chelper / "__init__.py"]
    if dest.exists() and dest.stat().st_mtime > max(p.resolve().stat().st_mtime for p in deps):
        return dest
    tmp = chelper / "_temp_c_helper.so"
    _run(["cc", "-O2", "-shared", "-fPIC", "-std=gnu11", "-w",
          "-I" + str(HERE / "macos_host_shim"), "-o", str(tmp)] + [str(s) for s in srcs])
    os.replace(tmp, dest)
    return dest


def _arm_has_libc():
    r = subprocess.run(["arm-none-eabi-gcc", "-x", "c", "-c", "-o", os.devnull, "-"],
                       input="#include <string.h>\n#include <setjmp.h>\nint x;\n",
                       capture_output=True, text=True)
    return r.returncode == 0


def build_dictionary(kdir=KDIR, mcu="stm32h723"):
    out = BUILD / ("mcu-" + mcu)
    dic = out / "klipper.dict"
    if dic.exists():
        return dic
    out.mkdir(parents=True, exist_ok=True)
    cfg = out / "kconfig"
    shutil.copy(kdir / "test" / "configs" / (mcu + ".config"), cfg)
    env = dict(os.environ)
    env["PWD"] = str(kdir)
    base = ["make", "KCONFIG_CONFIG=%s" % cfg, "OUT=%s/" % out,
            "PYTHON=%s" % sys.executable]
    _run(base + ["olddefconfig"], env=env, cwd=kdir)
    cc = "arm-none-eabi-gcc"
    if not _arm_has_libc():
        cc += " -isystem " + str(HERE / "arm_libc_shim")
    # The board links were made before olddefconfig filled in
    # CONFIG_BOARD_DIRECTORY: drop them so this run recreates them.
    for f in ("board-link", "board"):
        p = out / f
        if p.is_symlink() or p.exists():
            p.unlink()
    _run(base + ["CC=" + cc, "-j8", "%s/compile_time_request.o" % out], env=env, cwd=kdir)
    if not dic.exists():
        raise RuntimeError("dictionary not produced")
    return dic


def run_batch(cfg, gcode, dictionary, kdir=KDIR, tag="run", expect_fail=False, timeout=600):
    """Run klippy in batch mode.  A G-code error makes klippy exit with
    status 255 ("error_exit"); pass expect_fail=True when that is the
    point of the test."""
    out = BUILD / ("batch-" + tag)
    out.mkdir(parents=True, exist_ok=True)
    serial = out / "out.serial"
    log = out / "klippy.log"
    for f in (serial, log):        # klippy appends to an existing log
        if f.exists():
            f.unlink()
    if not isinstance(dictionary, dict):
        dictionary = {"": dictionary}
    dargs = []
    for name, path in dictionary.items():
        dargs += ["-d", ("%s=%s" % (name, path)) if name else str(path)]
    r = subprocess.run([sys.executable, str(kdir / "klippy" / "klippy.py"), str(cfg),
                        "-i", str(gcode), "-o", str(serial), "-v",
                        "-l", str(log)] + dargs,
                       capture_output=True, text=True, timeout=timeout)
    # G-code responses (RESPOND, respond_info) go to stdout in batch mode
    logtxt = (log.read_text() if log.exists() else "") + "\n" + r.stdout
    if bool(r.returncode) != expect_fail:
        raise RuntimeError("klippy batch exit %d (expect_fail=%s):\n%s\n%s"
                           % (r.returncode, expect_fail, r.stderr[-3000:], logtxt[-4000:]))
    if expect_fail:
        return None, logtxt
    p = _run([sys.executable, str(kdir / "klippy" / "parsedump.py"), str(dictionary[""]), str(serial)])
    (out / "out.txt").write_text(p.stdout)
    return p.stdout, logtxt


def decode_steps(text):
    """Per stepper oid: step pin and the list of (clock, position) after
    every step, from queue_step / set_next_step_dir commands."""
    pins, steps, cur, last_clock, direction = {}, {}, {}, {}, {}
    for line in text.splitlines():
        m = re.match(r"config_stepper oid=(\d+) step_pin=(\S+)", line)
        if m:
            oid = int(m.group(1))
            pins[oid] = m.group(2)
            steps[oid], cur[oid], last_clock[oid], direction[oid] = [], 0, 0, 1
            continue
        m = re.match(r"set_next_step_dir oid=(\d+) dir=(\d)", line)
        if m:
            direction[int(m.group(1))] = 1 if m.group(2) == "1" else -1
            continue
        m = re.match(r"queue_step oid=(\d+) interval=(\d+) count=(\d+) add=(-?\d+)", line)
        if m:
            oid, interval, count, add = (int(g) for g in m.groups())
            clock = last_clock[oid]
            for _ in range(count):
                clock += interval
                interval += add
                cur[oid] += direction[oid]
                steps[oid].append((clock, cur[oid]))
            last_clock[oid] = clock
    return pins, steps


def position_at(steps, clock):
    pos = 0
    for c, p in steps:
        if c > clock:
            break
        pos = p
    return pos


def rest_windows(steps_by_oid, min_gap):
    """Clock intervals longer than min_gap with no step on any stepper."""
    clocks = sorted(c for s in steps_by_oid.values() for c, _ in s)
    out = []
    for a, b in zip(clocks, clocks[1:]):
        if b - a > min_gap:
            out.append((a, b))
    return out
