"""Build and load kin_opentether.c outside Klipper (for the golden tests).

Compiles kin_opentether.c + trapq.c (from third_party/klipper if present,
else the layout-compatible shims in ./shim) + ot_harness.c with `cc` into a
shared library and opens it with cffi, using the same cffi declarations
that install.sh puts into klippy/chelper/__init__.py.
"""
from __future__ import annotations

import os
import re
import subprocess
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
FW = HERE.parent                                   # firmware/klipper
REPO = FW.parents[1]
KIN_C = FW / "klippy" / "chelper" / "kin_opentether.c"
KLIPPER = Path(os.environ.get("OPENTETHER_KLIPPER", REPO / "third_party" / "klipper"))
BUILD = Path(os.environ.get("OPENTETHER_BUILD", HERE / "build"))

HARNESS_DEFS = """
    struct move *ot_harness_move_new(void);
    void ot_harness_move_set(struct move *m, double print_time, double move_t
        , double start_v, double accel, double sx, double sy, double sz
        , double rx, double ry, double rz);
    double ot_harness_calc(struct stepper_kinematics *sk, struct move *m
        , double move_time);
    double ot_harness_calc_coord(struct stepper_kinematics *sk
        , double x, double y, double z);
    double ot_harness_bench(struct stepper_kinematics **sks, int n_sk
        , struct move *m, int n_calls, int same_time, double *sink);
    void free(void *);
"""


def cffi_defs() -> str:
    txt = KIN_C.read_text()
    m = re.search(r"CFFI_DEFS_BEGIN\n(.*?)CFFI_DEFS_END", txt, re.S)
    if not m:
        raise RuntimeError("CFFI_DEFS block missing in kin_opentether.c")
    return m.group(1)


def _sources():
    chelper = KLIPPER / "klippy" / "chelper"
    if (chelper / "trapq.c").exists() and (chelper / "itersolve.h").exists():
        return [KIN_C, chelper / "trapq.c", HERE / "ot_harness.c"], [chelper], "klipper"
    shim = HERE / "shim"
    return [KIN_C, shim / "trapq_shim.c", HERE / "ot_harness.c"], [shim], "shim"


def build(force=False) -> Path:
    srcs, incs, kind = _sources()
    BUILD.mkdir(parents=True, exist_ok=True)
    ext = ".dylib" if sys.platform == "darwin" else ".so"
    lib = BUILD / f"libot_harness_{kind}{ext}"
    deps = srcs + [p for d in incs for p in d.glob("*.h")]
    if not force and lib.exists() and lib.stat().st_mtime >= max(p.stat().st_mtime for p in deps):
        return lib
    cc = os.environ.get("CC", "cc")
    cmd = [cc, "-O2", "-Wall", "-shared", "-fPIC", "-std=gnu11",
           "-Wno-unknown-attributes", "-Wno-attributes"]
    cmd += [f"-I{d}" for d in incs]
    cmd += [str(s) for s in srcs] + ["-o", str(lib) + ".tmp", "-lm", "-lpthread"]
    r = subprocess.run(cmd, capture_output=True, text=True)
    if r.returncode:
        raise RuntimeError("build failed:\n" + " ".join(cmd) + "\n" + r.stderr)
    os.replace(str(lib) + ".tmp", lib)
    return lib


_cache = {}


def load():
    """Return (ffi, lib) for the harness library (built on demand)."""
    if "lib" not in _cache:
        import cffi
        path = build()
        ffi = cffi.FFI()
        ffi.cdef(cffi_defs())
        ffi.cdef(HARNESS_DEFS)
        _cache["ffi"], _cache["lib"] = ffi, ffi.dlopen(str(path))
    return _cache["ffi"], _cache["lib"]


def kin_module():
    """Import firmware/klipper/klippy/kinematics/opentether.py standalone."""
    import importlib.util
    if "kin" not in _cache:
        p = FW / "klippy" / "kinematics" / "opentether.py"
        spec = importlib.util.spec_from_file_location("ot_kinematics", p)
        mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(mod)
        _cache["kin"] = mod
    return _cache["kin"]


def extras_module():
    import importlib.util
    if "extras" not in _cache:
        p = FW / "klippy" / "extras" / "opentether.py"
        spec = importlib.util.spec_from_file_location("ot_extras", p)
        mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(mod)
        _cache["extras"] = mod
    return _cache["extras"]
