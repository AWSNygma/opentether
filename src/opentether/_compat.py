"""Compatibility shims for the on-device path (BTT CB1 image: Python 3.9,
numpy only).

`opentether.config` imports `tomllib` (Python >= 3.11) at module level, and
every solve-cal import (calibration, export) goes through it. The firmware
only hands machine JSON files to solve-cal, so TOML parsing is not needed
there. ensure_tomllib() makes `import tomllib` succeed on older Pythons:
it uses the `tomli` backport when installed, otherwise a stub whose load()
raises a clear error if a TOML file is actually read.
"""
from __future__ import annotations

import sys
import types


def ensure_tomllib() -> None:
    if "tomllib" in sys.modules:
        return
    try:
        import tomllib  # noqa: F401  (Python >= 3.11)
        return
    except ModuleNotFoundError:
        pass
    try:
        import tomli as mod  # backport with the same API
    except ModuleNotFoundError:
        mod = types.ModuleType("tomllib")

        def _missing(*_a, **_k):
            raise ModuleNotFoundError(
                "reading machine TOML files needs Python >= 3.11 or the 'tomli' package; "
                "machine JSON files (solve-cal, post, check) work without it")

        mod.load = mod.loads = _missing
        mod.__doc__ = "opentether stub: tomllib is not available on this Python"
    sys.modules["tomllib"] = mod


def have_scipy() -> bool:
    try:
        import scipy.optimize  # noqa: F401
        return True
    except ImportError:
        return False
