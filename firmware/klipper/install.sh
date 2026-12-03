#!/usr/bin/env bash
# Install the OpenTether Klipper module into a Klipper checkout.
#
#   firmware/klipper/install.sh [KLIPPER_DIR] [KLIPPY_ENV]
#
#   KLIPPER_DIR  Klipper checkout (default ~/klipper)
#   KLIPPY_ENV   Klipper's Python virtualenv (default ~/klippy-env);
#                pass "-" to skip the pip step.
#
# What it does (safe to run again, e.g. after a Klipper update):
#   1. symlinks kin_opentether.c, kinematics/opentether.py and
#      extras/opentether.py into the checkout,
#   2. patches klippy/chelper/__init__.py: adds kin_opentether.c to
#      SOURCE_FILES and the cffi declarations (defs_kin_opentether) to
#      defs_all, between "# OpenTether" markers (re-run replaces the block),
#   3. lists the symlinks in .git/info/exclude so `git status` stays short,
#   4. pip-installs the opentether host package (editable, --no-deps) and
#      numpy into the klippy env (needed by TETHER_TAPE / TETHER_CALIBRATE),
#      tries scipy (optional: solve-cal rebuilds the yaw map with it and
#      keeps the old map without it), and checks that solve-cal starts.
#
# Requirements: a Klipper with the motion_queuing API (tested with
# e6c3e65fd583, 2026-11-27); Python >= 3.9 in the klippy env (the BTT CB1
# image ships 3.9).  The firmware only hands machine JSON files to the host
# package, never TOML.
set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO="$(cd "$HERE/../.." && pwd)"
KLIPPER="${1:-$HOME/klipper}"
KENV="${2:-$HOME/klippy-env}"
PY="${PYTHON:-python3}"

if [ ! -f "$KLIPPER/klippy/chelper/__init__.py" ]; then
    echo "error: $KLIPPER does not look like a Klipper checkout" >&2
    exit 1
fi
KLIPPER="$(cd "$KLIPPER" && pwd)"
if [ ! -f "$KLIPPER/klippy/extras/motion_queuing.py" ]; then
    echo "error: $KLIPPER is too old: OpenTether needs the motion_queuing API" >&2
    echo "       (Klipper from late 2025 on; tested with e6c3e65fd583). Update Klipper." >&2
    exit 1
fi

link() {
    local src="$1" dst="$2"
    if [ -e "$dst" ] && [ ! -L "$dst" ]; then
        echo "error: $dst exists and is not a symlink; refusing to replace" >&2
        exit 1
    fi
    ln -sfn "$src" "$dst"
    echo "linked $dst -> $src"
}

link "$HERE/klippy/chelper/kin_opentether.c" "$KLIPPER/klippy/chelper/kin_opentether.c"
link "$HERE/klippy/kinematics/opentether.py" "$KLIPPER/klippy/kinematics/opentether.py"
link "$HERE/klippy/extras/opentether.py" "$KLIPPER/klippy/extras/opentether.py"

"$PY" - "$KLIPPER/klippy/chelper/__init__.py" "$HERE/klippy/chelper/kin_opentether.c" <<'PYEOF'
import re, sys
init_path, c_path = sys.argv[1], sys.argv[2]
src = open(init_path).read()
csrc = open(c_path).read()
m = re.search(r"CFFI_DEFS_BEGIN\n(.*?)CFFI_DEFS_END", csrc, re.S)
if not m:
    sys.exit("CFFI_DEFS block missing in kin_opentether.c")
defs = m.group(1)
BEGIN, END = "# OpenTether begin (install.sh)", "# OpenTether end"
block = ("%s\nif 'kin_opentether.c' not in SOURCE_FILES:\n"
         "    SOURCE_FILES.append('kin_opentether.c')\n"
         "defs_kin_opentether = \"\"\"\n%s\"\"\"\n"
         "if defs_kin_opentether not in defs_all:\n"
         "    defs_all.append(defs_kin_opentether)\n%s\n") % (BEGIN, defs, END)
pat = re.compile(re.escape(BEGIN) + r".*?" + re.escape(END) + r"\n", re.S)
if pat.search(src):
    new = pat.sub(lambda _: block, src)
else:
    # insert right after the defs_all list definition
    m2 = re.search(r"^defs_all = \[.*?\]\n", src, re.S | re.M)
    if not m2:
        sys.exit("could not find defs_all in %s" % init_path)
    new = src[:m2.end()] + "\n" + block + src[m2.end():]
if new != src:
    open(init_path, "w").write(new)
    print("patched", init_path)
else:
    print("already patched", init_path)
PYEOF

if [ -d "$KLIPPER/.git" ]; then
    EX="$KLIPPER/.git/info/exclude"
    mkdir -p "$(dirname "$EX")"
    touch "$EX"
    for f in klippy/chelper/kin_opentether.c klippy/kinematics/opentether.py \
             klippy/extras/opentether.py; do
        grep -qxF "$f" "$EX" || echo "$f" >> "$EX"
    done
fi

if [ "$KENV" != "-" ]; then
    if [ -x "$KENV/bin/pip" ]; then
        KPY="$KENV/bin/python"
        if ! "$KPY" -c 'import sys; sys.exit(0 if sys.version_info >= (3, 9) else 1)'; then
            echo "error: $KPY is $("$KPY" -V 2>&1); OpenTether needs Python >= 3.9" >&2
            exit 1
        fi
        # --ignore-requires-python: pyproject asks for a newer Python for the
        # full toolchain (TOML machine files); the JSON-only path the firmware
        # uses (solve-cal, tape math) runs on 3.9.
        "$KENV/bin/pip" install -q -e "$REPO" --no-deps --ignore-requires-python
        "$KPY" -c "import numpy" 2>/dev/null \
            || "$KENV/bin/pip" install -q numpy
        if ! "$KPY" -c "import scipy.optimize" 2>/dev/null; then
            "$KENV/bin/pip" install -q scipy 2>/dev/null \
                || echo "note: scipy not installed (optional): solve-cal keeps the old yaw map;" \
                        "rebuild it on a PC with 'opentether export --yaw-map'"
        fi
        if "$KPY" -m opentether.cli solve-cal --help >/dev/null 2>&1; then
            "$KPY" -m opentether.cli solve-cal --help 2>/dev/null | grep -q -- "--fit-ea" \
                || echo "note: this solve-cal has no --fit-ea/--fit-post; TETHER_CALIBRATE will not fit EA / posts"
        else
            echo "warning: 'opentether.cli solve-cal' does not start with $KPY:"
            "$KPY" -m opentether.cli solve-cal --help 2>&1 | tail -3 | sed 's/^/    /'
            echo "  TETHER_CALIBRATE will print the solver command to run on a PC instead."
        fi
        echo "installed opentether host package into $KENV ($("$KPY" -V 2>&1))"
    else
        echo "warning: $KENV/bin/pip not found; install the host package with"
        echo "  <klippy-env>/bin/pip install -e $REPO --no-deps && <klippy-env>/bin/pip install numpy [scipy]"
    fi
fi

echo "done. Restart Klipper (sudo systemctl restart klipper); the C helper"
echo "rebuilds automatically on the first start."
