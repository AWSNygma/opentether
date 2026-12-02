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
#      numpy into the klippy env (needed by TETHER_TAPE / TETHER_CALIBRATE).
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
        "$KENV/bin/pip" install -q -e "$REPO" --no-deps
        "$KENV/bin/python" -c "import numpy" 2>/dev/null \
            || "$KENV/bin/pip" install -q numpy
        echo "installed opentether host package into $KENV"
    else
        echo "warning: $KENV/bin/pip not found; install the host package with"
        echo "  <klippy-env>/bin/pip install -e $REPO --no-deps && <klippy-env>/bin/pip install numpy"
    fi
fi

echo "done. Restart Klipper (sudo systemctl restart klipper); the C helper"
echo "rebuilds automatically on the first start."
