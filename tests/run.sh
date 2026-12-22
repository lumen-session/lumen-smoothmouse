#!/bin/bash
# All of this repository's tests: tests/run.sh PREFIX (where it and what it
# needs are installed; see lumen-session/test.sh).
set -u
PREFIX=$(cd "${1:?usage: tests/run.sh PREFIX}" && pwd)
HERE=$(cd "$(dirname "$0")" && pwd)
export LUMEN_PREFIX=$PREFIX
cd "$HERE/.."
fail=0
export BUILD=${BUILD:-$PWD/build}
t() { echo "== $*"; timeout 900 "$@" || { echo "FAILED: $*"; fail=1; }; }
[ -d "$BUILD" ] && t meson test -C "$BUILD" --print-errorlogs
if [ -w /dev/uinput ]; then t tests/smoothmouse/run.sh "$PREFIX"
else echo 'SKIP tests/smoothmouse: needs root and /dev/uinput'; fi
exit $fail
