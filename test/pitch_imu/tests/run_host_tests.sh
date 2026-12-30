#!/bin/sh
set -eu
HERE=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
SRC="$HERE/../src"
OUT="${TMPDIR:-/tmp}/pitch_host_tests"
mkdir -p "$OUT"
gcc -std=c11 -O1 -g -Wall -Wextra -Werror -I"$SRC" \
  "$HERE/test_pitch_core.c" "$SRC/pitch_core.c" -lm -o "$OUT/test_pitch_core"
"$OUT/test_pitch_core"
