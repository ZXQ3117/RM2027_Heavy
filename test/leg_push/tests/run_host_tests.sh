#!/bin/sh
set -eu
HERE=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
SRC="$HERE/../src"
OUT="${TMPDIR:-/tmp}/lp_host_tests"
mkdir -p "$OUT"
gcc -std=c11 -O1 -g -Wall -Wextra -Werror -I"$SRC" \
  "$HERE/test_lp.c" "$SRC/lp_core.c" "$SRC/mh_core.c" -lm -o "$OUT/test_lp"
"$OUT/test_lp"
