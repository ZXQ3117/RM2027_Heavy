#!/bin/sh
set -eu
HERE=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
SRC="$HERE/../src"
OUT="${TMPDIR:-/tmp}/gantry_host_tests"
mkdir -p "$OUT"
gcc -std=c11 -O1 -g -Wall -Wextra -Werror -I"$SRC" \
  "$HERE/test_gantry.c" "$SRC/gantry_core.c" -lm -o "$OUT/test_gantry"
"$OUT/test_gantry"
gcc -std=c11 -O1 -g -Wall -Wextra -Werror -I"$SRC" -DGC_POSITION_POLICY=1 \
  "$HERE/test_gantry_position.c" "$SRC/gantry_core.c" -lm -o "$OUT/test_gantry_position"
"$OUT/test_gantry_position"
gcc -std=c11 -O1 -g -Wall -Wextra -Werror -I"$SRC" -DGC_POSITION_POLICY=1 \
  "$HERE/test_gantry_sync.c" "$SRC/gantry_core.c" -lm -o "$OUT/test_gantry_sync"
"$OUT/test_gantry_sync"
python3 -B "$HERE/test_gantry_tool.py"
