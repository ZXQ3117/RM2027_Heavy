#!/bin/sh
set -eu
HERE=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
SRC="$HERE/../src"
OUT="${TMPDIR:-/tmp}/mh_host_tests"
mkdir -p "$OUT"
gcc -std=c11 -O1 -g -Wall -Wextra -Werror -I"$SRC" -I"$SRC/../Application" \
  "$HERE/test_mh.c" "$SRC/mh_core.c" "$SRC/mh_legs.c" "$SRC/../Application/Board/Mc02CanProtocol.c" -lm -o "$OUT/test_mh"
"$OUT/test_mh"
