#!/bin/sh
set -eu
HERE=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
SRC="$HERE/../src"
OUT="${TMPDIR:-/tmp}/td_host_tests"
mkdir -p "$OUT"
gcc -std=c11 -O1 -g -Wall -Wextra -Werror -I"$SRC" "$HERE/test_td.c" "$SRC/td_core.c" "$SRC/mh_core.c" -lm -o "$OUT/test_td"
"$OUT/test_td"
