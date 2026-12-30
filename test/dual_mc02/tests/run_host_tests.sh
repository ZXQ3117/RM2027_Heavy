#!/usr/bin/env bash
set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"; ROOT="$(cd "$HERE/.." && pwd)"; OUT=$(mktemp -d)
trap 'rm -rf "$OUT"' EXIT
gcc -I"$ROOT/src" "$ROOT/src/mb_link.c" "$HERE/test_mb_link.c" -o "$OUT/link"
"$OUT/link"
gcc -I"$ROOT/Application" -DMC02_DUAL_BOARD=1 -DMC02_BOARD_ROLE=1 \
    "$ROOT/Application/Board/Mc02CanProtocol.c" "$HERE/test_dual_route.c" -o "$OUT/r1"
"$OUT/r1"
gcc -I"$ROOT/Application" -DMC02_DUAL_BOARD=1 -DMC02_BOARD_ROLE=2 \
    "$ROOT/Application/Board/Mc02CanProtocol.c" "$HERE/test_dual_route.c" -o "$OUT/r2"
"$OUT/r2"
