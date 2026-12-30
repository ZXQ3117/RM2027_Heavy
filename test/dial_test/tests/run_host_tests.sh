#!/usr/bin/env bash
set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"; ROOT="$(cd "$HERE/.." && pwd)"; OUT=$(mktemp -d)
trap 'rm -rf "$OUT"' EXIT
gcc -I"$ROOT/Application" -DMC02_DIAL_TEST=1 "$ROOT/Application/Board/Mc02CanProtocol.c" "$HERE/test_dial_route.c" -o "$OUT/ro"
"$OUT/ro"
gcc -I"$ROOT/Application" -DMC02_DIAL_TEST=1 -DMC02_DIAL_JOG=1 "$ROOT/Application/Board/Mc02CanProtocol.c" "$HERE/test_dial_route.c" -o "$OUT/jog"
"$OUT/jog"
