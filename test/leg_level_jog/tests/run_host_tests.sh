#!/usr/bin/env bash
set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
ROOT="$(dirname "$HERE")"
OUT="$(mktemp -d)"
trap 'rm -rf "$OUT"' EXIT
gcc -std=c11 -Wall -Wextra -Werror -I"$ROOT/src" "$HERE/test_jog.c" "$ROOT/src/jog_core.c" -lm -o "$OUT/test_jog"
"$OUT/test_jog"
