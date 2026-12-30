#!/usr/bin/env bash
set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
ROOT="$(dirname "$HERE")"
OUT="$(mktemp -d)"
trap 'rm -rf "$OUT"' EXIT
gcc -std=c11 -Wall -Wextra -Werror -I"$ROOT/src" "$HERE/test_llc.c" "$ROOT/src/llc_core.c" -lm -o "$OUT/test_llc"
"$OUT/test_llc"
python3 "$HERE/test_stats.py"
