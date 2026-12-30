#!/usr/bin/env bash
set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
ROOT="$(cd "$HERE/.." && pwd)"
OUT="$(mktemp -d)"
trap 'rm -rf "$OUT"' EXIT
gcc -std=c11 -Wall -Wextra -Werror -I"$ROOT/common" "$ROOT/common/iap_core.c" "$HERE/test_iap_core.c" -o "$OUT/iap_core"
"$OUT/iap_core"
python3 -B "$HERE/test_single_dap_tool.py"
python3 -B "$ROOT/tools/mc02_single_dap.py" selftest
