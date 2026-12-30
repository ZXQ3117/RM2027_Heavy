#!/bin/sh
# TASK-020 MC02 无气弹簧后腿专项主机回归（纯离线）
set -eu
HERE=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
SRC="$HERE/../src"
OUT="${TMPDIR:-/tmp}/lns_host_tests"
mkdir -p "$OUT"
gcc -std=c11 -O1 -g -Wall -Wextra -Werror \
    -DLNS_HOST_TEST \
    -I"$SRC" \
    "$HERE/test_lns.c" "$SRC/lns_control.c" "$SRC/lns_link.c" \
    "$SRC/lns_keyboard.c" "$SRC/lns_log.c" "$SRC/lns_power.c" \
    "$SRC/DM_ControlMode.c" -lm -o "$OUT/test_lns"
"$OUT/test_lns"
