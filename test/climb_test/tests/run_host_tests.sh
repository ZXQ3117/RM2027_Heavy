#!/usr/bin/env bash
set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"; SRC="$HERE/../src"; OUT="$(mktemp -d)"
trap 'rm -rf "$OUT"' EXIT
BASE="$SRC/cm_core.c $SRC/cm_keyboard.c $SRC/cm_rc.c $SRC/walk_core.c"
STEP="-DCM_WALK_POLICY=1 -DCM_CLIMB_CAN2_POLICY=1 -DCM_STEP_POLICY=1 -DCM_STEP_NO_50W=1"

# 原构建/旧协议回归（cm_config_word=0xB7）
gcc -std=gnu11 -O2 -Wall -Wextra -Wno-unused-parameter -I"$SRC" "$HERE/test_cm.c" $BASE -lm -o "$OUT/test_cm"
"$OUT/test_cm"
gcc -std=gnu11 -O2 -Wall -Wextra -Wno-unused-parameter -I"$SRC" "$HERE/test_rc.c" $BASE -lm -o "$OUT/test_rc"
"$OUT/test_rc"
gcc -std=gnu11 -O2 -Wall -Wextra -Wno-unused-parameter -DCM_WALK_POLICY=1 -I"$SRC" "$HERE/test_walk.c" $BASE "$SRC/mh_core.c" "$SRC/lp_core.c" "$SRC/lns_power.c" "$SRC/walk_power_io.c" -lm -o "$OUT/test_walk"
"$OUT/test_walk"
gcc -std=gnu11 -O2 -Wall -Wextra -Wno-unused-parameter -DCM_WALK_POLICY=1 -I"$SRC" "$HERE/test_walk_power.c" "$SRC/walk_power_io.c" "$SRC/lns_power.c" -lm -o "$OUT/test_walk_power"
"$OUT/test_walk_power"
gcc -std=gnu11 -O2 -Wall -Wextra -Wno-unused-parameter -DCM_WALK_POLICY=1 -I"$SRC" "$HERE/test_walk_sched.c" "$SRC/walk_sched.c" -lm -o "$OUT/test_walk_sched"
"$OUT/test_walk_sched"
# TASK-027第9-11节：step_can2_no_50w新协议/新阶段状态机/限矩4.0
gcc -std=gnu11 -O2 -Wall -Wextra -Wno-unused-parameter -I"$SRC" $STEP "$HERE/test_step.c" $BASE -lm -o "$OUT/test_step"
"$OUT/test_step"
# 原构建与step构建功率实际输出策略对照（无数据/低/40-50/超50/冲突/模式切换）
gcc -std=gnu11 -O2 -Wall -Wextra -Wno-unused-parameter -DCM_CLIMB_CAN2_POLICY=1 -I"$SRC" "$HERE/test_power_policy.c" $BASE -lm -o "$OUT/test_power_old"
"$OUT/test_power_old"
gcc -std=gnu11 -O2 -Wall -Wextra -Wno-unused-parameter -I"$SRC" $STEP "$HERE/test_power_policy.c" $BASE -lm -o "$OUT/test_power_step"
"$OUT/test_power_step"
# step构建下模式1/4伸腿行走回归（新config 0xB8兼容）
gcc -std=gnu11 -O2 -Wall -Wextra -Wno-unused-parameter -I"$SRC" $STEP "$HERE/test_walk.c" $BASE "$SRC/mh_core.c" "$SRC/lp_core.c" "$SRC/lns_power.c" "$SRC/walk_power_io.c" -lm -o "$OUT/test_walk_step"
"$OUT/test_walk_step"
python3 -B "$HERE/../tools/climb_remote.py" --selftest
