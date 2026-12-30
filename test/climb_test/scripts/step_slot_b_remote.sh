#!/usr/bin/env bash
# 板1槽B运行step_can2_no_50w时，DAP直连板1 SWD的电脑键鼠GUI启动
# 用法: bash scripts/step_slot_b_remote.sh [DAP序列号，默认305410062834] [ELF路径]
set -euo pipefail
cd "$(dirname "$0")/.."
DAP="${1:-305410062834}"
ELF="${2:-.pio/build/step_can2_no_50w_slot_b/firmware.elf}"
exec python3 tools/climb_remote.py --dap "$DAP" --elf "$ELF"
