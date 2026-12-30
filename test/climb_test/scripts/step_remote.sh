#!/usr/bin/env bash
# TASK-027 第9-11节 step_can2_no_50w 电脑键鼠遥控 GUI 启动（必须使用匹配本次构建的ELF）
# 用法: bash scripts/step_remote.sh [DAP序列号尾号/完整序列号，默认305410062834]
set -euo pipefail
cd "$(dirname "$0")/.."
DAP="${1:-305410062834}"
exec python3 tools/climb_remote.py --dap "$DAP" --elf .pio/build/step_can2_no_50w/firmware.elf
