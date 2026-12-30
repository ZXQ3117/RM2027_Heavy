#!/usr/bin/env bash
# TASK-033 walk_can2 电脑键鼠遥控 GUI 启动（必须使用匹配本次构建的ELF）
# 用法: bash scripts/walk_remote.sh [DAP序列号尾号/完整序列号，默认305410062834]
set -euo pipefail
cd "$(dirname "$0")/.."
DAP="${1:-305410062834}"
exec python3 tools/climb_remote.py --dap "$DAP" --elf .pio/build/walk_can2/firmware.elf
