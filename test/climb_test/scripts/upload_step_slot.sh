#!/usr/bin/env bash
# 单DAP在板2时，经UART1->CAN3桥把step_can2_no_50w按槽A/B编译并上传到板1
# 用法: bash scripts/upload_step_slot.sh [串口，默认/dev/ttyACM0] [附加update参数，如 --no-enter]
set -euo pipefail
cd "$(dirname "$0")/.."
PORT="${1:-/dev/ttyACM0}"; shift || true
pio run -e step_can2_no_50w_slot_a -e step_can2_no_50w_slot_b
python3 -B ../single_dap/tools/mc02_single_dap.py update --port "$PORT" \
  --image-a .pio/build/step_can2_no_50w_slot_a/firmware.bin \
  --image-b .pio/build/step_can2_no_50w_slot_b/firmware.bin "$@"
