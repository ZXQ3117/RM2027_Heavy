#!/usr/bin/env bash
# 双板协议与路由主机回归，不连接硬件。
set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
ROOT="$(cd "$HERE/../.." && pwd)"
OUT="$(mktemp -d)"
trap 'rm -rf "$OUT"' EXIT
COMPILER="${CC:-gcc}"
"$COMPILER" -std=c11 -I"$ROOT/Connection" -I"$ROOT/RC_Control_Computation" \
    "$ROOT/Connection/Two_Board.c" "$HERE/test_link.c" -o "$OUT/link"
"$OUT/link"
for role in 1 2; do
    "$COMPILER" -std=c11 -I"$ROOT/Extern" -I"$ROOT/../RM2027_MC02/Application" -DMC02_DUAL_BOARD=1 -DMC02_BOARD_ROLE="$role" \
        "$ROOT/Extern/Common/Mc02CanProtocol.c" "$HERE/test_dual_route.c" -lm -o "$OUT/role$role"
    "$OUT/role$role"
done
for role in 1 2; do
    "$COMPILER" -std=c11 -I"$ROOT/Extern" -I"$ROOT/Connection" -I"$ROOT/../RM2027_MC02/Application" -DMC02_DUAL_BOARD=1 -DMC02_BOARD_ROLE="$role" -DMC02_LINK_ONLY=1 \
        "$ROOT/Extern/Common/Mc02CanProtocol.c" "$HERE/test_link_only.c" -lm -o "$OUT/linkonly$role"
    "$OUT/linkonly$role"
done
"$COMPILER" -std=c11 -I"$ROOT/Extern" -I"$ROOT/Connection" -I"$ROOT/../RM2027_MC02/Application" -DMC02_DUAL_BOARD=1 -DMC02_BOARD_ROLE=2 -DMC02_SINGLE_DAP_BRIDGE=1 \
    "$ROOT/Extern/Common/Mc02CanProtocol.c" "$HERE/test_dual_route.c" -lm -o "$OUT/route2_bridge"
"$OUT/route2_bridge"
for role in 1 2; do
    "$COMPILER" -std=c11 -Wall -Wextra -Werror \
        -I"$HERE/host" -I"$ROOT/Data_Transmit" -I"$ROOT/Test/Imu_Readonly/host" -I"$ROOT/Core/Inc" -I"$ROOT/Extern" \
        -I"$ROOT/Connection" -I"$ROOT/RC_Control_Computation" \
        -DMC02_DUAL_BOARD=1 -DMC02_BOARD_ROLE="$role" \
        "$ROOT/Connection/HeavyBoard.c" \
        "$ROOT/Connection/LowerBoard.c" "$ROOT/Connection/UpperBoard.c" \
        "$ROOT/Connection/CanMonitor.c" \
        "$ROOT/Connection/Two_Board_Service.c" "$ROOT/Connection/Two_Board.c" \
        "$HERE/test_board_runtime.c" -o "$OUT/runtime$role"
    "$OUT/runtime$role"
done
"$COMPILER" -std=c11 -Wall -Wextra -Werror -I"$HERE/host" -I"$ROOT/Data_Transmit" \
    "$ROOT/Data_Transmit/Uart1_Buffer.c" "$HERE/test_uart_buffer.c" -o "$OUT/uart"
"$OUT/uart"
"$COMPILER" -std=c11 -Wall -Wextra -Werror -I"$HERE/host" -I"$ROOT/Data_Transmit" \
    -DUART1_RX_ENABLE=1 -DUART1_RX_RING_SIZE=2048 \
    "$ROOT/Data_Transmit/Uart1_Buffer.c" "$HERE/test_uart_rx_bridge.c" -o "$OUT/uartrx"
"$OUT/uartrx"
"$COMPILER" -std=c11 -Wall -Wextra -Werror -I"$HERE/host_bridge" -I"$HERE/host" \
    -I"$ROOT/Connection" -I"$ROOT/Extern" -I"$ROOT/../RM2027_MC02/Application" \
    -DMC02_DUAL_BOARD=1 -DMC02_BOARD_ROLE=2 -DMC02_SINGLE_DAP_BRIDGE=1 \
    "$ROOT/Connection/SingleDapBridge.c" "$ROOT/Extern/Common/IapCore.c" "$HERE/test_iap_bridge.c" \
    -o "$OUT/iapbridge"
"$OUT/iapbridge"
for role in 1 2; do
    "$COMPILER" -std=c11 -Wall -Wextra -Werror -I"$HERE/host" -I"$ROOT/Data_Transmit" -I"$ROOT/Connection" -I"$ROOT/Extern" \
        -DMC02_DUAL_BOARD=1 -DMC02_BOARD_ROLE="$role" \
        "$ROOT/Connection/CanMonitor.c" "$HERE/test_can_monitor.c" -o "$OUT/mon$role"
    "$OUT/mon$role"
done
"$COMPILER" -std=c11 -Wall -Wextra -Werror -I"$HERE/host" -I"$ROOT/Data_Transmit" -I"$ROOT/Connection" -I"$ROOT/Extern" -DMC02_DUAL_BOARD=1 -DMC02_BOARD_ROLE=1 \
    "$ROOT/Connection/Board_Diagnostics.c" "$HERE/test_board_diag.c" -o "$OUT/diag"
"$OUT/diag"
