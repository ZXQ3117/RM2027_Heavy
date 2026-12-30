#!/bin/sh
set -eu
HERE=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
APP="$HERE/../../../code/RM2027_MC02"
OUT="${TMPDIR:-/tmp}/mc02_can_host_tests"
mkdir -p "$OUT"
gcc -std=c11 -O1 -g -Wall -Wextra -Werror -I"$APP/Application" \
  "$HERE/test_mc02_can_protocol.c" "$APP/Application/Board/Mc02CanProtocol.c" -lm -o "$OUT/test_mc02_can_protocol"
"$OUT/test_mc02_can_protocol"
gcc -std=c11 -O1 -g -Wall -Wextra -Werror -DMC02_CAN_ID_TOOL=1 -DMC02_CAN_CONFIG_WRITE=1 -I"$APP/Application" \
  "$HERE/test_mc02_can_tool.c" "$APP/Application/Board/Mc02CanProtocol.c" -lm -o "$OUT/test_mc02_can_tool"
"$OUT/test_mc02_can_tool"

gcc -I"$APP/Application" -DMC02_BOARD1_DIAG=1 "$HERE/test_board1_diag.c" "$APP/Application/Board/Mc02CanProtocol.c" -lm -o "$OUT/b1d"
"$OUT/b1d"
gcc -std=c11 -O1 -g -Wall -Wextra -Werror -I"$HERE/../src" "$HERE/../src/b1d_logic.c" "$HERE/test_board1_diag_logic.c" -lm -o "$OUT/b1dlogic"
"$OUT/b1dlogic"
gcc -std=c11 -O1 -g -Wall -Wextra -Werror -I"$APP/Application" -DMC02_BOARD1_SINGLE=1 "$HERE/test_board1_single.c" "$APP/Application/Board/Mc02CanProtocol.c" -lm -o "$OUT/b1s"
"$OUT/b1s"
gcc -std=c11 -O1 -g -Wall -Wextra -Werror -I"$APP/Application" -DMC02_BOARD1_SINGLE=1 -DMC02_BOARD1_LEGS_ONLY=1 "$HERE/test_board1_single.c" "$APP/Application/Board/Mc02CanProtocol.c" -lm -o "$OUT/b1sl"
"$OUT/b1sl"
