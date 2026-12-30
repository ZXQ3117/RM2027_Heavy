#!/usr/bin/env bash
# 使用工程内 H723 头文件，在电脑上编译正式 CAN 驱动、路由与板间服务。
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
root="$(cd "$here/../.." && pwd)"
out="$(mktemp -d)"
trap 'rm -rf "$out"' EXIT
cd "$root"

for role in 1 2; do
    flags=(-std=c11 -Wall -Wextra -Werror -DMC02_DUAL_BOARD=1 -DMC02_BOARD_ROLE="$role" -IExtern -I../RM2027_MC02/Application)
    # 本地共享协议包含其他专项和板角色的静态辅助函数。
    "${CC:-gcc}" "${flags[@]}" -Wno-unused-parameter -Wno-unused-function -c Extern/Common/Mc02CanProtocol.c -o "$out/route.o"
    "${CC:-gcc}" "${flags[@]}" -DSTM32H723xx -DUSE_HAL_DRIVER \
        -I"$here/host" -IData_Transmit -IConnection -ICore/Inc \
        -isystem Drivers/STM32H7xx_HAL_Driver/Inc -isystem Drivers/CMSIS/Include \
        -isystem Drivers/CMSIS/Device/ST/STM32H7xx/Include \
        Data_Transmit/Mc02CanBus.c Connection/Two_Board.c Connection/Two_Board_Service.c \
        "$here/host/HostCan.c" "$here/test_can_bus.c" "$out/route.o" -lm -o "$out/can$role"
    args=()
    if [[ -n "${RM_HOST_ARTIFACT_DIR:-}" ]]; then
        args+=("$RM_HOST_ARTIFACT_DIR/can$role.csv")
    fi
    "$out/can$role" "${args[@]}"
done
