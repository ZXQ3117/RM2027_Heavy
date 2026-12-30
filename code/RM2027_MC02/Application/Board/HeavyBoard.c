#include "Board/HeavyBoard.h"

#if defined(HEAVY_MC02_CAN_MONITOR)
#include "Common/FdcanMonitor.h"
#else
#include "Board/Mc02CanBus.h"
#endif

HAL_StatusTypeDef HeavyBoard_Init(FDCAN_HandleTypeDef *can1, FDCAN_HandleTypeDef *can2,
                                  FDCAN_HandleTypeDef *can3)
{
#if defined(HEAVY_MC02_CAN_MONITOR)
    (void)can2;
    (void)can3;
    return FdcanMonitor_Init(can1);
#else
    /* 待机入口：三路总线均为经典 CAN 正常监听，不主动发送任何运动/参数帧。 */
    return Mc02Can_Init(can1, can2, can3);
#endif
}

void HeavyBoard_Poll(void)
{
#if defined(HEAVY_MC02_CAN_MONITOR)
    FdcanMonitor_Poll();
#else
    Mc02Can_Poll();
    Mc02CanFrame f;
    while (Mc02Can_TakeRx(&f)) {
        /* 待机入口消费并丢弃已接收帧，防止软件队列溢出；统计保留在 g_mc02_can_stats。 */
    }
#endif
}
