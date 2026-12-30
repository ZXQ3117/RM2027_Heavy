#include "Common/FdcanMonitor.h"

#include <string.h>

volatile FdcanMonitor_Status g_mc02_can_monitor;

static FDCAN_HandleTypeDef *monitorBus;

HAL_StatusTypeDef FdcanMonitor_Init(FDCAN_HandleTypeDef *can)
{
    if (can == NULL || monitorBus != NULL ||
        can->Init.Mode != FDCAN_MODE_BUS_MONITORING ||
        can->Init.RxFifo0ElmtSize != FDCAN_DATA_BYTES_64 ||
        can->Init.TxBuffersNbr != 0U || can->Init.TxFifoQueueElmtsNbr != 0U)
    {
        return HAL_ERROR;
    }

    if (HAL_FDCAN_ConfigGlobalFilter(can, FDCAN_ACCEPT_IN_RX_FIFO0, FDCAN_REJECT,
                                    FDCAN_REJECT_REMOTE, FDCAN_REJECT_REMOTE) != HAL_OK ||
        HAL_FDCAN_Start(can) != HAL_OK)
    {
        return HAL_ERROR;
    }

    monitorBus = can;

    g_mc02_can_monitor.Started = 1U;

    return HAL_OK;
}


void FdcanMonitor_Poll(void)
{
    if (monitorBus == NULL)
    {
        return;
    }

    if (__HAL_FDCAN_GET_FLAG(monitorBus, FDCAN_FLAG_RX_FIFO0_MESSAGE_LOST))
    {
        __HAL_FDCAN_CLEAR_FLAG(monitorBus, FDCAN_FLAG_RX_FIFO0_MESSAGE_LOST);

        ++g_mc02_can_monitor.FifoLossEvents;
    }

    /* 本轮只读已在 FIFO 的帧，给应用层后续任务留出调度机会。 */
    const uint32_t queued = HAL_FDCAN_GetRxFifoFillLevel(monitorBus, FDCAN_RX_FIFO0);

    for (uint32_t i = 0U; i < queued; ++i)
    {
        FDCAN_RxHeaderTypeDef header;

        /* HAL 在返回帧头前按 DLC 写数据，缓冲区与硬件配置一致。 */
        uint8_t data[64];

        if (HAL_FDCAN_GetRxMessage(monitorBus, FDCAN_RX_FIFO0, &header, data) != HAL_OK)
        {
            ++g_mc02_can_monitor.ReadErrors;

            break;
        }

        if (header.IdType != FDCAN_STANDARD_ID || header.RxFrameType != FDCAN_DATA_FRAME ||
            header.FDFormat != FDCAN_CLASSIC_CAN || header.DataLength > FDCAN_DLC_BYTES_8)
        {
            ++g_mc02_can_monitor.RejectedFrames;

            continue;
        }

        FdcanMonitor_Frame sample = {
            .TickMs = HAL_GetTick(),
            .ID = (uint16_t)header.Identifier,
            .Length = (uint8_t)header.DataLength,
        };

        memcpy(sample.Data, data, sample.Length);

        const uint32_t index = g_mc02_can_monitor.NextIndex;

        g_mc02_can_monitor.Recent[index] = sample;

        g_mc02_can_monitor.NextIndex = (index + 1U) % FDCAN_MONITOR_FRAME_CAPACITY;

        ++g_mc02_can_monitor.Frames;
    }
}
