#ifndef FDCAN_MONITOR_H
#define FDCAN_MONITOR_H

#include "fdcan.h"

#define FDCAN_MONITOR_FRAME_CAPACITY 128U

typedef struct
{
    uint32_t TickMs;

    uint16_t ID;

    uint8_t Length;

    uint8_t Data[8];
} FdcanMonitor_Frame;

typedef struct
{
    uint32_t Started;

    uint32_t NextIndex;

    uint32_t Frames;

    uint32_t FifoLossEvents;

    uint32_t ReadErrors;

    uint32_t RejectedFrames;

    FdcanMonitor_Frame Recent[FDCAN_MONITOR_FRAME_CAPACITY];
} FdcanMonitor_Status;

extern volatile FdcanMonitor_Status g_mc02_can_monitor;

HAL_StatusTypeDef FdcanMonitor_Init(FDCAN_HandleTypeDef *can);

void FdcanMonitor_Poll(void);

#endif
