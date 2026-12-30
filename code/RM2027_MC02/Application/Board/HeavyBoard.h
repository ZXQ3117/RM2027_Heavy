#ifndef HEAVY_BOARD_H
#define HEAVY_BOARD_H

#include "fdcan.h"

HAL_StatusTypeDef HeavyBoard_Init(FDCAN_HandleTypeDef *can1, FDCAN_HandleTypeDef *can2,
                                  FDCAN_HandleTypeDef *can3);

void HeavyBoard_Poll(void);

#endif
