#ifndef CAN_BRINGUP_H
#define CAN_BRINGUP_H
#include "fdcan.h"
#include <stdbool.h>
#include <stdint.h>

HAL_StatusTypeDef CanBringup_Init(FDCAN_HandleTypeDef *can1, FDCAN_HandleTypeDef *can2,
                                  FDCAN_HandleTypeDef *can3);
void CanBringup_Poll(void);

#endif
