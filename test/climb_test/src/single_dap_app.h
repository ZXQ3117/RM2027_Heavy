#ifndef SINGLE_DAP_APP_H
#define SINGLE_DAP_APP_H
#include <stdint.h>

void SingleDapApp_Confirm(void);
void SingleDapApp_Init(void);
void SingleDapApp_HandleCanFrame(uint16_t id, const uint8_t data[8]);
#endif
