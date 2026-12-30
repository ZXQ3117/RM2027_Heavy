#ifndef HOST_BRIDGE_UART1_BUFFER_H
#define HOST_BRIDGE_UART1_BUFFER_H
#include <stdint.h>
int Uart1Buffer_ReadByte(void);
void Uart1Buffer_WriteBytes(const uint8_t *data, uint16_t length);
#endif
