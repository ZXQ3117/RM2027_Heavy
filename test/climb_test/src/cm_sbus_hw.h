#ifndef CM_SBUS_HW_H
#define CM_SBUS_HW_H
#include "cm_rc.h"
#include <stdint.h>

/* MC02 SBUS 输入：UART5 RX = PD2 (AF8)，100000 bps、8bit+偶校验(9位字长)、2停止位、RX中断环形缓冲。
 * CM_SBUS_RX_INVERT=1 时启用 USART RXINV；标准反相 SBUS 若收到反码/乱码可切换此宏。 */
#ifndef CM_SBUS_RX_INVERT
#define CM_SBUS_RX_INVERT 0
#endif

void cm_sbus_hw_init(void);
void cm_sbus_hw_poll(CmRcState *rc, uint32_t now_us);
uint32_t cm_sbus_hw_rx_drops(void);
uint32_t cm_sbus_hw_rx_bytes(void);
#endif
