#ifndef GANTRY_IAP_BRIDGE_H
#define GANTRY_IAP_BRIDGE_H
#include <stdint.h>

/* TASK-029/022：gantry_cal 板2固件内嵌单DAP转发桥（UART1 115200 -> CAN3标准IAP帧）。 */
void gantry_iap_bridge_init(void);
void gantry_iap_bridge_poll(uint32_t now_us);
void gantry_iap_bridge_handle_can(uint16_t id, const uint8_t data[8]);
#endif
