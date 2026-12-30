#ifndef PITCH_IAP_BRIDGE_H
#define PITCH_IAP_BRIDGE_H
#include <stdint.h>

/* TASK-029/022：pitch_imu 板2固件内嵌单DAP转发桥（UART1 115200 -> CAN3标准IAP帧）。 */
void pitch_iap_bridge_init(void);
void pitch_iap_bridge_poll(uint32_t now_us);
void pitch_iap_bridge_handle_can(uint16_t id, const uint8_t data[8]);
#endif
