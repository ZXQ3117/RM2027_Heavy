#ifndef DUAL_COMMON_H
#define DUAL_COMMON_H
#include "Board/Mc02CanBus.h"
#include "mb_link.h"
#include <stdint.h>
#define DUAL_LINK_BUS MC02_CAN_BUS3
void dual_hw_init(void);
uint32_t dual_now_us(void);
void dual_uart_init(void);
void dual_uart_printf(const char *fmt, ...);
void dual_uart_poll(void);
/* 板间链路服务：周期发帧 + 接收轮询 + 超时；返回本拍来自对端的有效新帧数 */
int dual_link_service(MbLink *l, uint32_t now_us);
/* 诊断计数: [0]提交成功 [1]提交失败 [2]TX Event成功 [3]TX失败/超时 [4]RX总线错误 */
void dual_link_counters(uint32_t out[5]);
#endif
