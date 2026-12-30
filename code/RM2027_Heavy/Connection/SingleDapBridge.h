/**
  * @file    SingleDapBridge.h
  * @brief   板2正常应用内的单DAP升级桥：UART1编码升级包 -> CAN3标准帧IAP -> 板1引导。
  */
#ifndef SINGLE_DAP_BRIDGE_H
#define SINGLE_DAP_BRIDGE_H

#include <stdbool.h>
#include <stdint.h>

/** @brief 单DAP桥接诊断计数（可由板2诊断行输出）。 */
typedef struct {
    uint32_t packets;      /*!< 解析并接受的有效UART请求包数 */
    uint32_t responses;    /*!< 已入队到UART1的16字节应答数 */
    uint32_t bad_packets;  /*!< CRC/格式/长度无效的请求包数 */
    uint32_t retries;      /*!< CAN3请求重试次数 */
    uint32_t timeouts;     /*!< 经3次尝试仍未收到板1应答的次数 */
    uint32_t acks;         /*!< 收到匹配板1 CAN3应答的次数 */
    uint32_t last_status;  /*!< 最近一次返回给上位机的IAP状态字 */
    bool busy;             /*!< 当前是否在转发一个请求包 */
} SingleDapBridgeDiag;

/** @brief 注册CAN3非链路帧处理并复位桥接状态机（仅板2桥接构建有效）。 */
void SingleDapBridge_Init(void);

/** @brief 板级任务每轮调用：解析UART1字节、推进CAN3转发与应答（非阻塞）。 */
void SingleDapBridge_Poll(uint32_t nowUs);

/** @brief 读取桥接诊断计数。 */
void SingleDapBridge_GetDiag(SingleDapBridgeDiag *out);

#endif /* SINGLE_DAP_BRIDGE_H */
