/**
  * @file    Two_Board_Service.h
  * @brief   CAN3 板间服务发送事务、接收队列与诊断计数接口。
  */
#ifndef TWO_BOARD_SERVICE_H
#define TWO_BOARD_SERVICE_H

#include "Two_Board.h"
#include <stdbool.h>
#include <stdint.h>

/** @brief 板间服务累计计数（向后兼容5项）。 */
typedef struct {
    uint32_t submit;       /*!< 成功提交CAN3请求次数。 */
    uint32_t submit_fail;  /*!< SendRequest拒绝/队列忙次数。 */
    uint32_t tx_complete;  /*!< TX Event真实成功次数。 */
    uint32_t tx_error;     /*!< TX Event失败/中止次数（不含服务超时）。 */
    uint32_t tx_timeout;   /*!< 服务层待发送超时中止次数。 */
    uint32_t nonlink_rx;   /*!< CAN3非链路ID帧次数。 */
    bool pending;          /*!< 当前有在途CAN3请求。 */
    uint8_t pending_seq;   /*!< 在途协议序号，0=无。 */
} TwoBoardServiceDiag;

void TwoBoardService_Init(void);
int TwoBoardService_Poll(Link *link, uint32_t nowUs);
/** @brief 兼容旧测试：out至少5项 [submit, submit_fail, tx_complete, tx_error+tx_timeout, nonlink_rx]。 */
void TwoBoardService_ReadCounters(uint32_t out[5]);
/** @brief 完整诊断快照，区分TX失败与超时并给出在途序号。 */
void TwoBoardService_GetDiag(TwoBoardServiceDiag *out);
/** @brief 可选CAN3非链路帧处理器（单DAP应用自动唤起）；默认NULL保持原nonlink_rx计数。 */
typedef void (*TwoBoardIapRxFn)(uint16_t id, const uint8_t data[8]);
void TwoBoardService_SetIapRxHandler(TwoBoardIapRxFn fn);

#endif /* TWO_BOARD_SERVICE_H */
