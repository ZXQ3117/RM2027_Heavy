/**
  * @file    UpperBoard.c
  * @brief   板2角色链路调度，当前保持电机运动输出关闭。
  */
#include "UpperBoard.h"
#include "Board_Config.h"

#if RM2027_BOARD_ROLE == RM2027_ROLE_UPPER
#include "Mc02CanBus.h"
#include "Two_Board_Service.h"
#include "Board_Diagnostics.h"
#include "CanMonitor.h"
#if defined(MC02_SINGLE_DAP_BRIDGE)
#include "SingleDapBridge.h"
#include "Uart1_Buffer.h"
#endif

static Link upperLink;


/** @brief 初始化本板链路，上电不申请动作许可。 */
void UpperBoard_Init(void)
{
  link_init(&upperLink, BOARD2, (uint32_t)Mc02Can_TimeUs64());

  /* TASK-034首次联检：板2只报告在线和故障，摩擦轮/上装/拨盘准备位清零。 */
  link_set_board2_local(&upperLink, ST_ONLINE, 0U, 0U);
  CanMonitor_Init(BOARD2);

  BoardDiagnostics_ReportStartup(BOARD2);
}


/** @brief 推进 CAN3 发送事务、接收和超时处理。 */
void UpperBoard_Poll(void)
{
  const uint32_t nowUs = (uint32_t)Mc02Can_TimeUs64();
  (void)TwoBoardService_Poll(&upperLink, nowUs);
#if defined(MC02_SINGLE_DAP_BRIDGE)
  SingleDapBridge_Poll(nowUs);
#endif
  CanMonitor_Poll(BOARD2, nowUs);
}


/** @brief 输出本板链路摘要。 */
void UpperBoard_Report(void)
{
  BoardDiagnostics_ReportLink(&upperLink);
#if defined(MC02_SINGLE_DAP_BRIDGE)
  SingleDapBridgeDiag diag;
  SingleDapBridge_GetDiag(&diag);
  Uart1Buffer_Printf("IAPBRIDGE,packets=%lu,responses=%lu,bad=%lu,retries=%lu,timeouts=%lu,acks=%lu,last_status=%lu,busy=%u\r\n",
                     (unsigned long)diag.packets, (unsigned long)diag.responses,
                     (unsigned long)diag.bad_packets, (unsigned long)diag.retries,
                     (unsigned long)diag.timeouts, (unsigned long)diag.acks,
                     (unsigned long)diag.last_status, (unsigned)diag.busy);
#endif
}
#endif /* RM2027_BOARD_ROLE */
