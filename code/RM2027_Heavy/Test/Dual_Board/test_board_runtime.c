/**
  * @file    test_board_runtime.c
  * @brief   双角色启动、调度和 CAN3 收发行为主机回归。
  */
#include "HeavyBoard.h"
#include "IMU/ImuService.h"
#include "RC_Control.h"
#include "Board_Config.h"
#include "Mc02CanBus.h"
#include "Uart1_Buffer.h"
#include "Board_Diagnostics.h"
#include "CanMonitor.h"
#include "Two_Board_Service.h"
#include "../Host_Trace/HostTrace.h"
#include <stdarg.h>
#include <stddef.h>
#include <stdio.h>

SPI_HandleTypeDef hspi2;
TIM_HandleTypeDef htim3;
static ImuService *boardImu; /*!< 板1启动时绑定的服务实例，板2保持为空。 */
static unsigned imuPollCount; /*!< 记录遥控尚未启动时 IMU 是否仍在轮询。 */


/** @brief 核对正式板1的外设句柄，防止重复初始化清掉保护状态。 */
void ImuService_Init(ImuService *imu, SPI_HandleTypeDef *spi, TIM_HandleTypeDef *timer)
{
  HOST_ASSERT(!boardImu && imu && spi == &hspi2 && timer == &htim3);
  boardImu = imu;
}


/** @brief 核对板级任务沿用同一个采集与温控实例。 */
void ImuService_Poll(ImuService *imu)
{
  HOST_ASSERT(imu && imu == boardImu);
  imuPollCount++;
}


UART_HandleTypeDef huart5 = {5U};
static unsigned rcInitCount, rcPollCount, rcReports;
static char rcText[512];  /*!< 保存最后一条遥控摘要，供测试核对离线和拨杆字段。 */


/** @brief 板级桩设置与重装一致的默认接收协议。 */
void RC_StructInit(RC_InitTypeDef *config)
{
  *config = (RC_InitTypeDef){.Protocol = RC_ET08, .TimeoutMs = 200U};
}


/** @brief 核对板1传入 UART5，首次调用模拟启动失败以检查 CAN3 和重试。 */
HAL_StatusTypeDef RC_Init(const RC_InitTypeDef *config)
{
  HOST_ASSERT(config->UART == &huart5 && config->Protocol == RC_ET08);
  return ++rcInitCount == 1U ? HAL_ERROR : HAL_OK;
}


/** @brief 记录已启动后的板级接收轮询次数。 */
void RC_Poll(void) { rcPollCount++; }


/** @brief 第一次报告模拟未上线，随后提供一路摇杆和拨杆值。 */
bool RC_Read(RC_StateTypeDef *state)
{
  *state = (RC_StateTypeDef){.Online = rcReports != 0U};
  if (state->Online) state->Input.ET08.LeftY = 476;
  return state->Online;
}


static uint32_t nowUs;
static unsigned busInitCount, uartInitCount, uartPollCount, reports, abortCount, submits;
static bool failSend;
static bool completeTx;
static Mc02CanTxRequest *activeRequest;
static const Link *lastReport;
static Mc02CanFrame rxBatch[5];  /*!< 本轮预置的 CAN3 帧，允许绕过底层过滤检查服务的防御分支。 */
static unsigned rxRead, rxCount;  /*!< 下一帧下标和本批次有效帧数。 */
static Mc02CanFrame monBatch[2][16]; /*!< CAN1/CAN2 预置被动反馈帧。 */
static unsigned monRead[2], monCount[2]; /*!< 各总线CAN1/CAN2读取位置与有效数量。 */

/**
 * @brief 主机桩检查三个句柄并统计初始化次数。
 */
HAL_StatusTypeDef Mc02Can_Init(FDCAN_HandleTypeDef *a, FDCAN_HandleTypeDef *b,
                              FDCAN_HandleTypeDef *c)
{
  HOST_ASSERT(a && b && c);
  busInitCount++;
  return HAL_OK;
}
/**
 * @brief 返回测试程序推进的模拟时钟，单位 µs。
 */
uint64_t Mc02Can_TimeUs64(void) { return nowUs; }
/**
 * @brief 测试桩的总线轮询入口，发送完成由 TxPoll 单独注入。
 */
void Mc02Can_Poll(void) { }
/**
 * @brief 仅在测试置位完成标志后，为模拟在途对象写回成功结果。
 */
void Mc02Can_TxPoll(void)
{
  if (activeRequest && completeTx)
  {
    activeRequest->Flags = FDCAN_TX_EVENT;
    activeRequest->Pending = 0;
    activeRequest = NULL;
    completeTx = false;
  }
}
/**
 * @brief 只允许板间服务读取 CAN3，按预置顺序复制一帧，取空后保留调用者的输出。
 */
bool Mc02Can_TakeRxBus(uint8_t bus, Mc02CanFrame *frame)
{
  HOST_ASSERT(bus >= 1U && bus <= 3U && frame);
  if (bus == 1U || bus == 2U) {
    const unsigned i = bus - 1U;
    if (monRead[i] == monCount[i]) return false;
    *frame = monBatch[i][monRead[i]++];
    return true;
  }
  if (rxRead == rxCount) return false;
  *frame = rxBatch[rxRead++];
  return true;
}
/**
 * @brief 核对上电链路帧的角色和方向，并按测试开关模拟受理或忙。
 */
HAL_StatusTypeDef Mc02Can_SendRequest(uint8_t bus, uint16_t id, uint8_t dlc,
                                     const uint8_t *data, Mc02CanTxRequest *request)
{
  HOST_ASSERT(bus == 3U && dlc == 8U);
  HOST_ASSERT(id == (MC02_BOARD_ROLE == 1 ? 0x310U : 0x311U));
  HOST_ASSERT(data[0] == LINK_VERSION);
#if MC02_BOARD_ROLE == 1
  HOST_ASSERT(data[3] == REQ_STATUS); /* 上电只查询，不申请运动。 */
#else
  HOST_ASSERT(data[3] == ST_ONLINE);
  HOST_ASSERT((data[3] & (ST_FRICTION_VALID | ST_UPPER_VALID | ST_DIAL_READY)) == 0);
#endif
  submits++;
  if (failSend) return HAL_BUSY;
  HOST_ASSERT(!activeRequest);
  request->Pending = 1;
  request->Flags = 0;
  activeRequest = request;
  return HAL_OK;
}
/**
 * @brief 核对中止针对同一请求对象，结束模拟事务并记录次数。
 */
void Mc02Can_Abort(Mc02CanTxRequest *request)
{
  HOST_ASSERT(request == activeRequest);
  request->Pending = 0;
  request->Flags = 0;
  activeRequest = NULL;
  abortCount++;
}
/**
 * @brief 记录板级代码初始化串口队列的次数，供断言检查。
 */
void Uart1Buffer_Init(void) { uartInitCount++; }
/**
 * @brief 记录板级主循环访问模拟串口的次数。
 */
void Uart1Buffer_Poll(void) { uartPollCount++; }
/**
 * @brief 主机桩接收格式串，不访问 USART 寄存器。
 */
void Uart1Buffer_Printf(const char *format, ...)
{
  va_list args;
  va_start(args, format);
  int count = vsnprintf(rcText, sizeof(rcText), format, args);
  va_end(args);
  HOST_ASSERT(count > 0 && count < (int)sizeof(rcText));
  rcReports++;
}
/**
 * @brief 断言启动报告中的角色与本次测试构建一致。
 */
void BoardDiagnostics_ReportStartup(uint8_t role) { HOST_ASSERT(role == MC02_BOARD_ROLE); }
/**
 * @brief 保存最近报告的实例指针与次数，供主程序核对节拍和发送计数。
 */
void BoardDiagnostics_ReportLink(const Link *link)
{
  lastReport = link;
  reports++;
}


/** @brief 在板级服务到期前注入一批帧，验证角色入口、帧分流和接收超时边界。 */
static void TestBoardRx(void)
{
  HOST_STEP("未到 1 毫秒不取帧，到期后通过板角色入口读完 CAN3");
  const uint8_t peer = MC02_BOARD_ROLE == BOARD1 ? BOARD2 : BOARD1;
  const uint16_t id = peer == BOARD2 ? LINK_ID_B2_TO_B1 : LINK_ID_B1_TO_B2;
  const uint8_t flags = peer == BOARD2 ? ST_ONLINE : REQ_STATUS;
  uint32_t counters[5];
  HOST_ASSERT(activeRequest && lastReport->tx_pending_seq == 2U);
  rxBatch[0] = (Mc02CanFrame){.bus = 3U, .id = id, .dlc = LINK_DLC, .rx_us = 500100U};
  HOST_ASSERT(link_encode(peer, 41U, flags, 0U, 0U, 2U, rxBatch[0].data));
  rxBatch[1] = rxBatch[0];
  rxBatch[1].rx_us = 500200U;
  rxBatch[2] = rxBatch[0];
  rxBatch[2].id = 0x123U;  /* 实际驱动会过滤此帧，单独验证服务层的非链路计数。 */
  rxBatch[3] = rxBatch[0];
  rxBatch[3].dlc = 7U;
  rxBatch[4] = rxBatch[0];
  rxBatch[4].rx_us = 500400U;
  HOST_ASSERT(link_encode(peer, 42U, flags, 0U, 0U, 2U, rxBatch[4].data));
  rxCount = sizeof rxBatch / sizeof rxBatch[0];
  completeTx = true;
  nowUs = 500999U;
  HeavyBoard_Poll();
  HOST_ASSERT(!rxRead && !lastReport->rx_frames && activeRequest);
  nowUs = 501000U;
  HeavyBoard_Poll();
  TwoBoardService_ReadCounters(counters);
  HOST_ASSERT(rxRead == rxCount && counters[4] == 1U);
  HOST_ASSERT(lastReport->rx_frames == 2U && lastReport->rx_duplicates == 1U && lastReport->rx_bad == 1U);
  HOST_ASSERT(lastReport->rx_last_seq == 42U && lastReport->last_rx_us == 500400U);
  HOST_ASSERT(lastReport->session_valid && lastReport->echo_ok && lastReport->tx_frames == 2U);

  HOST_STEP("从最后有效帧计时，到 100 毫秒时关闭会话");
  nowUs = 599400U;
  HeavyBoard_Poll();
  HOST_ASSERT(lastReport->peer_online && lastReport->session_valid && !lastReport->rx_timeouts);
  nowUs = 600400U;
  HeavyBoard_Poll();
  HOST_ASSERT(!lastReport->peer_online && !lastReport->session_valid && lastReport->rx_timeouts == 1U);
}


/**
 * @brief 用模拟时钟驱动本板主循环，检查发送完成、失败、超时与报告节拍。
 */
int main(void)
{
  HOST_STEP("初始化与重复调用");
  FDCAN_HandleTypeDef a = {1}, b = {2}, c = {3};
  uint32_t counters[5];
  HeavyBoard_Poll();
  HOST_ASSERT(uartPollCount == 0);
  HOST_ASSERT(HeavyBoard_Init(&a, &b, &c) == HAL_OK);
  HOST_ASSERT(busInitCount == 1 && uartInitCount == 1 && submits == 0);
  HOST_ASSERT(HeavyBoard_Init(&a, &b, &c) == HAL_ERROR);
  HOST_ASSERT(busInitCount == 1);
  nowUs = 1000;
  HeavyBoard_Poll();
  HOST_ASSERT(submits == 0);
  HOST_STEP("只有板1启动 IMU，遥控初始化失败期间照常测温");
  HOST_ASSERT((boardImu != NULL) == (MC02_BOARD_ROLE == BOARD1));
  HOST_ASSERT(imuPollCount == (MC02_BOARD_ROLE == BOARD1 ? 1U : 0U));
  HOST_STEP("发送与完成事件");
  nowUs = 20000;
  HeavyBoard_Poll();
  HOST_ASSERT(submits == 1 && activeRequest);
  TwoBoardService_ReadCounters(counters);
  HOST_ASSERT(counters[0] == 1 && counters[2] == 0);
  completeTx = true;
  nowUs = 21000;
  HeavyBoard_Poll();
  TwoBoardService_ReadCounters(counters);
  HOST_ASSERT(counters[2] == 1 && !activeRequest);
  HOST_STEP("发送失败与超时撤销");
  failSend = true;
  nowUs = 40000;
  HeavyBoard_Poll();
  TwoBoardService_ReadCounters(counters);
  HOST_ASSERT(counters[1] == 1 && !activeRequest);
  failSend = false;
  nowUs = 60000;
  HeavyBoard_Poll();
  HOST_ASSERT(activeRequest);
  nowUs = 81000;
  HeavyBoard_Poll();
  HOST_ASSERT(abortCount == 1);
  TwoBoardService_ReadCounters(counters);
  HOST_ASSERT(counters[3] == 1);
  HOST_STEP("报告周期与成功提交计数");
  nowUs = 500000;
  HeavyBoard_Poll();
  HOST_ASSERT(reports == 1 && lastReport);
  HOST_ASSERT(lastReport->tx_frames == 1); /* 失败与超时均不提交协议发送历史。 */
  unsigned oldReports = reports;
  HeavyBoard_Poll();
  HOST_ASSERT(reports == oldReports);
  HOST_STEP("板1在启动失败后继续服务 CAN3 并重试，板2不启动遥控接收");
  HOST_ASSERT(rcInitCount == (MC02_BOARD_ROLE == BOARD1 ? 2U : 0U));
  HOST_ASSERT(rcReports == (MC02_BOARD_ROLE == BOARD1 ? 1U : 0U));
  HOST_ASSERT(rcPollCount == 0U);
  if (MC02_BOARD_ROLE == BOARD1)
    HOST_ASSERT(strstr(rcText, "online=0") && strstr(rcText, "SaSb=255,SdSc=255"));
  TestBoardRx();
  nowUs = 1000000U;
  HeavyBoard_Poll();
  if (MC02_BOARD_ROLE == BOARD1)
  {
    HOST_ASSERT(rcPollCount == 4U && rcReports == 2U);
    HOST_ASSERT(strstr(rcText, "online=1") && strstr(rcText, "ly=476"));
  }
  else HOST_ASSERT(!rcPollCount && !rcReports && !rcInitCount);

  HOST_STEP("CAN1/CAN2高流量限量消费且不阻断CAN3服务");
  {
    for (unsigned i = 0; i < 12U; ++i) {
      Mc02CanFrame f = {0};
      if (MC02_BOARD_ROLE == BOARD1) {
        f.bus = 1U; f.id = (uint16_t)(0x201U + (i % 4U)); f.dlc = 8U; f.rx_us = 700000U + i;
        monBatch[0][i] = f;
        f = (Mc02CanFrame){0}; f.bus = 2U; f.id = MC02_CAN3_MASTER_ID; f.dlc = 8U;
        f.data[0] = (uint8_t)(0x10U + 1U + (i % 4U)); f.rx_us = 700100U + i;
        monBatch[1][i] = f;
      } else {
        f.bus = 1U; f.id = (uint16_t)(0x201U + (i % 2U)); f.dlc = 8U; f.rx_us = 700000U + i;
        monBatch[0][i] = f;
        f = (Mc02CanFrame){0}; f.bus = 2U; f.dlc = 8U; f.rx_us = 700100U + i;
        f.id = (i % 5U) == 0U ? 0x201U : (i % 5U) == 1U ? 0x202U :
               (i % 5U) == 2U ? 0x203U : (i % 5U) == 3U ? 0x205U : 0x206U;
        monBatch[1][i] = f;
      }
    }
    monRead[0] = monRead[1] = 0U; monCount[0] = monCount[1] = 12U;
    rxBatch[0] = (Mc02CanFrame){.bus = 3U, .id = 0x123U, .dlc = 8U, .rx_us = 700200U};
    rxRead = 0U; rxCount = 1U;
    uint32_t c0[5], c1[5];
    TwoBoardService_ReadCounters(c0);
    nowUs = 700000U;
    HeavyBoard_Poll();
    TwoBoardService_ReadCounters(c1);
    const CanMonitorStats *ms = CanMonitor_Get();
    HOST_ASSERT(ms->role == MC02_BOARD_ROLE);
    HOST_ASSERT(ms->bus[0].consumed == CANMON_MAX_FRAMES_PER_TICK);
    HOST_ASSERT(ms->bus[1].consumed == CANMON_MAX_FRAMES_PER_TICK);
    HOST_ASSERT(monRead[0] == CANMON_MAX_FRAMES_PER_TICK && monRead[1] == CANMON_MAX_FRAMES_PER_TICK);
    HOST_ASSERT(rxRead == 1U && c1[4] == c0[4] + 1U); /* CAN3非链路帧被服务层消费 */
    nowUs = 701000U; HeavyBoard_Poll();
    HOST_ASSERT(ms->bus[0].consumed == 12U && ms->bus[1].consumed == 12U);
    HOST_ASSERT(ms->bus[0].feedback == 12U && ms->bus[1].feedback == 12U);
    if (MC02_BOARD_ROLE == BOARD1) HOST_ASSERT(ms->bus[0].id_mask == 0x0FU && ms->bus[1].damiao_mask == 0x1EU);
    else HOST_ASSERT(ms->bus[0].id_mask == 0x03U && ms->bus[1].id_mask == 0x37U);
  }
  printf("ok board runtime role%d\n", MC02_BOARD_ROLE);
  return 0;
}
