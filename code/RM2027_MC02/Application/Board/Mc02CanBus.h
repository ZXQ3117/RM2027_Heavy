#ifndef MC02_CAN_BUS_H
#define MC02_CAN_BUS_H

#include "Board/Mc02CanProtocol.h"
#include "fdcan.h"
#include <stdbool.h>
#include <stdint.h>

/* TASK-019/020 MC02 三总线统一 FDCAN 收发层
 *  - CAN1: 四麦轮 + 双摩擦轮（C620 0x200/0x1FF 组指令，0x201-0x206 反馈）
 *  - CAN2: 三龙门架 + M2006自锁 + Pitch（C620/C610/GM6020 反馈 0x201-0x205）
 *  - CAN3: 五台达妙（Master0 逐台应答，MIT ID5-8 运动，0x7FF/0x33 只读查参；拨盘ID9只读）
 * RX 在 FDCAN 中断中记录真实 DWT 到达时标并进入每总线环形队列；
 * TX 使用 FDCAN Tx Event FIFO (MessageMarker) 判定真实完成，入队不等于 TXOK。 */

#define MC02_CAN_RXQ_SIZE 64u
#define MC02_CAN_TX_TIMEOUT_US 3000u

typedef struct {
    uint8_t bus;        /* 1=CAN1, 2=CAN2, 3=CAN3 */
    uint16_t id;
    uint8_t dlc;
    uint8_t data[8];
    uint64_t rx_us;     /* 中断收到的 64 位连续微秒时标 */
} Mc02CanFrame;

typedef struct {
    /* 每总线（索引 bus-1）统计 */
    uint32_t rx_frames[3];       /* 中断读到的全部数据帧 */
    uint32_t rx_accepted[3];     /* 通过协议路由进入队列 */
    uint32_t rx_rejected[3];     /* 路由/帧格式拒绝 */
    uint32_t rx_fifo_lost[3];    /* 硬件 RX FIFO0 溢出丢帧事件 */
    uint32_t rx_queue_drops[3];  /* 软件队列满 */
    uint32_t rx_queue_peak[3];   /* 软件队列峰值深度 */
    uint32_t bad_frames[3];      /* 非经典标准帧/长度非法 */
    uint32_t tx_requests[3];     /* 到达 SendRequest 的请求 */
    uint32_t tx_accepted[3];     /* 成功写入 FDCAN TX FIFO */
    uint32_t tx_completed[3];    /* Tx Event 报告真实 TXOK */
    uint32_t tx_failed[3];       /* 入队失败/Tx Event 失败/超时 */
    uint32_t tx_rejected[3];     /* 协议白名单拒绝 */
    uint32_t tx_pending[3];      /* 当前在途等待 TX Event 的请求数 */
    uint32_t tx_busy[3];         /* 在途请求占用 */
    uint32_t tx_timeouts[3];     /* 等待 TX 完成超时 */
    uint32_t tx_event_lost[3];   /* Tx Event FIFO 溢出 */
    uint32_t bus_offs[3];        /* observed bus-off 事件计数 */
    uint32_t error_passive[3];
    uint32_t error_warnings[3];
    uint8_t  bus_off[3];
    uint8_t  error_passive_active[3];
    uint8_t  error_warning_active[3];
    /* 最近被拒绝帧（用于联检查明未知 ID/协议） */
    uint16_t last_rejected_id[3];
    uint8_t  last_rejected_dlc[3];
    uint8_t  last_rejected_data[3][8];
    uint8_t  last_rejected_verdict[3];
    uint64_t last_rejected_us[3];
    uint64_t last_rx_us[3];
    uint64_t last_tx_done_us[3];
    uint32_t last_tx_event_type[3]; /* 调试：最近 Tx Event 原始 EventType */
} Mc02CanStats;

/* 每总线单在途请求；调用方保留请求并轮询 Pending。
 * Flags: FDCAN_TX_EVENT=真实发送成功；0=失败/超时/中止。 */
typedef struct {
    uint32_t Flags;
    uint8_t Pending;
    uint8_t Bus;
    uint8_t reserved[2];
    uint64_t SubmitUs;
    uint64_t DoneUs;
} Mc02CanTxRequest;

extern volatile Mc02CanStats g_mc02_can_stats;

HAL_StatusTypeDef Mc02Can_Init(FDCAN_HandleTypeDef *can1, FDCAN_HandleTypeDef *can2,
                               FDCAN_HandleTypeDef *can3);
void Mc02Can_Poll(void);
bool Mc02Can_TakeRx(Mc02CanFrame *out);
bool Mc02Can_TakeRxBus(uint8_t bus, Mc02CanFrame *out);
HAL_StatusTypeDef Mc02Can_SendRequest(uint8_t bus, uint16_t id, uint8_t dlc,
                                      const uint8_t data[8], Mc02CanTxRequest *request);
bool Mc02Can_Send(uint8_t bus, uint16_t id, uint8_t dlc, const uint8_t data[8]);
void Mc02Can_TxPoll(void);
void Mc02Can_Abort(Mc02CanTxRequest *request);
uint64_t Mc02Can_TimeUs64(void);
uint32_t Mc02Can_Micros(void);
void Mc02Can_ResetStats(void);
/* 硬件自检：核对 HAL 实际计算的 Message RAM 区间不重叠且不越界 */
bool Mc02Can_MessageRamLayoutOk(void);

#endif
