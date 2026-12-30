/**
  * @file    CanMonitor.h
  * @brief   TASK-034 CAN1/CAN2 被动反馈监测与限量消费（不影响 CAN3 链路）。
  */
#ifndef CAN_MONITOR_H
#define CAN_MONITOR_H

#include <stdbool.h>
#include <stdint.h>

#define CANMON_BUS_COUNT 2u                 /*!< 监测CAN1、CAN2，CAN3由Two_Board_Service处理。 */
#define CANMON_MAX_FRAMES_PER_TICK 8u       /*!< 每路每次板级1ms节拍最多消费帧数，限制洪泛。 */
#define CANMON_ID_COUNT 8u                  /*!< 0x201..0x208反馈ID计数槽。 */
#define CANMON_DAMIAO_COUNT 8u              /*!< 达妙设备号1..7计数槽（索引0..7，0不用）。 */

/** @brief 单总线被动监测计数。 */
typedef struct {
    uint32_t consumed;        /*!< 已从该总线软件队列取出的帧数。 */
    uint32_t feedback;        /*!< 识别为本角色有效反馈ID的帧数。 */
    uint32_t other;           /*!< 通过路由但非预期反馈类型的帧数。 */
    uint32_t id_counts[CANMON_ID_COUNT]; /*!< 0x201..0x208 各ID计数。 */
    uint32_t damiao_counts[CANMON_DAMIAO_COUNT]; /*!< 板1 CAN2 达妙设备号计数。 */
    uint8_t id_mask;          /*!< 观察到0x201..0x208的位图（bit0=0x201）。 */
    uint8_t damiao_mask;      /*!< 观察到达妙dev1..7的位图（bit1..7）。 */
    uint16_t last_id;         /*!< 最近消费帧ID。 */
    uint8_t last_dev;         /*!< 最近达妙设备号，非达妙为0。 */
    uint32_t last_rx_us;      /*!< 最近有效反馈驱动时标低32位。 */
    uint32_t last_age_us;     /*!< 最近一次消费时相对驱动接收时标的年龄。 */
    uint32_t max_age_us;      /*!< 观察到的最大消费年龄。 */
} CanMonBusStats;

/** @brief 双总线监测总状态。 */
typedef struct {
    uint8_t role;             /*!< 当前角色 BOARD1/BOARD2，0=未初始化。 */
    CanMonBusStats bus[CANMON_BUS_COUNT]; /*!< bus[0]=CAN1, bus[1]=CAN2。 */
} CanMonitorStats;

/** @brief 上电初始化并清空统计，role为1或2。 */
void CanMonitor_Init(uint8_t role);

/** @brief 每ms板级节拍调用：各总线最多取CANMON_MAX_FRAMES_PER_TICK帧并更新ID/帧龄统计。 */
void CanMonitor_Poll(uint8_t role, uint32_t now_us);

/** @brief 只读统计快照，未初始化时返回全零静态对象。 */
const CanMonitorStats *CanMonitor_Get(void);

/** @brief 将角色应监测的总线映射为统计下标：CAN1=0,CAN2=1；其它返回-1。 */
int CanMonitor_BusIndex(uint8_t bus);

#endif /* CAN_MONITOR_H */
