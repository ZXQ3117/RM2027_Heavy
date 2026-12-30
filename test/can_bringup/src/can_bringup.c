/* TASK-021 MC02 三路无运动只读联检（最终编号）
 * CAN1: 四麦轮 C620 (ID1-4) + 双摩擦轮候选 (ID5-6) 被动反馈监听（不发送）
 * CAN2: 左/右/上龙门架(0x201/202/203)、M2006自锁(0x205)、Pitch(0x208) 被动监听
 * CAN3: 达妙 ID1-4 只读 0x7FF/0x33 逐台查参（单在途、匹配设备/寄存器/时标），
 *       同时被动记录 Master0 反馈；ID5 拨弹预留，不扫描、不发送。
 * 所有统计集中在 volatile g_can_bringup，可经 SWD 读取。 */
#include "can_bringup.h"
#include "Board/Mc02CanBus.h"
#include <string.h>

#define CB_MAGIC 0x4342524eu /* "CBRN" */
#define CB_SLOTS_CAN1 6u
#define CB_SLOTS_CAN2 5u
#define CB_DEVS_CAN3 4u /* 实装 ID1-4；ID5拨弹预留排除 */
#define CB_CAN3_FIRST_DEV 1u
#define CB_CAN3_LAST_DEV 4u
#define CB_RIDS 8u
#define CB_QUERY_GAP_US 2000u
#define CB_REPLY_TIMEOUT_US 50000u
#define CB_TX_TIMEOUT_US 10000u

typedef struct {
    uint32_t frames;
    uint64_t last_us;
    uint16_t last_id;
    uint8_t last_dlc;
    uint8_t data[8];
    uint8_t valid;
    uint8_t decoded_valid;
    uint16_t angle_raw;
    int16_t rpm;
    int16_t current_raw;
    uint8_t temp_c;
} CbSlot;

typedef struct {
    uint32_t frames;        /* Master0 来自该设备的所有合法帧 */
    uint32_t status_frames; /* 非读参回包的 MIT/状态反馈 */
    uint32_t read_replies;  /* 匹配事务的读参回包 */
    uint32_t reg_count;
    uint64_t last_us;
    uint8_t data[8];
    uint8_t valid;
    uint8_t last_status;
    uint8_t last_status_valid;
    Mc02DamiaoFeedback fb;
    uint32_t reg_value[CB_RIDS];
    uint8_t  reg_valid[CB_RIDS];
    uint32_t reg_timeouts[CB_RIDS];
} CbDev;

typedef struct {
    uint32_t magic;
    uint32_t initialized;
    uint32_t ticks;
    uint32_t layout_ok;
    /* Mc02CanBus 统计镜像 */
    uint32_t rx_frames[3];
    uint32_t rx_accepted[3];
    uint32_t rx_rejected[3];
    uint32_t rx_fifo_lost[3];
    uint32_t rx_queue_drops[3];
    uint32_t rx_queue_peak[3];
    uint32_t bad_frames[3];
    uint32_t tx_requests[3];
    uint32_t tx_accepted[3];
    uint32_t tx_completed[3];
    uint32_t tx_failed[3];
    uint32_t tx_rejected[3];
    uint32_t tx_busy[3];
    uint32_t tx_pending[3];
    uint32_t tx_timeouts[3];
    uint32_t tx_event_lost[3];
    uint32_t bus_offs[3];
    uint32_t error_passive[3];
    uint32_t error_warnings[3];
    uint8_t  bus_off[3];
    uint8_t  error_passive_active[3];
    uint8_t  error_warning_active[3];
    uint64_t last_rx_us[3];
    uint64_t last_tx_done_us[3];
    /* 最近被拒绝帧 */
    uint16_t last_rejected_id[3];
    uint8_t  last_rejected_dlc[3];
    uint8_t  last_rejected_data[3][8];
    uint8_t  last_rejected_verdict[3];
    uint32_t last_rejected_count[3];
    uint64_t last_rejected_us[3];
    /* CAN1 右前/左前/左后/右后(0-3) + 左/右摩擦轮候选(4-5) */
    CbSlot can1_slot[CB_SLOTS_CAN1];
    /* CAN2 左/右/上龙门架(0x201-203, 0-2) + 自锁(0x205, 3) + Pitch(0x208, 4) */
    CbSlot can2_slot[CB_SLOTS_CAN2];
    /* CAN3 设备 1..4: 右履带/左履带/右关节/左关节 */
    CbDev  can3_dev[CB_DEVS_CAN3];
    uint32_t can3_query_index;     /* 0..39 当前/下一槽 */
    uint32_t can3_query_rounds;
    uint32_t can3_query_enable;
    uint32_t can3_query_timeouts;
    uint32_t can3_query_tx_done;
    uint32_t can3_query_tx_fail;
    uint32_t can3_query_mismatch;  /* 旧响应/错设备/错寄存器/错魔数 */
    uint64_t can3_query_max_latency_us;
    uint64_t can3_query_last_reply_us;
    uint8_t  can3_query_state;     /* 0空闲 1等间隔 2等TX完成 3等应答 */
    uint8_t  can3_cur_dev;
    uint8_t  can3_cur_rid;
    uint64_t can3_cur_submit_us;
    uint64_t can3_cur_deadline_us;
    uint32_t can3_unmatched_replies;
    uint32_t can3_bad_magic_replies;
    uint8_t  can3_expected_id_ok;
} CanBringupStats;

volatile CanBringupStats g_can_bringup;

static const uint8_t k_rid[CB_RIDS] = {8u, 7u, 10u, 14u, 21u, 22u, 23u, 9u};

typedef enum { Q_IDLE = 0, Q_TX_WAIT, Q_RX_WAIT } QueryState;
static QueryState q_state;
static Mc02CanTxRequest q_req;
static uint64_t q_gap_due_us;
static uint64_t q_tx_deadline_us;

static uint32_t prev_rejected[3];

static void copy_bus_stats(uint32_t now_ms)
{
    const volatile Mc02CanStats *s = &g_mc02_can_stats;
    volatile CanBringupStats *g = &g_can_bringup;
    for (unsigned b = 0; b < 3u; ++b) {
        g->rx_frames[b] = s->rx_frames[b];
        g->rx_accepted[b] = s->rx_accepted[b];
        g->rx_rejected[b] = s->rx_rejected[b];
        g->rx_fifo_lost[b] = s->rx_fifo_lost[b];
        g->rx_queue_drops[b] = s->rx_queue_drops[b];
        g->rx_queue_peak[b] = s->rx_queue_peak[b];
        g->bad_frames[b] = s->bad_frames[b];
        g->tx_requests[b] = s->tx_requests[b];
        g->tx_accepted[b] = s->tx_accepted[b];
        g->tx_completed[b] = s->tx_completed[b];
        g->tx_failed[b] = s->tx_failed[b];
        g->tx_rejected[b] = s->tx_rejected[b];
        g->tx_busy[b] = s->tx_busy[b];
        g->tx_pending[b] = s->tx_pending[b];
        g->tx_timeouts[b] = s->tx_timeouts[b];
        g->tx_event_lost[b] = s->tx_event_lost[b];
        g->bus_offs[b] = s->bus_offs[b];
        g->error_passive[b] = s->error_passive[b];
        g->error_warnings[b] = s->error_warnings[b];
        g->bus_off[b] = s->bus_off[b];
        g->error_passive_active[b] = s->error_passive_active[b];
        g->error_warning_active[b] = s->error_warning_active[b];
        g->last_rx_us[b] = s->last_rx_us[b];
        g->last_tx_done_us[b] = s->last_tx_done_us[b];
        if (s->rx_rejected[b] != prev_rejected[b]) {
            prev_rejected[b] = s->rx_rejected[b];
            g->last_rejected_id[b] = s->last_rejected_id[b];
            g->last_rejected_dlc[b] = s->last_rejected_dlc[b];
            memcpy((void *)g->last_rejected_data[b], (const void *)s->last_rejected_data[b], 8);
            g->last_rejected_verdict[b] = s->last_rejected_verdict[b];
            g->last_rejected_us[b] = s->last_rejected_us[b];
            g->last_rejected_count[b] = s->rx_rejected[b];
        }
    }
    (void)now_ms;
}

static void handle_c620_slot(volatile CbSlot *slot, const Mc02CanFrame *f)
{
    Mc02C620Feedback fb;
    slot->frames++;
    slot->last_us = f->rx_us;
    slot->last_id = f->id;
    slot->last_dlc = f->dlc;
    memcpy((void *)slot->data, f->data, 8);
    slot->valid = 1u;
    if (Mc02Can_DecodeC620(f->id, f->data, &fb)) {
        slot->angle_raw = fb.angle_raw;
        slot->rpm = fb.rpm;
        slot->current_raw = fb.current_raw;
        slot->temp_c = fb.temp_c;
        slot->decoded_valid = 1u;
    }
}

static void record_query_mismatch(const Mc02CanFrame *f, const char *why)
{
    (void)why;
    g_can_bringup.can3_query_mismatch++;
    g_can_bringup.can3_unmatched_replies++;
    (void)f;
}

static void handle_can3(const Mc02CanFrame *f)
{
    volatile CanBringupStats *g = &g_can_bringup;
    const uint8_t *d = f->data;
    const uint8_t dir_dev = (uint8_t)(d[0] & 0x0fu);
    if (dir_dev < CB_CAN3_FIRST_DEV || dir_dev > CB_CAN3_LAST_DEV) return;
    const unsigned di = (unsigned)(dir_dev - CB_CAN3_FIRST_DEV);
    volatile CbDev *dev = &g->can3_dev[di];
    dev->frames++;
    dev->last_us = f->rx_us;
    memcpy((void *)dev->data, d, 8);
    dev->valid = 1u;

    const bool read_pattern = (d[1] == 0x00u && d[2] == 0x33u);
    const bool write_pattern = (d[1] == 0x00u && (d[2] == 0x55u || d[2] == 0xaau));
    if (read_pattern) {
        /* 只读查参应答必须完全匹配当前在途事务：总线/ID/设备/魔数/寄存器/DLC/新鲜时标 */
        const uint8_t rid = d[3];
        if (q_state != Q_RX_WAIT) {
            dev->read_replies++;
            g->can3_unmatched_replies++;
            return; /* 无在途事务的迟到/旧应答，不推进 */
        }
        if (d[0] != g->can3_cur_dev || rid != g->can3_cur_rid) {
            record_query_mismatch(f, "dev/rid");
            return;
        }
        if (f->rx_us < q_req.SubmitUs || f->rx_us > g->can3_cur_deadline_us) {
            record_query_mismatch(f, "stale");
            return;
        }
        unsigned ri = CB_RIDS;
        for (unsigned i = 0; i < CB_RIDS; ++i)
            if (k_rid[i] == rid) { ri = i; break; }
        if (ri >= CB_RIDS) {
            record_query_mismatch(f, "rid");
            return;
        }
        uint32_t val = 0;
        val = (uint32_t)d[4] | ((uint32_t)d[5] << 8) | ((uint32_t)d[6] << 16) |
              ((uint32_t)d[7] << 24);
        dev->reg_value[ri] = val;
        dev->reg_valid[ri] = 1u;
        dev->reg_count++;
        dev->read_replies++;
        const uint64_t lat = f->rx_us - q_req.SubmitUs;
        if (lat > g->can3_query_max_latency_us) g->can3_query_max_latency_us = lat;
        g->can3_query_last_reply_us = f->rx_us;
        q_state = Q_IDLE;
        g->can3_query_state = (uint8_t)q_state;
        g->can3_query_index++;
        if ((g->can3_query_index % (CB_DEVS_CAN3 * CB_RIDS)) == 0u)
            g->can3_query_rounds++;
        q_gap_due_us = f->rx_us + CB_QUERY_GAP_US;
        return;
    }
    if (write_pattern) {
        g->can3_bad_magic_replies++;
        return;
    }
    /* MIT 状态/反馈帧（被动接收；联检阶段没有主动 MIT 事务） */
    dev->status_frames++;
    dev->last_status = (uint8_t)(d[0] >> 4);
    dev->last_status_valid = 1u;
    {
        Mc02DamiaoFeedback tmp;
        if (Mc02Can_DecodeDamiaoFeedback(d, &tmp))
            memcpy((void *)&dev->fb, &tmp, sizeof tmp);
    }
}

static void handle_frame(const Mc02CanFrame *f)
{
    if (f->bus == MC02_CAN_BUS1) {
        if (f->id >= MC02_CAN1_FB_FIRST_ID && f->id <= MC02_CAN1_FB_LAST_ID &&
            (unsigned)(f->id - MC02_CAN1_FB_FIRST_ID) < CB_SLOTS_CAN1)
            handle_c620_slot(&g_can_bringup.can1_slot[f->id - MC02_CAN1_FB_FIRST_ID], f);
    } else if (f->bus == MC02_CAN_BUS2) {
        const int slot = Mc02Can_Can2FeedbackSlot(f->id);
        if (slot >= 0 && (unsigned)slot < CB_SLOTS_CAN2)
            handle_c620_slot(&g_can_bringup.can2_slot[slot], f);
    } else if (f->bus == MC02_CAN_BUS3) {
        handle_can3(f);
    }
}

static void query_advance_timeout(uint64_t now_us, bool tx_fail)
{
    volatile CanBringupStats *g = &g_can_bringup;
    const uint8_t dev = g->can3_cur_dev;
    const uint8_t rid = g->can3_cur_rid;
    if (tx_fail) {
        g->can3_query_tx_fail++;
    } else {
        g->can3_query_timeouts++;
        if (dev >= CB_CAN3_FIRST_DEV && dev <= CB_CAN3_LAST_DEV) {
            for (unsigned i = 0; i < CB_RIDS; ++i) {
                if (k_rid[i] == rid) {
                    g->can3_dev[dev - CB_CAN3_FIRST_DEV].reg_timeouts[i]++;
                    break;
                }
            }
        }
    }
    q_state = Q_IDLE;
    g->can3_query_state = (uint8_t)q_state;
    g->can3_query_index++;
    if ((g->can3_query_index % (CB_DEVS_CAN3 * CB_RIDS)) == 0u)
        g->can3_query_rounds++;
    q_gap_due_us = now_us + CB_QUERY_GAP_US;
}

static void query_service(uint64_t now_us)
{
    volatile CanBringupStats *g = &g_can_bringup;
    if (!g->can3_query_enable) return;
    if (q_state == Q_TX_WAIT) {
        Mc02Can_TxPoll();
        if (!q_req.Pending) {
            if (q_req.Flags & FDCAN_TX_EVENT) {
                g->can3_query_tx_done++;
                q_state = Q_RX_WAIT;
                g->can3_query_state = (uint8_t)q_state;
                g->can3_cur_deadline_us = q_req.DoneUs + CB_REPLY_TIMEOUT_US;
            } else {
                query_advance_timeout(now_us, true);
            }
        } else if (now_us > q_tx_deadline_us) {
            Mc02Can_Abort(&q_req);
            if (!q_req.Pending || q_req.Flags == 0u) {
                /* 超时由 bus 层记录；等待其 DoneUs/超时结束 */
                if (now_us > q_tx_deadline_us + MC02_CAN_TX_TIMEOUT_US) {
                    q_req.Pending = 0u;
                    q_req.Flags = 0u;
                    query_advance_timeout(now_us, true);
                }
            }
        }
        return;
    }
    if (q_state == Q_RX_WAIT) {
        if (now_us > g->can3_cur_deadline_us) {
            query_advance_timeout(now_us, false);
        }
        return;
    }
    /* Q_IDLE */
    if (now_us < q_gap_due_us) return;
    const uint32_t idx = g->can3_query_index % (CB_DEVS_CAN3 * CB_RIDS);
    const uint8_t dev = (uint8_t)(CB_CAN3_FIRST_DEV + idx / CB_RIDS);
    const uint8_t rid = k_rid[idx % CB_RIDS];
    uint8_t payload[4];
    if (!Mc02Can_EncodeDamiaoRead(dev, rid, payload)) {
        g->can3_query_index++;
        q_gap_due_us = now_us + CB_QUERY_GAP_US;
        return;
    }
    g->can3_cur_dev = dev;
    g->can3_cur_rid = rid;
    const HAL_StatusTypeDef st = Mc02Can_SendRequest(MC02_CAN_BUS3, MC02_CAN3_REGISTER_ID,
                                                     4u, payload, &q_req);
    if (st == HAL_OK) {
        q_state = Q_TX_WAIT;
        g->can3_query_state = (uint8_t)q_state;
        g->can3_cur_submit_us = q_req.SubmitUs;
        q_tx_deadline_us = q_req.SubmitUs + CB_TX_TIMEOUT_US;
    } else if (st == HAL_BUSY) {
        /* 保持槽位，稍后重试 */
    } else {
        g->can3_query_tx_fail++;
        g->can3_query_index++;
        if ((g->can3_query_index % (CB_DEVS_CAN3 * CB_RIDS)) == 0u)
            g->can3_query_rounds++;
        q_gap_due_us = now_us + CB_QUERY_GAP_US;
    }
}

HAL_StatusTypeDef CanBringup_Init(FDCAN_HandleTypeDef *can1, FDCAN_HandleTypeDef *can2,
                                  FDCAN_HandleTypeDef *can3)
{
    memset((void *)&g_can_bringup, 0, sizeof g_can_bringup);
    memset(prev_rejected, 0, sizeof prev_rejected);
    q_state = Q_IDLE;
    memset(&q_req, 0, sizeof q_req);
    q_gap_due_us = 0;
    const HAL_StatusTypeDef st = Mc02Can_Init(can1, can2, can3);
    if (st != HAL_OK) return st;
    g_can_bringup.magic = CB_MAGIC;
    g_can_bringup.layout_ok = Mc02Can_MessageRamLayoutOk() ? 1u : 0u;
    g_can_bringup.can3_query_enable = 1u;
    g_can_bringup.can3_query_state = (uint8_t)q_state;
    g_can_bringup.initialized = 1u;
    return HAL_OK;
}

void CanBringup_Poll(void)
{
    volatile CanBringupStats *g = &g_can_bringup;
    if (!g->initialized) return;
    g->ticks++;
    Mc02Can_Poll();
    Mc02CanFrame f;
    while (Mc02Can_TakeRx(&f)) handle_frame(&f);
    const uint64_t now_us = Mc02Can_TimeUs64();
    query_service(now_us);
    copy_bus_stats((uint32_t)(now_us / 1000u));
}
