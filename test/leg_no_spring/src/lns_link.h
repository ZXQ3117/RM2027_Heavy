#ifndef LNS_LINK_H
#define LNS_LINK_H

#include "lns_types.h"

/* 请求-应答事务：每批按顺序 7→应答→8→应答，共用 Master 0，禁止旧帧/残帧。
 * 本模块不访问 HAL；固件负责提交邮箱、轮询 RX 和提供微秒时钟。
 * 主机测试可直接驱动同一模块和专用控制器。 */

enum { LNS_LINK_IDLE, LNS_LINK_NEXT, LNS_LINK_TX, LNS_LINK_RX };

typedef struct {
    LnsPlan plan;
    uint8_t phase, index, retries;
    uint32_t start_us, submitted_us, tx_done_us;
    bool rejected;
    uint8_t ack_mask;          /* DISABLE 批次内收到 D 应答的位图（bit=id-1，ID1..4→bit0..3） */
    uint8_t reply_mask;        /* 本批合法应答位图 */
    uint8_t missed_slots;      /* 失能槽超时未获应答位图 */
    uint8_t reg_valid_mask;
    uint32_t reg_value[4];
    uint8_t reg_rid[4];
    float sent_wire_torque[2]; /* 本批 CONTROL 帧 TXOK 后解码出的量化线转矩 */
    uint8_t sent_mask;         /* bit0 左7, bit1 右8 */
    uint8_t last_device, last_status;
    uint8_t last_reply[8];
    uint32_t last_reply_us;
    /* 最近一次异常 */
    uint8_t error;             /* LnsReason，0 正常 */
    uint8_t error_device;
    uint8_t error_mask;
    /* 最近完成批次的回执。新批次开始时清空，迫使调用者在下一拍核对。 */
    bool receipt_valid;
    uint8_t receipt_kind;
    uint8_t receipt_mask;
    uint32_t receipt_start_us, receipt_done_us;
    uint32_t last_dur_us, longest_us;
} LnsLink;

void lns_link_init(LnsLink *l);
void lns_link_reset(LnsLink *l);
bool lns_link_begin(LnsLink *l, const LnsPlan *plan, uint32_t now_us);
const LnsPlanFrame *lns_link_submit(LnsLink *l, uint32_t now_us);
bool lns_link_tx_ok(LnsLink *l, uint32_t now_us);
bool lns_link_arbitration(LnsLink *l, uint8_t flags, uint32_t now_us);
void lns_link_progress(LnsLink *l, uint32_t now_us);
/* 返回 0 表示合法并推进；否则返回 LnsReason 且不推进（DISABLE 批次由槽超时推进）。 */
uint8_t lns_link_reply(LnsLink *l, LnsFeedback *fb, const LnsFrame *frame,
                       uint32_t now_us);
void lns_link_abort(LnsLink *l, uint8_t reason, uint8_t device, uint8_t mask);
bool lns_link_idle(const LnsLink *l);

/* 复用上游 DM_ControlMode.c，对控制帧做白名单与量化后检查。 */
bool lns_mit_encode_control(unsigned side, float wire_torque_nm, float limit_nm,
                            uint8_t data[8]);
bool lns_mit_decode_control(const uint8_t data[8], float *wire_torque_nm);
bool lns_mit_valid_control_frame(const LnsPlanFrame *f, float limit_nm);
bool lns_plan_valid(const LnsPlan *p, uint8_t *bad_device);
bool lns_limit_allowed(float limit_nm);

/* 反馈帧解码。主循环接收四轮被动反馈时直接调用它。 */
void lns_decode_wheel(LnsFeedback *fb, const LnsFrame *frame, uint32_t now_us);
void lns_decode_dm_sample(unsigned device, const uint8_t data[8],
                          LnsMotorSample *s, uint32_t now_us);

#endif
