#ifndef LNS_LOG_H
#define LNS_LOG_H

#include "lns_control.h"

#define LNS_RECORD_MAGIC   0x4c4e5331u /* "LNS1" */
#define LNS_RECORD_VERSION 4u /* TASK-020: MC02 CAN3 + 五速度档 */ /* TASK-013: 16ms + EXTEND前3s 4ms高率, 4ms stats */ /* TASK-011: sample period 16 ms + forced transition/final samples */

/* 48 字节/拍（250 Hz 约 8.2 s 环）：统一伸腿坐标、参考、速度、
 * 目标/命令/已 TXOK 量化力矩、反馈、功率、母线、电流、横滚。 */
typedef struct {
    uint32_t us;
    uint16_t raw_pos[2];
    int16_t x_e4[2];
    int16_t ref_e4[2];
    int16_t v_mrads[2];
    int16_t goal_cmN[2];
    int16_t cmd_cmN[2];
    int16_t sent_cmN[2];
    int16_t fb_cmN[2];
    int16_t power_cW;     /* 0.01 W 输入功率（可为负=回馈） */
    int16_t vbus_cV;      /* 0.01 V */
    int16_t current_cA;   /* 0.01 A 整组电流 */
    int16_t roll_cdeg;    /* 0.01° 横滚 */
    uint8_t stage, fault, info, status;
} LnsLogSample;
_Static_assert(sizeof(LnsLogSample) == 48, "LnsLogSample 48 bytes");

typedef struct {
    uint32_t magic, version, size, site_mask, reset_csr;
    uint32_t begin_us, last_us, ticks;
    uint32_t sample_total, sample_head;
    uint32_t event_total, event_head;
    uint32_t max_reply_us;
    int32_t max_wire_cmN[2], max_fb_cmN[2];
    uint32_t rxq_peak, worst_tick_us;
    int32_t max_rebound_e4[2];
    int32_t max_power_cW, max_current_cA;
    int32_t max_roll_cdeg, max_pitch_cdeg;
    uint32_t final_stage, final_reason, final_pass, final_fault_side;
    LnsLogSample sample[LNS_LOG_SAMPLES];
    LnsEvent event[LNS_EVENTS];
} LnsRecord;

extern volatile LnsRecord lns_record;

void lns_log_init(uint32_t now_us, uint32_t reset_csr, uint8_t site_mask);
void lns_log_tick(LnsControl *c, uint32_t now_us, const LnsFeedback *fb,
                  const LnsEnv *env);
bool lns_log_is_frozen(void);

#endif
