#ifndef LNS_CONTROL_H
#define LNS_CONTROL_H

#include "lns_types.h"
#include "lns_link.h"

typedef struct {
    uint32_t us, stage, reason, flags, batch, ack;
    float q[2], qref[2], v[2], u[2], fb[2], ff[2]; /* 字段名 q=统一伸腿坐标 x，兼容日志/工具 */
    uint16_t raw_pos[2];
    uint8_t temps[4], status[2], gear, step, fault_side;
    uint8_t first_fault, paused;
    int32_t supply_mv;
    uint32_t radio;
    /* TASK-005 保护触发快照：预测停止点、窗口边界、PD/同步分量、有效标志 */
    float pred_stop[2];
    float wmax[2];
    float wmin[2];
    float pd_term[2];
    float sync_term[2];
    float diff_rad;
    float target_rad;
    float abs_limit[2];
    uint8_t power_valid;
    uint8_t attitude_valid;
    uint8_t power_bypass;
    uint8_t limit_pred;
    float side_limit_nm[2];
} LnsEvent;

typedef struct {
    LnsDiag d;
    uint8_t stage;
    float x[2], xref[2], v[2], u_cmd[2], u_wire[2], fb_torque[2], ff[2];
    float x_peak[2], x_min[2], hold_ref[2];
    uint16_t raw_pos[2];
    bool fault_latched, failed, pass_pending;
    bool closing, stop_poll, stopped, finalized, unconfirmed;
    bool paused, sd_wait;
    uint8_t gear_idx_latched, speed_tier_latched, travel_latched, mode_latched;
    uint8_t dir_latched;
    bool cfg_valid;
    float target_rad;
    uint32_t gear_change_block;
    uint32_t stage_start_us, pause_start_us, active_us;
    uint32_t enable_start_us, wait_start_us, total_start_us;
    uint32_t run_start_us, closing_start_us;
    uint32_t hold_elapsed_us, arrive_us, settle_us, diff_us;
    uint32_t follow_us[2], stall_us[2], overload_us[2], high_torque_us[2];
    uint32_t track_warn_us[2], lower_follow_us[2], preload_us[2], speed_trip_us[2];
    bool power_freeze;
    float ff_hold[2];
    uint32_t roll_stop_us, pitch_dev_us;
    float u_sent[2];
    bool captured;
    float stop_anchor_x[2];
    bool stop_anchor_valid;
    int32_t stop_anchor_wheel[4];
    bool stop_anchor_wheel_valid;
    uint8_t stop_pose_bad;
    uint8_t stop_pose_reason;
    uint8_t wait_us;
    uint8_t boot_step, step, round, quiet_rounds, stop_round;
    bool inv_done;
    LnsReason inv_reason;
    uint8_t inv_phase;
    uint32_t inv_step;
    uint32_t inv_stamp_ms;
    uint16_t inv_low[4], inv_high[4];
    bool inv_win[4];
    bool pending;
    uint8_t pending_kind, pending_mask;
    uint32_t pending_start_us;
    uint8_t pending_action, pending_step;
    uint8_t attempt_mask, disabled_mask;
    uint8_t fd_errors;
    bool have_prev;
    uint32_t prev_stamp_us[2];
    float prev_pos[2];
    float p_start[2];
    float ref_r, ref_v;
    float vref[2];
    float pause_x[2];
    float start_x[2], frac, rate;
    bool responded[2];
    bool temp_warn[2];
    bool wheel_deadline;
    float stall_mark[2];
    bool stall_armed[2];
    uint16_t quiet_low[4], quiet_high[4];
    bool quiet_win[4];
    int32_t wheel_base[4];
    bool wheel_base_valid;
    float hold_x[2];
    uint8_t travel_idx_latched;
    bool radio_armed, last_enabled, last_proceed;
    bool sd_seen_low;
    uint32_t base_breaks, base_lost, base_sticks;
    uint32_t radio_good_seen;
    uint32_t mismatches;
    LnsEvent fault_event;
    LnsEvent last_event;
    uint32_t event_count;
    uint8_t site_mask;
    uint8_t diag_warn;
    uint8_t reserved;
    float lower_mark[2];
    /* BOOT 只读盘点捕获的详细 RID 快照（现场核对 KT/Rs/版本等） */
    uint32_t detail_value[2][LNS_DETAIL_COUNT];
    uint8_t detail_valid[2];
    uint32_t core_value[2][LNS_REG_COUNT];
    uint8_t core_valid[2];
    float abs_limit[2]; /* 每侧相对起点的绝对收腿软限位（以实测目标 raw 计算，含裕量） */
    float reverse_correct[2]; /* 分级反向处理记录的最大回退量 */
    uint32_t reverse_brake_us; /* 回退制动/暂停推进累计时间 */
    uint32_t catchup_us; /* 停止推进后有界追赶累计时间 */
    float catchup_hold[2]; /* 进入有界追赶时冻结的领先侧保持参考 */
    uint8_t catchup_lead; /* 进入追赶时锁存的领先侧索引 */
    bool catchup_active; /* 追赶显式锁存：角差<1.5°才恢复 */
    uint32_t release_us[2]; /* 双腿收腿前馈释放过渡计时（有界豁免） */
    uint32_t limit_pred_us[2]; /* 预测越界制动宽限计时 */
    uint32_t release_budget_us[2]; /* 回落前馈释放过渡预计移交时间预算 */
    bool smooth_latched; /* TASK-008 平滑连续轨迹/拟合前馈模式 */
    float sm_alpha;
    float sm_T;
    float sm_z;
    float sm_start[2];
    float sm_v0[2];
    float sm_vref[2];
    float sm_aref[2];
    float sm_trim[2];
    uint32_t sm_lower_us;
    float sm_lower_T;
    uint32_t high_torque_total_us[2];
    uint8_t limit_pred_mask;
    bool power_used;
} LnsControl;

enum {
    LNS_ACT_NONE = 0,
    LNS_ACT_BOOT_REG, LNS_ACT_BOOT_POLL,
    LNS_ACT_REG, LNS_ACT_PRE_POLL,
    LNS_ACT_ENABLE, LNS_ACT_CONTROL,
    LNS_ACT_DISABLE, LNS_ACT_STOP_POLL
};

void lns_control_init(LnsControl *c, uint8_t site_mask);
void lns_control_reset(LnsControl *c, uint8_t site_mask);
void lns_control_tick(LnsControl *c, uint32_t now_us, const LnsRadioIn *radio,
                      const LnsEnv *env, LnsFeedback *fb, LnsLink *link);
const char *lns_stage_name(uint8_t stage);
const char *lns_reason_name(uint8_t reason);
bool lns_control_active(const LnsControl *c);

#endif
