#include "cm_core.h"
#include "lp_core.h"
#include <math.h>
#include <string.h>

static const float k_speed[7] = {0.20f, 0.45f, 0.75f, 1.0f, 1.5f, 2.0f, 3.0f};
static const float k_torque[4] = {0.5f, 1.0f, 1.5f, 2.0f};
static const float k_track_sign[2] = {CM_TRACK_SIGN_L, CM_TRACK_SIGN_R};
static const float k_leg_home[2] = {(float)CM_LEG_HOME_LEFT, (float)CM_LEG_HOME_RIGHT};

/* 设备位约定：bit0=ID1右履带, bit1=ID2左履带, bit2=ID3右腿, bit3=ID4左腿 */
static uint8_t dev_bit(uint8_t dev_id) { return dev_id >= 1u && dev_id <= 4u ? (uint8_t)(1u << (dev_id - 1u)) : 0u; }
static float clampf(float v, float lo, float hi)
{
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}
float cm_speed_tier(uint8_t idx) { return idx < 7u ? k_speed[idx] : k_speed[0]; }
float cm_torque_tier(uint8_t idx) { return idx < 4u ? k_torque[idx] : k_torque[3]; }
float cm_power_output_scale(uint8_t mode, uint8_t stage, bool pwr_valid, float advised_scale)
{
#if defined(CM_NO_POWER_LIMIT)
    /* 用户要求：当前测试取消全部功率限制（保留功率计算/日志，仅输出不再缩放/封锁） */
    (void)mode; (void)stage; (void)pwr_valid; (void)advised_scale;
    return 1.0f;
#endif
    const float sc = (advised_scale >= 0.0f && advised_scale <= 1.0f) ? advised_scale : 0.0f;
#if defined(CM_STEP_POLICY)
    /* 第9节：仅step构建模式5旁路功率缩放，实际输出1.0；退出模式5恢复原策略 */
    if (mode == CM_MODE_CLIMB) return 1.0f;
    (void)stage;
#endif
#if defined(CM_CLIMB_CAN2_POLICY)
    if (pwr_valid) return sc;
    if (mode == CM_MODE_CLIMB && stage >= CM_STAGE_B) return 0.0f;
    return 1.0f;
#else
    (void)mode; (void)stage;
    return pwr_valid ? sc : 1.0f;
#endif
}

float cm_torque_tier_for_mode(uint8_t idx, uint8_t gear)
{
#if defined(CM_STEP_POLICY)
    /* 第10节：仅step_can2_no_50w模式5最高档每侧4.0 N·m；模式2/其他模式/原构建2.0。 */
    if (gear == CM_MODE_CLIMB && idx == 3u) return 4.0f;
#else
    (void)gear;
#endif
    return cm_torque_tier(idx);
}
float cm_quantize_torque_nm(float tq_nm)
{
    const float tn = clampf(tq_nm / 28.0f, -1.0f, 1.0f);
    const uint32_t raw = (uint32_t)((tn + 1.0f) * 0.5f * 4095.0f + 0.5f) & 0xfffu;
    return ((2.0f * (float)raw / 4095.0f) - 1.0f) * 28.0f;
}
static float quantize_track_torque(float tq_nm, float limit)
{
    const float tn = clampf(tq_nm / 10.0f, -1.0f, 1.0f);
    uint32_t raw = (uint32_t)((tn + 1.0f) * 0.5f * 4095.0f + 0.5f) & 0xfffu;
    float q = ((2.0f * (float)raw / 4095.0f) - 1.0f) * 10.0f;
    if (q > limit) {
        raw = (uint32_t)((clampf(limit / 10.0f, 0.0f, 1.0f) + 1.0f) * 0.5f * 4095.0f);
        q = ((2.0f * (float)raw / 4095.0f) - 1.0f) * 10.0f;
    } else if (q < -limit) {
        raw = (uint32_t)((-clampf(limit / 10.0f, 0.0f, 1.0f) + 1.0f) * 0.5f * 4095.0f);
        q = ((2.0f * (float)raw / 4095.0f) - 1.0f) * 10.0f;
    }
    return q;
}
const char *cm_mode_name(uint8_t m)
{
    switch (m) { case 1: return "WHEEL"; case 2: return "MANUAL"; case 3: return "REMOTE";
    case 4: return "WALK"; case 5: return "CLIMB"; default: return "OFF"; }
}
const char *cm_walk_stage_name(uint8_t st)
{
    static const char *const n[] = {"PREP","EXTEND","HOLD","STRAIGHT","FULL","LOWER","RECOVER","DONE"};
    return st <= CM_WALK_ST_DONE ? n[st] : "?";
}
const char *cm_stage_name(uint8_t s)
{
    static const char *const n[] = {"A_PREP","B_CONTACT","C_PULL_LEG","D_FRONT_ON","E_TRANSFER","F_PULL_REAR","DONE"};
    return s <= CM_STAGE_DONE ? n[s] : "?";
}
const char *cm_fault_name(uint8_t f)
{
    static const char *const n[] = {"NONE","FEEDBACK","TEMP","TORQUE","SPEED","STALL","SYNC","ESTOP","STATUS","CONFIG","WHEEL","INPUT"};
    return f <= 11u ? n[f] : "?";
}
const char *cm_end_name(uint8_t e)
{
    static const char *const n[] = {"NONE","PAUSED","STOPPED","FAULT","DONE"};
    return e <= CM_END_DONE ? n[e] : "?";
}

const char *cm_confirm_reject_name(uint8_t c)
{
    static const char *const n[] = {"OK","NOT_NEUTRAL","TRK_STILL","FB","A_NOT_LEVEL","LEG_STILL","LEG_TRACK","E_NOT_RETRACTED","PAUSED","WHEEL_STILL","WALK_GATE","WRONG_STAGE"};
    return c <= CM_CFM_WRONG_STAGE ? n[c] : "?";
}
const char *cm_stage_reject_name(uint8_t r)
{
    static const char *const n[] = {"NONE","NOT_ARMED","NOT_MODE5","CONFLICT","C_UNAVAILABLE","JUMP","BACK","KEYS_HELD","SAFE_HOLD","INVALID","WHEEL_STOP","WHEEL_HOLD","LEG_STILL","LEG_TRACK","LEG_POSE","TRK_STILL"};
    return r <= CM_STAGE_REJ_TRK_STILL ? n[r] : "?";
}
const char *cm_stage_result_name(uint8_t r)
{
    static const char *const n[] = {"NONE","ACCEPTED","IDEMPOTENT","REJECTED","CONFIRM_OK","CONFIRM_REJ"};
    return r <= CM_STAGE_RES_CONFIRM_REJ ? n[r] : "?";
}

void cm_init(CmCore *c, uint32_t now_us)
{
    memset(c, 0, sizeof *c);
    cm_keyboard_init(&c->kb);
#if defined(CM_CLIMB_CAN2_POLICY)
    c->outer_enable = 0u; /* 8.3 首轮默认关闭未实车验证的自动差速/姿态外环，可串口1..5逐项开启 */
#else
    c->outer_enable = CM_OUTER_ALL;
#endif
    c->speed_tier = cm_speed_tier(c->kb.speed_idx);
    c->torque_tier_limit = cm_torque_tier_for_mode(c->kb.torque_idx, c->kb.gear);
    c->trk_limit_nm = c->torque_tier_limit;
    c->trk_kp[0] = CM_TRK_KP_L; c->trk_kp[1] = CM_TRK_KP_R;
    c->trk_ki[0] = c->trk_ki[1] = CM_TRK_KI;
    c->trk_ff[0] = CM_TRK_FF_L; c->trk_ff[1] = CM_TRK_FF_R;
    c->trk_ff_low[0] = CM_TRK_FFLOW_L; c->trk_ff_low[1] = CM_TRK_FFLOW_R;
    c->leg_limit_nm = CM_LEG_LIMIT_NM;
    c->state_us = c->last_tick_us = now_us;
    c->mode = CM_MODE_OFF; c->wheel_mode = CM_WHEEL_OFF;
    c->trk[0].odom_valid = c->trk[1].odom_valid = true;
    wc_init(&c->walk);
    c->wheel_mask_cmd = 0x0Fu;
    c->walk_power_valid = false;
    c->walk_power_scale = 1.0f;
}

void cm_wheel_feedback_state(CmCore *c, const float omega[4], const bool valid[4],
                             const uint32_t last_fb_us[4])
{
    for (unsigned i = 0; i < 4; ++i) {
        c->wheel_omega[i] = omega ? omega[i] : 0.0f;
        c->wheel_fb_valid[i] = valid ? valid[i] : false;
        c->wheel_fb_us[i] = last_fb_us ? last_fb_us[i] : 0u;
    }
}

void cm_walk_power_update(CmCore *c, bool valid, float scale)
{
    c->walk_power_valid = valid;
    c->walk_power_scale = (scale >= 0.0f && scale <= 1.0f) ? scale : 0.0f;
}

void cm_wheel_hold_ready_update(CmCore *c, bool ready)
{
    c->wheel_hold_ready = ready;
}

void cm_walk_leg_status(CmCore *c, uint8_t lp_state, bool lp_fault, bool track_ok,
                        float torque0_nm, float torque1_nm)
{
    c->walk_lp_state = lp_state;
    c->walk_lp_fault = lp_fault;
    c->walk_leg_track_ok = track_ok;
    c->walk_leg_torque[0] = torque0_nm;
    c->walk_leg_torque[1] = torque1_nm;
}

/* 保护进入支撑保持，不立即清零腿/轮输出：履带目标0制动、腿部保持位置、四轮HOLD。
 * 只有操作手在外部可靠承托后显式复位/退出才失能。 */
static void set_fault(CmCore *c, uint32_t code, uint32_t now_us)
{
    if (c->fault != CM_FAULT_NONE) return;
    c->fault = (uint8_t)code;
    c->safe_hold = true;
    c->paused = true;
    c->end_reason = CM_END_FAULT;
    c->state_us = now_us;
}
void cm_estop(CmCore *c, uint32_t now_us) { set_fault(c, CM_FAULT_ESTOP, now_us); }
void cm_wheel_fault(CmCore *c, uint32_t fault, uint32_t now_us)
{
    if (fault != 0u && c->fault == CM_FAULT_NONE) set_fault(c, CM_FAULT_WHEEL, now_us);
}

static bool reset_device_ack(const CmCore *c, uint8_t bit, uint32_t now_us)
{
    if ((c->reset_need_mask & bit) == 0u) return true;
    if ((c->disable_sent_mask & bit) == 0u || (c->disabled_ack_mask & bit) == 0u) return false;
    const uint32_t timeout = CM_FB_TIMEOUT_US;
    if (bit == 0x01u) return c->trk[1].valid && c->trk[1].status == 0u && (uint32_t)(now_us - c->trk[1].last_fb_us) <= timeout; /* ID1 right track */
    if (bit == 0x02u) return c->trk[0].valid && c->trk[0].status == 0u && (uint32_t)(now_us - c->trk[0].last_fb_us) <= timeout; /* ID2 left track */
    if (bit == 0x04u) return c->leg[1].valid && c->leg[1].status == 0u && (uint32_t)(now_us - c->leg[1].last_fb_us) <= timeout; /* ID3 right leg */
    return c->leg[0].valid && c->leg[0].status == 0u && (uint32_t)(now_us - c->leg[0].last_fb_us) <= timeout; /* ID4 left leg */
}

bool cm_reset(CmCore *c, uint32_t now_us)
{
    if (!c->reset_pending) {
        if (c->fault == CM_FAULT_NONE && !c->safe_hold && c->mode == CM_MODE_OFF) return false;
        /* P0: 停止→逐设备失能请求→新鲜ACK→OFF；先冻结所有输出，不直接声称成功 */
        c->reset_pending = true;
        c->reset_need_mask = (c->mode == CM_MODE_CLIMB || c->mode == CM_MODE_MANUAL || c->mode == CM_MODE_RC || c->mode == CM_MODE_WALK) ? 0x0Fu : 0x00u;
        c->disable_sent_mask = 0u; c->disabled_ack_mask = 0u;
        for (unsigned i = 0; i < 4; ++i) { c->disable_sent_at[i] = 0u; c->wheel_rpm_cmd[i] = 0.0f; }
        c->track_enable = c->leg_enable = false; c->wheel_mode = CM_WHEEL_OFF;
        if (c->reset_need_mask == 0u) {
            /* 无需CAN3失能的模式续走完成流程 */
        } else {
            return false; /* 等待主循环发失能并收ACK */
        }
    }
    if (c->reset_need_mask != 0u) {
        for (uint8_t b = 0; b < 4; ++b)
            if (!reset_device_ack(c, (uint8_t)(1u << b), now_us)) return false;
    }
    c->fault = CM_FAULT_NONE; c->safe_hold = false; c->paused = false;
    c->rc_armed = false; c->rc_confirm_pending = false; c->rc_rearm_hold = c->rc_selected;
    c->imu_roll_over_us = 0u; c->imu_valid = false; c->yaw_ref_valid = false;
    c->end_reason = CM_END_NONE; c->mode = CM_MODE_OFF; c->stage = CM_STAGE_A;
    c->track_enable = c->leg_enable = false; c->wheel_mode = CM_WHEEL_OFF;
    wc_reset(&c->walk); c->wheel_mask_cmd = 0x0Fu;
    c->walk_gate = WC_GATE_OK; c->walk_hold_req = false; c->walk_hold_expired = false;
    c->walk_leg_start_req = false; c->walk_leg_lower_req = false; c->walk_f_hold_us = 0u;
    c->walk_input_latched = false; c->walk_hold_all4 = false; c->walk_perm_lost = false;
    c->walk_drive_seen = false;
    c->leg_ref_valid = false; c->trk_sync_active = false;
    c->trk_sync_us = c->trk_sync_fail_us = 0;
    c->a_level_authorized = false; c->a_level_done = false;
#if defined(CM_STEP_POLICY)
    c->stage_motion_inhibit = false;
    c->stage_result = CM_STAGE_RES_NONE; c->stage_reject = CM_STAGE_REJ_NONE;
    c->stage_event_req_code = 0u; c->stage_entry_us = now_us;
    c->stage_leg_load_us[0] = c->stage_leg_load_us[1] = 0u;
    c->stage_leg_tq_peak[0] = c->stage_leg_tq_peak[1] = 0.0f;
    c->stage_leg_temp_peak[0] = c->stage_leg_temp_peak[1] = 0u;
    c->leg_sync_base_valid = false; c->leg_floor_valid = false;
    c->f_rear_engaged = false; c->f_rear_blend = 0.0f; c->f_rear_ground_us = 0u;
#endif
    c->reset_pending = false; c->reset_need_mask = 0u;
    c->disable_sent_mask = 0; c->disabled_ack_mask = 0;
    for (unsigned i = 0; i < 4; ++i) { c->disable_sent_at[i] = 0; c->wheel_rpm_cmd[i] = 0.0f; }
    for (unsigned i = 0; i < 2; ++i) {
        c->trk_ref[i] = 0.0f; c->trk_torque_cmd[i] = 0.0f; c->trk_torque_state[i] = 0.0f;
        c->trk_integral[i] = 0.0f; c->trk_tol_us[i] = c->trk_stall_us[i] = c->trk_over_us[i] = 0;
        c->leg_torque_cmd[i] = 0.0f; c->leg_integral[i] = 0.0f;
        c->trk_sync_lp[i] = 0.0f; c->leg_ref[i] = 0.0f;
    }
    c->leg_ref_vel = 0.0f; c->arm_us = now_us; c->state_us = now_us;
    return true;
}

void cm_track_feedback(CmCore *c, uint8_t side, uint16_t pos_raw, uint16_t vel_raw, uint16_t tq_raw,
                       uint8_t status, uint8_t tmos, uint8_t trotor, uint32_t rx_us, uint32_t now_us)
{
    (void)now_us;
    if (side >= 2u) return;
    CmTrack *t = &c->trk[side];
    const float pos = ((2.0f * (float)pos_raw / 65535.0f) - 1.0f) * 12.5f;
    if (t->prev_valid) {
        const uint32_t gap = rx_us - t->last_fb_us;
        const float delta = pos - t->prev_pos;
        const float max_d = 30.0f * ((float)gap * 1e-6f) + 0.05f;
        if (gap == 0u || gap > 200000u || fabsf(delta) > max_d) t->odom_valid = false;
        else if (t->odom_valid) t->theta_motor += k_track_sign[side] * delta;
    }
    t->prev_pos = pos; t->prev_valid = true;
    t->pos_raw = pos_raw; t->vel_raw = vel_raw; t->tq_raw = tq_raw; t->pos_rad = pos;
    t->omega = k_track_sign[side] * ((2.0f * (float)vel_raw / 4095.0f) - 1.0f) * 30.0f;
    if (!t->valid) t->omega_filt = t->omega;
    else t->omega_filt += CM_TRK_FILTER_ALPHA * (t->omega - t->omega_filt);
    t->torque_fb = k_track_sign[side] * ((2.0f * (float)tq_raw / 4095.0f) - 1.0f) * 10.0f;
    t->status = status; t->tmos = tmos; t->trotor = trotor;
    t->valid = true; t->last_fb_us = rx_us;
    const uint8_t dev = (side == 0 ? CM_TRACK_LEFT_ID : CM_TRACK_RIGHT_ID);
    const uint8_t bit = dev_bit(dev);
    const uint32_t idx = dev - 1u;
    if ((c->disable_sent_mask & bit) && c->disable_sent_at[idx] != 0u && status == 0u &&
        (int32_t)(rx_us - c->disable_sent_at[idx]) >= 0)
        c->disabled_ack_mask |= bit;
}

void cm_leg_feedback(CmCore *c, uint8_t side, uint16_t pos_raw, uint16_t vel_raw, uint16_t tq_raw,
                     uint8_t status, uint8_t tmos, uint8_t trotor, uint32_t rx_us, uint32_t now_us)
{
    (void)now_us;
    if (side >= 2u) return;
    CmLeg *l = &c->leg[side];
    l->raw = pos_raw;
    l->x = ((float)pos_raw - k_leg_home[side]) / (65535.0f / 25.0f) * (side == 0 ? 1.0f : -1.0f);
    const float lsign = (side == 0) ? 1.0f : -1.0f; /* 伸腿物理正向：左+右-（与主循环线力矩一致） */
    l->vel = lsign * ((2.0f * (float)vel_raw / 4095.0f) - 1.0f) * 10.0f;
    l->torque = lsign * ((2.0f * (float)tq_raw / 4095.0f) - 1.0f) * 28.0f;
    l->status = status; l->tmos = tmos; l->trotor = trotor;
    l->valid = true; l->last_fb_us = rx_us;
    const uint8_t dev = (side == 0 ? CM_LEG_LEFT_ID : CM_LEG_RIGHT_ID);
    const uint8_t bit = dev_bit(dev);
    const uint32_t idx = dev - 1u;
    if ((c->disable_sent_mask & bit) && c->disable_sent_at[idx] != 0u && status == 0u &&
        (int32_t)(rx_us - c->disable_sent_at[idx]) >= 0)
        c->disabled_ack_mask |= bit;
}

void cm_set_disable_sent(CmCore *c, uint8_t dev_id, uint32_t now_us)
{
    if (dev_id < 1u || dev_id > 4u) return;
    const uint32_t idx = dev_id - 1u;
    const uint8_t bit = dev_bit(dev_id);
    if (!(c->disable_sent_mask & bit)) c->disable_sent_at[idx] = now_us ? now_us : 1u;
    c->disable_sent_mask |= bit;
}

static bool both_fb_ok(const CmCore *c, uint32_t now_us, bool check_leg)
{
    for (unsigned i = 0; i < 2; ++i) {
        if (!c->trk[i].valid || (uint32_t)(now_us - c->trk[i].last_fb_us) > CM_FB_TIMEOUT_US) return false;
        if (check_leg && (!c->leg[i].valid || (uint32_t)(now_us - c->leg[i].last_fb_us) > CM_FB_TIMEOUT_US)) return false;
    }
    return true;
}

#if defined(CM_STEP_POLICY)
static void step_record_event(CmCore *c, uint8_t result, uint8_t reject, uint8_t code, uint32_t latency_us)
{
    c->stage_result = result;
    c->stage_reject = reject;
    c->stage_event_req_code = code;
    c->stage_event_latency_us = latency_us;
    c->stage_event_seq++;
}
static bool step_wheels_still(const CmCore *c)
{
    for (unsigned i = 0; i < 4; ++i) {
        if (!c->wheel_fb_valid[i] || fabsf(c->wheel_omega[i]) > 0.05f) return false;
    }
    return true;
}
static bool step_tracks_still(const CmCore *c)
{
    return fabsf(c->trk[0].omega) < CM_TRK_STOP_VEL && fabsf(c->trk[1].omega) < CM_TRK_STOP_VEL;
}
static bool step_legs_park_ready(const CmCore *c, uint8_t *rej)
{
    const float park[2] = {CM_PARK_REF_L, CM_PARK_REF_R};
    bool still = true, track = true, pose = true;
    for (unsigned i = 0; i < 2; ++i) {
        if (fabsf(c->leg[i].vel) > CM_LEG_STILL_VEL) still = false;
        if (fabsf(c->leg_ref[i] - c->leg[i].x) > CM_LEG_TRACK_TOL) track = false;
        if (fabsf(c->leg_ref[i] - park[i]) > CM_E_PARK_TOL) pose = false;
    }
    if (!pose) { if (rej) *rej = CM_STAGE_REJ_LEG_POSE; return false; }
    if (!still) { if (rej) *rej = CM_STAGE_REJ_LEG_STILL; return false; }
    if (!track) { if (rej) *rej = CM_STAGE_REJ_LEG_TRACK; return false; }
    return true;
}
#endif

void cm_keyboard_input(CmCore *c, uint32_t word, uint32_t config, uint32_t now_ms, uint32_t now_us)
{
    const bool was_armed = c->kb.armed;
    const uint8_t prev_mode = c->mode;
    cm_keyboard_sample(&c->kb, word, config, now_ms);
#if defined(CM_STEP_POLICY)
    if (c->kb.stage_req_edge) {
        c->kb.stage_req_us = now_us;
        if (!c->kb.armed) {
            step_record_event(c, CM_STAGE_RES_REJECTED, CM_STAGE_REJ_NOT_ARMED,
                              c->kb.stage_req_code, 0u);
            c->kb.stage_req_edge = false;
        } else if (c->mode != CM_MODE_CLIMB) {
            step_record_event(c, CM_STAGE_RES_REJECTED, CM_STAGE_REJ_NOT_MODE5,
                              c->kb.stage_req_code, 0u);
            c->kb.stage_req_edge = false;
        }
    }
#endif
    if (!c->kb.valid) {
        if (c->mode != CM_MODE_OFF) {
            c->safe_hold = true; c->paused = true; c->end_reason = CM_END_PAUSED; c->state_us = now_us;
        }
        cm_keyboard_reset(&c->kb);
        return;
    }
    if (!c->kb.armed) {
        if (was_armed && c->mode != CM_MODE_OFF) {
#if defined(CM_WALK_POLICY)
            if (c->mode == CM_MODE_WALK && c->stage == CM_WALK_ST_DONE) {
                /* TASK-033：双腿失能ACK+轮组安全退出并回落完成后允许直接退出回OFF */
                c->mode = CM_MODE_OFF; c->safe_hold = false; c->paused = false;
                c->end_reason = CM_END_DONE; c->wheel_mode = CM_WHEEL_OFF;
                for (unsigned i = 0; i < 4; ++i) c->wheel_rpm_cmd[i] = 0.0f;
            } else
#endif
            {
                /* ARM 释放：支撑保持，不立即失能 */
                c->safe_hold = true; c->paused = true; c->end_reason = CM_END_PAUSED; c->state_us = now_us;
            }
        }
        if (c->mode == CM_MODE_OFF || !c->safe_hold) {
            c->speed_tier = cm_speed_tier(c->kb.speed_idx);
            c->torque_tier_limit = cm_torque_tier_for_mode(c->kb.torque_idx, c->kb.gear);
            c->trk_limit_nm = c->torque_tier_limit;
        }
        return;
    }
    if (!was_armed) {
        if (c->fault != CM_FAULT_NONE) {
            c->kb.armed = false; c->kb.held = false; return;
        }
        if (c->safe_hold && prev_mode != CM_MODE_OFF && c->kb.gear == prev_mode) {
            /* 输入暂停/失联后中立解锁：恢复当前阶段与参考，不自动给运动 */
            c->safe_hold = false; c->paused = false; c->end_reason = CM_END_NONE;
            c->mode = prev_mode; c->state_us = now_us;
#if defined(CM_WALK_POLICY)
            /* CODEX-038：暂停恢复后旧按键作废，需中立+新输入；行走中暂停需重新G确认才恢复推进 */
            c->walk_input_latched = true;
            if (c->mode == CM_MODE_WALK &&
                (c->stage == CM_WALK_ST_STRAIGHT || c->stage == CM_WALK_ST_FULL)) {
                c->stage = CM_WALK_ST_HOLD;
                c->walk_hold_all4 = true;
                c->walk_drive_seen = false;
                c->walk_perm_lost = false;
                c->walk_start_armed = false;
                c->walk_f_hold_us = 0u;
            }
#endif
        } else {
#if defined(CM_WALK_POLICY)
            /* TASK-033：伸腿行走未完成受控回落/失能ACK/轮组退出前，禁止切换回常态或其它模式 */
            if (c->mode == CM_MODE_WALK && c->stage != CM_WALK_ST_DONE) {
                c->kb.armed = false; c->kb.held = false;
                c->safe_hold = true; c->paused = true; c->end_reason = CM_END_PAUSED;
                c->walk_gate = WC_GATE_SUPPORT; c->walk_gate_seq++;
                return;
            }
#endif
            c->mode = c->kb.gear; c->stage = CM_STAGE_A;
            c->safe_hold = false; c->paused = false; c->end_reason = CM_END_NONE;
            c->leg_ref_valid = false;
            c->yaw_ref_valid = false;
            wc_reset(&c->walk); c->wheel_mask_cmd = 0x0Fu;
            c->walk_gate = WC_GATE_OK; c->walk_hold_req = false; c->walk_hold_expired = false;
            c->walk_leg_start_req = false; c->walk_leg_lower_req = false; c->walk_f_hold_us = 0u;
            c->walk_hold_start_us = 0u;
            c->walk_input_latched = false; c->walk_hold_all4 = false; c->walk_perm_lost = false;
            c->walk_drive_seen = false;
            c->a_level_authorized = false; c->a_level_done = false;
#if defined(CM_STEP_POLICY)
            c->stage_motion_inhibit = false;
            c->stage_result = CM_STAGE_RES_NONE; c->stage_reject = CM_STAGE_REJ_NONE;
            c->stage_event_req_code = 0u; c->stage_entry_us = now_us;
            c->stage_leg_load_us[0] = c->stage_leg_load_us[1] = 0u;
            c->stage_leg_tq_peak[0] = c->stage_leg_tq_peak[1] = 0.0f;
            c->stage_leg_temp_peak[0] = c->stage_leg_temp_peak[1] = 0u;
            c->leg_sync_base_valid = false; c->leg_floor_valid = false;
            c->f_rear_engaged = false; c->f_rear_blend = 0.0f; c->f_rear_ground_us = 0u;
#endif
            c->trk_sync_active = false; c->trk_sync_us = c->trk_sync_fail_us = 0;
            for (unsigned i = 0; i < 2; ++i) {
                c->trk_ref[i] = 0.0f; c->trk_integral[i] = 0.0f; c->trk_torque_cmd[i] = 0.0f;
                c->trk_torque_state[i] = 0.0f; c->trk_sync_lp[i] = 0.0f;
                c->leg_torque_cmd[i] = 0.0f; c->leg_integral[i] = 0.0f;
                c->trk_tol_us[i] = c->trk_stall_us[i] = c->trk_over_us[i] = 0;
            }
            c->leg_ref_vel = 0.0f;
        }
        c->speed_tier = cm_speed_tier(c->kb.armed_speed_idx);
        c->torque_tier_limit = cm_torque_tier_for_mode(c->kb.armed_torque_idx, c->kb.armed_gear);
        c->trk_limit_nm = c->torque_tier_limit;
        c->arm_us = now_us; c->state_us = now_us;
    }
}

/* 遥控来源（新步兵式语义）：
 * A上(SA=0)+在线：遥控常态——四麦轮始终由左杆速度(矢量归一化)/右杆横向转向驱动；
 *   D下：右杆纵向手动控制后腿（上蹬下收）；D上：右杆纵向预留云台（不作用腿）；
 *   B上：预留自动上台阶(暂不动作)；B中：摩擦轮请求(未装，仅标志)；B下：无指令；C留空；
 * A下(SA=2)+在线：明确失能（清输出、回OFF、不保持安全支撑），并清键盘状态；
 * 遥控离线/开关未知：释放遥控，安全保持，键盘/GUI可重新解锁。 */
void cm_rc_input(CmCore *c, const CmRcState *rc, uint32_t now_us)
{
    const bool online = rc->online && rc->switch_valid;
    if (online && rc->sa == 2u) {
        /* A下 = 失能：立即清输出/回OFF，不保留安全保持 */
        c->rc_selected = true; c->rc_online = true; c->rc_ready = false;
        c->rc_sa = 2u; c->rc_sb = rc->sb; c->rc_sc = rc->sc; c->rc_sd = rc->sd;
        c->rc_leg_mode = false; c->rc_friction_req = false; c->rc_bup_reserved = false;
        c->rc_armed = false; c->rc_confirm_pending = false;
        c->mode = CM_MODE_OFF; c->safe_hold = false; c->paused = false;
        c->end_reason = CM_END_STOPPED; c->state_us = now_us;
        c->track_enable = c->leg_enable = false; c->wheel_mode = CM_WHEEL_OFF;
        c->leg_ref_valid = false; c->leg_ref_vel = 0.0f;
        for (unsigned i = 0; i < 2; ++i) {
            c->trk_ref[i] = 0.0f; c->trk_torque_cmd[i] = 0.0f; c->trk_torque_state[i] = 0.0f;
            c->trk_integral[i] = 0.0f; c->leg_torque_cmd[i] = 0.0f; c->leg_integral[i] = 0.0f;
            c->trk_sync_lp[i] = 0.0f; c->trk_tol_us[i] = c->trk_stall_us[i] = c->trk_over_us[i] = 0;
        }
        for (unsigned i = 0; i < 4; ++i) c->wheel_rpm_cmd[i] = 0.0f;
        c->rc_fwd = c->rc_left = c->rc_turn = c->rc_leg = 0.0f;
        cm_keyboard_reset(&c->kb);
        return;
    }
    if (online && rc->sa == 0u) {
        const bool was_selected = c->rc_selected;
        c->rc_selected = true; c->rc_online = true; c->rc_ready = rc->ready;
        c->rc_sa = 0u; c->rc_sb = rc->sb; c->rc_sc = rc->sc; c->rc_sd = rc->sd;
        if (!was_selected) {
            if ((c->kb.valid && c->kb.armed) && c->mode != CM_MODE_OFF && c->fault == CM_FAULT_NONE) {
                c->safe_hold = true; c->paused = true; c->end_reason = CM_END_PAUSED; c->state_us = now_us;
            }
            cm_keyboard_reset(&c->kb);
            c->rc_armed = false; c->rc_confirm_pending = false;
        }
        c->rc_leg_mode = rc->leg_enabled;
        c->rc_friction_req = (rc->sb == 1u);
        c->rc_bup_reserved = (rc->sb == 0u);
        if (!rc->ready) {
            if (c->rc_armed) {
                c->rc_armed = false; c->rc_confirm_pending = false;
                if (c->mode != CM_MODE_OFF && c->fault == CM_FAULT_NONE) {
                    c->safe_hold = true; c->paused = true; c->end_reason = CM_END_PAUSED; c->state_us = now_us;
                }
            }
            c->rc_rearm_hold = false;
            return;
        }
        if (!c->rc_armed) {
            if (c->fault == CM_FAULT_NONE && !c->rc_rearm_hold) {
                /* 遥控常态：模式 RC（非阶段模式），四轮驱动；腿仅由D下使能 */
                c->mode = CM_MODE_RC; c->stage = CM_STAGE_A;
                c->safe_hold = false; c->paused = false; c->end_reason = CM_END_NONE;
                c->leg_ref_valid = false; c->trk_sync_active = false; c->yaw_ref_valid = false;
                c->a_level_authorized = false; c->a_level_done = false;
                c->trk_sync_us = c->trk_sync_fail_us = 0;
                for (unsigned i = 0; i < 2; ++i) {
                    c->trk_ref[i] = 0.0f; c->trk_integral[i] = 0.0f; c->trk_torque_cmd[i] = 0.0f;
                    c->trk_torque_state[i] = 0.0f; c->trk_sync_lp[i] = 0.0f;
                    c->leg_torque_cmd[i] = 0.0f; c->leg_integral[i] = 0.0f;
                    c->trk_tol_us[i] = c->trk_stall_us[i] = c->trk_over_us[i] = 0;
                }
                c->leg_ref_vel = 0.0f;
                c->arm_us = now_us; c->state_us = now_us;
                c->rc_armed = true;
            }
            if (!c->rc_armed) return;
        }
        c->rc_mode = CM_MODE_RC;
        c->rc_fwd = rc->forward; c->rc_left = rc->left;
        c->rc_turn = rc->turn; c->rc_leg = rc->leg;
        c->rc_speed_scale = rc->speed_scale;
        c->rc_confirm_pending = false; /* C留空 */
    } else {
        c->rc_selected = false; c->rc_online = false; c->rc_ready = false;
        c->rc_leg_mode = false; c->rc_friction_req = false; c->rc_bup_reserved = false;
        if (c->rc_armed) {
            c->rc_armed = false; c->rc_confirm_pending = false;
            if (c->mode != CM_MODE_OFF && c->fault == CM_FAULT_NONE) {
                c->safe_hold = true; c->paused = true; c->end_reason = CM_END_PAUSED; c->state_us = now_us;
            }
        }
        c->rc_rearm_hold = false;
        c->rc_fwd = c->rc_left = c->rc_turn = c->rc_leg = 0.0f;
        c->rc_confirm_pending = false;
    }
}

void cm_imu_update(CmCore *c, bool valid, float pitch, float roll, float pitch_rate, float roll_rate, float yaw, float yaw_rate, uint32_t now_us)
{
    (void)now_us;
    c->imu_valid = valid;
    if (!valid) { c->imu_roll_over_us = 0u; c->yaw_ref_valid = false; return; }
    c->imu_pitch = pitch; c->imu_roll = roll;
    c->imu_pitch_rate = pitch_rate; c->imu_roll_rate = roll_rate;
    c->imu_yaw = yaw; c->imu_yaw_rate = yaw_rate;
}

static void track_update(CmCore *c, const float target[2], uint32_t now_us, uint32_t dt_us, float dt, bool protection)
{
    if (!c->track_enable) {
        for (unsigned i = 0; i < 2; ++i) {
            c->trk_integral[i] = 0.0f; c->trk_torque_state[i] = 0.0f;
            c->trk_torque_cmd[i] = 0.0f; c->trk_torque_raw[i] = 0.0f; c->trk_ref[i] = 0.0f;
        }
        return;
    }
    const float sa = dt / (CM_TRK_SYNC_LP_TAU + dt);
    for (unsigned i = 0; i < 2; ++i)
        c->trk_sync_lp[i] += sa * (c->trk[i].omega - c->trk_sync_lp[i]);
    float eff[2] = {target[0], target[1]};
    const float base_mag = fmaxf(fabsf(target[0]), fabsf(target[1]));
    if (base_mag > 0.05f) {
        const float diff = fabsf(c->trk_sync_lp[0] - c->trk_sync_lp[1]);
        if (diff > CM_TRK_SYNC_DIFF_FRAC * base_mag) {
            c->trk_sync_us += dt_us;
            if (c->trk_sync_us >= CM_TRK_SYNC_TIME_US) c->trk_sync_active = true;
        } else if (c->trk_sync_us > 4u * dt_us) c->trk_sync_us -= 4u * dt_us;
        else c->trk_sync_us = 0;
        if (c->trk_sync_active) {
            if (diff > CM_TRK_SYNC_FAIL_FRAC * base_mag) {
                c->trk_sync_fail_us += dt_us;
                if (protection && c->trk_sync_fail_us >= CM_TRK_SYNC_FAIL_US)
                    set_fault(c, CM_FAULT_SYNC, now_us);
            } else if (c->trk_sync_fail_us > 2u * dt_us) c->trk_sync_fail_us -= 2u * dt_us;
            else c->trk_sync_fail_us = 0;
            if (diff < CM_TRK_SYNC_DIFF_FRAC * base_mag * 0.5f) c->trk_sync_active = false;
            const float sgn = target[0] >= 0.0f ? 1.0f : -1.0f;
            const unsigned lead = (sgn * c->trk_sync_lp[0] >= sgn * c->trk_sync_lp[1]) ? 0u : 1u;
            const float cut = fminf(0.6f * base_mag, 1.5f * diff);
            eff[lead] -= sgn * cut;
        }
    } else { c->trk_sync_us = c->trk_sync_fail_us = 0; c->trk_sync_active = false; }
    for (unsigned i = 0; i < 2; ++i) {
        const float limit = c->trk_limit_nm;
        const float step = CM_TRK_ACCEL * dt;
        const float dref = eff[i] - c->trk_ref[i];
        if (dref > step) c->trk_ref[i] += step;
        else if (dref < -step) c->trk_ref[i] -= step;
        else c->trk_ref[i] = eff[i];
        if (!c->trk[i].valid || (uint32_t)(now_us - c->trk[i].last_fb_us) > CM_FB_TIMEOUT_US ||
            c->trk[i].tmos >= CM_TEMP_FAULT_C || c->trk[i].trotor >= CM_TEMP_FAULT_C) {
            /* 失效/超温轴零输出，不继续旧力矩 */
            c->trk_integral[i] = 0.0f; c->trk_torque_cmd[i] = 0.0f; c->trk_torque_state[i] = 0.0f;
            continue;
        }
        const float aref = fabsf(c->trk_ref[i]);
        float ff_nm = c->trk_ff[i];
        if (aref < CM_TRK_FF_LOW_ZERO) {
            const float fref = clampf((CM_TRK_FF_LOW_ZERO - aref) / (CM_TRK_FF_LOW_ZERO - CM_TRK_FF_LOW_FULL), 0.0f, 1.0f);
            const float avel = fabsf(c->trk[i].omega_filt);
            const float fvel = clampf((CM_TRK_FF_VEL_ZERO - avel) / (CM_TRK_FF_VEL_ZERO - CM_TRK_FF_VEL_FULL), 0.0f, 1.0f);
            ff_nm += c->trk_ff_low[i] * fref * fvel;
        }
        const float ff = aref > 0.05f ? copysignf(ff_nm, c->trk_ref[i]) : 0.0f;
        const float err = c->trk_ref[i] - c->trk[i].omega_filt;
        float I = c->trk_integral[i];
        const float u_raw = c->trk_kp[i] * err + I + ff;
        c->trk_torque_raw[i] = u_raw;
        const bool sat = (u_raw >= limit && err > 0.0f) || (u_raw <= -limit && err < 0.0f);
        if (!sat) I = clampf(I + c->trk_ki[i] * err * dt, -limit, limit);
        c->trk_integral[i] = I;
        float tau = clampf(c->trk_kp[i] * err + I + ff, -limit, limit);
        const float ms = CM_TRK_SLEW * dt;
        tau = clampf(tau, c->trk_torque_state[i] - ms, c->trk_torque_state[i] + ms);
        tau = clampf(tau, -limit, limit);
        c->trk_torque_state[i] = tau;
        c->trk_torque_cmd[i] = quantize_track_torque(tau, limit);
        if (!protection) continue;
        if (fabsf(c->trk[i].torque_fb) > limit + CM_TRK_TORQUE_FB_MARGIN) {
            c->trk_tol_us[i] += dt_us;
            if (c->trk_tol_us[i] >= CM_TRK_TORQUE_FB_US) set_fault(c, CM_FAULT_TORQUE, now_us);
        } else c->trk_tol_us[i] = 0;
        const float aw = fabsf(c->trk[i].omega);
        if (aw > CM_TRK_OVER_HIGH_FACTOR * aref + CM_TRK_OVER_HIGH_MARGIN) {
            c->trk_over_us[i] += dt_us;
            if (c->trk_over_us[i] >= CM_TRK_OVER_HIGH_US) set_fault(c, CM_FAULT_SPEED, now_us);
        } else if (c->trk_over_us[i] > 4u * dt_us) c->trk_over_us[i] -= 4u * dt_us;
        else c->trk_over_us[i] = 0;
        if (aref > 0.05f && aw < CM_TRK_STALL_VEL && fabsf(c->trk_torque_cmd[i]) >= CM_TRK_SAT_FRAC * limit) {
            c->trk_stall_us[i] += dt_us;
            if (c->trk_stall_us[i] >= CM_TRK_STALL_US) set_fault(c, CM_FAULT_STALL, now_us);
        } else c->trk_stall_us[i] = 0;
    }
}

static float leg_sync_err(const CmCore *c)
{
#if defined(CM_STEP_POLICY)
    /* 第11.2节：按两侧各自起点/目标的相对行程判定同步，消除自然停车左右零偏。 */
    if (c->leg_sync_base_valid)
        return fabsf((c->leg[0].x - c->leg_sync_base_x[0]) - (c->leg[1].x - c->leg_sync_base_x[1]));
#endif
    return fabsf(c->leg[0].x - c->leg[1].x);
}

static void leg_update(CmCore *c, float lvL, float lvR, bool allow_move, bool auto_level,
                       uint32_t now_us, uint32_t dt_us, float dt, bool protection)
{
    if (!c->leg_enable) {
        c->leg_ref_vel = 0.0f;
        for (unsigned i = 0; i < 2; ++i) { c->leg_torque_cmd[i] = 0.0f; c->leg_integral[i] = 0.0f; }
        c->leg_ref_valid = false; /* 下次再使能从当前实际位置重新初始化，避免跳变 */
        return;
    }
    if (!c->leg_ref_valid) {
        if (c->leg[0].valid && c->leg[1].valid) {
            c->leg_ref[0] = c->leg[0].x; c->leg_ref[1] = c->leg[1].x;
            c->leg_ref_valid = true; c->leg_integral[0] = c->leg_integral[1] = 0.0f;
#if defined(CM_STEP_POLICY)
            c->leg_sync_base_x[0] = c->leg[0].x; c->leg_sync_base_x[1] = c->leg[1].x;
            c->leg_sync_base_valid = true;
#endif
        } else {
            for (unsigned i = 0; i < 2; ++i) c->leg_torque_cmd[i] = 0.0f;
            return;
        }
    }
    float vref[2] = {0.0f, 0.0f};
    if (auto_level) {
        /* 常态行走/爬坡准备：自动以 0.12 rad/s 且受同步差限速地回到水平几何参考 x=0 */
        const float dx = leg_sync_err(c);
        float rate = CM_LEG_SPEED_RADPS;
        if (dx > 0.0349f) rate = 0.0f;
        else if (dx > 0.01745f) rate *= 0.5f;
        const float step = rate * dt;
        for (unsigned i = 0; i < 2; ++i) {
            const float old = c->leg_ref[i];
            float nv = old;
            if (old > step) nv = old - step;
            else if (old < -step) nv = old + step;
            else nv = 0.0f;
            nv = clampf(nv, CM_LEG_X_MIN, CM_LEG_X_MAX);
#if defined(CM_STEP_POLICY)
            if (c->leg_floor_valid && nv < c->leg_floor[i]) nv = c->leg_floor[i];
#endif
            c->leg_ref[i] = nv;
            vref[i] = (nv - old) / dt; /* 已含同步限速后的参考速度 */
        }
        c->leg_ref_vel = 0.5f * (vref[0] + vref[1]);
    } else if (allow_move && (lvL != 0.0f || lvR != 0.0f)) {
        const float dx = leg_sync_err(c);
        float scale = 1.0f;
        if (dx > 0.0349f) scale = 0.0f;        /* 2° 冻结推进 */
        else if (dx > 0.01745f) scale = 0.5f;  /* 1° 降速 */
        const float rates[2] = {
            clampf(lvL * scale, -CM_LEG_SPEED_RADPS, CM_LEG_SPEED_RADPS),
            clampf(lvR * scale, -CM_LEG_SPEED_RADPS, CM_LEG_SPEED_RADPS)
        };
        for (unsigned i = 0; i < 2; ++i) {
            const float old = c->leg_ref[i];
            float nv = clampf(old + rates[i] * dt, CM_LEG_X_MIN, CM_LEG_X_MAX);
#if defined(CM_STEP_POLICY)
            if (c->leg_floor_valid && nv < c->leg_floor[i]) nv = c->leg_floor[i];
#endif
            c->leg_ref[i] = nv;
            vref[i] = (nv - old) / dt;
        }
        c->leg_ref_vel = 0.5f * (rates[0] + rates[1]);
    } else {
        c->leg_ref_vel = 0.0f;
    }
    for (unsigned i = 0; i < 2; ++i) {
        if (!c->leg[i].valid || (uint32_t)(now_us - c->leg[i].last_fb_us) > CM_FB_TIMEOUT_US ||
            c->leg[i].tmos >= CM_TEMP_FAULT_C || c->leg[i].trotor >= CM_TEMP_FAULT_C || c->leg[i].status != 1u) {
            /* P0: 失效/超温/驱动异常轴立即零输出，禁止无限发送旧力矩；其他有效轴仍可保持 */
            c->leg_torque_cmd[i] = 0.0f; c->leg_integral[i] = 0.0f;
            vref[i] = 0.0f;
            continue;
        }
        const float err = c->leg_ref[i] - c->leg[i].x;
        const float verr = vref[i] - c->leg[i].vel;
        const float lim = c->leg_limit_nm;
        float I = c->leg_integral[i];
        const float u_raw = CM_LEG_KP * err + CM_LEG_KD * verr + I;
        const bool sat = (u_raw >= lim && err > 0.0f) || (u_raw <= -lim && err < 0.0f);
        if (!sat) I = clampf(I + CM_LEG_KI * err * dt, -lim, lim);
        c->leg_integral[i] = I;
        const float tau = clampf(CM_LEG_KP * err + CM_LEG_KD * verr + I, -lim, lim);
        c->leg_torque_cmd[i] = cm_quantize_torque_nm(tau);
        if (!protection) continue;
        if (fabsf(c->leg[i].torque) > lim + 3.0f) {
            c->leg_over_us[i] += dt_us;
            if (c->leg_over_us[i] >= 300000u) set_fault(c, CM_FAULT_TORQUE, now_us);
        } else c->leg_over_us[i] = 0;
    }
    if (protection && leg_sync_err(c) > 0.05236f)
        set_fault(c, CM_FAULT_SYNC, now_us);
}

static void wheel_center_mix(const CmCore *c, float vx, float vy, float wz, float out[4])
{
    (void)c;
    const float k = CM_HALF_LW;
    /* 轮序 [RF, LF, LR, RR]（ID1..ID4）：正wz=左/CCW转向；修正原RF/LF公式互换 */
    const float v[4] = { vx + vy + k * wz, vx - vy - k * wz, vx + vy - k * wz, vx - vy + k * wz };
    for (unsigned i = 0; i < 4; ++i)
        out[i] = (v[i] / CM_WHEEL_RADIUS) * (60.0f / (2.0f * 3.14159265f)) * CM_MECANUM_GEAR;
}

#if defined(CM_WALK_POLICY)
/* TASK-033 常态入口只读核对：双腿失能+自然停车姿态、履带失能、四轮反馈新鲜、功率有效。
 * 不对关节发任何使能/清错/MIT；任一条件不满足则禁止驱动四轮。 */
static uint8_t walk_normal_gate(const CmCore *c, uint32_t now_us)
{
    const float park[2] = {CM_PARK_REF_L, CM_PARK_REF_R};
    for (unsigned i = 0; i < 2; ++i) {
        const CmLeg *l = &c->leg[i];
        if (!l->valid || (uint32_t)(now_us - l->last_fb_us) > CM_FB_TIMEOUT_US)
            return WC_GATE_LEG_POSE;
        if (l->status != 0u) return WC_GATE_LEG_NOT_DISABLED;
        if (fabsf(l->x - park[i]) > CM_WALK_PARK_TOL_RAD) return WC_GATE_LEG_POSE;
    }
    for (unsigned i = 0; i < 2; ++i) {
        const CmTrack *t = &c->trk[i];
        if (!t->valid || (uint32_t)(now_us - t->last_fb_us) > CM_FB_TIMEOUT_US ||
            t->status != 0u) return WC_GATE_TRACK_STATE;
    }
    for (unsigned i = 0; i < 4; ++i) {
        if (!c->wheel_fb_valid[i] ||
            (uint32_t)(now_us - c->wheel_fb_us[i]) > CM_WALK_WHEEL_FB_US)
            return WC_GATE_WHEEL_FB;
    }
    if (!c->walk_power_valid || c->walk_power_scale <= 0.0f) return WC_GATE_POWER;
    return WC_GATE_OK;
}

static bool walk_all_wheels_still(const CmCore *c)
{
    for (unsigned i = 0; i < 4; ++i)
        if (fabsf(c->wheel_omega[i]) > WC_STOP_OMEGA_RADPS) return false;
    return true;
}

/* 常态行走：车体斜坡/等比混控/按需HOLD/停稳回零输出 */
static void walk_handle_wheel(CmCore *c, bool permit, float ax_fwd, float ax_left, float ax_turn,
                              float drive_scale, float yaw_corr_left, bool neutral_keys,
                              uint32_t now_us, uint32_t dt_us)
{
    const uint8_t gate = walk_normal_gate(c, now_us);
    if (gate != c->walk_gate) { c->walk_gate = gate; c->walk_gate_seq++; }
    /* CODEX-038：门禁失权后旧按键/旧驻车请求作废；恢复须先见中立再接受新输入/重新G */
    if (gate != WC_GATE_OK) {
        c->walk_input_latched = true;
        c->walk_hold_req = false;
    } else if (c->walk_input_latched && neutral_keys) {
        c->walk_input_latched = false;
    }
    /* 门禁不满足/旧按键锁存时即使按键保持也按无运动指令受控减速到ZERO */
    const bool motion_cmd = permit && gate == WC_GATE_OK && !c->walk_input_latched &&
        (fabsf(ax_fwd) + fabsf(ax_left) + fabsf(ax_turn) > 1e-4f);

    /* G 单次：停稳且中立时选择/取消驻车 HOLD；不自动进入HOLD；无有效功率门禁时拒绝 */
    if (c->kb.confirm_edge) {
        if (c->walk_hold_req) {
            c->walk_hold_req = false;
        } else {
            uint8_t reason = CM_CFM_OK;
            if (!neutral_keys) reason = CM_CFM_NOT_NEUTRAL;
            else if (!walk_all_wheels_still(c) || !c->walk.stopped) reason = CM_CFM_WHEEL_STILL;
            else if (gate != WC_GATE_OK) reason = CM_CFM_WALK_GATE;
            if (reason == CM_CFM_OK) c->walk_hold_req = true;
            else { c->confirm_reject_code = reason; c->confirm_reject_seq++; }
        }
        c->kb.confirm_edge = false;
    }
    /* 任何新行走指令退出HOLD选择，后续由速度斜坡从0起步 */
    if (motion_cmd && c->walk_hold_req) c->walk_hold_req = false;

    float tgt_vx = 0.0f, tgt_vy = 0.0f, tgt_wz = 0.0f;
    if (permit && gate == WC_GATE_OK && !c->walk_input_latched) {
        const float ps = c->walk_power_scale;
        tgt_vx = ax_fwd * drive_scale * CM_WHEEL_TURBO_OUTPUT_PER_RADPS * ps;
        tgt_vy = ax_left * drive_scale * CM_WHEEL_TURBO_OUTPUT_PER_RADPS * ps;
        const float yaw_left = (-ax_turn) * drive_scale * 0.5f + yaw_corr_left;
        tgt_wz = CM_YAW_WHEEL_SIGN * yaw_left * ps;
    }
    wc_step(&c->walk, dt_us, tgt_vx, tgt_vy, tgt_wz, 0.0f, c->wheel_omega);
    for (unsigned i = 0; i < 4; ++i) c->wheel_rpm_cmd[i] = c->walk.wheel_rpm[i];
    c->wheel_mask_cmd = 0x0Fu;

    if (!motion_cmd && c->walk.ramp_done && c->walk.stopped) {
        c->wheel_mode = (gate == WC_GATE_OK && c->walk_hold_req) ? CM_WHEEL_HOLD : CM_WHEEL_ZERO;
    } else {
        c->wheel_mode = CM_WHEEL_SPEED;
    }
}

static void walk_record_gate(CmCore *c, uint8_t g)
{
    if (g != c->walk_gate) { c->walk_gate = g; c->walk_gate_seq++; }
}

/* 伸腿行走运行门禁：IMU、功率、履带失能、四轮反馈、腿有效/温度 */
static uint8_t walk_ext_run_gate(const CmCore *c, uint32_t now_us)
{
    if (!c->imu_valid || fabsf(c->imu_roll) >= CM_IMU_ROLL_STOP_RAD) return WC_GATE_IMU;
    for (unsigned i = 0; i < 2; ++i) {
        const CmTrack *t = &c->trk[i];
        if (!t->valid || (uint32_t)(now_us - t->last_fb_us) > CM_FB_TIMEOUT_US || t->status != 0u)
            return WC_GATE_TRACK_STATE;
    }
    for (unsigned i = 0; i < 4; ++i) {
        if (!c->wheel_fb_valid[i] ||
            (uint32_t)(now_us - c->wheel_fb_us[i]) > CM_WALK_WHEEL_FB_US)
            return WC_GATE_WHEEL_FB;
    }
    if (!c->walk_power_valid || c->walk_power_scale <= 0.0f) return WC_GATE_POWER;
    for (unsigned i = 0; i < 2; ++i) {
        const CmLeg *l = &c->leg[i];
        if (!l->valid || (uint32_t)(now_us - l->last_fb_us) > CM_FB_TIMEOUT_US ||
            l->tmos >= CM_TEMP_FAULT_C || l->trotor >= CM_TEMP_FAULT_C)
            return WC_GATE_LEG_TRACK;
    }
    return WC_GATE_OK;
}

static uint8_t walk_hold_leg_check(const CmCore *c, uint32_t now_us)
{
    if (c->walk_lp_state != LP_ST_HOLD || c->walk_lp_fault || !c->walk_leg_track_ok)
        return WC_GATE_LEG_TRACK;
    for (unsigned i = 0; i < 2; ++i) {
        const CmLeg *l = &c->leg[i];
        if (!l->valid || (uint32_t)(now_us - l->last_fb_us) > CM_FB_TIMEOUT_US ||
            l->tmos >= CM_TEMP_FAULT_C || l->trotor >= CM_TEMP_FAULT_C || l->status != 1u)
            return WC_GATE_LEG_TRACK;
        if (fabsf(c->walk_leg_torque[i]) > CM_LEG_LIMIT_NM + 3.0f)
            return WC_GATE_LEG_TRACK;
    }
    return WC_GATE_OK;
}

/* TASK-033 伸腿保持后行走入口（mode=4）
 * PREP(四轮HOLD,腿失能) -G中性-> EXTEND(5°小行程,前轮HOLD/后轮自由)
 * -> HOLD(保持不自动回落) -G确认-> STRAIGHT(≤100转子rpm仅W直行)
 * -> 停稳后G-> FULL(四轮全向≤100rpm) -> 停稳后中性+F 500ms -> LOWER
 * -> RECOVER(等双腿新鲜失能ACK+轮组停稳) -> DONE(轮组零输出,可退出)。 */
static void walk_handle_ext(CmCore *c, bool permit, float ax_fwd, float ax_left, float ax_turn,
                            float drive_scale, bool neutral_move, bool r_key, bool f_key,
                            uint32_t now_us, uint32_t dt_us)
{
    const bool neutral_all = neutral_move && !r_key && !f_key;
    const float dt = (float)dt_us * 1e-6f;
    (void)dt;

    if (c->walk_lp_fault && c->stage < CM_WALK_ST_RECOVER) {
        c->wheel_mode = CM_WHEEL_HOLD;
        c->wheel_mask_cmd = 0x0Fu;
        for (unsigned i = 0; i < 4; ++i) c->wheel_rpm_cmd[i] = 0.0f;
        c->kb.confirm_edge = false;
        walk_record_gate(c, WC_GATE_LEG_TRACK);
        set_fault(c, CM_FAULT_STATUS, now_us);
        return;
    }

    switch (c->stage) {
    case CM_WALK_ST_PREP: {
        uint8_t gate = walk_normal_gate(c, now_us);
        if (gate == WC_GATE_OK && (!c->imu_valid || fabsf(c->imu_roll) >= CM_IMU_ROLL_STOP_RAD))
            gate = WC_GATE_IMU;
        walk_record_gate(c, gate);
        /* CODEX-038：无有效功率/门禁不满足时不得新增驻车HOLD，保持ZERO零输出 */
        if (gate != WC_GATE_OK) {
            c->walk_input_latched = true;
            c->wheel_mode = CM_WHEEL_ZERO; c->wheel_mask_cmd = 0x0Fu;
        } else {
            if (neutral_all) c->walk_input_latched = false;
            c->wheel_mode = CM_WHEEL_HOLD; c->wheel_mask_cmd = 0x0Fu;
        }
        for (unsigned i = 0; i < 4; ++i) c->wheel_rpm_cmd[i] = 0.0f;
        wc_step(&c->walk, dt_us, 0.0f, 0.0f, 0.0f, WC_WALK_MAX_ROTOR_RPM, c->wheel_omega);
        if (c->kb.confirm_edge) {
            c->kb.confirm_edge = false;
            uint8_t reason = CM_CFM_OK;
            if (!permit || !neutral_all) reason = CM_CFM_NOT_NEUTRAL;
            else if (gate != WC_GATE_OK) reason = CM_CFM_WALK_GATE;
            else if (!walk_all_wheels_still(c) || !c->walk.stopped || !c->wheel_hold_ready)
                reason = CM_CFM_WHEEL_STILL;
            if (reason == CM_CFM_OK) {
                c->walk_leg_start_req = true;
                c->stage = CM_WALK_ST_EXTEND;
                c->walk_hold_start_us = now_us; /* 模式4全程保持/伸腿时限从启动伸腿开始计时 */
                c->walk_hold_expired = false;
                c->walk_start_armed = false;
                c->walk_input_latched = false;
                c->walk_perm_lost = false;
                c->walk_drive_seen = false;
                c->walk_hold_all4 = false;
            } else { c->confirm_reject_code = reason; c->confirm_reject_seq++; }
        }
        break;
    }
    case CM_WALK_ST_EXTEND: {
        if (!c->walk_hold_expired && c->walk_hold_start_us != 0u &&
            (uint32_t)(now_us - c->walk_hold_start_us) >= CM_WALK_HOLD_LIMIT_US)
            c->walk_hold_expired = true;
        uint8_t gate = walk_ext_run_gate(c, now_us);
        if (gate == WC_GATE_OK && c->walk_hold_expired) gate = WC_GATE_HOLD_TIMEOUT;
        walk_record_gate(c, gate);
        for (unsigned i = 0; i < 4; ++i) c->wheel_rpm_cmd[i] = 0.0f;
        wc_step(&c->walk, dt_us, 0.0f, 0.0f, 0.0f, WC_WALK_MAX_ROTOR_RPM, c->wheel_omega);
        /* CODEX-038：EXTEND失权/超时禁止继续伸腿，请求受控停止/回落并保留支撑 */
        if (gate != WC_GATE_OK) {
            c->walk_input_latched = true;
            c->walk_leg_lower_req = true;
            c->stage = CM_WALK_ST_LOWER;
            c->wheel_mode = CM_WHEEL_HOLD;
            c->wheel_mask_cmd = c->walk_hold_all4 ? 0x0Fu : 0x03u;
            break;
        }
        c->wheel_mode = CM_WHEEL_HOLD;
        c->wheel_mask_cmd = c->walk_hold_all4 ? 0x0Fu : 0x03u; /* 初始:前轮保持，后轮自由随动 */
        if (c->walk_lp_state == LP_ST_HOLD) {
            c->stage = CM_WALK_ST_HOLD;
            c->walk_f_hold_us = 0u;
            c->walk_start_armed = false;
            c->walk_drive_seen = false;
        }
        break;
    }
    case CM_WALK_ST_HOLD: {
        if (!c->walk_hold_expired && c->walk_hold_start_us != 0u &&
            (uint32_t)(now_us - c->walk_hold_start_us) >= CM_WALK_HOLD_LIMIT_US)
            c->walk_hold_expired = true;
        uint8_t gate = walk_ext_run_gate(c, now_us);
        if (gate == WC_GATE_OK) {
            const uint8_t lg = walk_hold_leg_check(c, now_us);
            if (lg != WC_GATE_OK) gate = lg;
        }
        if (gate == WC_GATE_OK && c->walk_hold_expired) gate = WC_GATE_HOLD_TIMEOUT;
        walk_record_gate(c, gate);
        for (unsigned i = 0; i < 4; ++i) c->wheel_rpm_cmd[i] = 0.0f;
        wc_step(&c->walk, dt_us, 0.0f, 0.0f, 0.0f, WC_WALK_MAX_ROTOR_RPM, c->wheel_omega);
        /* CODEX-038：已有支撑在安全门禁失效(非纯超时)时受控回落；纯保持超时仅禁止起步，不自动释放支撑 */
        if (gate != WC_GATE_OK && gate != WC_GATE_HOLD_TIMEOUT) {
            c->walk_input_latched = true;
            c->walk_leg_lower_req = true;
            c->stage = CM_WALK_ST_LOWER;
            c->wheel_mode = CM_WHEEL_HOLD;
            c->wheel_mask_cmd = c->walk_hold_all4 ? 0x0Fu : 0x03u;
            break;
        }
        if (gate == WC_GATE_OK && neutral_all) c->walk_input_latched = false;
        c->wheel_mode = CM_WHEEL_HOLD;
        c->wheel_mask_cmd = c->walk_hold_all4 ? 0x0Fu : 0x03u;

        /* 中性+按住F 500ms 为明确受控回落指令 */
        if (neutral_move && f_key && !r_key && c->walk_lp_state == LP_ST_HOLD &&
            walk_all_wheels_still(c) && c->walk.stopped) {
            c->walk_f_hold_us += dt_us;
            if (c->walk_f_hold_us >= 500000u) {
                c->walk_f_hold_us = 0u; c->walk_leg_lower_req = true;
                c->stage = CM_WALK_ST_LOWER;
            }
        } else c->walk_f_hold_us = 0u;
        if (c->stage != CM_WALK_ST_HOLD) break;

        if (c->kb.confirm_edge) {
            c->kb.confirm_edge = false;
            uint8_t reason = CM_CFM_OK;
            if (!permit || !neutral_all) reason = CM_CFM_NOT_NEUTRAL;
            else if (gate != WC_GATE_OK) reason = CM_CFM_WALK_GATE;
            else if (!walk_all_wheels_still(c) || !c->walk.stopped || !c->wheel_hold_ready)
                reason = CM_CFM_WHEEL_STILL;
            if (reason == CM_CFM_OK) {
                c->stage = CM_WALK_ST_STRAIGHT;
                c->walk_start_armed = true;
                c->walk_drive_seen = false;
                c->walk_perm_lost = false;
                c->walk_f_hold_us = 0u;
                c->walk_input_latched = false;
                walk_record_gate(c, WC_GATE_OK);
            } else { c->confirm_reject_code = reason; c->confirm_reject_seq++; }
        }
        break;
    }
    case CM_WALK_ST_STRAIGHT:
    case CM_WALK_ST_FULL: {
        if (!c->walk_hold_expired && c->walk_hold_start_us != 0u &&
            (uint32_t)(now_us - c->walk_hold_start_us) >= CM_WALK_HOLD_LIMIT_US)
            c->walk_hold_expired = true;
        uint8_t gate = walk_ext_run_gate(c, now_us);
        if (gate == WC_GATE_OK && !c->walk_hold_expired) {
            const uint8_t lg = walk_hold_leg_check(c, now_us);
            if (lg != WC_GATE_OK) gate = lg;
        }
        if (gate == WC_GATE_OK && c->walk_hold_expired) gate = WC_GATE_HOLD_TIMEOUT;
        walk_record_gate(c, gate);
        /* CODEX-038：门禁/超时失权撤销推进与旧按键许可；恢复须先中立，再由G重新确认 */
        if (gate != WC_GATE_OK) {
            c->walk_input_latched = true;
            c->walk_perm_lost = true;
        } else if (neutral_all && !c->walk_perm_lost) {
            c->walk_input_latched = false;
        }
        float axf = ax_fwd, axl = ax_left, axt = ax_turn;
        if (c->stage == CM_WALK_ST_STRAIGHT) {
            axf = (ax_fwd > 0.0f) ? ax_fwd : 0.0f; /* 首轮仅正向直行 */
            axl = 0.0f; axt = 0.0f;
        }
        const bool motion = permit && gate == WC_GATE_OK && !c->walk_input_latched &&
            !c->walk_perm_lost && (fabsf(axf) + fabsf(axl) + fabsf(axt) > 1e-4f);
        float tgt_vx = 0.0f, tgt_vy = 0.0f, tgt_wz = 0.0f;
        if (motion) {
            const float ps = c->walk_power_scale;
            const float derate = (c->imu_valid && fabsf(c->imu_roll) > CM_IMU_ROLL_DERATE_RAD) ? 0.5f : 1.0f;
            tgt_vx = axf * drive_scale * CM_WHEEL_TURBO_OUTPUT_PER_RADPS * ps * derate;
            tgt_vy = axl * drive_scale * CM_WHEEL_TURBO_OUTPUT_PER_RADPS * ps * derate;
            tgt_wz = CM_YAW_WHEEL_SIGN * ((-axt) * drive_scale * 0.5f + c->outer_yaw_corr_left) * ps * derate;
            c->walk_drive_seen = true;
            c->walk_hold_all4 = true;
            c->walk_start_armed = false;
        }
        wc_step(&c->walk, dt_us, tgt_vx, tgt_vy, tgt_wz, WC_WALK_MAX_ROTOR_RPM, c->wheel_omega);
        for (unsigned i = 0; i < 4; ++i) c->wheel_rpm_cmd[i] = c->walk.wheel_rpm[i];

        if (c->walk_perm_lost || gate != WC_GATE_OK) {
            /* 失权/超时：先受控减速，停稳后回HOLD并保持腿部支撑；重起步需中立+G重新确认 */
            if (!motion && c->walk.ramp_done && c->walk.stopped) {
                c->wheel_mode = CM_WHEEL_HOLD;
                c->wheel_mask_cmd = 0x0Fu;
                c->walk_hold_all4 = true;
                c->walk_drive_seen = false;
                c->walk_start_armed = true;
                c->walk_f_hold_us = 0u;
                c->walk_perm_lost = false;
                c->stage = CM_WALK_ST_HOLD;
                break;
            }
            c->wheel_mode = CM_WHEEL_SPEED;
            c->wheel_mask_cmd = 0x0Fu;
        } else if (!motion && c->walk.ramp_done && c->walk.stopped) {
            c->wheel_mode = CM_WHEEL_HOLD;
            c->wheel_mask_cmd = c->walk_hold_all4 ? 0x0Fu : 0x03u;
            c->walk_start_armed = true;
        } else {
            c->wheel_mode = CM_WHEEL_SPEED;
            c->wheel_mask_cmd = 0x0Fu;
        }

        /* 停稳后中性+F 500ms 明确回落 */
        if (c->wheel_mode == CM_WHEEL_HOLD && neutral_move && f_key && !r_key &&
            c->walk_lp_state == LP_ST_HOLD && c->walk.stopped) {
            c->walk_f_hold_us += dt_us;
            if (c->walk_f_hold_us >= 500000u) {
                c->walk_f_hold_us = 0u; c->walk_leg_lower_req = true;
                c->stage = CM_WALK_ST_LOWER;
            }
        } else c->walk_f_hold_us = 0u;

        /* STRAIGHT 停稳后 G 确认才解锁全向 FULL */
        if (c->stage == CM_WALK_ST_STRAIGHT && c->kb.confirm_edge) {
            c->kb.confirm_edge = false;
            uint8_t reason = CM_CFM_OK;
            if (!permit || !neutral_all) reason = CM_CFM_NOT_NEUTRAL;
            else if (gate != WC_GATE_OK) reason = CM_CFM_WALK_GATE;
            else if (!walk_all_wheels_still(c) || !c->walk.stopped ||
                     c->wheel_mode != CM_WHEEL_HOLD || !c->wheel_hold_ready)
                reason = CM_CFM_WHEEL_STILL;
            else if (!c->walk_drive_seen) {
                walk_record_gate(c, WC_GATE_SUPPORT); reason = CM_CFM_WALK_GATE;
            } else {
                const uint8_t lg = walk_hold_leg_check(c, now_us);
                if (lg != WC_GATE_OK) { walk_record_gate(c, lg); reason = CM_CFM_WALK_GATE; }
            }
            if (reason == CM_CFM_OK) {
                c->stage = CM_WALK_ST_FULL;
                c->walk_start_armed = true;
                c->walk_input_latched = false;
                walk_record_gate(c, WC_GATE_OK);
            } else { c->confirm_reject_code = reason; c->confirm_reject_seq++; }
        }
        break;
    }
    case CM_WALK_ST_LOWER: {
        /* 轮组保持当前驻车(HOLD)等待双腿受控回落、卸载与失能ACK */
        bool legs_off_ok = true;
        for (unsigned i = 0; i < 2; ++i) {
            const CmLeg *l = &c->leg[i];
            if (!l->valid || (uint32_t)(now_us - l->last_fb_us) > CM_FB_TIMEOUT_US || l->status != 0u)
                legs_off_ok = false;
        }
        c->wheel_mode = CM_WHEEL_HOLD;
        c->wheel_mask_cmd = c->walk_hold_all4 ? 0x0Fu : 0x03u;
        for (unsigned i = 0; i < 4; ++i) c->wheel_rpm_cmd[i] = 0.0f;
        wc_step(&c->walk, dt_us, 0.0f, 0.0f, 0.0f, WC_WALK_MAX_ROTOR_RPM, c->wheel_omega);
        if (c->walk_lp_state == LP_ST_DONE ||
            (c->walk_lp_state == LP_ST_IDLE && legs_off_ok))
            c->stage = CM_WALK_ST_RECOVER;
        break;
    }
    case CM_WALK_ST_RECOVER: {
        bool legs_acked = true;
        for (unsigned i = 0; i < 2; ++i) {
            const CmLeg *l = &c->leg[i];
            if (!l->valid || (uint32_t)(now_us - l->last_fb_us) > CM_FB_TIMEOUT_US || l->status != 0u)
                legs_acked = false;
        }
        const bool lp_done = (c->walk_lp_state == LP_ST_DONE || c->walk_lp_state == LP_ST_IDLE);
        for (unsigned i = 0; i < 4; ++i) c->wheel_rpm_cmd[i] = 0.0f;
        wc_step(&c->walk, dt_us, 0.0f, 0.0f, 0.0f, WC_WALK_MAX_ROTOR_RPM, c->wheel_omega);
        if (legs_acked && lp_done && c->walk.stopped) {
            c->stage = CM_WALK_ST_DONE;
            c->wheel_mode = CM_WHEEL_ZERO; c->wheel_mask_cmd = 0x0Fu;
        } else {
            c->wheel_mode = CM_WHEEL_HOLD;
            c->wheel_mask_cmd = c->walk_hold_all4 ? 0x0Fu : 0x03u;
        }
        break;
    }
    case CM_WALK_ST_DONE:
    default:
        c->wheel_mode = CM_WHEEL_ZERO; c->wheel_mask_cmd = 0x0Fu;
        for (unsigned i = 0; i < 4; ++i) c->wheel_rpm_cmd[i] = 0.0f;
        wc_step(&c->walk, dt_us, 0.0f, 0.0f, 0.0f, WC_WALK_MAX_ROTOR_RPM, c->wheel_omega);
        break;
    }
    /* G 为单次确认：任何阶段一旦处理完本拍即消费，防止跨阶段陈旧边沿触发 */
    c->kb.confirm_edge = false;
}
#endif

#if defined(CM_STEP_POLICY)
static void step_copy_prev_stats(CmCore *c)
{
    for (unsigned i = 0; i < 2; ++i) {
        c->prev_stage_leg_load_us[i] = c->stage_leg_load_us[i];
        c->prev_stage_leg_tq_peak[i] = c->stage_leg_tq_peak[i];
        c->prev_stage_leg_temp_peak[i] = c->stage_leg_temp_peak[i];
        c->stage_leg_load_us[i] = 0u;
        c->stage_leg_tq_peak[i] = 0.0f;
        c->stage_leg_temp_peak[i] = 0u;
    }
    c->prev_stage_id = c->stage;
}
static void step_enter_stage(CmCore *c, uint8_t req, uint32_t now_us)
{
    step_copy_prev_stats(c);
    c->stage = req;
    c->state_us = now_us;
    c->stage_entry_us = now_us;
    c->stage_motion_inhibit = false;
    c->leg_floor_valid = false;
    c->f_rear_engaged = false;
    c->f_rear_blend = 0.0f;
    c->f_rear_ground_us = 0u;
    if (req == CM_STAGE_E) {
        /* E收腿下限：向各自自然停车参考回收，不继续压簧（若已在参考下方则不再下探）。 */
        c->leg_floor_valid = true;
        c->leg_floor[0] = fminf(c->leg_ref[0], CM_PARK_REF_L);
        c->leg_floor[1] = fminf(c->leg_ref[1], CM_PARK_REF_R);
    }
}
static void step_process_stage_event(CmCore *c, uint32_t now_us)
{
    if (!c->kb.stage_req_edge) return;
    c->kb.stage_req_edge = false;
    const uint8_t code = c->kb.stage_req_code;
    const uint32_t lat = (now_us >= c->kb.stage_req_us) ? (now_us - c->kb.stage_req_us) : 0u;
    uint8_t rej = CM_STAGE_REJ_NONE;
    uint8_t req = 0u;
    bool idem = false;

    if (code == CM_STAGE_KEY_CONFLICT) rej = CM_STAGE_REJ_CONFLICT;
    else if (code < 1u || code > 6u) rej = CM_STAGE_REJ_INVALID;
    else if (code == 3u) rej = CM_STAGE_REJ_C_UNAVAILABLE; /* C 不再可达 */
    else {
        req = (uint8_t)(code - 1u);
        if (!c->kb.armed) rej = CM_STAGE_REJ_NOT_ARMED;
        else if (c->mode != CM_MODE_CLIMB) rej = CM_STAGE_REJ_NOT_MODE5;
        else if (c->stage == CM_STAGE_DONE) rej = CM_STAGE_REJ_INVALID;
        else if (req == c->stage) idem = true;
        else if (req < c->stage) rej = CM_STAGE_REJ_BACK;
        else {
            const bool allowed = (c->stage == CM_STAGE_A && req == CM_STAGE_B) ||
                                 (c->stage == CM_STAGE_B && req == CM_STAGE_D) ||
                                 (c->stage == CM_STAGE_D && req == CM_STAGE_E) ||
                                 (c->stage == CM_STAGE_E && req == CM_STAGE_F);
            if (!allowed) rej = CM_STAGE_REJ_JUMP;
            else {
                /* 上一段持续按住的运动键不得跨阶段自动执行：若当前仍按住且上一帧也按住则拒绝。
                 * 与阶段键同帧新按下的键(上一帧未按住)允许，实现按阶段键后紧接按W/腿键。 */
                const uint16_t prev = c->kb.have_prev_keys ? c->kb.prev_keys : 0u;
                if (((c->kb.keys & prev) & CM_STEP_MOTION_MASK) != 0u) rej = CM_STAGE_REJ_KEYS_HELD;
            }
        }
    }
    if (rej == CM_STAGE_REJ_NONE && !idem && req == CM_STAGE_F) {
        uint8_t r = CM_STAGE_REJ_NONE;
        if (!c->wheel_hold_ready) rej = CM_STAGE_REJ_WHEEL_HOLD;
        else if (!step_wheels_still(c)) rej = CM_STAGE_REJ_WHEEL_STOP;
        else if (!step_tracks_still(c)) rej = CM_STAGE_REJ_TRK_STILL;
        else if (!step_legs_park_ready(c, &r)) rej = r;
    }
    if (rej != CM_STAGE_REJ_NONE) {
        c->stage_motion_inhibit = true;
        step_record_event(c, CM_STAGE_RES_REJECTED, rej, code, lat);
    } else if (idem) {
        /* 幂等：不重置积分、参考、支撑计时与阶段进入时间 */
        c->stage_motion_inhibit = false;
        step_record_event(c, CM_STAGE_RES_IDEMPOTENT, CM_STAGE_REJ_NONE, code, lat);
    } else {
        step_enter_stage(c, req, now_us);
        step_record_event(c, CM_STAGE_RES_ACCEPTED, CM_STAGE_REJ_NONE, code, lat);
    }
}
static void step_process_confirm(CmCore *c, bool confirm_req, bool use_rc, uint32_t now_us)
{
    if (!confirm_req) return;
    const uint16_t k = use_rc ? 0u : c->kb.keys;
    const bool neutral = use_rc ? (fabsf(c->rc_fwd) < 0.05f && fabsf(c->rc_left) < 0.05f &&
                                   fabsf(c->rc_turn) < 0.05f && fabsf(c->rc_leg) < 0.05f)
                                : (((k & CM_STEP_MOTION_MASK) == 0u) && c->kb.dx == 0);
    uint8_t rej = CM_CFM_OK;
    if (c->stage != CM_STAGE_F) {
        rej = CM_CFM_WRONG_STAGE; /* G仅用于F阶段完成后结束确认，禁止跨阶段 */
    } else if (!neutral) rej = CM_CFM_NOT_NEUTRAL;
    else if (!both_fb_ok(c, now_us, true)) rej = CM_CFM_FB;
    else if (!step_tracks_still(c)) rej = CM_CFM_TRK_STILL;
    else if (!step_wheels_still(c)) rej = CM_CFM_WHEEL_STILL;
    else {
        uint8_t r = CM_STAGE_REJ_NONE;
        if (!step_legs_park_ready(c, &r)) {
            if (r == CM_STAGE_REJ_LEG_STILL) rej = CM_CFM_LEG_STILL;
            else if (r == CM_STAGE_REJ_LEG_TRACK) rej = CM_CFM_LEG_TRACK;
            else rej = CM_CFM_E_NOT_RETRACTED;
        }
    }
    if (rej == CM_CFM_OK) {
        step_copy_prev_stats(c);
        c->stage = CM_STAGE_DONE;
        c->end_reason = CM_END_DONE;
        c->state_us = now_us;
        c->stage_entry_us = now_us;
        c->stage_motion_inhibit = false;
        step_record_event(c, CM_STAGE_RES_CONFIRM_OK, CM_CFM_OK, 0x0Fu, 0u);
    } else {
        c->confirm_reject_code = rej;
        c->confirm_reject_seq++;
        step_record_event(c, CM_STAGE_RES_CONFIRM_REJ, rej, 0x0Fu, 0u);
    }
    if (use_rc) c->rc_confirm_pending = false;
    else c->kb.confirm_edge = false;
}
#endif

void cm_tick(CmCore *c, uint32_t now_us)
{
    uint32_t dt_us = now_us - c->last_tick_us;
    if (dt_us > 20000u) dt_us = 20000u;
    c->outer_yaw_corr_left = 0.0f; c->outer_leg_att_pitch = 0.0f; c->outer_leg_att_roll = 0.0f;
    c->outer_trk_yaw_diff = 0.0f; c->outer_trk_pitch_corr = 0.0f;
    c->last_tick_us = now_us;
    const float dt = (float)dt_us * 1e-6f;
    c->ticks++;
    const uint32_t now_ms = now_us / 1000u;
#if defined(CM_STEP_POLICY)
    if (c->kb.stage_req_edge &&
        (c->reset_pending || c->safe_hold || c->fault != CM_FAULT_NONE ||
         !c->kb.armed || c->mode != CM_MODE_CLIMB)) {
        uint8_t rej = CM_STAGE_REJ_SAFE;
        if (!c->kb.armed) rej = CM_STAGE_REJ_NOT_ARMED;
        else if (c->mode != CM_MODE_CLIMB) rej = CM_STAGE_REJ_NOT_MODE5;
        step_record_event(c, CM_STAGE_RES_REJECTED, rej, c->kb.stage_req_code,
                          (now_us >= c->kb.stage_req_us) ? (now_us - c->kb.stage_req_us) : 0u);
        c->kb.stage_req_edge = false;
    }
    if (c->mode == CM_MODE_CLIMB && c->leg_enable) {
        for (unsigned i = 0; i < 2; ++i) {
            c->stage_leg_load_us[i] += dt_us;
            const float tq = fabsf(c->leg[i].torque);
            if (tq > c->stage_leg_tq_peak[i]) c->stage_leg_tq_peak[i] = tq;
            const uint8_t tp = c->leg[i].tmos > c->leg[i].trotor ? c->leg[i].tmos : c->leg[i].trotor;
            if (tp > c->stage_leg_temp_peak[i]) c->stage_leg_temp_peak[i] = tp;
        }
    }
#endif

    if (!c->rc_selected && c->kb.valid && (uint32_t)(now_ms - c->kb.stamp_ms) >= CM_KEY_TIMEOUT_MS) {
        cm_keyboard_reset(&c->kb);
        if (c->mode != CM_MODE_OFF) {
            c->safe_hold = true; c->paused = true; c->end_reason = CM_END_PAUSED; c->state_us = now_us;
        }
    }
    if (c->reset_pending) {
        /* reset事务：冻结全部输出，主循环逐设备发失能；等待新鲜ACK后 cm_reset 才置OFF。
         * 伸腿行走复位时轮组保持HOLD，待双腿失能ACK完成后再由主循环释放。 */
        c->track_enable = c->leg_enable = false;
        c->wheel_mode = (c->mode == CM_MODE_WALK) ? CM_WHEEL_HOLD : CM_WHEEL_OFF;
        c->wheel_mask_cmd = 0x0Fu;
        for (unsigned i = 0; i < 4; ++i) c->wheel_rpm_cmd[i] = 0.0f;
        track_update(c, (const float[2]){0.0f, 0.0f}, now_us, dt_us, dt, false);
        leg_update(c, 0.0f, 0.0f, false, false, now_us, dt_us, dt, false);
        c->leg_ref_vel = 0.0f;
        return;
    }
    if (c->mode == CM_MODE_OFF && c->fault == CM_FAULT_NONE && !c->safe_hold) {
        c->track_enable = c->leg_enable = false; c->wheel_mode = CM_WHEEL_OFF;
        for (unsigned i = 0; i < 4; ++i) c->wheel_rpm_cmd[i] = 0.0f;
        track_update(c, (const float[2]){0.0f, 0.0f}, now_us, dt_us, dt, false);
        leg_update(c, 0.0f, 0.0f, false, false, now_us, dt_us, dt, false);
        return;
    }
    const bool use_rc = c->rc_selected && c->rc_online && c->rc_ready && c->rc_armed;
    const bool use_kb = !c->rc_selected && c->kb.valid && c->kb.armed;
    if (c->fault != CM_FAULT_NONE || c->safe_hold || !(use_rc || use_kb)) {
        const bool was_leg_mode = (c->mode == CM_MODE_MANUAL || c->mode == CM_MODE_CLIMB);
        c->track_enable = was_leg_mode;
        c->leg_enable = was_leg_mode; /* 常态行走(WHEEL)不使能后腿；只有手动/爬坡保姿时腿保持 */
        c->wheel_mode = (c->mode != CM_MODE_OFF) ? CM_WHEEL_HOLD : CM_WHEEL_OFF;
        c->wheel_mask_cmd = 0x0Fu;
        c->yaw_ref_valid = false;
#if defined(CM_WALK_POLICY)
        c->walk_input_latched = true;
        if (c->mode == CM_MODE_WALK) {
            /* 暂停/保护期间同步显示 LpCore 停止/回落/完成阶段 */
            if (c->walk_lp_state == LP_ST_LOWER || c->walk_lp_state == LP_ST_UNLOAD ||
                c->walk_lp_state == LP_ST_DISABLING) c->stage = CM_WALK_ST_LOWER;
            else if (c->walk_lp_state == LP_ST_IDLE && c->stage == CM_WALK_ST_EXTEND)
                c->stage = CM_WALK_ST_LOWER;
            else if (c->walk_lp_state == LP_ST_DONE && c->stage >= CM_WALK_ST_LOWER)
                c->stage = CM_WALK_ST_RECOVER;
        }
#endif
        for (unsigned i = 0; i < 4; ++i) c->wheel_rpm_cmd[i] = 0.0f;
        /* P0: SAFE_HOLD/故障期间仍持续监察温度/反馈/状态，坏轴由 leg_update/track_update 零输出 */
        for (unsigned i = 0; i < 2; ++i) {
            if (c->track_enable) {
                if ((c->trk[i].valid && (c->trk[i].tmos >= CM_TEMP_FAULT_C || c->trk[i].trotor >= CM_TEMP_FAULT_C)))
                    set_fault(c, CM_FAULT_TEMP, now_us);
                if (!c->trk[i].valid || (uint32_t)(now_us - c->trk[i].last_fb_us) > CM_FB_TIMEOUT_US)
                    set_fault(c, CM_FAULT_FEEDBACK, now_us);
                else if (c->trk[i].status != 1u) set_fault(c, CM_FAULT_STATUS, now_us);
            }
            if (c->leg_enable) {
                if ((c->leg[i].valid && (c->leg[i].tmos >= CM_TEMP_FAULT_C || c->leg[i].trotor >= CM_TEMP_FAULT_C)))
                    set_fault(c, CM_FAULT_TEMP, now_us);
                if (!c->leg[i].valid || (uint32_t)(now_us - c->leg[i].last_fb_us) > CM_FB_TIMEOUT_US)
                    set_fault(c, CM_FAULT_FEEDBACK, now_us);
                else if (c->leg[i].status != 1u) set_fault(c, CM_FAULT_STATUS, now_us);
            }
        }
        track_update(c, (const float[2]){0.0f, 0.0f}, now_us, dt_us, dt, true);
        leg_update(c, 0.0f, 0.0f, false, false, now_us, dt_us, dt, true);
        c->leg_ref_vel = 0.0f;
        return;
    }

    const bool permit = use_rc ? true : c->kb.held;
    const uint16_t k = use_rc ? 0u : c->kb.keys;
    const int w = (k & CM_K_W) ? 1 : 0, s = (k & CM_K_S) ? 1 : 0;
    const int a = (k & CM_K_A) ? 1 : 0, d = (k & CM_K_D) ? 1 : 0;
    const int q = (k & CM_K_Q) ? 1 : 0, e = (k & CM_K_E) ? 1 : 0;
    const int r = (k & CM_K_R) ? 1 : 0, f = (k & CM_K_F) ? 1 : 0;
    const int dir = w - s, strafe = d - a, turn = e - q;
    float speed_scale = c->speed_tier;
    if (k & CM_K_CTRL) speed_scale *= 0.3f;
    else if (k & CM_K_SHIFT) speed_scale *= 1.0f;
    else speed_scale *= 0.6f;
    /* 模拟轴：遥控归一化轴 / 键盘二值映射统一到同一通道；转向仅四麦轮，履带只前后 */
    float ax_fwd = use_rc ? c->rc_fwd : (float)dir;
    float ax_left = use_rc ? c->rc_left : (float)strafe;
    const float ax_turn = use_rc ? c->rc_turn : ((float)turn + (float)c->kb.dx * 0.02f);
    const float ax_leg = use_rc ? c->rc_leg : (float)(r - f);
    /* 同新过洞步兵左摇杆逻辑：左摇杆平移矢量模长超过1时等比归一化（斜向不增压） */
    {
        const float norm = sqrtf(ax_fwd * ax_fwd + ax_left * ax_left);
        if (norm > 1.0f) { ax_fwd /= norm; ax_left /= norm; }
    }
    float drive_scale = use_rc ? c->rc_speed_scale : speed_scale;
    const bool is_climb = (c->mode == CM_MODE_CLIMB);
    /* 爬坡陀螺仪横滚保护：>2° 降速50%，>3° 持续300ms -> SAFE_HOLD/SYNC锁存 */
    if ((is_climb || c->mode == CM_MODE_RC) && c->imu_valid) {
        if (fabsf(c->imu_roll) > CM_IMU_ROLL_STOP_RAD) {
            c->imu_roll_over_us += dt_us;
            if (c->imu_roll_over_us >= CM_IMU_ROLL_STOP_US) { set_fault(c, CM_FAULT_SYNC, now_us); return; }
        } else if (c->imu_roll_over_us > dt_us) c->imu_roll_over_us -= dt_us;
        else c->imu_roll_over_us = 0u;
        if (fabsf(c->imu_roll) > CM_IMU_ROLL_DERATE_RAD) drive_scale *= 0.5f;
    } else c->imu_roll_over_us = 0u;
#if defined(CM_CLIMB_CAN2_POLICY)
    if (is_climb && !c->imu_valid) { set_fault(c, CM_FAULT_SYNC, now_us); return; } /* 8.1/8.2 IMU失效禁止爬坡推进 */
#endif

    /* 四麦轮/履带爬坡 陀螺仪航向外环：yaw角PD -> 期望yaw rate(left+) */
    float yaw_corr_left = 0.0f; /* 额外左转 yaw rate 命令 (rad/s) */
    {
#if defined(CM_WALK_POLICY)
        /* 模式4伸腿行走STRAIGHT/FULL接入四轮航向保持（复用CM_OUTER_WHEEL_YAW） */
        const bool ext_drive_ctx = (c->mode == CM_MODE_WALK) &&
            (c->stage == CM_WALK_ST_STRAIGHT || c->stage == CM_WALK_ST_FULL);
#else
        const bool ext_drive_ctx = false;
#endif
        const bool wheel_yaw_act = (c->mode == CM_MODE_WHEEL) ||
            (c->mode == CM_MODE_RC) || ext_drive_ctx ||
            (is_climb && (c->stage == CM_STAGE_A || c->stage == CM_STAGE_D || c->stage == CM_STAGE_F));
        const bool track_yaw_act = is_climb && (c->stage == CM_STAGE_B || c->stage == CM_STAGE_C);
        const bool yaw_any = wheel_yaw_act || track_yaw_act;
        const bool yaw_enabled = wheel_yaw_act
            ? ((c->outer_enable & CM_OUTER_WHEEL_YAW) != 0u)
            : ((c->outer_enable & CM_OUTER_TRK_YAW) != 0u);
        const bool turn_input = wheel_yaw_act && fabsf(ax_turn) > 0.02f;
#if defined(CM_WALK_POLICY)
        /* TASK-033：仅IMU有效且有平移请求时启用限幅航向保持；主动转向/松键/失联/静止清理旧参考 */
        const bool walk_ctx = (c->mode == CM_MODE_WHEEL) || ext_drive_ctx;
        const float trans_req_mag = fabsf(ax_fwd) + fabsf(ax_left);
        bool trans_ok = true;
        if (c->mode == CM_MODE_WHEEL)
            trans_ok = permit && trans_req_mag > 0.02f && walk_normal_gate(c, now_us) == WC_GATE_OK;
        else if (ext_drive_ctx) {
            const bool req = (c->stage == CM_WALK_ST_STRAIGHT) ? (ax_fwd > 0.02f) : (trans_req_mag > 0.02f);
            trans_ok = permit && req && !c->walk_input_latched && !c->walk_perm_lost &&
                       !c->walk_hold_expired && walk_ext_run_gate(c, now_us) == WC_GATE_OK &&
                       walk_hold_leg_check(c, now_us) == WC_GATE_OK;
        }
        /* STRAIGHT忽略转向输入；FULL主动转向时禁用航向保持 */
        const bool active_turn = (c->mode == CM_MODE_WHEEL ||
            (ext_drive_ctx && c->stage == CM_WALK_ST_FULL)) && fabsf(ax_turn) > 0.02f;
        if (walk_ctx) {
            if (!yaw_any || !c->imu_valid || !yaw_enabled || !trans_ok || active_turn) {
                c->yaw_ref_valid = false;
            } else {
                if (!c->yaw_ref_valid) { c->yaw_ref = c->imu_yaw; c->yaw_ref_valid = true; }
                float err = c->yaw_ref - c->imu_yaw;
                while (err > 3.14159265f) err -= 6.2831853f;
                while (err < -3.14159265f) err += 6.2831853f;
                const float rate_left = CM_YAW_KP * err - CM_YAW_KD * c->imu_yaw_rate;
                const float trans_lat = (ext_drive_ctx && c->stage == CM_WALK_ST_STRAIGHT) ? 0.0f : ax_left;
                const float trans_mps = sqrtf(ax_fwd * ax_fwd + trans_lat * trans_lat) * drive_scale *
                                        CM_WHEEL_TURBO_OUTPUT_PER_RADPS;
                float lim = fminf(CM_YAW_RATE_MAX, 0.35f * trans_mps / WC_HALF_LW);
                if (lim < 0.0f) lim = 0.0f;
                yaw_corr_left = clampf(rate_left, -lim, lim);
            }
        } else
#endif
        if (!yaw_any || !c->imu_valid || !yaw_enabled) {
            c->yaw_ref_valid = false;
        } else if (!turn_input) {
            if (!c->yaw_ref_valid) { c->yaw_ref = c->imu_yaw; c->yaw_ref_valid = true; }
            float err = c->yaw_ref - c->imu_yaw;
            while (err > 3.14159265f) err -= 6.2831853f;
            while (err < -3.14159265f) err += 6.2831853f;
            float rate_left = CM_YAW_KP * err - CM_YAW_KD * c->imu_yaw_rate;
            yaw_corr_left = clampf(rate_left, -CM_YAW_RATE_MAX, CM_YAW_RATE_MAX);
        } else {
            c->yaw_ref = c->imu_yaw; c->yaw_ref_valid = true;
        }
    }
    c->outer_yaw_corr_left = yaw_corr_left;

    c->track_enable = (c->mode == CM_MODE_MANUAL || c->mode == CM_MODE_CLIMB);
    c->leg_enable = (c->mode == CM_MODE_RC) ? c->rc_leg_mode :
                    (c->mode == CM_MODE_MANUAL || c->mode == CM_MODE_CLIMB); /* 模式1不使能后腿；遥控仅D下使能腿 */
    c->wheel_mode = CM_WHEEL_OFF;
    for (unsigned i = 0; i < 4; ++i) c->wheel_rpm_cmd[i] = 0.0f;

    if (c->track_enable || c->leg_enable) {
        const bool grace = (uint32_t)(now_us - c->arm_us) < 1500000u;
        for (unsigned i = 0; i < 2; ++i) {
            if (c->track_enable) {
                if ((c->trk[i].valid && (c->trk[i].tmos >= CM_TEMP_FAULT_C || c->trk[i].trotor >= CM_TEMP_FAULT_C))) {
                    set_fault(c, CM_FAULT_TEMP, now_us); return;
                }
                if (!c->trk[i].valid || (uint32_t)(now_us - c->trk[i].last_fb_us) > CM_FB_TIMEOUT_US) {
                    set_fault(c, CM_FAULT_FEEDBACK, now_us); return;
                }
                const uint8_t st = c->trk[i].status;
                if (!(st == 1u || (grace && (st == 0u || st == 13u)))) { set_fault(c, CM_FAULT_STATUS, now_us); return; }
            }
            if (c->leg_enable) {
                if (c->leg[i].valid && (c->leg[i].tmos >= CM_TEMP_FAULT_C || c->leg[i].trotor >= CM_TEMP_FAULT_C)) {
                    set_fault(c, CM_FAULT_TEMP, now_us); return;
                }
                if (!c->leg[i].valid || (uint32_t)(now_us - c->leg[i].last_fb_us) > CM_FB_TIMEOUT_US) {
                    set_fault(c, CM_FAULT_FEEDBACK, now_us); return;
                }
                const uint8_t sl = c->leg[i].status;
                if (!(sl == 1u || (grace && (sl == 0u || sl == 13u)))) { set_fault(c, CM_FAULT_STATUS, now_us); return; }
            }
        }
    }

#if defined(CM_STEP_POLICY)
    if (is_climb) {
        step_process_stage_event(c, now_us);
        const bool step_confirm = use_rc ? c->rc_confirm_pending : c->kb.confirm_edge;
        if (step_confirm) step_process_confirm(c, true, use_rc, now_us);
    }
#else
    if (is_climb && c->stage < CM_STAGE_DONE && (use_rc ? c->rc_confirm_pending : c->kb.confirm_edge)) {
        const bool neutral = use_rc
            ? c->rc_armed && (fabsf(ax_fwd) < 0.05f && fabsf(ax_left) < 0.05f && fabsf(ax_turn) < 0.05f && fabsf(ax_leg) < 0.05f)
            : (c->kb.held && dir == 0 && strafe == 0 && turn == 0 && r == 0 && f == 0 && c->kb.dx == 0);
        const bool trk_still = fabsf(c->trk[0].omega) < CM_TRK_STOP_VEL && fabsf(c->trk[1].omega) < CM_TRK_STOP_VEL;
        uint8_t reason = CM_CFM_OK;
        bool a_just_authorized = false;
        if (!neutral) reason = CM_CFM_NOT_NEUTRAL;
        else if (!both_fb_ok(c, now_us, true)) reason = CM_CFM_FB;
        else if (!trk_still) reason = CM_CFM_TRK_STILL;
        else if (c->stage == CM_STAGE_A) {
#if defined(CM_CLIMB_CAN2_POLICY)
            /* 8.3 A阶段取消首次G自动回旧水平：腿保持自然停车参考，G直接中立确认进B */
#else
            if (!c->a_level_authorized) {
                c->a_level_authorized = true;
                a_just_authorized = true;
                c->state_us = now_us;
            } else if (!c->a_level_done) {
                reason = CM_CFM_A_NOT_LEVEL;
            }
#endif
        }
        if (reason == CM_CFM_OK && c->stage != CM_STAGE_A) {
            bool leg_still = true, leg_track = true, contact_ok = true;
            for (unsigned i = 0; i < 2; ++i) {
                if (fabsf(c->leg[i].vel) > CM_LEG_STILL_VEL) leg_still = false;
                if (fabsf(c->leg_ref[i] - c->leg[i].x) > CM_LEG_TRACK_TOL) leg_track = false;
            }
#if defined(CM_CLIMB_CAN2_POLICY)
            if (c->stage == CM_STAGE_E &&
                (fabsf(c->leg_ref[0] - CM_PARK_REF_L) > CM_E_PARK_TOL ||
                 fabsf(c->leg_ref[1] - CM_PARK_REF_R) > CM_E_PARK_TOL))
                contact_ok = false;
#else
            if (c->stage == CM_STAGE_E && (c->leg_ref[0] > CM_E_RETRACT_MAX_X || c->leg_ref[1] > CM_E_RETRACT_MAX_X))
                contact_ok = false;
#endif
            if (!leg_still) reason = CM_CFM_LEG_STILL;
            else if (!leg_track) reason = CM_CFM_LEG_TRACK;
            else if (!contact_ok) reason = CM_CFM_E_NOT_RETRACTED;
        }
        if (reason == CM_CFM_OK && !a_just_authorized) {
            c->stage++;
            c->state_us = now_us;
            if (c->stage == CM_STAGE_DONE) c->end_reason = CM_END_DONE;
            if (c->stage > CM_STAGE_A) { c->a_level_authorized = false; c->a_level_done = false; }
        } else if (reason != CM_CFM_OK) {
            c->confirm_reject_code = reason;
            c->confirm_reject_seq++;
        }
    }
#endif
#if defined(CM_WALK_POLICY)
    if (c->mode != CM_MODE_WHEEL && c->mode != CM_MODE_WALK)
        c->kb.confirm_edge = false; /* 行走模式由对应处理器消费单次确认 */
#else
    c->kb.confirm_edge = false; /* P0: 单次确认消费，不跨tick重复 */
#endif
    if (use_rc) c->rc_confirm_pending = false; /* 单次边沿，不跨周期残留 */

    float trk_tgt[2] = {0.0f, 0.0f};
    float lv = 0.0f;
    bool allow_leg = false;
    float leg_att_c = 0.0f, leg_att_d = 0.0f;
    const bool permit_fwd = permit && (ax_fwd > 0.0f); /* W才授权前进；S在爬坡B/C/D/F忽略 */

#if defined(CM_WALK_POLICY)
    if (c->mode == CM_MODE_WHEEL) {
        c->track_enable = false;
        c->leg_enable = false;
        const bool neutral_keys = (dir == 0 && strafe == 0 && turn == 0 && r == 0 && f == 0 &&
                                   c->kb.dx == 0);
        walk_handle_wheel(c, permit, ax_fwd, ax_left, ax_turn, drive_scale, yaw_corr_left,
                          neutral_keys, now_us, dt_us);
    } else if (c->mode == CM_MODE_WALK) {
        c->track_enable = false;
        c->leg_enable = false; /* TASK-033 伸腿模式下后腿由主循环 LpCore 唯一控制 */
        const bool neutral_move = (dir == 0 && strafe == 0 && turn == 0 && c->kb.dx == 0);
        walk_handle_ext(c, permit, ax_fwd, ax_left, ax_turn, drive_scale,
                        neutral_move, r != 0, f != 0, now_us, dt_us);
    }
#else
    if (c->mode == CM_MODE_WHEEL) {
        c->track_enable = false;
        c->leg_enable = false;
        c->wheel_mode = CM_WHEEL_SPEED;
        if (permit) {
            const float vx = ax_fwd * drive_scale * CM_WHEEL_TURBO_OUTPUT_PER_RADPS;
            const float vy = ax_left * drive_scale * CM_WHEEL_TURBO_OUTPUT_PER_RADPS;
            const float yaw_left = (-ax_turn) * drive_scale * 0.5f + yaw_corr_left;
            const float wz = CM_YAW_WHEEL_SIGN * yaw_left;
            wheel_center_mix(c, vx, vy, wz, c->wheel_rpm_cmd);
        }
    }
#endif
    else if (c->mode == CM_MODE_MANUAL) {
        trk_tgt[0] = trk_tgt[1] = permit ? ax_fwd * drive_scale : 0.0f;
        allow_leg = permit;
        lv = ax_leg * CM_LEG_SPEED_RADPS;
    } else if (c->mode == CM_MODE_RC) {
        c->track_enable = false;
        c->leg_enable = c->rc_leg_mode;
        c->wheel_mode = CM_WHEEL_SPEED;
        if (permit) {
            const float vx = ax_fwd * drive_scale * CM_WHEEL_TURBO_OUTPUT_PER_RADPS;
            const float vy = ax_left * drive_scale * CM_WHEEL_TURBO_OUTPUT_PER_RADPS;
            const float yaw_left = (-ax_turn) * drive_scale * 0.5f + yaw_corr_left;
            const float wz = CM_YAW_WHEEL_SIGN * yaw_left;
            wheel_center_mix(c, vx, vy, wz, c->wheel_rpm_cmd);
        }
        allow_leg = permit && c->rc_leg_mode;
        lv = ax_leg * CM_LEG_SPEED_RADPS;
    } else if (is_climb) {
#if defined(CM_STEP_POLICY)
        /* 第11节：模式5 A→B→D→E→F，B合并接触/牵引/抬腿；C不可达；无G跨阶段。 */
        c->wheel_mask_cmd = 0x0Fu;
        if (c->stage_motion_inhibit) {
            /* 阶段请求被拒：清除推进请求，保持当前腿部支撑与四轮HOLD，要求重新选择阶段 */
            c->wheel_mode = CM_WHEEL_HOLD;
            trk_tgt[0] = trk_tgt[1] = 0.0f;
            lv = 0.0f; allow_leg = false; leg_att_c = leg_att_d = 0.0f;
        } else switch (c->stage) {
        case CM_STAGE_A:
            c->wheel_mode = CM_WHEEL_SPEED;
            if (permit) {
                const float vx = ax_fwd * drive_scale * CM_WHEEL_TURBO_OUTPUT_PER_RADPS;
                const float vy = ax_left * drive_scale * CM_WHEEL_TURBO_OUTPUT_PER_RADPS;
                const float yaw_left = (-ax_turn) * drive_scale * 0.5f + yaw_corr_left;
                const float wz = CM_YAW_WHEEL_SIGN * yaw_left;
                wheel_center_mix(c, vx, vy, wz, c->wheel_rpm_cmd);
            }
            break;
        case CM_STAGE_B: {
            /* B接触与抬升：双履带W正向连续牵引，麦轮自由；R伸腿/下箭头收腿手动优先，可选姿态辅助 */
            float fwd = permit_fwd ? ax_fwd * drive_scale : 0.0f;
            if (fwd > 0.0f && c->imu_valid && (c->outer_enable & CM_OUTER_TRK_PITCH)) {
                const float err_p = c->imu_pitch - CM_TRK_PITCH_DEAD_RAD;
                const float pr = c->imu_pitch_rate > 0.0f ? c->imu_pitch_rate : 0.0f;
                float reduce = CM_TRK_PITCH_KP * (err_p > 0.0f ? err_p : 0.0f) + CM_TRK_PITCH_KD * pr;
                reduce = clampf(reduce, 0.0f, CM_TRK_PITCH_REDUCE_MAX);
                const float prev = fwd;
                fwd *= (1.0f - reduce);
                c->outer_trk_pitch_corr = fwd - prev;
            }
            float diff = 0.0f;
            if (fwd > 0.0f && c->imu_valid && c->yaw_ref_valid && (c->outer_enable & CM_OUTER_TRK_YAW)) {
                const float maxd = fminf(CM_TRK_YAW_DIFF_MAX, CM_TRK_YAW_DIFF_FRAC * fabsf(fwd));
                diff = clampf(CM_TRK_YAW_SIGN * CM_TRK_YAW_DIFF_PER_RATE * yaw_corr_left, -maxd, maxd);
                c->outer_trk_yaw_diff = diff;
            }
            trk_tgt[0] = fwd - diff;
            trk_tgt[1] = fwd + diff;
            c->wheel_mode = CM_WHEEL_OFF;
            allow_leg = permit;
            if (permit && ax_leg != 0.0f) {
                lv = ax_leg * CM_LEG_SPEED_RADPS;
            } else if (permit_fwd && c->imu_valid) {
                if (c->outer_enable & CM_OUTER_LEG_PITCH) {
                    float vp = CM_LEG_ATT_PITCH_KP * c->imu_pitch + CM_LEG_ATT_PITCH_KD * c->imu_pitch_rate;
                    leg_att_c = clampf(vp, -CM_LEG_ATT_RATE_MAX, CM_LEG_ATT_RATE_MAX);
                }
                if (c->outer_enable & CM_OUTER_LEG_ROLL) {
                    float vr = CM_LEG_ATT_ROLL_KP * c->imu_roll + CM_LEG_ATT_ROLL_KD * c->imu_roll_rate;
                    leg_att_d = clampf(vr, -CM_LEG_ATT_RATE_MAX, CM_LEG_ATT_RATE_MAX);
                }
            }
            break;
        }
        case CM_STAGE_D:
            c->wheel_mode = CM_WHEEL_SPEED;
            if (permit_fwd) {
                const float vx = ax_fwd * drive_scale * CM_WHEEL_TURBO_OUTPUT_PER_RADPS * 0.5f;
                const float vy = ax_left * drive_scale * CM_WHEEL_TURBO_OUTPUT_PER_RADPS * 0.5f;
                const float yaw_left = (-ax_turn) * drive_scale * 0.25f + yaw_corr_left * 0.5f;
                const float wz = CM_YAW_WHEEL_SIGN * yaw_left;
                wheel_center_mix(c, vx, vy, wz, c->wheel_rpm_cmd);
            }
            break;
        case CM_STAGE_E:
            /* E转移支撑：四轮减速/HOLD，实际停稳且驻车建立后，空格+下箭头才收腿 */
            c->wheel_mode = CM_WHEEL_HOLD;
            if (permit && ax_leg < 0.0f && c->wheel_hold_ready && step_wheels_still(c)) {
                allow_leg = true;
                lv = ax_leg * CM_LEG_SPEED_RADPS;
            }
            break;
        case CM_STAGE_F: {
            /* F登顶：前两轮牵引，后轮悬空自由随动(不零速闭环制动)；实测轮速确认接地后平滑接入。 */
            c->wheel_mode = CM_WHEEL_SPEED;
            float full[4] = {0.0f, 0.0f, 0.0f, 0.0f};
            if (permit_fwd) {
                const float vx = ax_fwd * drive_scale * CM_WHEEL_TURBO_OUTPUT_PER_RADPS * 0.5f;
                const float vy = ax_left * drive_scale * CM_WHEEL_TURBO_OUTPUT_PER_RADPS * 0.5f;
                const float yaw_left = (-ax_turn) * drive_scale * 0.25f + yaw_corr_left * 0.5f;
                const float wz = CM_YAW_WHEEL_SIGN * yaw_left;
                wheel_center_mix(c, vx, vy, wz, full);
            }
            c->wheel_rpm_cmd[0] = full[0];
            c->wheel_rpm_cmd[1] = full[1];
            c->wheel_rpm_cmd[2] = 0.0f;
            c->wheel_rpm_cmd[3] = 0.0f;
            if (!c->f_rear_engaged) {
                c->wheel_mask_cmd = 0x03u;
                const bool fb_ok = c->wheel_fb_valid[2] && c->wheel_fb_valid[3];
                const float dir = (full[0] + full[1]) >= 0.0f ? 1.0f : -1.0f;
                const bool cmd_on = permit_fwd && (fabsf(full[0]) + fabsf(full[1]) > 10.0f);
                const bool ground = fb_ok && cmd_on &&
                    fabsf(c->wheel_omega[2]) > 0.10f && fabsf(c->wheel_omega[3]) > 0.10f &&
                    c->wheel_omega[2] * dir > 0.0f && c->wheel_omega[3] * dir > 0.0f;
                if (ground) {
                    c->f_rear_ground_us += dt_us;
                    if (c->f_rear_ground_us >= 150000u) {
                        c->f_rear_engaged = true;
                        c->f_rear_blend = 0.0f;
                        for (unsigned i = 2; i < 4; ++i)
                            c->f_rear_meas_rpm[i] = c->wheel_omega[i] * (60.0f / (2.0f * 3.14159265f)) * CM_MECANUM_GEAR;
                    }
                } else if (c->f_rear_ground_us > dt_us) c->f_rear_ground_us -= dt_us;
                else c->f_rear_ground_us = 0u;
            } else {
                c->wheel_mask_cmd = 0x0Fu;
                c->f_rear_blend = fminf(1.0f, c->f_rear_blend + dt / 0.4f);
                for (unsigned i = 2; i < 4; ++i)
                    c->wheel_rpm_cmd[i] = c->f_rear_blend * full[i] +
                                          (1.0f - c->f_rear_blend) * c->f_rear_meas_rpm[i];
            }
            break;
        }
        default:
            c->wheel_mode = CM_WHEEL_HOLD;
            break;
        }
#else
        /* P0爬坡阶段权限：
         * A：四轮低速接近（permit）；回水平需G单独授权且permit；腿不手动
         * B：仅W+空格履带正向先爬（pitch降速系数/yaw差速），后腿保持参考不自动/不手动
         * C：W+空格履带继续；后腿自动pitch/roll外环仅W推进时，R/F手动优先；无W冻结自动腿参考
         * D：四轮前进仅W授权；腿锁支撑参考
         * E：四轮HOLD；仅空格+F受控收腿（R忽略），无自动
         * F：前两轮仅W前进；腿保持收回姿态 */
        switch (c->stage) {
        case CM_STAGE_A:
            c->wheel_mode = CM_WHEEL_SPEED;
            if (permit) {
                const float vx = ax_fwd * drive_scale * CM_WHEEL_TURBO_OUTPUT_PER_RADPS;
                const float vy = ax_left * drive_scale * CM_WHEEL_TURBO_OUTPUT_PER_RADPS;
                const float yaw_left = (-ax_turn) * drive_scale * 0.5f + yaw_corr_left;
                const float wz = CM_YAW_WHEEL_SIGN * yaw_left;
                wheel_center_mix(c, vx, vy, wz, c->wheel_rpm_cmd);
            }
            break;
        case CM_STAGE_B:
        case CM_STAGE_C: {
            float fwd = permit_fwd ? ax_fwd * drive_scale : 0.0f;
            if (fwd > 0.0f && c->imu_valid && (c->outer_enable & CM_OUTER_TRK_PITCH)) {
                const float err_p = c->imu_pitch - CM_TRK_PITCH_DEAD_RAD;
                const float pr = c->imu_pitch_rate > 0.0f ? c->imu_pitch_rate : 0.0f;
                float reduce = CM_TRK_PITCH_KP * (err_p > 0.0f ? err_p : 0.0f) + CM_TRK_PITCH_KD * pr;
                reduce = clampf(reduce, 0.0f, CM_TRK_PITCH_REDUCE_MAX);
                const float prev = fwd;
                fwd *= (1.0f - reduce); /* 非负降速系数：不产生反向/无指令推进 */
                c->outer_trk_pitch_corr = fwd - prev;
            }
            float diff = 0.0f;
            if (fwd > 0.0f && c->imu_valid && c->yaw_ref_valid && (c->outer_enable & CM_OUTER_TRK_YAW)) {
                const float maxd = fminf(CM_TRK_YAW_DIFF_MAX, CM_TRK_YAW_DIFF_FRAC * fabsf(fwd));
                diff = clampf(CM_TRK_YAW_SIGN * CM_TRK_YAW_DIFF_PER_RATE * yaw_corr_left, -maxd, maxd);
                c->outer_trk_yaw_diff = diff;
            }
            trk_tgt[0] = fwd - diff;
            trk_tgt[1] = fwd + diff;
            c->wheel_mode = CM_WHEEL_OFF;
            if (c->stage == CM_STAGE_C) {
                allow_leg = permit;
                if (permit && ax_leg != 0.0f) {
                    lv = ax_leg * CM_LEG_SPEED_RADPS; /* 手动优先，不叠加自动 */
                } else if (permit_fwd && c->imu_valid) {
                    if (c->outer_enable & CM_OUTER_LEG_PITCH) {
                        float vp = CM_LEG_ATT_PITCH_KP * c->imu_pitch + CM_LEG_ATT_PITCH_KD * c->imu_pitch_rate;
                        leg_att_c = clampf(vp, -CM_LEG_ATT_RATE_MAX, CM_LEG_ATT_RATE_MAX);
                    }
                    if (c->outer_enable & CM_OUTER_LEG_ROLL) {
                        float vr = CM_LEG_ATT_ROLL_KP * c->imu_roll + CM_LEG_ATT_ROLL_KD * c->imu_roll_rate;
                        leg_att_d = clampf(vr, -CM_LEG_ATT_RATE_MAX, CM_LEG_ATT_RATE_MAX);
                    }
                }
            }
            break;
        }
        case CM_STAGE_D:
            c->wheel_mode = CM_WHEEL_SPEED;
            if (permit_fwd) {
                const float vx = ax_fwd * drive_scale * CM_WHEEL_TURBO_OUTPUT_PER_RADPS * 0.5f;
                const float vy = ax_left * drive_scale * CM_WHEEL_TURBO_OUTPUT_PER_RADPS * 0.5f;
                const float yaw_left = (-ax_turn) * drive_scale * 0.25f + yaw_corr_left * 0.5f;
                const float wz = CM_YAW_WHEEL_SIGN * yaw_left;
                wheel_center_mix(c, vx, vy, wz, c->wheel_rpm_cmd);
            }
            break;
        case CM_STAGE_E:
            c->wheel_mode = CM_WHEEL_HOLD;
            if (permit && ax_leg < 0.0f) {
                allow_leg = true;
                lv = ax_leg * CM_LEG_SPEED_RADPS; /* 仅F收腿，R忽略 */
            }
            break;
        case CM_STAGE_F:
            c->wheel_mode = CM_WHEEL_SPEED;
            if (permit_fwd) {
                const float vx = ax_fwd * drive_scale * CM_WHEEL_TURBO_OUTPUT_PER_RADPS * 0.5f;
                const float vy = ax_left * drive_scale * CM_WHEEL_TURBO_OUTPUT_PER_RADPS * 0.5f;
                const float yaw_left = (-ax_turn) * drive_scale * 0.25f + yaw_corr_left * 0.5f;
                const float wz = CM_YAW_WHEEL_SIGN * yaw_left;
                const float kk = CM_HALF_LW;
                const float vf[2] = { vx + vy + kk * wz, vx - vy - kk * wz }; /* RF, LF */
                for (unsigned i = 0; i < 2; ++i)
                    c->wheel_rpm_cmd[i] = (vf[i] / CM_WHEEL_RADIUS) * (60.0f / (2.0f * 3.14159265f)) * CM_MECANUM_GEAR;
            }
            break;
        default:
            c->wheel_mode = CM_WHEEL_HOLD;
            break;
        }
#endif
    } else {
        c->track_enable = c->leg_enable = false; c->wheel_mode = CM_WHEEL_OFF;
    }
    c->outer_leg_att_pitch = leg_att_c;
    c->outer_leg_att_roll = leg_att_d;

    if (!permit) {
        trk_tgt[0] = trk_tgt[1] = 0.0f;
        lv = 0.0f; allow_leg = false; leg_att_c = leg_att_d = 0.0f;
        c->outer_leg_att_pitch = 0.0f; c->outer_leg_att_roll = 0.0f;
        if (is_climb && (c->stage == CM_STAGE_D || c->stage == CM_STAGE_F)) {
            c->wheel_mode = CM_WHEEL_SPEED;
            for (unsigned i = 0; i < 4; ++i) c->wheel_rpm_cmd[i] = 0.0f;
        }
    }

    track_update(c, trk_tgt, now_us, dt_us, dt, true);
    if (c->fault != CM_FAULT_NONE) return;
#if defined(CM_CLIMB_CAN2_POLICY)
    const bool auto_level = false; /* A阶段保持进入时腿参考/自然停车，不回旧水平 */
#else
    const bool auto_level = (c->mode == CM_MODE_CLIMB && c->stage == CM_STAGE_A && c->a_level_authorized && permit);
#endif
    float lvL = lv + leg_att_c + leg_att_d;
    float lvR = lv + leg_att_c - leg_att_d;
    leg_update(c, lvL, lvR, allow_leg, auto_level, now_us, dt_us, dt, true);

    /* A阶段回水平完成判定（供第二次G进入B） */
    if (c->mode == CM_MODE_CLIMB && c->stage == CM_STAGE_A) {
        bool done = c->a_level_authorized && both_fb_ok(c, now_us, true);
        for (unsigned i = 0; i < 2; ++i) {
            if (fabsf(c->leg_ref[i]) > CM_A_LEVEL_REF_TOL ||
                fabsf(c->leg[i].x) > CM_A_LEVEL_X_TOL ||
                fabsf(c->leg[i].vel) > CM_A_LEVEL_VEL_TOL) done = false;
        }
        c->a_level_done = done;
    }
}
