#include "td_core.h"
#include <math.h>
#include <string.h>

static const float k_speed[TD_SPEED_COUNT] = {0.20f, 0.45f, 0.75f, 1.0f, 1.5f, 2.0f, 3.0f};
static const float k_sign[TD_AXES] = {TD_SIGN_L, TD_SIGN_R};

static float clampf(float v, float lo, float hi)
{
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}
float td_raw_pos_to_rad(uint16_t raw) { return ((2.0f * (float)raw / 65535.0f) - 1.0f) * TD_PMAX_RAD; }
float td_raw_vel_to_radps(uint16_t raw) { return ((2.0f * (float)raw / 4095.0f) - 1.0f) * TD_VMAX_RADPS; }
float td_raw_tq_to_nm(uint16_t raw) { return ((2.0f * (float)raw / 4095.0f) - 1.0f) * TD_TMAX_NM; }
float td_quantize_torque_nm(float tq_nm)
{
    const float tn = clampf(tq_nm / TD_TMAX_NM, -1.0f, 1.0f);
    const uint32_t raw = (uint32_t)((tn + 1.0f) * 0.5f * 4095.0f + 0.5f) & 0xfffu;
    return ((2.0f * (float)raw / 4095.0f) - 1.0f) * TD_TMAX_NM;
}
float td_speed_tier(uint8_t idx) { return idx < TD_SPEED_COUNT ? k_speed[idx] : k_speed[0]; }
bool td_active(const TdCore *c)
{
    return c->state == TD_ST_PRECHECK || c->state == TD_ST_ENABLE || c->state == TD_ST_RUN ||
           c->state == TD_ST_STOPPING || c->state == TD_ST_DISABLING;
}
const char *td_state_name(uint8_t st)
{
    static const char *const n[] = {"IDLE","PRECHECK","ENABLE","RUN","STOPPING","DISABLING","DONE","FAULT"};
    return st <= TD_ST_FAULT ? n[st] : "?";
}
const char *td_fault_name(uint8_t f)
{
    static const char *const n[] = {"NONE","FEEDBACK","TEMP","TORQUE","SPEED","STALL",
                                    "SYNC","ESTOP","STATUS","DISABLE","CONFIG"};
    return f <= TD_FAULT_CONFIG ? n[f] : "?";
}
const char *td_end_name(uint8_t e)
{
    static const char *const n[] = {"NONE","STOPPED","SYNC","FAULT"};
    return e <= TD_END_FAULT ? n[e] : "?";
}

void td_init(TdCore *c)
{
    memset(c, 0, sizeof *c);
    c->side_mask = TD_SIDE_BOTH;
    c->dir = 1;
    c->speed_idx = TD_SPEED_DEFAULT_IDX;
    c->speed_tier = td_speed_tier(c->speed_idx);
    c->torque_limit_nm = TD_TORQUE_DEFAULT_NM;
    c->kp[0] = TD_KP_L_DEFAULT; c->kp[1] = TD_KP_R_DEFAULT;
    c->ki[0] = TD_KI_L_DEFAULT; c->ki[1] = TD_KI_R_DEFAULT;
    c->ff_nm[0] = TD_FF_L_DEFAULT; c->ff_nm[1] = TD_FF_R_DEFAULT;
    c->ff_low_nm[0] = TD_FF_LOW_L_DEFAULT; c->ff_low_nm[1] = TD_FF_LOW_R_DEFAULT;
    c->state = TD_ST_IDLE;
    for (unsigned i = 0; i < TD_AXES; ++i) c->track[i].odom_valid = true;
}
static bool editable(const TdCore *c) { return c->state == TD_ST_IDLE || c->state == TD_ST_DONE; }
bool td_set_side_mask(TdCore *c, uint8_t mask)
{
    if (!editable(c) || (mask & ~3u) || mask == 0u) return false;
    c->side_mask = mask; return true;
}
bool td_set_dir(TdCore *c, int8_t dir)
{
    if (!editable(c) || (dir != 1 && dir != -1)) return false;
    c->dir = dir; return true;
}
bool td_set_speed_idx(TdCore *c, uint8_t idx)
{
    if (!editable(c) || idx >= TD_SPEED_COUNT) return false;
    c->speed_idx = idx; c->speed_tier = td_speed_tier(idx); return true;
}
bool td_set_torque_limit(TdCore *c, float nm)
{
    if (!editable(c)) return false;
    if (!(nm >= TD_TORQUE_MIN_NM - 1e-6f && nm <= TD_TORQUE_MAX_NM + 1e-6f)) return false;
    c->torque_limit_nm = nm; return true;
}
bool td_torque_step(TdCore *c, int8_t up_down)
{
    if (!editable(c)) return false;
    float v = c->torque_limit_nm + (up_down > 0 ? TD_TORQUE_STEP_NM : -TD_TORQUE_STEP_NM);
    v = clampf(v, TD_TORQUE_MIN_NM, TD_TORQUE_MAX_NM);
    c->torque_limit_nm = v; return true;
}
bool td_set_gains_side(TdCore *c, uint8_t side, float kp, float ki, float ff_nm)
{
    if (!editable(c) || side >= TD_AXES) return false;
    if (!(kp >= 0.0f && kp <= TD_KP_MAX) || !(ki >= 0.0f && ki <= TD_KI_MAX) ||
        !(ff_nm >= 0.0f && ff_nm <= TD_FF_MAX)) return false;
    c->kp[side] = kp; c->ki[side] = ki; c->ff_nm[side] = ff_nm;
    return true;
}
bool td_start(TdCore *c, uint32_t now_us)
{
    if (c->state != TD_ST_IDLE && c->state != TD_ST_DONE) return false;
    if (c->side_mask == 0u || (c->side_mask & ~3u)) return false;
    c->fault = TD_FAULT_NONE; c->end_reason = TD_END_NONE;
    c->state = TD_ST_PRECHECK; c->state_us = now_us; c->last_tick_us = now_us;
    c->disable_mask = c->disable_sent_mask = c->disabled_ack_mask = 0;
    c->sync_active = false; c->overspeed_derate = false;
    c->sync_diff_us = c->sync_fail_us = c->sync_rel_us = 0;
    c->stop_settle_us = 0;
    for (unsigned i = 0; i < TD_AXES; ++i) {
        TdTrack *t = &c->track[i];
        t->valid = false; t->prev_valid = false; t->odom_valid = true; t->theta_motor = 0.0f;
        c->omega_ref[i] = 0.0f; c->torque_cmd[i] = 0.0f; c->torque_state[i] = 0.0f; c->integral[i] = 0.0f;
        c->stall_us[i] = c->tol_over_us[i] = 0;
        c->over_low_us[i] = c->over_high_us[i] = 0;
        c->sync_lp[i] = 0.0f;
        c->disable_sent_at[i] = 0;
    }
    return true;
}
void td_on_enabled(TdCore *c, uint32_t now_us)
{
    if (c->state != TD_ST_ENABLE) return;
    c->state = TD_ST_RUN; c->state_us = now_us;
    c->sync_active = false; c->overspeed_derate = false;
    for (unsigned i = 0; i < TD_AXES; ++i) {
        c->integral[i] = 0.0f; c->torque_cmd[i] = 0.0f; c->torque_state[i] = 0.0f;
        c->sync_lp[i] = c->track[i].omega_filt;
    }
    c->sync_diff_us = c->sync_fail_us = c->sync_rel_us = 0;
    c->sync_active = false;
}
void td_feedback(TdCore *c, uint8_t side, uint16_t pos_raw, uint16_t vel_raw, uint16_t tq_raw,
                 uint8_t status, uint8_t temp_mos, uint8_t temp_rotor,
                 uint32_t rx_us, uint32_t now_us)
{
    (void)now_us;
    if (side >= TD_AXES) return;
    TdTrack *t = &c->track[side];
    const float pos = td_raw_pos_to_rad(pos_raw);
    if (t->prev_valid) {
        const uint32_t gap = rx_us - t->last_fb_us;
        const float delta = pos - t->prev_pos;
        const float max_d = TD_VMAX_RADPS * ((float)gap * 1e-6f) + 0.05f;
        if (gap == 0u || gap > 200000u || fabsf(delta) > max_d) t->odom_valid = false; /* 未选侧100ms轮询不误判；>200ms/跳变仍失效 */
        else if (t->odom_valid) t->theta_motor += k_sign[side] * delta;
    }
    t->prev_pos = pos; t->prev_valid = true;
    t->pos_raw = pos_raw; t->vel_raw = vel_raw; t->tq_raw = tq_raw;
    t->pos_rad = pos;
    t->omega = k_sign[side] * td_raw_vel_to_radps(vel_raw);
    if (!t->valid) t->omega_filt = t->omega;
    else t->omega_filt += TD_VEL_FILTER_ALPHA * (t->omega - t->omega_filt);
    t->torque_fb = k_sign[side] * td_raw_tq_to_nm(tq_raw);
    t->status = status; t->tmos = temp_mos; t->trotor = temp_rotor;
    t->valid = true; t->last_fb_us = rx_us;
    if ((c->state == TD_ST_DISABLING || c->state == TD_ST_FAULT) &&
        (c->disable_mask & (1u << side)) && (c->disable_sent_mask & (1u << side)) &&
        c->disable_sent_at[side] != 0u && status == 0u &&
        (int32_t)(rx_us - c->disable_sent_at[side]) >= 0) {
        c->disabled_ack_mask |= (uint8_t)(1u << side);
    }
}
void td_set_disable_sent(TdCore *c, uint8_t mask, uint32_t now_us)
{
    mask &= 3u;
    for (unsigned i = 0; i < TD_AXES; ++i)
        if ((mask & (1u << i)) && !(c->disable_sent_mask & (1u << i)))
            c->disable_sent_at[i] = now_us ? now_us : 1u;
    c->disable_sent_mask |= mask;
}
void td_request_stop(TdCore *c, uint32_t now_us)
{
    if (c->state == TD_ST_RUN) {
        c->state = TD_ST_STOPPING; c->state_us = now_us; c->end_reason = TD_END_STOPPED;
        c->stop_settle_us = 0; c->sync_active = false;
    } else if (c->state == TD_ST_PRECHECK) {
        c->state = TD_ST_IDLE; c->state_us = now_us; c->end_reason = TD_END_STOPPED;
        c->torque_cmd[0] = c->torque_cmd[1] = 0.0f;
    } else if (c->state == TD_ST_ENABLE || c->state == TD_ST_STOPPING) {
        if (c->state == TD_ST_ENABLE) {
            c->state = TD_ST_DISABLING; c->state_us = now_us; c->end_reason = TD_END_STOPPED;
            c->disable_mask = c->side_mask; c->disable_sent_mask = 0; c->disabled_ack_mask = 0;
            for (unsigned i = 0; i < TD_AXES; ++i) c->disable_sent_at[i] = 0;
        }
    }
}
void td_request_estop(TdCore *c, uint32_t now_us)
{
    if (c->state == TD_ST_FAULT) return;
    c->state = TD_ST_FAULT; c->fault = TD_FAULT_ESTOP; c->end_reason = TD_END_FAULT;
    c->state_us = now_us;
    c->disable_mask = c->side_mask; c->disable_sent_mask = 0; c->disabled_ack_mask = 0;
    for (unsigned i = 0; i < TD_AXES; ++i) {
        c->torque_cmd[i] = 0.0f; c->torque_state[i] = 0.0f; c->omega_ref[i] = 0.0f; c->integral[i] = 0.0f;
        c->disable_sent_at[i] = 0;
    }
}
bool td_reset(TdCore *c, uint32_t now_us)
{
    if (c->state != TD_ST_FAULT && c->state != TD_ST_DONE) return false;
    c->state = TD_ST_IDLE; c->fault = TD_FAULT_NONE; c->end_reason = TD_END_NONE;
    c->state_us = now_us;
    c->disable_mask = c->disable_sent_mask = c->disabled_ack_mask = 0;
    for (unsigned i = 0; i < TD_AXES; ++i) {
        c->torque_cmd[i] = 0.0f; c->torque_state[i] = 0.0f; c->omega_ref[i] = 0.0f; c->integral[i] = 0.0f;
        c->disable_sent_at[i] = 0;
    }
    return true;
}
void td_set_attitude(TdCore *c, bool valid, float roll_rad, float pitch_rad)
{ c->attitude_valid = valid; c->roll_rad = roll_rad; c->pitch_rad = pitch_rad; }

static void set_fault(TdCore *c, uint8_t fault, uint32_t now_us)
{
    c->state = TD_ST_FAULT; c->fault = fault; c->end_reason = TD_END_FAULT; c->state_us = now_us;
    c->disable_mask = c->side_mask; c->disable_sent_mask = 0; c->disabled_ack_mask = 0;
    for (unsigned i = 0; i < TD_AXES; ++i) {
        c->torque_cmd[i] = 0.0f; c->torque_state[i] = 0.0f; c->omega_ref[i] = 0.0f; c->integral[i] = 0.0f;
        c->disable_sent_at[i] = 0;
    }
}
static void begin_stop(TdCore *c, uint8_t reason, uint32_t now_us)
{
    c->state = TD_ST_STOPPING; c->state_us = now_us; c->end_reason = reason;
    c->stop_settle_us = 0.0f; c->sync_active = false; c->overspeed_derate = false;
}

/* 选择侧的保护；返回 false 表示已置故障 */
static bool check_active(TdCore *c, uint32_t now_us, bool enabled_state)
{
    for (unsigned i = 0; i < TD_AXES; ++i) {
        const TdTrack *t = &c->track[i];
        const bool sel = (c->side_mask & (1u << i)) != 0u;
        if (t->valid && (t->tmos >= TD_TEMP_FAULT_C || t->trotor >= TD_TEMP_FAULT_C)) {
            set_fault(c, TD_FAULT_TEMP, now_us); return false;
        }
        if (!sel) {
            if (t->valid && t->status != 0u) { set_fault(c, TD_FAULT_STATUS, now_us); return false; }
            continue;
        }
        if (!t->valid || (uint32_t)(now_us - t->last_fb_us) > TD_FB_TIMEOUT_US) {
            set_fault(c, TD_FAULT_FEEDBACK, now_us); return false;
        }
        if (!enabled_state) {
            if (!(t->status == 0u || t->status == 13u)) { set_fault(c, TD_FAULT_STATUS, now_us); return false; }
        } else if (c->state == TD_ST_RUN && (uint32_t)(now_us - c->state_us) < TD_ENABLE_GRACE_US) {
            if (!(t->status == 1u || t->status == 0u || t->status == 13u)) { set_fault(c, TD_FAULT_STATUS, now_us); return false; }
        } else if (t->status != 1u) {
            set_fault(c, TD_FAULT_STATUS, now_us); return false;
        }
    }
    return true;
}

static void compute_side(TdCore *c, unsigned i, float dt)
{
    TdTrack *t = &c->track[i];
    const float limit = c->torque_limit_nm;
    const float err = c->omega_ref[i] - t->omega_filt;
    const float kp = c->kp[i], ki = c->ki[i];
    float ff_nm = c->ff_nm[i];
    const float aref = fabsf(c->omega_ref[i]);
    /* 低速段附加静摩擦前馈：|ref| 0.6→1.2 rad/s 线性衰减到0 */
    if (aref < TD_LOW_FF_REF_ZERO) {
        const float fref = clampf((TD_LOW_FF_REF_ZERO - aref) / (TD_LOW_FF_REF_ZERO - TD_LOW_FF_REF_FULL), 0.0f, 1.0f);
        const float avel = fabsf(t->omega_filt);
        const float fvel = clampf((TD_LOW_FF_VEL_ZERO - avel) / (TD_LOW_FF_VEL_ZERO - TD_LOW_FF_VEL_FULL), 0.0f, 1.0f);
        ff_nm += c->ff_low_nm[i] * fref * fvel;
    }
    const float ff = (aref > 0.05f) ? copysignf(ff_nm, c->omega_ref[i]) : 0.0f;
    float I = c->integral[i];
    float u = kp * err + I + ff;
    const bool sat = (u >= limit && err > 0.0f) || (u <= -limit && err < 0.0f);
    if (!sat) I = clampf(I + ki * err * dt, -limit, limit);
    c->integral[i] = I;
    float tau = clampf(kp * err + I + ff, -limit, limit);
    const float max_step = TD_TORQUE_SLEW_NMPS * dt;
    tau = clampf(tau, c->torque_state[i] - max_step, c->torque_state[i] + max_step);
    tau = clampf(tau, -limit, limit);
    c->torque_state[i] = tau;
    float q = td_quantize_torque_nm(tau);
    if (q > limit && tau > 0.0f) q = td_quantize_torque_nm(fmaxf(0.0f, limit - 0.02f));
    if (q < -limit && tau < 0.0f) q = td_quantize_torque_nm(fminf(0.0f, -limit + 0.02f));
    c->torque_cmd[i] = q;
}

static void ramp_ref(TdCore *c, unsigned i, float target, float dt)
{
    float diff = target - c->omega_ref[i];
    const float step = TD_ACCEL_RADPS2 * dt;
    if (diff > step) c->omega_ref[i] += step;
    else if (diff < -step) c->omega_ref[i] -= step;
    else c->omega_ref[i] = target;
}

void td_tick(TdCore *c, uint32_t now_us)
{
    uint32_t dt_us = (uint32_t)(now_us - c->last_tick_us);
    if (dt_us > 20000u) dt_us = 20000u;
    c->last_tick_us = now_us;
    const float dt = (float)dt_us * 1e-6f;
    c->ticks++;

    switch (c->state) {
    case TD_ST_IDLE:
    case TD_ST_DONE:
        c->torque_cmd[0] = c->torque_cmd[1] = 0.0f;
        c->torque_state[0] = c->torque_state[1] = 0.0f;
        return;
    case TD_ST_FAULT:
        c->torque_cmd[0] = c->torque_cmd[1] = 0.0f;
        c->torque_state[0] = c->torque_state[1] = 0.0f;
        return;
    case TD_ST_PRECHECK:
        if ((uint32_t)(now_us - c->state_us) > TD_PRECHECK_TIMEOUT_US) {
            set_fault(c, TD_FAULT_FEEDBACK, now_us); return;
        }
        for (unsigned i = 0; i < TD_AXES; ++i) {
            const TdTrack *t = &c->track[i];
            if (!t->valid || (uint32_t)(now_us - t->last_fb_us) > TD_FB_TIMEOUT_US) return; /* wait */
            if (t->tmos >= TD_TEMP_FAULT_C || t->trotor >= TD_TEMP_FAULT_C) {
                set_fault(c, TD_FAULT_TEMP, now_us); return;
            }
            const bool sel = (c->side_mask & (1u << i)) != 0u;
            if (sel) {
                if (!(t->status == 0u || t->status == 13u)) { set_fault(c, TD_FAULT_STATUS, now_us); return; }
            } else if (t->status != 0u) { set_fault(c, TD_FAULT_STATUS, now_us); return; }
        }
        c->state = TD_ST_ENABLE; c->state_us = now_us;
        return;
    case TD_ST_ENABLE:
        c->torque_cmd[0] = c->torque_cmd[1] = 0.0f;
        c->torque_state[0] = c->torque_state[1] = 0.0f;
        if ((uint32_t)(now_us - c->state_us) > TD_ENABLE_TIMEOUT_US) {
            set_fault(c, TD_FAULT_FEEDBACK, now_us); return;
        }
        for (unsigned i = 0; i < TD_AXES; ++i) {
            const TdTrack *t = &c->track[i];
            if (t->tmos >= TD_TEMP_FAULT_C || t->trotor >= TD_TEMP_FAULT_C) {
                set_fault(c, TD_FAULT_TEMP, now_us); return;
            }
        }
        return;
    case TD_ST_RUN: {
        if (!check_active(c, now_us, true)) return;
        const float base = (float)c->dir * c->speed_tier;
        const bool both = c->side_mask == TD_SIDE_BOTH;
        /* 保护：反馈力矩越限/超速/堵转 + 双侧同步 */
        bool any_derate = false;
        for (unsigned i = 0; i < TD_AXES; ++i) {
            if (!(c->side_mask & (1u << i))) continue;
            const TdTrack *t = &c->track[i];
            if (fabsf(t->torque_fb) > c->torque_limit_nm + TD_TORQUE_FB_MARGIN_NM) {
                c->tol_over_us[i] += dt_us;
                if (c->tol_over_us[i] >= TD_TORQUE_FB_TIME_US) { set_fault(c, TD_FAULT_TORQUE, now_us); return; }
            } else c->tol_over_us[i] = 0;
            const float aref = fabsf(c->omega_ref[i]);
            const float aw = fabsf(t->omega);
            if (aw > TD_OVER_LOW_FACTOR * aref + TD_OVER_LOW_MARGIN) {
                c->over_low_us[i] += dt_us;
                if (c->over_low_us[i] >= TD_OVER_LOW_TIME_US) any_derate = true;
            } else c->over_low_us[i] = 0;
            if (aw > TD_OVER_HIGH_FACTOR * aref + TD_OVER_HIGH_MARGIN) {
                c->over_high_us[i] += dt_us;
                if (c->over_high_us[i] >= TD_OVER_HIGH_TIME_US) { set_fault(c, TD_FAULT_SPEED, now_us); return; }
            } else c->over_high_us[i] = 0;
            if (aref > 0.05f && aw < TD_STALL_VEL_RADPS &&
                fabsf(c->torque_cmd[i]) >= TD_SAT_FRAC * c->torque_limit_nm) {
                c->stall_us[i] += dt_us;
                if (c->stall_us[i] >= TD_STALL_TIME_US) { set_fault(c, TD_FAULT_STALL, now_us); return; }
            } else c->stall_us[i] = 0;
        }
        c->overspeed_derate = any_derate;
        /* 同步用低通角速度（同步策略：滤波差+累计角差；持续差异→降低领先侧目标，明显不收敛→停止） */
        const float sync_a = dt / (TD_SYNC_LP_TAU_S + dt);
        for (unsigned i = 0; i < TD_AXES; ++i)
            c->sync_lp[i] += sync_a * (c->track[i].omega - c->sync_lp[i]);
        float tgt[TD_AXES] = {0.0f, 0.0f};
        for (unsigned i = 0; i < TD_AXES; ++i)
            if (c->side_mask & (1u << i)) tgt[i] = base;
        if (both) {
            const float babs = fabsf(base);
            const bool odom_ok = c->track[0].odom_valid && c->track[1].odom_valid;
            const float adv0 = (float)c->dir * c->sync_lp[0];
            const float adv1 = (float)c->dir * c->sync_lp[1];
            const float diff_adv = adv0 - adv1; /* 正=side0领先 */
            const float dth = (float)c->dir * (c->track[0].theta_motor - c->track[1].theta_motor);
            const bool over = fabsf(diff_adv) > TD_SYNC_DIFF_FRAC * babs ||
                              (odom_ok && fabsf(dth) > TD_SYNC_ODOM_RAD);
            if (over) {
                c->sync_diff_us += dt_us;
                if (c->sync_diff_us >= TD_SYNC_TIME_US) c->sync_active = true;
            } else if (c->sync_diff_us > 4u * dt_us) c->sync_diff_us -= 4u * dt_us;
            else c->sync_diff_us = 0;
            if (c->sync_active) {
                const bool released = fabsf(diff_adv) < TD_SYNC_RELEASE_FRAC * babs &&
                                      (!odom_ok || fabsf(dth) < 0.5f * TD_SYNC_ODOM_RAD);
                if (released) {
                    c->sync_rel_us += dt_us;
                    if (c->sync_rel_us >= TD_SYNC_RELEASE_US) {
                        c->sync_active = false; c->sync_rel_us = 0; c->sync_diff_us = 0; c->sync_fail_us = 0;
                    }
                } else c->sync_rel_us = 0;
                const bool severe = fabsf(diff_adv) > TD_SYNC_FAIL_FRAC * babs ||
                                    (odom_ok && fabsf(dth) > TD_SYNC_ODOM_FAIL_RAD);
                if (severe) {
                    c->sync_fail_us += dt_us;
                    if (c->sync_fail_us >= TD_SYNC_FAIL_US) { begin_stop(c, TD_END_SYNC, now_us); return; }
                } else if (c->sync_fail_us > 2u * dt_us) c->sync_fail_us -= 2u * dt_us;
                else c->sync_fail_us = 0;
                /* 优先减小领先侧目标：按滤波差的比例削减（最多削减至目标的一半），避免落后侧继续被推 */
                const unsigned lead = (diff_adv >= 0.0f) ? 0u : 1u;
                float cut = fminf(0.6f * babs, 1.5f * fabsf(diff_adv));
                if (odom_ok && fabsf(dth) > TD_SYNC_ODOM_RAD && fabsf(diff_adv) < 0.1f * babs)
                    cut = fmaxf(cut, 0.1f * babs);
                if (cut > 0.0f) tgt[lead] = base - copysignf(cut, base);
            } else c->sync_fail_us = 0;
        } else { c->sync_active = false; c->sync_diff_us = 0; c->sync_fail_us = 0; c->sync_rel_us = 0; }
        if (c->overspeed_derate) for (unsigned i = 0; i < TD_AXES; ++i) tgt[i] *= 0.5f;
        for (unsigned i = 0; i < TD_AXES; ++i) {
            if (c->side_mask & (1u << i)) ramp_ref(c, i, tgt[i], dt);
            else { c->omega_ref[i] = 0.0f; c->torque_cmd[i] = 0.0f; c->integral[i] = 0.0f; }
        }
        for (unsigned i = 0; i < TD_AXES; ++i)
            if (c->side_mask & (1u << i)) compute_side(c, i, dt);
        return;
    }
    case TD_ST_STOPPING: {
        if (!check_active(c, now_us, true)) return;
        for (unsigned i = 0; i < TD_AXES; ++i) {
            if (c->side_mask & (1u << i)) {
                ramp_ref(c, i, 0.0f, dt);
                compute_side(c, i, dt);
            } else { c->torque_cmd[i] = 0.0f; c->omega_ref[i] = 0.0f; c->integral[i] = 0.0f; }
        }
        bool stopped = true;
        for (unsigned i = 0; i < TD_AXES; ++i) {
            if (!(c->side_mask & (1u << i))) continue;
            if (fabsf(c->omega_ref[i]) > 1e-4f || fabsf(c->track[i].omega) > TD_STOP_VEL_RADPS) stopped = false;
        }
        if (stopped) {
            c->stop_settle_us += dt_us;
            if (c->stop_settle_us >= TD_STOP_SETTLE_US) {
                c->state = TD_ST_DISABLING; c->state_us = now_us;
                c->disable_mask = c->side_mask; c->disable_sent_mask = 0; c->disabled_ack_mask = 0;
                for (unsigned i = 0; i < TD_AXES; ++i) {
                    c->disable_sent_at[i] = 0; c->torque_cmd[i] = 0.0f; c->torque_state[i] = 0.0f; c->integral[i] = 0.0f;
                }
            }
        } else c->stop_settle_us = 0;
        if ((uint32_t)(now_us - c->state_us) > TD_STOP_TIMEOUT_US) set_fault(c, TD_FAULT_SPEED, now_us);
        return;
    }
    case TD_ST_DISABLING:
        c->torque_cmd[0] = c->torque_cmd[1] = 0.0f;
        c->torque_state[0] = c->torque_state[1] = 0.0f;
        if ((c->disable_sent_mask & c->disable_mask) == c->disable_mask &&
            (c->disabled_ack_mask & c->disable_mask) == c->disable_mask) {
            c->state = TD_ST_DONE; c->state_us = now_us;
        } else if ((uint32_t)(now_us - c->state_us) > TD_DISABLE_TIMEOUT_US) {
            set_fault(c, TD_FAULT_DISABLE, now_us);
        }
        return;
    default:
        return;
    }
}
