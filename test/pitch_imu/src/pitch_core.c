#include "pitch_core.h"
#include <math.h>

#define PITCH_FB_TIMEOUT_US 50000u
#define PITCH_HB_TIMEOUT_US 250000u
#define PITCH_ANGLES_PER_REV 8192
#define PITCH_TWO_PI 6.28318530717958647692f
#define PITCH_MAX_JUMP_COUNTS 1024
#define PITCH_ZERO_FLUSH_TICKS 4u

static float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }

void pitch_core_init(PitchCore *c, bool readonly, uint32_t now_us)
{
    if (!c) return;
    for (unsigned i = 0; i < sizeof(*c); ++i) ((uint8_t *)c)[i] = 0;
    c->readonly = readonly;
    c->mode = PITCH_MODE_UNKNOWN;
    c->mode_confirmed = false;
    c->state = readonly ? PITCH_ST_READONLY : PITCH_ST_OFF;
    c->now_us = now_us;
    c->gear_ratio = 1.0f;
    c->direction = 1;
    /* 速度内环保守初值；模式未确认/未使能前不会输出。实车按步进/阶跃重新调。 */
    /* 用户反馈Pitch负载较重：速度内环初始P/力矩限幅已放大，实车先小速度步进后按响应调整。 */
    c->vel_kp = 15.0f; c->vel_ki = 20.0f; c->vel_kff = 0.0f;
    c->angle_kp = 0.0f; c->angle_kd = 0.0f; c->angle_ki = 0.0f;
    c->vel_limit = 1.0f; c->out_limit = 6000.0f; c->angle_i_limit = 0.5f;
    c->pitch_unwrapped = 0;
}

bool pitch_core_set_mode(PitchCore *c, PitchCanMode mode, bool confirmed)
{
    if (!c) return false;
    if (mode != PITCH_MODE_UNKNOWN && mode != PITCH_MODE_VOLTAGE && mode != PITCH_MODE_CURRENT) return false;
    if (!confirmed) return false;
    if (c->enabled) return false; /* 运行中禁止改模式 */
    c->mode = mode;
    c->mode_confirmed = (mode != PITCH_MODE_UNKNOWN);
    if (mode == PITCH_MODE_UNKNOWN) c->state = c->readonly ? PITCH_ST_READONLY : PITCH_ST_OFF;
    return true;
}

bool pitch_core_feedback_fresh(const PitchCore *c, uint32_t now_us)
{
    return c && c->have_pitch && (uint32_t)(now_us - c->pitch_last_us) <= PITCH_FB_TIMEOUT_US;
}

int32_t pitch_core_angle_counts(const PitchCore *c)
{
    return c ? (c->pitch_unwrapped - c->pitch_zero_counts) : 0;
}

void pitch_core_on_gm6020(PitchCore *c, uint16_t angle_raw, int16_t rpm, int16_t current_raw,
                          uint8_t temp_c, uint32_t now_us)
{
    if (!c) return;
    angle_raw &= 0x1FFFu;
    if (angle_raw >= 8192u) { c->pitch_bad++; return; }
    if (c->have_pitch) {
        int32_t delta = (int32_t)((angle_raw - (uint16_t)c->pitch_angle_raw) & 8191u);
        if (delta > 4096) delta -= 8192;
        c->pitch_unwrapped += delta;
        if (c->enabled && (delta > PITCH_MAX_JUMP_COUNTS || delta < -PITCH_MAX_JUMP_COUNTS)) {
            c->fault = PITCH_FAULT_ANGLE_JUMP;
            c->state = PITCH_ST_FAULT;
            c->enabled = false;
            c->zero_flush = true; c->zero_flush_ticks = PITCH_ZERO_FLUSH_TICKS;
            c->out_cmd = 0;
        }
    } else {
        c->pitch_unwrapped = (int32_t)angle_raw;
        c->have_pitch = true;
    }
    c->pitch_angle_raw = angle_raw;
    c->pitch_rpm_raw = rpm;
    c->pitch_current_raw = current_raw;
    c->pitch_temp_c = temp_c;
    c->pitch_last_us = now_us;
    c->pitch_frames++;
    if (c->pitch_zero_valid && c->pitch_zero_raw_valid) {
        int32_t d = (int32_t)((angle_raw - c->pitch_zero_raw) & 8191u);
        if (d > 4096) d -= 8192;
        c->pitch_angle_rad = (float)c->direction * c->gear_ratio *
                             (float)d * PITCH_TWO_PI / (float)PITCH_ANGLES_PER_REV;
    } else {
        c->pitch_angle_rad = (float)c->direction * c->gear_ratio *
                             (float)(c->pitch_unwrapped - c->pitch_zero_counts) * PITCH_TWO_PI / (float)PITCH_ANGLES_PER_REV;
    }
    c->pitch_vel_radps = (float)c->direction * c->gear_ratio * (float)rpm * PITCH_TWO_PI / 60.0f;
}

void pitch_core_on_lock(PitchCore *c, uint16_t angle_raw, int16_t rpm, int16_t current_raw,
                        uint8_t temp_c, uint32_t now_us)
{
    if (!c) return;
    c->have_lock = true; c->lock_angle_raw = (int16_t)angle_raw; c->lock_rpm_raw = rpm;
    c->lock_current_raw = current_raw; c->lock_temp_c = temp_c; c->lock_last_us = now_us;
    c->lock_frames++;
}

bool pitch_core_capture_zero(PitchCore *c, uint32_t now_us)
{
    if (!c || !pitch_core_feedback_fresh(c, now_us)) return false;
    if (fabsf(c->pitch_vel_radps) > 0.05f) return false;
    c->pitch_zero_counts = c->pitch_unwrapped;
    c->pitch_zero_raw = c->pitch_angle_raw;
    c->pitch_zero_raw_valid = true;
    c->pitch_zero_valid = true;
    c->pitch_angle_rad = 0.0f;
    return true;
}

bool pitch_core_record_limit(PitchCore *c, bool high, uint32_t now_us)
{
    if (!c || !pitch_core_feedback_fresh(c, now_us)) return false;
    if (high) { c->angle_max_rad = c->pitch_angle_rad; c->high_recorded = true; }
    else { c->angle_min_rad = c->pitch_angle_rad; c->low_recorded = true; }
    c->limits_valid = c->low_recorded && c->high_recorded && (c->angle_max_rad > c->angle_min_rad);
    return true;
}

bool pitch_core_set_direction(PitchCore *c, int8_t dir)
{
    if (!c || (dir != 1 && dir != -1)) return false;
    if (c->enabled) return false;
    c->direction = dir;
    /* 方向改变后已记录的零位/上下限位失效，需重新标定 */
    c->pitch_zero_valid = false; c->pitch_zero_raw_valid = false;
    c->limits_valid = false; c->low_recorded = false; c->high_recorded = false;
    c->pitch_angle_rad = (float)c->direction * c->gear_ratio *
                         (float)(c->pitch_unwrapped - c->pitch_zero_counts) * PITCH_TWO_PI / (float)PITCH_ANGLES_PER_REV;
    c->pitch_vel_radps = (float)c->direction * c->gear_ratio * (float)c->pitch_rpm_raw * PITCH_TWO_PI / 60.0f;
    return true;
}

bool pitch_core_set_limits_rad(PitchCore *c, float low_rad, float high_rad)
{
    if (!c || !isfinite(low_rad) || !isfinite(high_rad) || !(high_rad > low_rad)) return false;
    if (c->enabled) return false;
    c->angle_min_rad = low_rad; c->angle_max_rad = high_rad;
    c->low_recorded = true; c->high_recorded = true; c->limits_valid = true;
    return true;
}

bool pitch_core_set_velocity_open(PitchCore *c, bool open, float default_target_radps)
{
    if (!c) return false;
    if (c->enabled) return false;
    c->velocity_open_mode = open;
    c->target_vel_radps = isfinite(default_target_radps) ? default_target_radps : 0.0f;
    return true;
}

bool pitch_core_set_velocity_target(PitchCore *c, float radps)
{
    if (!c || !isfinite(radps)) return false;
    if (!c->enabled || !c->velocity_open_mode) return false;
    c->target_vel_radps = radps;
    return true;
}

void pitch_core_export_cal(const PitchCore *c, PitchCal *cal)
{
    if (!c || !cal) return;
    cal->direction = c->direction;
    cal->zero_valid = c->pitch_zero_valid ? 1u : 0u;
    cal->zero_raw_valid = c->pitch_zero_raw_valid ? 1u : 0u;
    cal->zero_raw = c->pitch_zero_raw;
    cal->low_recorded = c->low_recorded ? 1u : 0u;
    cal->high_recorded = c->high_recorded ? 1u : 0u;
    cal->limits_valid = c->limits_valid ? 1u : 0u;
    cal->angle_min_rad = c->angle_min_rad;
    cal->angle_max_rad = c->angle_max_rad;
}

void pitch_core_restore_cal(PitchCore *c, const PitchCal *cal)
{
    if (!c || !cal) return;
    c->direction = (cal->direction == -1) ? -1 : 1;
    c->pitch_zero_valid = cal->zero_valid != 0u;
    c->pitch_zero_raw_valid = cal->zero_raw_valid != 0u;
    c->pitch_zero_raw = cal->zero_raw & 8191u;
    c->low_recorded = cal->low_recorded != 0u;
    c->high_recorded = cal->high_recorded != 0u;
    c->limits_valid = cal->limits_valid != 0u;
    c->angle_min_rad = cal->angle_min_rad;
    c->angle_max_rad = cal->angle_max_rad;
}

void pitch_core_heartbeat(PitchCore *c, uint32_t hb_seq, uint32_t now_us)
{
    if (!c) return;
    if (!c->hb_seen || hb_seq != c->last_hb_seq) {
        c->last_hb_seq = hb_seq; c->last_hb_us = now_us; c->hb_seen = true;
    }
}

static void fault_latch(PitchCore *c, uint32_t fault, uint32_t now_us)
{
    c->fault = fault;
    c->state = PITCH_ST_FAULT;
    c->enabled = false;
    c->out_cmd = 0;
    c->zero_flush = true; c->zero_flush_ticks = PITCH_ZERO_FLUSH_TICKS;
    c->now_us = now_us;
}

bool pitch_core_enable(PitchCore *c, uint32_t now_us)
{
    if (!c || c->readonly) return false;
    if (c->state == PITCH_ST_FAULT) return false;
    if (!c->mode_confirmed || c->mode == PITCH_MODE_UNKNOWN) return false;
    if (!pitch_core_feedback_fresh(c, now_us)) return false;
    if (!c->hb_seen || (uint32_t)(now_us - c->last_hb_us) > PITCH_HB_TIMEOUT_US) return false;
    if (c->pitch_temp_c >= 80u) { fault_latch(c, PITCH_FAULT_TEMP, now_us); return false; }
    if (c->pitch_zero_valid && c->limits_valid) {
        if (c->pitch_angle_rad < c->angle_min_rad || c->pitch_angle_rad > c->angle_max_rad) return false;
    }
    c->enabled = true;
    c->state = PITCH_ST_ARMED;
    c->hb_lost_latched = false;
    c->vel_integral = 0.0f;
    c->angle_integral = 0.0f;
    c->vel_ref_radps = 0.0f;
    c->target_vel_radps = 0.0f;
    c->target_angle_rad = c->pitch_angle_rad;
    c->out_cmd = 0;
    c->now_us = now_us;
    return true;
}

void pitch_core_disable(PitchCore *c, uint32_t now_us)
{
    if (!c) return;
    if (c->state != PITCH_ST_FAULT) c->state = c->readonly ? PITCH_ST_READONLY : PITCH_ST_OFF;
    c->enabled = false;
    c->out_cmd = 0;
    c->vel_ref_radps = 0.0f;
    c->zero_flush = true; c->zero_flush_ticks = PITCH_ZERO_FLUSH_TICKS;
    c->now_us = now_us;
}

void pitch_core_estop(PitchCore *c, uint32_t now_us)
{
    fault_latch(c, PITCH_FAULT_ESTOP, now_us);
}

void pitch_core_reset_fault(PitchCore *c, uint32_t now_us)
{
    if (!c || c->state != PITCH_ST_FAULT) return;
    if (c->fault != PITCH_FAULT_ESTOP && c->fault != PITCH_FAULT_TEMP && c->fault != PITCH_FAULT_FEEDBACK &&
        c->fault != PITCH_FAULT_ANGLE_JUMP && c->fault != PITCH_FAULT_OVERSPEED && c->fault != PITCH_FAULT_LIMIT)
        return;
    /* 允许用户确认后清故障，但保持失能，必须重新enable */
    c->fault = PITCH_FAULT_NONE;
    c->enabled = false;
    c->state = c->readonly ? PITCH_ST_READONLY : PITCH_ST_OFF;
    c->out_cmd = 0;
    c->vel_integral = 0.0f; c->angle_integral = 0.0f;
    c->now_us = now_us;
}

bool pitch_core_set_target(PitchCore *c, float angle_rad)
{
    if (!c || !isfinite(angle_rad)) return false;
    if (!c->enabled) return false;
    if (c->limits_valid) {
        if (angle_rad < c->angle_min_rad || angle_rad > c->angle_max_rad) return false;
    }
    c->target_angle_rad = angle_rad;
    return true;
}

void pitch_core_tick(PitchCore *c, uint32_t now_us, uint32_t dt_us)
{
    if (!c) return;
    const float dt = (float)dt_us * 1e-6f;
    c->now_us = now_us;
    if (c->state == PITCH_ST_FAULT) { c->out_cmd = 0; return; }
    if (c->readonly) { c->enabled = false; c->out_cmd = 0; return; }
    if (c->zero_flush && c->zero_flush_ticks) { c->zero_flush_ticks--; if (!c->zero_flush_ticks) c->zero_flush = false; }

    if (c->hb_seen && (uint32_t)(now_us - c->last_hb_us) > PITCH_HB_TIMEOUT_US) {
        if (c->enabled || c->state == PITCH_ST_ARMED) {
            c->hb_lost_latched = true;
            c->enabled = false;
            c->state = PITCH_ST_OFF;
            c->out_cmd = 0;
            c->zero_flush = true; c->zero_flush_ticks = PITCH_ZERO_FLUSH_TICKS;
        }
    }
    if (!c->enabled) { c->out_cmd = 0; return; }
    if (c->pitch_temp_c >= 80u) { fault_latch(c, PITCH_FAULT_TEMP, now_us); return; }
    if (!pitch_core_feedback_fresh(c, now_us)) { fault_latch(c, PITCH_FAULT_FEEDBACK, now_us); return; }
    if (fabsf(c->pitch_vel_radps) > c->vel_limit * 2.0f + 2.0f) { fault_latch(c, PITCH_FAULT_OVERSPEED, now_us); return; }
    if (c->limits_valid && (c->pitch_angle_rad < c->angle_min_rad || c->pitch_angle_rad > c->angle_max_rad))
        { fault_latch(c, PITCH_FAULT_LIMIT, now_us); return; }

    float vref;
    if (c->velocity_open_mode) {
        vref = clampf(c->target_vel_radps, -c->vel_limit, c->vel_limit);
        c->angle_integral = 0.0f;
    } else {
        const float err_ang = c->target_angle_rad - c->pitch_angle_rad;
        c->angle_integral = clampf(c->angle_integral + c->angle_ki * err_ang * dt, -c->angle_i_limit, c->angle_i_limit);
        vref = c->angle_kp * err_ang + c->angle_integral - c->angle_kd * c->pitch_vel_radps;
        vref = clampf(vref, -c->vel_limit, c->vel_limit);
    }
    c->vel_ref_radps = vref;

    const float err_v = vref - c->pitch_vel_radps;
    const float lim = c->out_limit > 0.0f ? c->out_limit : 0.0f;
    if (lim <= 0.0f) { c->out_cmd = 0; return; }
    float integ = clampf(c->vel_integral + c->vel_ki * err_v * dt, -lim, lim);
    const float ff = c->vel_kff * vref;
    const float kp_term = c->vel_kp * err_v;
    float u = ff + kp_term + integ;
    if (u > lim) { integ = clampf(lim - ff - kp_term, -lim, lim); u = lim; }
    else if (u < -lim) { integ = clampf(-lim - ff - kp_term, -lim, lim); u = -lim; }
    c->vel_integral = integ;
    if (u > 32767.0f) u = 32767.0f;
    if (u < -32767.0f) u = -32767.0f;
    c->out_cmd = (int16_t)lroundf(u);
}

bool pitch_core_should_send_zero(const PitchCore *c)
{
    return c && c->zero_flush && c->zero_flush_ticks > 0u;
}
