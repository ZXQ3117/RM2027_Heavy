#include "mh_core.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>

#define MH_PI 3.14159265358979323846f
#define MH_RPM_PER_OMEGA (MH_GEAR_RATIO * 60.0f / (2.0f * MH_PI))
#define MH_OMEGA_PER_RPM (2.0f * MH_PI / (MH_GEAR_RATIO * 60.0f))
#define MH_MAX_RPM_BOUND 3000.0f /* 4x轮速映射最高目标约2200rpm；原1200导致高速delta越界误报CONTINUITY+钳制 */
#define MH_HIGH_CURRENT_MS 2000u
#define MH_STALL_MS 1500u
#define MH_OC_MS 100u
#define MH_TORQUE_DIFF_RAW 1400.0f
#define MH_TORQUE_DIFF_MS 1000u
#define MH_DIR_MS 400u
#define MH_DIR_RPM 60.0f
#define MH_STALL_ERR_RAD 0.050f /* HOLD静载允许饱和保持；误差>约2.9°且饱和1.5s才判堵转 */
#define MH_D_ALPHA 0.25f /* 速度环D低通（4ms拍） */
#define MH_RPM_FILTER_ALPHA 0.15f
#define MH_FF_FADE_LO_RPM 5.0f  /* TASK-033：低速前馈渐入起点，替代20rpm硬门槛跳变 */
#define MH_FF_FADE_HI_RPM 25.0f /* TASK-033：前馈渐入满值 */
#define MH_FF_ERR_FULL_RPM (-10.0f) /* 目标方向误差≥-10rpm保留满前馈 */
#define MH_FF_ERR_ZERO_RPM (-40.0f) /* 超调≥40rpm前馈降到0，避免近目标抖动 */
#define MH_INT_BACKOFF_RATE 10.0f /* TASK-033：误差与积分反向时额外回退速率(1/s)，抑制低速超调 */
#define MH_START_BOOST_RAW 200.0f /* 起步助力：实测低速且明显落后目标时附加前馈raw */
#define MH_START_BOOST_MAX_RPM 30.0f /* 实测转速达到30rpm平滑撤除起步助力 */
#define MH_START_BOOST_ERR_RPM 20.0f /* 仅当误差>20rpm(重车静摩擦起步)才助力 */

static float clampf(float v, float lo, float hi) { return v < lo ? lo : v > hi ? hi : v; }

float mh_counts_to_theta(int32_t counts, int32_t sign)
{
    return (float)sign * (float)counts * (2.0f * MH_PI) / (MH_COUNTS * MH_GEAR_RATIO);
}

void mh_fault(MhCore *c, uint32_t fault, int32_t detail)
{
    c->state = MH_ST_FAULT;
    c->fault = fault;
    c->fault_detail = detail;
    memset(c->out_current, 0, sizeof c->out_current);
    for (unsigned i = 0; i < MH_WHEELS; ++i) {
        c->w[i].integral = 0.0f;
        c->w[i].omega_ref = 0.0f;
        c->w[i].rpm_ref = 0.0f;
        c->w[i].u_phys = 0.0f;
        c->w[i].raw_cmd = 0.0f;
        c->w[i].d_filt = 0.0f;
        c->w[i].have_prev_err = false;
        c->w[i].hold_dead = false;
    }
}

void mh_init(MhCore *c)
{
    memset(c, 0, sizeof *c);
    const int32_t sg[MH_WHEELS] = {-1, +1, +1, -1};
    c->wheel_mask = 0x0Fu;
    for (unsigned i = 0; i < MH_WHEELS; ++i) {
        c->sign[i] = sg[i];
        c->w[i].last_cum = 0;
    }
    c->ktheta = 8.0f;
    c->omega_max = 0.25f;
    for (unsigned i = 0; i < MH_WHEELS; ++i) { c->kpv[i] = 3.0f; c->ki[i] = 12.0f; c->kd[i] = 0.0f; }
    c->int_limit = 700.0f;
    c->current_limit = 980.0f;
    c->deadband_in = 1.0f;
    c->deadband_out = 2.5f;
    c->slew_limit = 300.0f; /* raw current per 4ms tick */
    c->hold_offset = 0.0f;
    c->ff_raw = 300.0f; /* 起步去摩擦前馈 raw（参考 shoot START_FF_RAW） */
    c->state = MH_ST_DISABLED;
}

static bool all_fresh(const MhCore *c, uint32_t now_us)
{
    for (unsigned i = 0; i < MH_WHEELS; ++i) {
        if (!c->w[i].have_raw || !c->w[i].cont_valid) return false;
        if ((uint32_t)(now_us - c->w[i].last_fb_us) > MH_FB_TIMEOUT_US) return false;
    }
    return true;
}

bool mh_enter_hold(MhCore *c, uint32_t now_us)
{
    if (c->state == MH_ST_FAULT || c->state == MH_ST_DISABLED) {
        c->last_status = 1; return false;
    }
    if (!all_fresh(c, now_us)) { c->last_status = 1; return false; }
    /* CODEX-023/TASK-025：先停稳再捕获 HOLD；仅要求主动控制轮静止 */
    for (unsigned i = 0; i < MH_WHEELS; ++i) {
        if (c->wheel_mask & (1u << i)) {
            if (fabsf(c->w[i].omega_radps) > 0.05f) { c->last_status = 1; return false; }
        }
    }
    for (unsigned i = 0; i < MH_WHEELS; ++i) {
        MhWheel *w = &c->w[i];
        w->hold_theta_ref = w->theta_rad + c->hold_offset;
        c->hold_start_theta[i] = w->theta_rad;
        w->integral = 0.0f;
        w->omega_ref = 0.0f;
        w->rpm_ref = 0.0f;
        w->stall_us = w->high_us = w->dir_bad_us = w->oc_us = 0;
        w->in_deadband = false;
        w->d_filt = 0.0f; w->have_prev_err = false; w->hold_dead = false;
    }
    c->hold_us = 0;
    c->state = MH_ST_HOLD;
    c->last_status = 0;
    return true;
}

uint32_t mh_command(MhCore *c, uint32_t cmd, int32_t arg0, int32_t arg1, int32_t arg2,
                    int32_t arg3, uint32_t now_us)
{
    switch (cmd) {
    case MH_CMD_ARM:
        if (c->state == MH_ST_FAULT) { c->last_status = 1; return 1; }
        if (!all_fresh(c, now_us)) { c->last_status = 1; return 1; }
        c->state = MH_ST_ARMED;
        memset(c->out_current, 0, sizeof c->out_current);
        for (unsigned i = 0; i < MH_WHEELS; ++i) {
            c->w[i].integral = 0.0f;
            c->w[i].stall_us = c->w[i].high_us = c->w[i].dir_bad_us = c->w[i].oc_us = 0;
            c->w[i].in_deadband = false;
            c->w[i].d_filt = 0.0f;
            c->w[i].have_prev_err = false;
            c->w[i].rpm_filt = 0.0f;
            c->speed_rpm[i] = 0;
        }
        c->last_status = 0;
        return 0;
    case MH_CMD_DISARM:
        c->state = MH_ST_DISABLED;
        memset(c->out_current, 0, sizeof c->out_current);
        for (unsigned i = 0; i < MH_WHEELS; ++i) { c->w[i].integral = 0; c->w[i].u_phys = 0; c->w[i].raw_cmd = 0; }
        c->last_status = 0;
        return 0;
    case MH_CMD_RELEASE:
        if (c->state == MH_ST_HOLD || c->state == MH_ST_SPEED) {
            c->state = MH_ST_ARMED;
            memset(c->out_current, 0, sizeof c->out_current);
            for (unsigned i = 0; i < MH_WHEELS; ++i) { c->w[i].integral = 0; c->w[i].u_phys = 0; c->w[i].raw_cmd = 0; c->w[i].in_deadband = false; c->w[i].d_filt = 0; c->w[i].have_prev_err = false; }
            c->last_status = 0;
        } else c->last_status = 1;
        return c->last_status;
    case MH_CMD_SPEED:
        if (c->state == MH_ST_FAULT || c->state == MH_ST_DISABLED) { c->last_status = 1; return 1; }
        if (!all_fresh(c, now_us)) { c->last_status = 1; return 1; }
        c->speed_rpm[0] = arg0; c->speed_rpm[1] = arg1; c->speed_rpm[2] = arg2; c->speed_rpm[3] = arg3;
        for (unsigned i = 0; i < MH_WHEELS; ++i) {
            MhWheel *w = &c->w[i];
#if defined(CM_WALK_POLICY)
            /* TASK-033：退出HOLD/ARMED进入速度控制时清理旧位置目标、积分与微分状态；
             * 保留 out_current 以便下一次 apply_slew 仍按斜率过渡，避免电流突变。 */
            w->hold_theta_ref = 0.0f; w->hold_dead = false;
            c->hold_start_theta[i] = 0.0f;
            w->integral = 0.0f;
            w->prev_err = 0.0f;
            w->rpm_ref = 0.0f; w->e_rpm = 0.0f;
#endif
            w->in_deadband = false;
            w->d_filt = 0.0f;
            w->have_prev_err = false;
            w->stall_us = w->high_us = w->dir_bad_us = w->oc_us = 0;
        }
        c->state = MH_ST_SPEED;
        c->last_hb_us = now_us; /* 给首次心跳留出超时窗口 */
        c->hb_seen = true;
        c->last_status = 0;
        return 0;
    case MH_CMD_HOLD:
        return mh_enter_hold(c, now_us) ? 0u : 1u;
    case MH_CMD_ESTOP:
        mh_fault(c, MH_FAULT_ESTOP, 0);
        c->last_status = 0;
        return 0;
    case MH_CMD_RESET_FAULT:
        if (c->state == MH_ST_FAULT) { c->fault = 0; c->fault_detail = 0; c->state = MH_ST_DISABLED; memset(c->out_current, 0, sizeof c->out_current); }
        c->last_status = 0;
        return 0;
    case MH_CMD_SET_PARAM: {
        float v;
        memcpy(&v, &arg1, sizeof v);
        switch (arg0) {
        case MH_PARAM_KTHETA: c->ktheta = clampf(v, 0.1f, 50.0f); break;
        case MH_PARAM_OMEGA_MAX: c->omega_max = clampf(v, 0.02f, 5.0f); break;
        case MH_PARAM_KPV: for (unsigned i = 0; i < MH_WHEELS; ++i) c->kpv[i] = clampf(v, 0.0f, 50.0f); break;
        case MH_PARAM_KI: for (unsigned i = 0; i < MH_WHEELS; ++i) c->ki[i] = clampf(v, 0.0f, 200.0f); break;
        case MH_PARAM_INT_LIMIT: c->int_limit = clampf(v, 0.0f, 8000.0f); break;
        case MH_PARAM_CURRENT_LIMIT: c->current_limit = clampf(v, 0.0f, 16383.0f); break;
        case MH_PARAM_DEADBAND_IN: c->deadband_in = clampf(v, 0.0f, 100.0f); break;
        case MH_PARAM_DEADBAND_OUT: c->deadband_out = clampf(v, c->deadband_in, 200.0f); break;
        case MH_PARAM_SLEW: c->slew_limit = clampf(v, 1.0f, 16383.0f); break;
        case MH_PARAM_HOLD_OFFSET: c->hold_offset = clampf(v, -1.0f, 1.0f); break;
        case MH_PARAM_KD: for (unsigned i = 0; i < MH_WHEELS; ++i) c->kd[i] = clampf(v, 0.0f, 10.0f); break;
        case MH_PARAM_FF: c->ff_raw = clampf(v, 0.0f, 2000.0f); break;
        default: c->last_status = 1; return 1;
        }
        c->last_status = 0;
        return 0;
    }
    default:
        c->last_status = 1;
        return 1;
    }
}

void mh_feedback(MhCore *c, uint8_t wheel, uint16_t angle_raw, int16_t rpm,
                 int16_t current_raw, uint8_t temp_c, uint32_t rx_us, uint32_t now_us)
{
    (void)now_us;
    if (wheel >= MH_WHEELS) return;
    MhWheel *w = &c->w[wheel];
    c->fb_frames++;
    if (angle_raw >= MH_COUNTS) {
        c->fb_errors++;
        w->cont_valid = false;
        w->epoch_bumped = true;
        if (c->state == MH_ST_SPEED || c->state == MH_ST_HOLD)
            mh_fault(c, MH_FAULT_CONTINUITY, (int32_t)wheel);
        return;
    }
    const uint32_t prev_us = w->last_fb_us;
    const bool was_have = w->have_raw;
    int32_t delta = 0;
    bool disc = false;
    if (was_have) {
        delta = (int32_t)((angle_raw - w->raw_angle) & 8191u);
        if (delta > 4096) delta -= 8192;
        const uint32_t gap = rx_us - prev_us;
        const float rpm_bound = MH_MAX_RPM_BOUND;
        const float bound = ((float)gap * 1e-6f + 0.001f) * rpm_bound * (MH_COUNTS / 60.0f) + 32.0f;
        /* 1200rpm上界下反馈间隔>25ms可能越过半圈，最短单圈差不再唯一 -> 基准失效 */
        if (gap > MH_FB_LOST_US || gap > 25000u || gap == 0u ||
            fabsf((float)delta) > bound || abs(delta) == 4096) disc = true;
    }
    if (!was_have || disc) {
        if (was_have && disc) {
            w->epoch_bumped = true;
            w->cont_valid = false;
            if (c->state == MH_ST_SPEED || c->state == MH_ST_HOLD)
                mh_fault(c, MH_FAULT_CONTINUITY, (int32_t)wheel);
        } else {
            w->cont_valid = true;
        }
        w->cum_counts = 0;
        w->last_cum = 0;
        w->theta_rad = 0.0f;
        w->omega_radps = 0.0f;
        w->rpm_filt = 0.0f;
    } else {
        w->cum_counts += delta;
        w->theta_rad = mh_counts_to_theta(w->cum_counts, c->sign[wheel]);
        const uint32_t gap = rx_us - prev_us;
        if (gap > 0u && gap < 200000u) {
            const float dt = (float)gap * 1e-6f;
            w->omega_radps = mh_counts_to_theta(delta, c->sign[wheel]) / dt;
        }
        w->cont_valid = true;
    }
    if (!was_have) w->rpm_filt = (float)c->sign[wheel] * (float)rpm;
    else w->rpm_filt += MH_RPM_FILTER_ALPHA * ((float)c->sign[wheel] * (float)rpm - w->rpm_filt);
    w->raw_angle = angle_raw;
    w->raw_rpm = rpm;
    w->raw_current = current_raw;
    w->temp_c = temp_c;
    w->last_fb_us = rx_us;
    w->have_raw = true;
    w->last_cum = w->cum_counts;
}

static void clear_outputs(MhCore *c)
{
    memset(c->out_current, 0, sizeof c->out_current);
    for (unsigned i = 0; i < MH_WHEELS; ++i) { c->w[i].u_phys = 0; c->w[i].raw_cmd = 0; }
}

static void compute_inner(MhCore *c, unsigned i, float rpm_ref_phys, float dt, float ilim)
{
    MhWheel *w = &c->w[i];
    const float rpm_meas = w->rpm_filt;
    const float err = rpm_ref_phys - rpm_meas;
#if defined(CM_WALK_POLICY)
    /* TASK-033：参考方向反转时先回退旧积分/微分，避免反向起步拖尾 */
    if (w->rpm_ref * rpm_ref_phys < 0.0f && fabsf(rpm_ref_phys) > c->deadband_in) {
        w->integral = 0.0f;
        w->d_filt = 0.0f;
        w->have_prev_err = false;
    }
#endif
    w->rpm_ref = rpm_ref_phys;
    w->e_rpm = err;
    /* 滞回微动死区：目标/误差很小时清输出与积分，避免齿隙抖动 */
    if (w->in_deadband) {
        if (fabsf(err) > c->deadband_out) w->in_deadband = false;
    } else {
        if (fabsf(err) < c->deadband_in && fabsf(rpm_ref_phys) < c->deadband_in) w->in_deadband = true;
    }
    if (w->in_deadband) {
        w->integral = 0.0f;
        w->u_phys = 0.0f;
        w->raw_cmd = 0.0f;
        w->d_filt = 0.0f;
        w->prev_err = err;
        w->have_prev_err = true;
        return;
    }
    float d_term = 0.0f;
    if (w->have_prev_err && dt > 0.0f) {
        const float raw_d = (err - w->prev_err) / dt;
        w->d_filt += MH_D_ALPHA * (raw_d - w->d_filt);
        d_term = c->kd[i] * w->d_filt;
    }
    w->prev_err = err;
    w->have_prev_err = true;
    /* 起步/运行静摩擦前馈：TASK-033低速渐入，消除原20rpm门槛处阶跃 */
#if defined(CM_WALK_POLICY)
    float ff_mag = (fabsf(rpm_ref_phys) - MH_FF_FADE_LO_RPM) /
                   (MH_FF_FADE_HI_RPM - MH_FF_FADE_LO_RPM);
    ff_mag = clampf(ff_mag, 0.0f, 1.0f);
    /* 沿目标方向定义误差：实际已超过目标幅值时平滑撤除前馈，不再反向顶住制动；
     * 正向/反向起步未到目标及零误差仍保留满前馈以维持静摩擦补偿。 */
    const float err_dir = (rpm_ref_phys >= 0.0f) ? err : -err;
    const float ff_err_gate = clampf((err_dir - MH_FF_ERR_ZERO_RPM) /
                                     (MH_FF_ERR_FULL_RPM - MH_FF_ERR_ZERO_RPM), 0.0f, 1.0f);
    const float ff = (ff_mag > 0.0f && ff_err_gate > 0.0f) ?
                     copysignf(c->ff_raw * ff_mag * ff_err_gate, rpm_ref_phys) : 0.0f;
    /* 起步助力：参考已明显建立但实测仍低速且误差大时，附加短时前馈帮助突破静摩擦；
     * 实测>30rpm后线性撤除，不影响稳态。/ */
    float start_boost = 0.0f;
    if (fabsf(rpm_ref_phys) > MH_FF_FADE_HI_RPM &&
        fabsf(rpm_meas) < MH_START_BOOST_MAX_RPM &&
        fabsf(err) > MH_START_BOOST_ERR_RPM) {
        const float bfade = clampf((MH_START_BOOST_MAX_RPM - fabsf(rpm_meas)) /
                                   MH_START_BOOST_MAX_RPM, 0.0f, 1.0f);
        start_boost = copysignf(MH_START_BOOST_RAW * bfade, rpm_ref_phys);
    }
#else
    const float ff_thr = c->deadband_in > 20.0f ? c->deadband_in : 20.0f;
    const float ff = (fabsf(rpm_ref_phys) > ff_thr) ?
                     copysignf(c->ff_raw, rpm_ref_phys) : 0.0f;
    const float start_boost = 0.0f;
#endif
    float I_prev = w->integral;
#if defined(CM_WALK_POLICY)
    /* TASK-033积分回退：误差与积分反向时额外衰减，再执行正常积分 */
    if (I_prev * err < 0.0f) {
        const float k = fminf(1.0f, MH_INT_BACKOFF_RATE * dt);
        I_prev *= (1.0f - k);
    }
#endif
    float u_unsat = c->kpv[i] * err + d_term + I_prev + ff + start_boost;
    /* 抗积分饱和：饱和且误差同向时停止积分 */
    const bool sat = fabsf(u_unsat) >= ilim && (u_unsat > 0.0f) == (err > 0.0f);
    if (!sat) {
        I_prev = clampf(I_prev + c->ki[i] * err * dt, -c->int_limit, c->int_limit);
        if (ilim < c->int_limit) I_prev = clampf(I_prev, -ilim, ilim);
    }
    w->integral = I_prev;
    u_unsat = c->kpv[i] * err + d_term + w->integral + ff + start_boost;
    w->u_phys = clampf(u_unsat, -ilim, ilim);
    w->raw_cmd = (float)c->sign[i] * w->u_phys;
}

static void apply_slew(MhCore *c, unsigned i, float target_raw, float ilim)
{
    const float prev = (float)(int16_t)c->out_current[i];
    float next = target_raw;
    if (next > prev + c->slew_limit) next = prev + c->slew_limit;
    if (next < prev - c->slew_limit) next = prev - c->slew_limit;
    next = clampf(next, -ilim, ilim);
    if (next > 16383.0f) next = 16383.0f;
    if (next < -16383.0f) next = -16383.0f;
    c->out_current[i] = (uint16_t)(int16_t)lroundf(next);
}

void mh_tick(MhCore *c, uint32_t now_us, uint32_t hb_seq, int32_t mode_req,
             int32_t speed_rpm0, int32_t speed_rpm1, int32_t speed_rpm2, int32_t speed_rpm3)
{
    const float dt = (float)MH_TICK_US * 1e-6f;
    /* 心跳：SPEED 模式下持续刷新目标，心跳丢失进入受控停止（ARMED 零输出） */
    if (hb_seq != c->last_hb_seq) {
        c->last_hb_seq = hb_seq;
        c->last_hb_us = now_us;
        c->hb_seen = true;
        if (c->state == MH_ST_SPEED && mode_req == 1) {
            c->speed_rpm[0] = speed_rpm0; c->speed_rpm[1] = speed_rpm1;
            c->speed_rpm[2] = speed_rpm2; c->speed_rpm[3] = speed_rpm3;
        }
    }
    if (c->state == MH_ST_DISABLED || c->state == MH_ST_FAULT) {
        clear_outputs(c);
        return;
    }
    /* 反馈连续性/时效：活动模式失效立即故障断输出 */
    if (c->state == MH_ST_SPEED || c->state == MH_ST_HOLD) {
        for (unsigned i = 0; i < MH_WHEELS; ++i) {
            MhWheel *w = &c->w[i];
            if (!w->have_raw || !w->cont_valid) { mh_fault(c, MH_FAULT_CONTINUITY, (int32_t)i); return; }
            if ((uint32_t)(now_us - w->last_fb_us) > MH_FB_TIMEOUT_US) { mh_fault(c, MH_FAULT_FEEDBACK, (int32_t)i); return; }
            if (w->temp_c >= MH_WHEEL_TEMP_FAULT_C) { mh_fault(c, MH_FAULT_TEMP, (int32_t)i); return; }
            if (abs(w->raw_current) > (int32_t)c->current_limit + 1500) {
                w->oc_us += MH_TICK_US;
                if (w->oc_us >= MH_OC_MS * 1000u) { mh_fault(c, MH_FAULT_OVERCURRENT, (int32_t)i); return; }
            } else w->oc_us = 0;
        }
    }
    if (c->state == MH_ST_SPEED) {
        /* 心跳超时：平滑减速回零并保持 ARMED 零输出 */
        if (c->hb_seen && (uint32_t)(now_us - c->last_hb_us) > MH_CMD_TIMEOUT_US) {
            c->state = MH_ST_ARMED;
            clear_outputs(c);
            return;
        }
        const float ilim = c->current_limit;
        for (unsigned i = 0; i < MH_WHEELS; ++i) {
            MhWheel *w = &c->w[i];
            /* wheel_mask未使能轮(如F阶段后轮悬空自由随动)：零输出，不做零速闭环制动 */
            if (!(c->wheel_mask & (1u << i))) {
                w->omega_ref = 0.0f; w->rpm_ref = 0.0f; w->u_phys = 0.0f; w->raw_cmd = 0.0f;
                w->integral = 0.0f; w->d_filt = 0.0f; w->have_prev_err = false;
                w->dir_bad_us = 0u; w->high_us = 0u;
                apply_slew(c, i, 0.0f, ilim);
                continue;
            }
            float rpm_t = clampf((float)c->speed_rpm[i], -MH_MAX_RPM_BOUND, MH_MAX_RPM_BOUND);
            if (w->temp_c >= 55) rpm_t *= 0.5f;
            /* 方向错误保护：目标转速明显而实际反向持续 */
            const float rpm_meas = w->rpm_filt;
            if (fabsf(rpm_t) > MH_DIR_RPM && rpm_meas * rpm_t < -fabsf(rpm_t) * 0.5f) {
                w->dir_bad_us += MH_TICK_US;
                if (w->dir_bad_us >= MH_DIR_MS * 1000u) { mh_fault(c, MH_FAULT_DIRECTION, (int32_t)i); return; }
            } else w->dir_bad_us = 0;
            compute_inner(c, i, rpm_t, dt, ilim);
            apply_slew(c, i, w->raw_cmd, ilim);
            /* 高电流堵转累计：仅输出接近限幅且实际转速接近零时计入，避免正常高速/调参误报 */
            if (fabsf((float)(int16_t)c->out_current[i]) >= 0.95f * ilim && fabsf(rpm_meas) < 5.0f) {
                w->high_us += MH_TICK_US;
                if (w->high_us >= MH_HIGH_CURRENT_MS * 1000u) { mh_fault(c, MH_FAULT_OVERCURRENT, (int32_t)i); return; }
            } else w->high_us = 0;
        }
    } else if (c->state == MH_ST_HOLD) {
        c->hold_us += MH_TICK_US;
        const float ilim = c->current_limit;
        for (unsigned i = 0; i < MH_WHEELS; ++i) {
            MhWheel *w = &c->w[i];
            if (!(c->wheel_mask & (1u << i))) {
                w->hold_dead = true; w->omega_ref = 0.0f; w->rpm_ref = 0.0f;
                w->u_phys = 0.0f; w->raw_cmd = 0.0f; w->integral = 0.0f;
                w->stall_us = w->high_us = 0; w->dir_bad_us = 0; w->oc_us = 0;
                c->out_current[i] = 0; continue;
            }
            w->theta_ref = w->hold_theta_ref;
            w->e_theta = w->theta_ref - w->theta_rad;
            /* 位置死区滞回：误差<0.010rad 进入零输出死区，>0.020rad 或反馈速度超过0.05rad/s
             * 才重新修正（CODEX-023：使零目标有实际制动）。 */
            if (w->hold_dead) {
                if (fabsf(w->e_theta) > 0.020f || fabsf(w->omega_radps) > 0.05f) w->hold_dead = false;
            } else if (fabsf(w->e_theta) < 0.010f && fabsf(w->omega_radps) < 0.05f) {
                w->hold_dead = true;
            }
            if (w->hold_dead) {
                w->omega_ref = 0.0f; w->rpm_ref = 0.0f; w->e_rpm = 0.0f;
                w->u_phys = 0.0f; w->raw_cmd = 0.0f;
                w->integral = 0.0f; w->d_filt = 0.0f; w->have_prev_err = false;
                w->in_deadband = true; w->stall_us = 0; w->high_us = 0;
                apply_slew(c, i, 0.0f, ilim);
                continue;
            }
            float omega = clampf(c->ktheta * w->e_theta, -c->omega_max, c->omega_max);
            if (w->temp_c >= 55) omega *= 0.5f;
            w->omega_ref = omega;
            const float rpm_ref = MH_RPM_PER_OMEGA * omega;
            compute_inner(c, i, rpm_ref, dt, ilim);
            apply_slew(c, i, w->raw_cmd, ilim);
            /* 持续大电流无进展（堵转）保护：有意承托允许低速/零速力矩，但长时间满限流且误差明显才故障 */
            const float u_out = fabsf((float)(int16_t)c->out_current[i]);
            if (u_out >= 0.95f * ilim && fabsf(w->e_theta) > MH_STALL_ERR_RAD && fabsf(w->omega_radps) < 0.02f) {
                w->stall_us += MH_TICK_US;
                if (w->stall_us >= MH_STALL_MS * 1000u) { mh_fault(c, MH_FAULT_STALL, (int32_t)i); return; }
            } else w->stall_us = 0;
            /* HOLD 静载保持允许持续高力矩：不再按指令饱和2s判过流；
             * 真实过流由反馈电流 oc_us 检查，力矩差/温度/大误差堵转另行保护。 */
            w->high_us = 0;
        }
        /* 左右平均力矩差保护：按左(1,2)/右(0,3)及各自安装符号换算到同一物理方向 */
        float left_sum = 0.0f, right_sum = 0.0f; unsigned nl = 0, nr = 0;
        for (unsigned i = 0; i < MH_WHEELS; ++i) {
            if (!(c->wheel_mask & (1u << i))) continue;
            const float phys = (float)(int16_t)c->out_current[i] * (float)c->sign[i];
            if (i == 1u || i == 2u) { left_sum += phys; ++nl; }
            else { right_sum += phys; ++nr; }
        }
        const float left = nl ? left_sum / (float)nl : 0.0f;
        const float right = nr ? right_sum / (float)nr : 0.0f;
        if (nl && nr && fabsf(left - right) > MH_TORQUE_DIFF_RAW) {
            c->w[0].dir_bad_us += MH_TICK_US; /* 复用计数槽 */
            if (c->w[0].dir_bad_us >= MH_TORQUE_DIFF_MS * 1000u) { mh_fault(c, MH_FAULT_TORQUE_DIFF, 0); return; }
        } else c->w[0].dir_bad_us = 0;
    } else {
        /* ARMED：输出零 */
        clear_outputs(c);
    }
}
