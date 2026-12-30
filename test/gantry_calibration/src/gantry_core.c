#include "gantry_core.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>

#define COUNTS_PER_REV 8192.0f
#define COUNTS_PER_RPM (COUNTS_PER_REV / 60.0f)
#define GC_ACCEL_CPS2 12000.0f
#define GC_DECEL_CPS2 10000.0f
#define GC_BRAKE_PLAN_CPS2 8000.0f /* 行程规划减速度 */
#define GC_KP_POS 1.50f      /* HOLD 位置环 */
#define GC_KV 0.35f
#define GC_KI_POS 1.50f
#define GC_KFF_V 0.10f       /* 速度环：目标速度前馈 raw/(counts/s) */
#define GC_KP_V 0.22f
#define GC_KI_V 0.35f
#define GC_STALL_MS 1000u
#define GC_STALL_SPEED 120.0f
#define GC_STALL_HOLD_FRAC 0.95f
#define GC_SYNC_K 0.15f
#define GC_HOLD_TOL 600.0f
#define GC_STOP_V 60.0f
#define GC_DIR_TOL 150.0f
#define GC_LIMIT_BAND 120.0f
#define GC_LIMIT_MARGIN 1500.0f
#define GC_MAX_SLEW_COUNTS 80000.0f /* 速度反馈限幅，覆盖300rpm=40960 counts/s */

static float clampf(float v, float lo, float hi) { return v < lo ? lo : v > hi ? hi : v; }
static float phys_abs(const GantryCore *gc, unsigned i) { return (float)gc->sign[i] * (float)(gc->cum_counts[i] - gc->zero_counts[i]); }

float gc_phys_pos(const GantryCore *gc, uint8_t axis)
{
    if (axis >= GC_AXES) return 0.0f;
    return (float)gc->sign[axis] * (float)(gc->cum_counts[axis] - gc->zero_counts[axis]);
}

bool gc_axis_fresh(const GantryCore *gc, uint8_t axis, uint32_t now_us)
{
    if (axis >= GC_AXES || !gc->have_angle[axis]) return false;
    return (uint32_t)(now_us - gc->last_fb_us[axis]) <= GC_FB_TIMEOUT_US;
}

void gc_fault(GantryCore *gc, uint32_t fault, int32_t detail)
{
    gc->state = GC_ST_FAULT;
    gc->fault = fault;
    gc->fault_detail = detail;
    gc->hold_input_lost = false;
    gc->hold_mask = 0u;
    gc->move_mask = 0u;
    gc->fault_descend = false;
    gc->fault_descend_us = 0u;
    /* 保护触发后不再零电流自由下落：有有效底位标定/升降反馈时进入受控慢速下降 */
    if (fault != GC_FAULT_FEEDBACK && fault != GC_FAULT_INTERNAL &&
        gc->zero_valid && (gc->limit_mask & 1u)) {
        gc->fault_descend = true;
    }
    memset(gc->out_current, 0, sizeof gc->out_current);
    for (unsigned i = 0; i < GC_AXES; ++i) {
        gc->vref[i] = 0.0f;
        gc->integral[i] = 0.0f;
    }
}

void gc_init(GantryCore *gc)
{
    memset(gc, 0, sizeof *gc);
    for (unsigned i = 0; i < GC_AXES; ++i) gc->sign[i] = 1;
    gc->rpm_param = 120.0f;
    gc->current_param = 3000.0f;
    gc->active_ilim = gc->current_param;
    gc->sync_limit = GC_DEFAULT_SYNC_LIMIT;
    for (unsigned i = 0; i < GC_AXES; ++i) {
        gc->pos_kp[i] = GC_POS_OUT_KP; gc->pos_kd[i] = GC_POS_OUT_KD;
        gc->vel_kff[i] = GC_KFF_V; gc->vel_kp[i] = GC_KP_V; gc->vel_ki[i] = GC_KI_V;
        gc->hold_kp[i] = GC_KP_POS; gc->hold_ki[i] = GC_KI_POS; gc->hold_kv[i] = GC_KV;
        gc->ff_up[i] = 0.0f; gc->ff_down[i] = 0.0f; gc->hold_ff[i] = 0.0f;
    }
    /* ID3前伸轴保持阻尼不跟随升降放大，避免轻载前伸轴保持环振荡 */
    gc->hold_kv[GC_AXIS_EXTEND] = 0.12f;
    gc->state = GC_ST_DISABLED;
    gc->hold_input_lost = false;
    for (unsigned i = 0; i < GC_AXES; ++i) gc->axis_ilim[i] = gc->current_param;
    gc->move_result = GC_MOVE_RES_NONE;
    gc->move_reject = GC_MOVE_REJ_NONE;
    gc->need_fresh_cmd = false;
    gc->lift_sync_active = 0; gc->lift_sync_ref = 0.0f; gc->lift_sync_vref = 0.0f;
    for (unsigned i = 0; i < GC_AXES; ++i) gc->hold_learned[i] = 0.0f;
    gc->move_timeout_us = GC_MOVE_TIMEOUT_US;
}

static uint8_t axis_mask(int32_t axis)
{
    if (axis == 0) return 0x3u; /* 升降联动左右 */
    if (axis == 1) return 0x4u; /* 前伸 ID3 */
    return 0u;
}

static bool feedback_ok_active(GantryCore *gc, uint8_t mask, uint32_t now_us)
{
    for (unsigned i = 0; i < GC_AXES; ++i)
        if ((mask & (1u << i)) && !gc_axis_fresh(gc, (uint8_t)i, now_us)) return false;
    return true;
}

static void recompute_limits(GantryCore *gc)
{
    gc->limit_mask = 0;
    if ((gc->endpoint_mask & 0x3u) == 0x3u) {
        const int32_t lo = gc->lift_low[0] > gc->lift_low[1] ? gc->lift_low[0] : gc->lift_low[1];
        const int32_t hi = gc->lift_high[0] < gc->lift_high[1] ? gc->lift_high[0] : gc->lift_high[1];
        if (lo < hi) { gc->lift_common_min = lo; gc->lift_common_max = hi; gc->limit_mask |= 1u; }
    }
    if ((gc->endpoint_mask & 0xCu) == 0xCu && gc->ext_low < gc->ext_high) {
        gc->ext_min = gc->ext_low; gc->ext_max = gc->ext_high; gc->limit_mask |= 2u;
    }
}

#if defined(GC_POSITION_POLICY)
static uint32_t gc_command_position(GantryCore *gc, uint32_t cmd, int32_t arg0, int32_t arg1,
                                    int32_t arg2, uint32_t now_us);
#endif
uint32_t gc_command(GantryCore *gc, uint32_t cmd, int32_t arg0, int32_t arg1,
                    int32_t arg2, uint32_t now_us)
{
#if defined(GC_POSITION_POLICY)
    return gc_command_position(gc, cmd, arg0, arg1, arg2, now_us);
#else
    (void)arg2; (void)now_us;
    switch (cmd) {
    case GC_CMD_ARM:
        if (gc->state == GC_ST_FAULT) { gc->last_status = GC_RES_REJECTED; return GC_RES_REJECTED; }
        gc->state = GC_ST_ARMED;
        gc->hold_mask = 0;
        gc->stall_latched = false;
        gc->hold_input_lost = false;
        gc->active_ilim = gc->current_param;
        memset(gc->out_current, 0, sizeof gc->out_current);
        for (unsigned i = 0; i < GC_AXES; ++i) { gc->vref[i] = 0; gc->integral[i] = 0; gc->dir_bad_us[i] = 0; gc->stall_us[i] = 0; }
        gc->last_status = GC_RES_OK;
        return GC_RES_OK;
    case GC_CMD_DISARM:
        gc->state = GC_ST_DISABLED;
        gc->hold_mask = 0;
        gc->stall_latched = false;
        gc->hold_input_lost = false;
        memset(gc->out_current, 0, sizeof gc->out_current);
        for (unsigned i = 0; i < GC_AXES; ++i) { gc->vref[i] = 0; gc->integral[i] = 0; }
        gc->last_status = GC_RES_OK;
        return GC_RES_OK;
    case GC_CMD_HOLD:
        if (gc->state == GC_ST_JOG || gc->state == GC_ST_STOPPING) {
            gc->state = GC_ST_STOPPING; gc->jog_decaying = true; gc->last_status = GC_RES_OK; return GC_RES_OK;
        }
        if (gc->state == GC_ST_ARMED || gc->state == GC_ST_HOLD) {
            if (!feedback_ok_active(gc, 0x7u, now_us)) { gc->last_status = GC_RES_REJECTED; return GC_RES_REJECTED; }
            gc->state = GC_ST_HOLD; gc->hold_mask = 0x7u;
            if (gc->active_ilim <= 0.0f) gc->active_ilim = gc->current_param;
            gc->hold_input_lost = false;
            for (unsigned i = 0; i < GC_AXES; ++i) { gc->hold_pos[i] = phys_abs(gc, i); gc->ref[i] = gc->hold_pos[i]; gc->vref[i] = 0; gc->hold_drift_us[i] = 0; }
            gc->last_status = GC_RES_OK; return GC_RES_OK;
        }
        gc->last_status = GC_RES_REJECTED; return GC_RES_REJECTED;
    case GC_CMD_ESTOP:
        gc_fault(gc, GC_FAULT_ESTOP, 0);
        gc->last_status = GC_RES_OK;
        return GC_RES_OK;
    case GC_CMD_ZERO: {
        if (gc->state == GC_ST_JOG || gc->state == GC_ST_STOPPING) { gc->last_status = GC_RES_REJECTED; return GC_RES_REJECTED; }
        if (!feedback_ok_active(gc, 0x7u, now_us)) { gc->last_status = GC_RES_REJECTED; return GC_RES_REJECTED; }
        for (unsigned i = 0; i < GC_AXES; ++i) {
            if (abs(gc->raw_rpm[i]) > 5 || !gc->cont_valid[i]) { gc->last_status = GC_RES_REJECTED; return GC_RES_REJECTED; }
        }
        for (unsigned i = 0; i < GC_AXES; ++i) gc->zero_counts[i] = gc->cum_counts[i];
        gc->zero_valid = true;
        gc->endpoint_mask = 0; gc->limit_mask = 0;
        /* HOLD中重新定义零位会平移坐标：同步更新保持参考，避免误触发HOLD_LOST */
        if (gc->state == GC_ST_HOLD) {
            for (unsigned i = 0; i < GC_AXES; ++i) {
                gc->hold_pos[i] = phys_abs(gc, i);
                gc->ref[i] = gc->hold_pos[i];
                gc->hold_drift_us[i] = 0;
            }
        }
        gc->last_status = GC_RES_OK;
        return GC_RES_OK;
    }
    case GC_CMD_SET_SIGN:
        if (arg0 < 0 || arg0 >= GC_AXES || (arg1 != 1 && arg1 != -1) ||
            gc->state == GC_ST_JOG || gc->state == GC_ST_STOPPING || gc->state == GC_ST_HOLD) {
            gc->last_status = GC_RES_REJECTED; return GC_RES_REJECTED;
        }
        gc->sign[arg0] = arg1;
        gc->zero_valid = false; gc->endpoint_mask = 0; gc->limit_mask = 0;
        gc->v_phys[arg0] = 0.0f; gc->integral[arg0] = 0.0f; gc->vref[arg0] = 0.0f;
        gc->speed_integral[arg0] = 0.0f; gc->hold_integral[arg0] = 0.0f; gc->last_u[arg0] = 0.0f;
        gc->last_status = GC_RES_OK;
        return GC_RES_OK;
    case GC_CMD_RECORD_ENDPOINT: {
        if (!gc->zero_valid || gc->state == GC_ST_JOG || gc->state == GC_ST_STOPPING) {
            gc->last_status = GC_RES_REJECTED; return GC_RES_REJECTED;
        }
        uint8_t need = (arg0 <= GC_EP_LIFT_HIGH) ? 0x3u : 0x4u;
        if (!feedback_ok_active(gc, need, now_us)) { gc->last_status = GC_RES_REJECTED; return GC_RES_REJECTED; }
        for (unsigned i = 0; i < GC_AXES; ++i)
            if ((need & (1u << i)) && abs(gc->raw_rpm[i]) > 5) { gc->last_status = GC_RES_REJECTED; return GC_RES_REJECTED; }
        if (arg0 == GC_EP_LIFT_LOW || arg0 == GC_EP_LIFT_HIGH) {
            const int32_t p0 = (int32_t)lroundf(gc_phys_pos(gc, GC_AXIS_LIFT_L));
            const int32_t p1 = (int32_t)lroundf(gc_phys_pos(gc, GC_AXIS_LIFT_R));
            if (arg0 == GC_EP_LIFT_LOW) { gc->lift_low[0] = p0; gc->lift_low[1] = p1; gc->endpoint_mask |= 1u; }
            else { gc->lift_high[0] = p0; gc->lift_high[1] = p1; gc->endpoint_mask |= 2u; }
        } else if (arg0 == GC_EP_EXT_LOW || arg0 == GC_EP_EXT_HIGH) {
            const int32_t p = (int32_t)lroundf(gc_phys_pos(gc, GC_AXIS_EXTEND));
            if (arg0 == GC_EP_EXT_LOW) { gc->ext_low = p; gc->endpoint_mask |= 4u; }
            else { gc->ext_high = p; gc->endpoint_mask |= 8u; }
        } else { gc->last_status = GC_RES_REJECTED; return GC_RES_REJECTED; }
        recompute_limits(gc);
        if (((arg0 <= GC_EP_LIFT_HIGH) && (gc->endpoint_mask & 0x3u) == 0x3u && !(gc->limit_mask & 1u)) ||
            ((arg0 > GC_EP_LIFT_HIGH) && (gc->endpoint_mask & 0xCu) == 0xCu && !(gc->limit_mask & 2u))) {
            gc->last_status = GC_RES_REJECTED; return GC_RES_REJECTED;
        }
        gc->last_status = GC_RES_OK; return GC_RES_OK;
    }
    case GC_CMD_SET_PARAM:
        if (gc->state == GC_ST_JOG || gc->state == GC_ST_STOPPING || gc->state == GC_ST_MOVE) {
            gc->last_status = GC_RES_REJECTED; return GC_RES_REJECTED;
        }
        if (arg0 == GC_PARAM_RPM) gc->rpm_param = clampf((float)arg1, 1.0f, GC_MAX_RPM);
        else if (arg0 == GC_PARAM_CURRENT) gc->current_param = clampf((float)arg1, 100.0f, GC_MAX_CURRENT);
        else if (arg0 == GC_PARAM_SYNC_LIMIT) gc->sync_limit = clampf((float)arg1, 50.0f, 20000.0f);
        else { gc->last_status = GC_RES_REJECTED; return GC_RES_REJECTED; }
        gc->last_status = GC_RES_OK; return GC_RES_OK;
    case GC_CMD_RESET_FAULT:
        if (gc->state == GC_ST_FAULT) { gc->fault = 0; gc->fault_detail = 0; gc->state = GC_ST_DISABLED; gc->fault_descend = false; gc->fault_descend_us = 0u; }
        gc->last_status = GC_RES_OK; return GC_RES_OK;
    default:
        gc->last_status = GC_RES_REJECTED; return GC_RES_REJECTED;
    }
#endif
}

void gc_feedback(GantryCore *gc, uint8_t axis, uint16_t angle_raw, int16_t rpm,
                 int16_t current_raw, uint8_t temp_c, uint32_t rx_us, uint32_t now_us)
{
    if (axis >= GC_AXES) return;
    (void)now_us;
    if (angle_raw >= 8192u) {
        gc->fb_errors++; gc->cont_valid[axis] = false; gc->zero_valid = false;
        gc->endpoint_mask = 0; gc->limit_mask = 0;
        if (gc->state == GC_ST_JOG || gc->state == GC_ST_STOPPING || gc->state == GC_ST_HOLD)
            gc_fault(gc, GC_FAULT_FEEDBACK, (int32_t)axis);
        return;
    }
    gc->angle[axis] = (int16_t)angle_raw;
    gc->raw_rpm[axis] = rpm;
    gc->raw_current[axis] = current_raw;
    gc->temp[axis] = temp_c;
    const uint32_t prev_us = gc->last_fb_us[axis];
    int32_t delta = 0;
    bool disc = false;
    if (!gc->have_angle[axis]) {
        gc->have_angle[axis] = true;
        gc->last_angle[axis] = angle_raw;
        gc->last_fb_us[axis] = rx_us;
        gc->cont_valid[axis] = true;
        gc->v_phys[axis] = 0.0f;
        return;
    }
    delta = (int32_t)((angle_raw - (uint16_t)gc->last_angle[axis]) & 8191u);
    if (delta > 4096) delta -= 8192;
    const uint32_t gap = rx_us - prev_us;
    if (gap > GC_FB_LOST_US || abs(delta) > 2000) disc = true;
    gc->cum_counts[axis] += delta;
    gc->last_angle[axis] = angle_raw;
    gc->last_fb_us[axis] = rx_us;
    if (gap > 0u && gap < 200000u) {
        float v = (float)delta * 1000000.0f / (float)gap;
        if (v > GC_MAX_SLEW_COUNTS) v = GC_MAX_SLEW_COUNTS;
        if (v < -GC_MAX_SLEW_COUNTS) v = -GC_MAX_SLEW_COUNTS;
        const float vp = (float)gc->sign[axis] * v;
        gc->v_phys[axis] = gc->v_phys[axis] * 0.6f + vp * 0.4f;
    }
    if (disc) {
        gc->cont_valid[axis] = false;
        gc->zero_valid = false;
        gc->endpoint_mask = 0; gc->limit_mask = 0;
        gc->v_phys[axis] = 0.0f;
        if (gc->state == GC_ST_JOG || gc->state == GC_ST_STOPPING || gc->state == GC_ST_HOLD)
            gc_fault(gc, GC_FAULT_FEEDBACK, (int32_t)axis);
    } else {
        gc->cont_valid[axis] = true;
    }
}

uint32_t gc_restore_cal(GantryCore *gc, const int32_t sign[3], const int32_t zero[3],
                        const int32_t lift_low[2], const int32_t lift_high[2],
                        int32_t ext_low, int32_t ext_high, uint32_t endpoint_mask,
                        uint32_t now_us)
{
    (void)zero; /* 旧累计参考段零位不可跨复位复用；以当前反馈计数重新建立零位 */
    if (gc->state == GC_ST_JOG || gc->state == GC_ST_STOPPING || gc->state == GC_ST_MOVE) {
        gc->last_status = GC_RES_REJECTED;
        return GC_RES_REJECTED;
    }
    /* 需要三轴反馈新鲜且连续，否则当前 cum_counts 不能作为物理初始位基准 */
    for (unsigned i = 0; i < GC_AXES; ++i) {
        if (!gc_axis_fresh(gc, (uint8_t)i, now_us) || !gc->cont_valid[i]) {
            gc->last_status = GC_RES_REJECTED;
            return GC_RES_REJECTED;
        }
    }
    for (unsigned i = 0; i < GC_AXES; ++i) {
        gc->sign[i] = (sign[i] >= 0) ? 1 : -1;
        gc->zero_counts[i] = gc->cum_counts[i]; /* 当前物理初始位=0，跨复位新参考段 */
        gc->v_phys[i] = 0.0f; gc->integral[i] = 0.0f; gc->vref[i] = 0.0f;
        gc->speed_integral[i] = 0.0f; gc->hold_integral[i] = 0.0f; gc->last_u[i] = 0.0f;
    }
    gc->lift_low[0] = lift_low[0]; gc->lift_low[1] = lift_low[1];
    gc->lift_high[0] = lift_high[0]; gc->lift_high[1] = lift_high[1];
    gc->ext_low = ext_low; gc->ext_high = ext_high;
    gc->endpoint_mask = (uint8_t)endpoint_mask;
    gc->zero_valid = true;
    recompute_limits(gc);
    gc->state = GC_ST_DISABLED; gc->fault = 0; gc->fault_detail = 0;
    gc->fault_descend = false; gc->fault_descend_us = 0u;
    gc->hold_input_lost = false;
    gc->hold_mask = 0; gc->move_mask = 0; gc->move_result = GC_MOVE_RES_NONE;
    gc->move_reject = GC_MOVE_REJ_NONE; gc->need_fresh_cmd = false;
    gc->lift_sync_active = 0; gc->lift_progress = 0.0f; gc->lift_vprogress = 0.0f; gc->hold_reinit_mask = 0u;
    for (unsigned i = 0; i < GC_AXES; ++i) { gc->axis_ilim[i] = gc->current_param; gc->hold_learned[i] = 0.0f; }
    gc->lift_diff_base = 0.0f; gc->lift_diff_now = 0.0f;
    gc->lift_sync_active = 0; gc->lift_sync_ref = 0.0f; gc->lift_sync_vref = 0.0f;
    memset(gc->out_current, 0, sizeof gc->out_current);
    gc->last_status = GC_RES_OK;
    return GC_RES_OK;
}

static bool __attribute__((unused)) limit_blocks(const GantryCore *gc, unsigned axis_i, int32_t dir, float pos_phys)
{
    if (!gc->zero_valid) return false;
    if (axis_i < 2 && (gc->limit_mask & 1u)) {
        /* 左右升降零点/行程不完全一致时按各轴自身端点限制，公共范围仅作诊断显示 */
        if (dir > 0 && pos_phys >= (float)gc->lift_high[axis_i] - GC_LIMIT_BAND) return true;
        if (dir < 0 && pos_phys <= (float)gc->lift_low[axis_i] + GC_LIMIT_BAND) return true;
    }
    if (axis_i == 2 && (gc->limit_mask & 2u)) {
        if (dir > 0 && pos_phys >= (float)gc->ext_max - GC_LIMIT_BAND) return true;
        if (dir < 0 && pos_phys <= (float)gc->ext_min + GC_LIMIT_BAND) return true;
    }
    return false;
}

static bool __attribute__((unused)) axis_limit_range(const GantryCore *gc, unsigned i, float *lo, float *hi)
{
    if (!gc->zero_valid) return false;
    if (i < 2u && (gc->limit_mask & 1u)) { *lo = (float)gc->lift_low[i]; *hi = (float)gc->lift_high[i]; return true; }
    if (i == 2u && (gc->limit_mask & 2u)) { *lo = (float)gc->ext_low; *hi = (float)gc->ext_high; return true; }
    return false;
}

#if defined(GC_POSITION_POLICY)
static void gc_tick_position(GantryCore *gc, uint32_t now_us, uint32_t hb_seq, int32_t axis_in,
                             int32_t dir_in, int32_t rpm_in, int32_t current_in);
#endif
void gc_tick(GantryCore *gc, uint32_t now_us, uint32_t hb_seq, int32_t axis_in,
             int32_t dir_in, int32_t rpm_in, int32_t current_in)
{
#if defined(GC_POSITION_POLICY)
    gc_tick_position(gc, now_us, hb_seq, axis_in, dir_in, rpm_in, current_in);
    return;
#else
    const float dt = (float)GC_TICK_US * 1e-6f;
    memset(gc->out_current, 0, sizeof gc->out_current);
    /* 反馈断联/超时：零位与端点失效；活动状态直接故障断输出 */
    for (unsigned i = 0; i < GC_AXES; ++i) {
        if (gc->have_angle[i] && (uint32_t)(now_us - gc->last_fb_us[i]) > GC_FB_LOST_US) {
            gc->cont_valid[i] = false; gc->zero_valid = false;
            gc->endpoint_mask = 0; gc->limit_mask = 0;
            gc->v_phys[i] = 0.0f;
            if (gc->state == GC_ST_JOG || gc->state == GC_ST_STOPPING || gc->state == GC_ST_HOLD) {
                gc_fault(gc, GC_FAULT_FEEDBACK, (int32_t)i);
                return;
            }
        }
    }
    if (gc->state == GC_ST_FAULT || gc->state == GC_ST_DISABLED) return;

    if (gc->stall_latched && gc->hb_seen &&
        (uint32_t)(now_us - gc->last_hb_us) > GC_CMD_TIMEOUT_US)
        gc->stall_latched = false;
    const bool hb_new = (hb_seq != gc->last_hb_seq);
    if (hb_new) {
        gc->last_hb_seq = hb_seq;
        gc->last_hb_us = now_us;
        gc->hb_seen = true;
        if ((gc->state == GC_ST_ARMED || gc->state == GC_ST_JOG || gc->state == GC_ST_HOLD ||
            gc->state == GC_ST_STOPPING) && !(gc->stall_latched && (axis_in == 0 || axis_in == 1))) {
            if ((axis_in == 0 || axis_in == 1) && (dir_in == 1 || dir_in == -1)) {
                const uint8_t mask = axis_mask(axis_in);
                if (!feedback_ok_active(gc, mask, now_us)) { gc_fault(gc, GC_FAULT_FEEDBACK, axis_in); return; }
                const bool starting = (gc->state != GC_ST_JOG) || (gc->jog_axis != axis_in) ||
                                      (gc->jog_dir != dir_in);
                if (starting) {
                    gc->hold_mask = mask;
                    for (unsigned i = 0; i < GC_AXES; ++i)
                        if (mask & (1u << i)) { gc->ref[i] = phys_abs(gc, i); gc->vref[i] = 0; gc->integral[i] = 0; gc->dir_bad_us[i] = 0; gc->stall_us[i] = 0; }
                    gc->lift_diff_base = phys_abs(gc, 0) - phys_abs(gc, 1);
                    gc->jog_start_us = now_us;
                }
                gc->jog_axis = axis_in;
                gc->jog_dir = dir_in;
                gc->jog_rpm = (int32_t)clampf((float)rpm_in, 1.0f, gc->rpm_param);
                gc->jog_current = (int32_t)clampf((float)current_in, 100.0f, gc->current_param);
                gc->active_ilim = (float)gc->jog_current;
                gc->state = GC_ST_JOG;
                gc->jog_decaying = false;
            } else if (gc->state == GC_ST_ARMED || gc->state == GC_ST_HOLD) {
                /* jog_dir=0 仅作为心跳，不启动运动 */
            }
        }
    }
    if (gc->state == GC_ST_JOG && (!gc->hb_seen || (uint32_t)(now_us - gc->last_hb_us) > GC_CMD_TIMEOUT_US)) {
        gc->state = GC_ST_STOPPING;
        gc->jog_decaying = true;
    }
    if (gc->state == GC_ST_HOLD && !feedback_ok_active(gc, gc->hold_mask, now_us)) {
        gc_fault(gc, GC_FAULT_FEEDBACK, 0); return;
    }
    if (gc->state == GC_ST_JOG || gc->state == GC_ST_STOPPING || gc->state == GC_ST_HOLD) {
        const uint8_t mask = (gc->state == GC_ST_HOLD) ? gc->hold_mask : axis_mask(gc->jog_axis);
        const float eff_ilim = (gc->active_ilim > 0.0f) ? gc->active_ilim : gc->current_param;
        if (!feedback_ok_active(gc, mask, now_us)) { gc_fault(gc, GC_FAULT_FEEDBACK, 0); return; }
        /* 统一保护：JOG/STOPPING/HOLD 均持续检查温度、过流/高电流与反馈新鲜度 */
        for (unsigned i = 0; i < GC_AXES; ++i) {
            if (!(mask & (1u << i))) continue;
            if (gc->temp[i] >= 80) { gc_fault(gc, GC_FAULT_TEMP, (int32_t)i); return; } /* TASK-025 过温故障80°C */
            if (abs(gc->raw_current[i]) > (int32_t)eff_ilim + 1200) {
                gc_fault(gc, GC_FAULT_OVERLOAD, (int32_t)i); return;
            }
        }
        if (gc->state == GC_ST_HOLD) {
            /* 心跳超时：继续位置保持避免升降负载掉落；保护持续有效并对外置位诊断 */
            gc->hold_input_lost = (!gc->hb_seen) ||
                ((uint32_t)(now_us - gc->last_hb_us) > GC_CMD_TIMEOUT_US);
        } else {
            gc->hold_input_lost = false;
            if (mask == 0x3u) {
                const float diff = (phys_abs(gc, 0) - phys_abs(gc, 1)) - gc->lift_diff_base;
                if (fabsf(diff) > gc->sync_limit) { gc_fault(gc, GC_FAULT_SKEW, (int32_t)lroundf(diff)); return; }
            }
        }
        /* 软限位：已记录端点且零位有效时阻止越过 */
        if (gc->state == GC_ST_JOG && gc->zero_valid) {
            const int32_t dir = gc->jog_dir;
            bool block = false;
            for (unsigned i = 0; i < GC_AXES; ++i)
                if ((mask & (1u << i)) && limit_blocks(gc, i, dir, gc_phys_pos(gc, (uint8_t)i))) block = true;
            if (block) {
                for (unsigned i = 0; i < GC_AXES; ++i) if (mask & (1u << i)) {
                    /* 受控停在端点前 */
                    gc->vref[i] = 0.0f;
                    gc->ref[i] = phys_abs(gc, i);
                }
            }
            for (unsigned i = 0; i < GC_AXES; ++i) {
                if (!(mask & (1u << i))) continue;
                const float pos = gc_phys_pos(gc, (uint8_t)i);
                bool over_hi = false, over_lo = false;
                if (i < 2 && (gc->limit_mask & 1u)) {
                    over_hi = pos > (float)gc->lift_high[i] + GC_LIMIT_MARGIN;
                    over_lo = pos < (float)gc->lift_low[i] - GC_LIMIT_MARGIN;
                }
                if (i == 2 && (gc->limit_mask & 2u)) {
                    over_hi = pos > (float)gc->ext_max + GC_LIMIT_MARGIN;
                    over_lo = pos < (float)gc->ext_min - GC_LIMIT_MARGIN;
                }
                /* 越界时只禁止继续向外运动，允许向工作区内收回恢复 */
                if ((over_hi && gc->jog_dir > 0) || (over_lo && gc->jog_dir < 0)) {
                    gc_fault(gc, GC_FAULT_LIMIT, (int32_t)i); return;
                }
            }
        }
    }

    /* 零位/端点运动控制 */
    if (gc->state == GC_ST_JOG || gc->state == GC_ST_STOPPING || gc->state == GC_ST_HOLD) {
        const uint8_t mask = (gc->state == GC_ST_HOLD) ? gc->hold_mask : axis_mask(gc->jog_axis);
        const float v_target_mag = (float)gc->jog_rpm * COUNTS_PER_RPM;
        /* 端前刹车减速包络：接近已记录端点时按剩余距离限制目标速度（伸出/收回双向生效） */
        float v_allow_mask = v_target_mag;
        if (gc->state == GC_ST_JOG && gc->zero_valid) {
            for (unsigned i = 0; i < GC_AXES; ++i) {
                if (!(mask & (1u << i))) continue;
                bool has = false;
                float rem = 0.0f;
                const float pos = gc_phys_pos(gc, (uint8_t)i);
                if (i < 2 && (gc->limit_mask & 1u)) {
                    has = true;
                    rem = gc->jog_dir > 0 ? (float)gc->lift_high[i] - pos
                                          : pos - (float)gc->lift_low[i];
                } else if (i == 2 && (gc->limit_mask & 2u)) {
                    has = true;
                    rem = gc->jog_dir > 0 ? (float)gc->ext_max - pos
                                          : pos - (float)gc->ext_min;
                }
                if (has) {
                    float usable = rem - (float)GC_LIMIT_BAND;
                    if (usable < 0.0f) usable = 0.0f;
                    const float vs = sqrtf(2.0f * GC_BRAKE_PLAN_CPS2 * usable);
                    if (vs < v_allow_mask) v_allow_mask = vs;
                }
            }
        }
        for (unsigned i = 0; i < GC_AXES; ++i) {
            if (!(mask & (1u << i))) continue;
            if (gc->state == GC_ST_JOG) {
                float vtg = (float)gc->jog_dir * v_allow_mask;
                if (gc->temp[i] >= 55) vtg *= 0.5f;
                const float dv = GC_ACCEL_CPS2 * dt;
                if (gc->vref[i] < vtg) gc->vref[i] = fminf(vtg, gc->vref[i] + dv);
                else if (gc->vref[i] > vtg) gc->vref[i] = fmaxf(vtg, gc->vref[i] - dv);
                gc->ref[i] += gc->vref[i] * dt;
            } else if (gc->state == GC_ST_STOPPING) {
                const float dv = GC_DECEL_CPS2 * dt;
                if (gc->vref[i] > 0) gc->vref[i] = fmaxf(0.0f, gc->vref[i] - dv);
                else if (gc->vref[i] < 0) gc->vref[i] = fminf(0.0f, gc->vref[i] + dv);
                gc->ref[i] += gc->vref[i] * dt;
            } else { /* HOLD */
                gc->vref[i] = 0.0f;
                gc->ref[i] = gc->hold_pos[i];
            }
            /* 位置参考按运动方向夹紧在端点工作区内，防止减速滑行越过软限位；
             * 越界后向反方向收回时不硬拉参考，允许受控退出。 */
            if (gc->state != GC_ST_HOLD && gc->zero_valid) {
                bool has = false;
                float lo = 0.0f, hi = 0.0f;
                if (i < 2 && (gc->limit_mask & 1u)) { has = true; lo = (float)gc->lift_low[i]; hi = (float)gc->lift_high[i]; }
                else if (i == 2 && (gc->limit_mask & 2u)) { has = true; lo = (float)gc->ext_min; hi = (float)gc->ext_max; }
                if (has) {
                    const float rmax = hi - (float)GC_LIMIT_BAND;
                    const float rmin = lo + (float)GC_LIMIT_BAND;
                    if (gc->state == GC_ST_JOG) {
                        if (gc->jog_dir > 0 && gc->ref[i] > rmax) gc->ref[i] = rmax;
                        if (gc->jog_dir < 0 && gc->ref[i] < rmin) gc->ref[i] = rmin;
                    } else {
                        if (gc->ref[i] > rmax) gc->ref[i] = rmax;
                        if (gc->ref[i] < rmin) gc->ref[i] = rmin;
                    }
                }
            }
        }
        if (gc->state == GC_ST_STOPPING) {
            bool stopped = true;
            for (unsigned i = 0; i < GC_AXES; ++i) {
                if (!(mask & (1u << i))) continue;
                if (fabsf(gc->vref[i]) > GC_STOP_V || fabsf(gc->v_phys[i]) > 120.0f) stopped = false;
            }
            if (stopped) {
                gc->state = GC_ST_HOLD; gc->hold_mask = mask;
                for (unsigned i = 0; i < GC_AXES; ++i) {
                    if (!(mask & (1u << i))) continue;
                    gc->hold_pos[i] = phys_abs(gc, i);
                    gc->ref[i] = gc->hold_pos[i]; gc->vref[i] = 0; gc->hold_drift_us[i] = 0;
                }
            }
        }
        /* 方向错误保护 */
        if (gc->state == GC_ST_JOG) {
            for (unsigned i = 0; i < GC_AXES; ++i) {
                if (!(mask & (1u << i))) continue;
                const float expected = (float)gc->jog_dir;
                if ((uint32_t)(now_us - gc->jog_start_us) > 300000u &&
                    gc->v_phys[i] * expected < -GC_DIR_TOL) {
                    gc->dir_bad_us[i] += GC_TICK_US;
                    if (gc->dir_bad_us[i] >= 200000u) { gc_fault(gc, GC_FAULT_DIRECTION, (int32_t)i); return; }
                } else gc->dir_bad_us[i] = 0;
            }
        }
        /* 升降同步差速修正 */
        float sync_corr = 0.0f;
        if (mask == 0x3u) {
            const float diff = (phys_abs(gc, 0) - phys_abs(gc, 1)) - gc->lift_diff_base;
            sync_corr = GC_SYNC_K * diff;
            if (fabsf(diff) > gc->sync_limit) { gc_fault(gc, GC_FAULT_SKEW, (int32_t)lroundf(diff)); return; }
        }
        /* 各轴控制 → 电流指令；堵转检测：力矩饱和且实际速度持续低于阈值时受控停止 */
        bool stall_stop = false;
        for (unsigned i = 0; i < GC_AXES; ++i) {
            if (!(mask & (1u << i))) continue;
            if (gc->state == GC_ST_HOLD) {
                const float drift = phys_abs(gc, i) - gc->hold_pos[i];
                if (fabsf(drift) > GC_HOLD_TOL) {
                    gc->hold_drift_us[i] += GC_TICK_US;
                    if (gc->hold_drift_us[i] >= 500000u) { gc_fault(gc, GC_FAULT_HOLD_LOST, (int32_t)i); return; }
                } else gc->hold_drift_us[i] = 0;
            }
            const float pos = phys_abs(gc, i);
            const float ilim = gc->active_ilim > 0 ? gc->active_ilim : gc->current_param;
            float u;
            if (gc->state == GC_ST_HOLD) {
                const float err = gc->ref[i] - pos;
                gc->integral[i] = clampf(gc->integral[i] + GC_KI_POS * err * dt, -ilim, ilim);
                u = GC_KP_POS * err + GC_KV * (0.0f - gc->v_phys[i]) + gc->integral[i];
            } else {
                /* 运动段速度环：前馈+PI，避免位置误差在高斜坡下累积饱和 */
                const float err_v = gc->vref[i] - gc->v_phys[i];
                gc->integral[i] = clampf(gc->integral[i] + GC_KI_V * err_v * dt, -ilim, ilim);
                u = GC_KFF_V * gc->vref[i] + GC_KP_V * err_v + gc->integral[i];
            }
            if (mask == 0x3u) {
                if (i == 0) u -= sync_corr;
                else if (i == 1) u += sync_corr;
            }
            if (gc->state == GC_ST_JOG) {
                const float demand = fabsf(gc->vref[i]);
                const bool saturated = fabsf(u) >= GC_STALL_HOLD_FRAC * ilim;
                const float along = gc->vref[i] >= 0.0f ? gc->v_phys[i] : -gc->v_phys[i];
                if (demand > 500.0f && saturated && along < GC_STALL_SPEED) {
                    gc->stall_us[i] += GC_TICK_US;
                    if (gc->stall_us[i] >= GC_STALL_MS * 1000u) stall_stop = true;
                } else {
                    gc->stall_us[i] = 0;
                }
            } else {
                gc->stall_us[i] = 0;
            }
            u = clampf(u, -ilim, ilim);
            const float raw = (float)gc->sign[i] * u;
            int32_t final = (int32_t)lroundf(clampf(raw, -gc->current_param, gc->current_param));
            if (final > 16383) final = 16383;
            if (final < -16383) final = -16383;
            gc->out_current[i] = (uint16_t)(int16_t)final;
        }
        if (stall_stop && gc->state == GC_ST_JOG) {
            /* 堵转到无法推进：结束推进，进入受控停止→保持，不视为故障锁存 */
            gc->state = GC_ST_STOPPING;
            gc->jog_decaying = true;
            gc->stall_latched = true;
            for (unsigned i = 0; i < GC_AXES; ++i) {
                if (mask & (1u << i)) { gc->vref[i] = 0.0f; gc->integral[i] = 0.0f; gc->stall_us[i] = 0; }
            }
            memset(gc->out_current, 0, sizeof gc->out_current);
        }
    }
    gc->out_current[3] = 0;
#endif
}

/* ===================== TASK-035 gantry_position 策略 ===================== */
#if defined(GC_POSITION_POLICY)
static float axis_ilim_eff(const GantryCore *gc, unsigned i)
{
    const float lim = gc->axis_ilim[i] > 0.0f ? gc->axis_ilim[i] : gc->current_param;
    return clampf(lim, 100.0f, GC_MAX_CURRENT);
}

static void clear_log_terms(GantryCore *gc)
{
    for (unsigned i = 0; i < GC_AXES; ++i) {
        gc->log_target[i] = phys_abs(gc, i);
        gc->log_kff[i] = 0.0f;
        gc->log_pi[i] = 0.0f;
        gc->log_sync[i] = 0.0f;
        gc->log_u_before[i] = 0.0f;
        gc->log_u_after[i] = 0.0f;
    }
}

static uint32_t gc_command_position(GantryCore *gc, uint32_t cmd, int32_t arg0, int32_t arg1,
                                    int32_t arg2, uint32_t now_us)
{
    gc->move_reject = GC_MOVE_REJ_NONE;
    switch (cmd) {
    case GC_CMD_ARM:
        if (gc->state == GC_ST_FAULT) { gc->last_status = GC_RES_REJECTED; return GC_RES_REJECTED; }
        if (gc->state == GC_ST_DISABLED || gc->state == GC_ST_ARMED) {
            if (!feedback_ok_active(gc, 0x7u, now_us)) { gc->last_status = GC_RES_REJECTED; return GC_RES_REJECTED; }
            gc->state = GC_ST_HOLD;
            gc->hold_mask = 0x7u;
            gc->move_mask = 0u;
            gc->move_result = GC_MOVE_RES_NONE;
            gc->move_done_mask = 0u;
            gc->stall_latched = false;
            gc->hold_input_lost = false;
            gc->need_fresh_cmd = false;
            gc->active_ilim = gc->current_param;
            for (unsigned i = 0; i < GC_AXES; ++i) {
                gc->axis_ilim[i] = gc->current_param;
                gc->hold_pos[i] = phys_abs(gc, i);
                gc->ref[i] = gc->hold_pos[i];
                gc->vref[i] = 0.0f;
                gc->integral[i] = 0.0f;
                gc->speed_integral[i] = 0.0f;
                gc->hold_integral[i] = 0.0f;
                gc->last_u[i] = 0.0f;
                gc->v_phys[i] = 0.0f;
                gc->hold_drift_us[i] = 0u;
                gc->stall_us[i] = 0u;
                gc->dir_bad_us[i] = 0u;
                gc->move_stable_us[i] = 0u;
            }
            gc->lift_arm_diff = phys_abs(gc, 0) - phys_abs(gc, 1);
            gc->lift_diff_now = (phys_abs(gc, 0) - phys_abs(gc, 1)) - gc->lift_diff_base;
            gc->lift_sync_active = 0; gc->lift_progress = 0.0f; gc->lift_vprogress = 0.0f;
            gc->hold_reinit_mask = 0u;
            gc->limit_bypass_lo = 0; gc->limit_bypass_hi = 0;
            for (unsigned i = 0; i < GC_AXES; ++i) {
                float lo, hi;
                if (!axis_limit_range(gc, i, &lo, &hi)) continue;
                const float p = phys_abs(gc, i);
                if (p < lo - GC_LIMIT_BAND) gc->limit_bypass_lo |= (uint8_t)(1u << i);
                if (p > hi + GC_LIMIT_BAND) gc->limit_bypass_hi |= (uint8_t)(1u << i);
            }
            memset(gc->out_current, 0, sizeof gc->out_current);
        }
        /* 重复ARM：保留现有支撑目标/积分/限幅，不重置 */
        gc->last_status = GC_RES_OK;
        return GC_RES_OK;
    case GC_CMD_DISARM:
        gc->state = GC_ST_DISABLED;
        gc->hold_mask = 0u;
        gc->move_mask = 0u;
        gc->stall_latched = false;
        gc->hold_input_lost = false;
        gc->need_fresh_cmd = false;
        gc->fault_descend = false; gc->fault_descend_us = 0u;
        gc->lift_sync_active = 0; gc->hold_reinit_mask = 0u;
        memset(gc->out_current, 0, sizeof gc->out_current);
        for (unsigned i = 0; i < GC_AXES; ++i) {
            gc->vref[i] = 0.0f; gc->integral[i] = 0.0f;
            gc->speed_integral[i] = 0.0f; gc->hold_integral[i] = 0.0f; gc->last_u[i] = 0.0f;
        }
        gc->last_status = GC_RES_OK;
        return GC_RES_OK;
    case GC_CMD_HOLD:
        if (gc->state == GC_ST_FAULT) { gc->last_status = GC_RES_REJECTED; return GC_RES_REJECTED; }
        if (gc->state == GC_ST_DISABLED) { gc->last_status = GC_RES_REJECTED; return GC_RES_REJECTED; }
        if (gc->state == GC_ST_HOLD) { gc->last_status = GC_RES_OK; return GC_RES_OK; }
        if (gc->state == GC_ST_MOVE) gc->move_result = GC_MOVE_RES_ABORTED;
        if (gc->state == GC_ST_JOG || gc->state == GC_ST_MOVE || gc->state == GC_ST_STOPPING) {
            gc->state = GC_ST_STOPPING;
            gc->lift_sync_active = 0;
        }
        gc->last_status = GC_RES_OK;
        return GC_RES_OK;
    case GC_CMD_ESTOP:
        gc_fault(gc, GC_FAULT_ESTOP, 0);
        gc->last_status = GC_RES_OK;
        return GC_RES_OK;
    case GC_CMD_ZERO: {
        if (gc->state == GC_ST_JOG || gc->state == GC_ST_STOPPING || gc->state == GC_ST_MOVE) {
            gc->last_status = GC_RES_REJECTED; return GC_RES_REJECTED;
        }
        if (!feedback_ok_active(gc, 0x7u, now_us)) { gc->last_status = GC_RES_REJECTED; return GC_RES_REJECTED; }
        for (unsigned i = 0; i < GC_AXES; ++i)
            if (abs(gc->raw_rpm[i]) > 5 || !gc->cont_valid[i]) { gc->last_status = GC_RES_REJECTED; return GC_RES_REJECTED; }
        for (unsigned i = 0; i < GC_AXES; ++i) gc->zero_counts[i] = gc->cum_counts[i];
        gc->zero_valid = true;
        gc->endpoint_mask = 0u; gc->limit_mask = 0u; gc->move_done_mask = 0u;
        if (gc->state == GC_ST_HOLD || gc->state == GC_ST_ARMED) {
            for (unsigned i = 0; i < GC_AXES; ++i) {
                gc->hold_pos[i] = phys_abs(gc, i);
                gc->ref[i] = gc->hold_pos[i];
                gc->hold_drift_us[i] = 0u;
            }
        }
        gc->lift_diff_base = phys_abs(gc, 0) - phys_abs(gc, 1);
        gc->lift_arm_diff = gc->lift_diff_base;
        gc->lift_diff_now = 0.0f;
        gc->limit_bypass_lo = 0; gc->limit_bypass_hi = 0;
        gc->last_status = GC_RES_OK;
        return GC_RES_OK;
    }
    case GC_CMD_SET_SIGN:
        if (arg0 < 0 || arg0 >= GC_AXES || (arg1 != 1 && arg1 != -1) ||
            gc->state == GC_ST_JOG || gc->state == GC_ST_STOPPING ||
            gc->state == GC_ST_HOLD || gc->state == GC_ST_MOVE) {
            gc->last_status = GC_RES_REJECTED; return GC_RES_REJECTED;
        }
        gc->sign[arg0] = arg1;
        gc->zero_valid = false; gc->endpoint_mask = 0u; gc->limit_mask = 0u;
        gc->v_phys[arg0] = 0.0f; gc->integral[arg0] = 0.0f; gc->vref[arg0] = 0.0f;
        gc->last_status = GC_RES_OK;
        return GC_RES_OK;
    case GC_CMD_RECORD_ENDPOINT: {
        if (!gc->zero_valid || gc->state == GC_ST_JOG || gc->state == GC_ST_STOPPING ||
            gc->state == GC_ST_MOVE) {
            gc->last_status = GC_RES_REJECTED; return GC_RES_REJECTED;
        }
        const uint8_t need = (arg0 <= GC_EP_LIFT_HIGH) ? 0x3u : 0x4u;
        if (!feedback_ok_active(gc, need, now_us)) { gc->last_status = GC_RES_REJECTED; return GC_RES_REJECTED; }
        for (unsigned i = 0; i < GC_AXES; ++i)
            if ((need & (1u << i)) && abs(gc->raw_rpm[i]) > 5) { gc->last_status = GC_RES_REJECTED; return GC_RES_REJECTED; }
        if (arg0 == GC_EP_LIFT_LOW || arg0 == GC_EP_LIFT_HIGH) {
            const int32_t p0 = (int32_t)lroundf(gc_phys_pos(gc, GC_AXIS_LIFT_L));
            const int32_t p1 = (int32_t)lroundf(gc_phys_pos(gc, GC_AXIS_LIFT_R));
            if (arg0 == GC_EP_LIFT_LOW) { gc->lift_low[0] = p0; gc->lift_low[1] = p1; gc->endpoint_mask |= 1u; }
            else { gc->lift_high[0] = p0; gc->lift_high[1] = p1; gc->endpoint_mask |= 2u; }
        } else if (arg0 == GC_EP_EXT_LOW || arg0 == GC_EP_EXT_HIGH) {
            const int32_t p = (int32_t)lroundf(gc_phys_pos(gc, GC_AXIS_EXTEND));
            if (arg0 == GC_EP_EXT_LOW) { gc->ext_low = p; gc->endpoint_mask |= 4u; }
            else { gc->ext_high = p; gc->endpoint_mask |= 8u; }
        } else { gc->last_status = GC_RES_REJECTED; return GC_RES_REJECTED; }
        recompute_limits(gc);
        if (((arg0 <= GC_EP_LIFT_HIGH) && (gc->endpoint_mask & 0x3u) == 0x3u && !(gc->limit_mask & 1u)) ||
            ((arg0 > GC_EP_LIFT_HIGH) && (gc->endpoint_mask & 0xCu) == 0xCu && !(gc->limit_mask & 2u))) {
            gc->last_status = GC_RES_REJECTED; return GC_RES_REJECTED;
        }
        gc->last_status = GC_RES_OK; return GC_RES_OK;
    }
    case GC_CMD_SET_PARAM:
        if (gc->state == GC_ST_JOG || gc->state == GC_ST_STOPPING || gc->state == GC_ST_MOVE) {
            gc->last_status = GC_RES_REJECTED; return GC_RES_REJECTED;
        }
        if (arg0 == GC_PARAM_RPM) gc->rpm_param = clampf((float)arg1, 1.0f, GC_MAX_RPM);
        else if (arg0 == GC_PARAM_CURRENT) gc->current_param = clampf((float)arg1, 100.0f, GC_MAX_CURRENT);
        else if (arg0 == GC_PARAM_SYNC_LIMIT) gc->sync_limit = clampf((float)arg1, 50.0f, 20000.0f);
        else { gc->last_status = GC_RES_REJECTED; return GC_RES_REJECTED; }
        gc->last_status = GC_RES_OK; return GC_RES_OK;
    case GC_CMD_RESET_FAULT:
        if (gc->state == GC_ST_FAULT) {
            gc->fault = 0; gc->fault_detail = 0; gc->state = GC_ST_DISABLED;
            gc->hold_mask = 0u; gc->move_mask = 0u; gc->move_result = GC_MOVE_RES_NONE;
            gc->need_fresh_cmd = false; gc->lift_diff_now = 0.0f;
        }
        gc->last_status = GC_RES_OK; return GC_RES_OK;
    case GC_CMD_MOVE_TO: {
        if (gc->state == GC_ST_FAULT) { gc->move_reject = GC_MOVE_REJ_NOT_HOLD; goto rej; }
        if (gc->state == GC_ST_MOVE || gc->move_mask != 0u) {
            /* 忙时拒绝不覆盖在途任务结果 */
            gc->move_reject = GC_MOVE_REJ_BUSY;
            gc->move_reject_seq++;
            gc->last_status = GC_RES_REJECTED;
            return GC_RES_REJECTED;
        }
        if (gc->state != GC_ST_HOLD) { gc->move_reject = GC_MOVE_REJ_NOT_HOLD; goto rej; }
        if (!gc->zero_valid) { gc->move_reject = GC_MOVE_REJ_UNCAL; goto rej; }
        if (!feedback_ok_active(gc, 0x7u, now_us)) { gc->move_reject = GC_MOVE_REJ_FEEDBACK; goto rej; }
        for (unsigned i = 0; i < GC_AXES; ++i)
            if (!gc->cont_valid[i]) { gc->move_reject = GC_MOVE_REJ_FEEDBACK; goto rej; }
        uint8_t mask;
        float targets[GC_AXES] = {0.0f, 0.0f, 0.0f};
        if (arg0 == 0) {
            if ((gc->endpoint_mask & 0x3u) != 0x3u || !(gc->limit_mask & 1u)) { gc->move_reject = GC_MOVE_REJ_UNCAL; goto rej; }
            mask = 0x3u;
            targets[0] = (float)arg1; targets[1] = (float)arg2;
            for (unsigned i = 0; i < 2; ++i) {
                const float lo = (float)gc->lift_low[i] + GC_LIMIT_BAND;
                const float hi = (float)gc->lift_high[i] - GC_LIMIT_BAND;
                if (targets[i] < lo || targets[i] > hi) { gc->move_reject = GC_MOVE_REJ_RANGE; goto rej; }
            }
        } else if (arg0 == 1) {
            if ((gc->endpoint_mask & 0xCu) != 0xCu || !(gc->limit_mask & 2u)) { gc->move_reject = GC_MOVE_REJ_UNCAL; goto rej; }
            mask = 0x4u;
            targets[2] = (float)arg1;
            const float lo = (float)gc->ext_low + GC_LIMIT_BAND;
            const float hi = (float)gc->ext_high - GC_LIMIT_BAND;
            if (targets[2] < lo || targets[2] > hi) { gc->move_reject = GC_MOVE_REJ_RANGE; goto rej; }
        } else {
            gc->move_reject = GC_MOVE_REJ_GROUP; goto rej;
        }
        gc->lift_sync_active = 0;
        if (mask == 0x3u) {
            const float p0 = phys_abs(gc, 0), p1 = phys_abs(gc, 1);
            const float d0 = targets[0] - p0, d1 = targets[1] - p1;
#if defined(GC_SYNC_DISABLED)
            /* 用户要求：同步逻辑先全部停用；左右升降各自独立按目标运行，无同步差拒绝/共享进度/冻结/同步电流修正 */
            (void)p0; (void)p1; (void)d0; (void)d1;
            gc->lift_progress = 1.0f;
            gc->lift_vprogress = 0.0f;
            gc->lift_sync_err = 0.0f;
            gc->lift_sync_ref = 0.0f; gc->lift_sync_vref = 0.0f;
            gc->lift_sync_active = 0;
            gc->move_ref[0] = targets[0]; gc->move_ref[1] = targets[1];
#else
            const bool mixed_dir = (d0 > 0.0f && d1 < 0.0f) || (d0 < 0.0f && d1 > 0.0f);
            if (mixed_dir && fmaxf(fabsf(d0), fabsf(d1)) > GC_TRIM_MAX_COUNTS) {
                gc->move_reject = GC_MOVE_REJ_TARGET; goto rej;
            }
            if (fabsf((targets[0] - targets[1]) - gc->lift_diff_base) > gc->sync_limit) {
                gc->move_reject = GC_MOVE_REJ_TARGET; goto rej;
            }
            gc->lift_sync_start[0] = p0; gc->lift_sync_start[1] = p1;
            gc->lift_sync_end[0] = targets[0]; gc->lift_sync_end[1] = targets[1];
            gc->lift_sync_delta[0] = d0; gc->lift_sync_delta[1] = d1;
            if (mixed_dir) {
                gc->lift_progress = 1.0f;
                gc->lift_vprogress = 0.0f;
                gc->lift_sync_err = 0.0f;
                gc->lift_sync_ref = 0.0f; gc->lift_sync_vref = 0.0f;
                gc->lift_sync_active = 0;
                gc->move_ref[0] = targets[0]; gc->move_ref[1] = targets[1];
            } else {
                gc->lift_progress = (fabsf(d0) < 0.5f && fabsf(d1) < 0.5f) ? 1.0f : 0.0f;
                gc->lift_vprogress = 0.0f;
                gc->lift_sync_err = 0.0f;
                gc->lift_sync_ref = 0.0f; gc->lift_sync_vref = 0.0f;
                gc->lift_sync_active = 1;
                gc->move_ref[0] = p0; gc->move_ref[1] = p1;
            }
#endif
        } else {
            gc->move_ref[2] = targets[2];
        }
        /* 记录请求目标；move_target 保持请求终点（执行终点=请求终点） */
        for (unsigned i = 0; i < 3; ++i) gc->move_req_target[i] = targets[i];
        gc->hold_mask &= (uint8_t)~mask;
        gc->hold_reinit_mask &= (uint8_t)~mask;
        gc->move_mask = mask;
        gc->move_group = (uint8_t)arg0;
        gc->move_target[0] = targets[0]; gc->move_target[1] = targets[1]; gc->move_target[2] = targets[2];
        for (unsigned i = 0; i < GC_AXES; ++i) {
            if (mask & (1u << i)) {
                gc->axis_ilim[i] = gc->current_param;
                gc->vref[i] = 0.0f;
                gc->move_stable_us[i] = 0u;
                gc->hold_drift_us[i] = 0u;
                /* 上升起步清速度积分避免旧HOLD支撑抵消ff_up；下降起步保留HOLD支撑连续性，避免释放支撑后自由下落 */
                float d_i = targets[i] - phys_abs(gc, i);
                if (d_i < -0.5f) {
                    const float ff_init = -gc->ff_down[i];
                    gc->speed_integral[i] = clampf(gc->last_u[i] - ff_init, -gc->current_param, gc->current_param);
                } else {
                    gc->speed_integral[i] = 0.0f;
                }
            }
        }
        float maxd = 0.0f;
        for (unsigned i = 0; i < GC_AXES; ++i) {
            if (mask & (1u << i)) {
                const float d = fabsf(targets[i] - phys_abs(gc, i));
                if (d > maxd) maxd = d;
            }
        }
        {
            const float vm = gc->rpm_param * COUNTS_PER_RPM;
            /* 中程/近目标留足调整与收敛时间：基础余量5s→20s */
            float est = (maxd > 0.5f) ? (maxd / vm + vm / GC_ACCEL_CPS2 + 20.0f) : 2.0f;
            if (est < 20.0f) est = 20.0f;
            if (est > 120.0f) est = 120.0f;
            gc->move_timeout_us = (uint32_t)(est * 1.0e6f);
        }
        gc->state = GC_ST_MOVE;
        gc->move_elapsed_us = 0u;
        gc->move_result = GC_MOVE_RES_RUNNING;
        gc->move_done_mask = 0u;
        gc->need_fresh_cmd = false;
        gc->last_hb_us = now_us;
        gc->hb_seen = true;
        gc->hold_input_lost = false;
        gc->last_status = GC_RES_OK;
        return GC_RES_OK;
    rej:
        gc->move_result = GC_MOVE_RES_REJECTED;
        gc->move_reject_seq++;
        gc->last_status = GC_RES_REJECTED;
        return GC_RES_REJECTED;
    }
    case GC_CMD_MOVE_STOP:
        if (gc->state == GC_ST_FAULT) { gc->last_status = GC_RES_REJECTED; return GC_RES_REJECTED; }
        if (gc->state == GC_ST_MOVE) { gc->move_result = GC_MOVE_RES_ABORTED; gc->state = GC_ST_STOPPING; gc->lift_sync_active = 0; }
        else if (gc->state == GC_ST_JOG) gc->state = GC_ST_STOPPING;
        gc->last_status = GC_RES_OK;
        return GC_RES_OK;
    case GC_CMD_SET_GAIN: {
        if (arg0 < 0 || arg0 >= (int32_t)GC_AXES || arg1 < 0 || arg1 > 10 ||
            gc->state == GC_ST_JOG || gc->state == GC_ST_STOPPING || gc->state == GC_ST_MOVE) {
            gc->last_status = GC_RES_REJECTED; return GC_RES_REJECTED;
        }
        float v = (float)arg2 / 1000.0f;
        switch (arg1) {
        case GC_GAIN_POS_KP: v = clampf(v, 0.0f, 20.0f); gc->pos_kp[arg0] = v; break;
        case GC_GAIN_POS_KD: v = clampf(v, 0.0f, 5.0f);  gc->pos_kd[arg0] = v; break;
        case GC_GAIN_VEL_KFF: v = clampf(v, 0.0f, 1.0f); gc->vel_kff[arg0] = v; break;
        case GC_GAIN_VEL_KP: v = clampf(v, 0.0f, 2.0f);  gc->vel_kp[arg0] = v; break;
        case GC_GAIN_VEL_KI: v = clampf(v, 0.0f, 5.0f);  gc->vel_ki[arg0] = v; break;
        case GC_GAIN_HOLD_KP: v = clampf(v, 0.0f, 20.0f); gc->hold_kp[arg0] = v; break;
        case GC_GAIN_HOLD_KI: v = clampf(v, 0.0f, 10.0f); gc->hold_ki[arg0] = v; break;
        case GC_GAIN_HOLD_KV: v = clampf(v, 0.0f, 2.0f); gc->hold_kv[arg0] = v; break;
        case GC_GAIN_FF_UP: gc->ff_up[arg0] = clampf((float)arg2, 0.0f, 16000.0f); break;
        case GC_GAIN_FF_DOWN: gc->ff_down[arg0] = clampf((float)arg2, 0.0f, 16000.0f); break;
        case GC_GAIN_HOLD_FF: gc->hold_ff[arg0] = clampf((float)arg2, 0.0f, 16000.0f); break;
        default: gc->last_status = GC_RES_REJECTED; return GC_RES_REJECTED;
        }
        gc->last_status = GC_RES_OK;
        return GC_RES_OK;
    }
    default:
        gc->last_status = GC_RES_REJECTED;
        return GC_RES_REJECTED;
    }
}

#if defined(GC_POSITION_POLICY)
/* 保护触发后的受控慢速下降：保持低目标下行速度，避免故障直接零电流掉下 */
static void gc_fault_descend_tick(GantryCore *gc, uint32_t now_us, uint32_t dt_us)
{
    const float dt = (float)dt_us * 1e-6f;
    if (!gc->zero_valid || !(gc->limit_mask & 1u) ||
        !gc_axis_fresh(gc, 0, now_us) || !gc_axis_fresh(gc, 1, now_us) ||
        !gc->cont_valid[0] || !gc->cont_valid[1]) {
        gc->fault_descend = false;
        memset(gc->out_current, 0, sizeof gc->out_current);
        return;
    }
    float lim = gc->current_param;
    if (lim > GC_FAULT_DESCEND_ILIM) lim = GC_FAULT_DESCEND_ILIM;
    if (lim < 100.0f) lim = 100.0f;
    const bool first = (gc->fault_descend_us == 0u);
    bool both_stopped = true;
    for (unsigned i = 0; i < 2; ++i) {
        const float pos = phys_abs(gc, i);
        const float low = (float)gc->lift_low[i];
        const float kp = GC_FAULT_KP;
        const float ki = GC_FAULT_KI;
        /* 距底位距离平滑限速：远处恒定慢速，近底位按 sqrt(2*a*dist) 平滑减速到0，避免硬切换极限环 */
        float dist = pos - (low + 100.0f);
        if (dist < 0.0f) dist = 0.0f;
        float vcap = sqrtf(2.0f * GC_FAULT_DESCEND_DECEL * dist);
        if (vcap > GC_FAULT_DESCEND_CPS) vcap = GC_FAULT_DESCEND_CPS;
        const float vtg = -vcap;
        if (first) {
            float base_u = gc->last_u[i];
            if (base_u < 0.0f) base_u = 0.0f;
            gc->speed_integral[i] = clampf(base_u, 0.0f, lim);
            gc->vref[i] = 0.0f;
        }
        const float dv = 4000.0f * dt;
        if (gc->vref[i] > vtg) gc->vref[i] = fmaxf(vtg, gc->vref[i] - dv);
        else if (gc->vref[i] < vtg) gc->vref[i] = fminf(vtg, gc->vref[i] + dv);
        const float kff = gc->vel_kff[i] * gc->vref[i];
        const float kp_term = kp * (gc->vref[i] - gc->v_phys[i]);
        float integ = clampf(gc->speed_integral[i] + ki * (gc->vref[i] - gc->v_phys[i]) * dt, -lim, lim);
        float u_try = kff + kp_term + integ;
        if (u_try > lim) integ = clampf(lim - kff - kp_term, -lim, lim);
        else if (u_try < -lim) integ = clampf(-lim - kff - kp_term, -lim, lim);
        gc->speed_integral[i] = integ;
        float u = kff + kp_term + integ;
        u = clampf(u, -lim, lim);
        float raw = clampf((float)gc->sign[i] * u, -lim, lim);
        gc->out_current[i] = (uint16_t)(int16_t)lroundf(raw);
        gc->last_u[i] = (float)gc->sign[i] * raw;
        gc->log_u_after[i] = raw;
        if (!(pos <= low + 200.0f && fabsf(gc->v_phys[i]) < 250.0f)) both_stopped = false;
    }
    gc->out_current[2] = 0u; gc->out_current[3] = 0u;
    gc->fault_descend_us += dt_us;
    if (both_stopped) {
        gc->fault_descend = false;
        memset(gc->out_current, 0, sizeof gc->out_current);
    }
}
#endif

static void gc_tick_position(GantryCore *gc, uint32_t now_us, uint32_t hb_seq, int32_t axis_in,
                             int32_t dir_in, int32_t rpm_in, int32_t current_in)
{
    const float dt = (float)GC_TICK_US * 1e-6f;
    const uint32_t dt_us = GC_TICK_US;
    memset(gc->out_current, 0, sizeof gc->out_current);
    clear_log_terms(gc);

    for (unsigned i = 0; i < GC_AXES; ++i) {
        if (gc->have_angle[i] && (uint32_t)(now_us - gc->last_fb_us[i]) > GC_FB_LOST_US) {
            gc->cont_valid[i] = false;
            gc->zero_valid = false; gc->endpoint_mask = 0u; gc->limit_mask = 0u;
            gc->v_phys[i] = 0.0f;
            if (gc->state != GC_ST_DISABLED && gc->state != GC_ST_FAULT)
                gc_fault(gc, GC_FAULT_FEEDBACK, (int32_t)i);
            if (gc->state == GC_ST_FAULT) return;
        }
    }
    if (gc->state == GC_ST_FAULT) {
        if (gc->fault_descend) gc_fault_descend_tick(gc, now_us, dt_us);
        return;
    }
    if (gc->state == GC_ST_DISABLED) return;

    /* ---- 心跳：超时=运动轴停止、保持轴继续支撑、自动恢复禁止 ---- */
    const bool lost_before = (!gc->hb_seen) ||
        ((uint32_t)(now_us - gc->last_hb_us) > GC_CMD_TIMEOUT_US);
    if (lost_before) {
        if (!gc->hold_input_lost) gc->need_fresh_cmd = true;
        gc->hold_input_lost = true;
        if (gc->state == GC_ST_JOG || gc->state == GC_ST_MOVE) {
            if (gc->state == GC_ST_MOVE) gc->move_result = GC_MOVE_RES_ABORTED;
            gc->state = GC_ST_STOPPING;
            gc->need_fresh_cmd = true;
        }
    }
    const bool hb_new = (hb_seq != gc->last_hb_seq);
    if (hb_new) {
        gc->last_hb_seq = hb_seq;
        gc->last_hb_us = now_us;
        gc->hb_seen = true;
        gc->hold_input_lost = false;
        if (lost_before) gc->need_fresh_cmd = true;
        const bool valid_jog = ((axis_in == 0 || axis_in == 1) && (dir_in == 1 || dir_in == -1));
        if (gc->need_fresh_cmd) {
            if (!valid_jog) gc->need_fresh_cmd = false; /* 中立心跳解除失联锁存 */
        } else if (valid_jog) {
            if (gc->state == GC_ST_HOLD || gc->state == GC_ST_JOG) {
                const uint8_t mask = axis_mask(axis_in);
                if (gc->state == GC_ST_JOG && (gc->jog_axis != axis_in || gc->jog_dir != dir_in)) {
                    /* 切换组：旧运动轴转为保持当前实际位置，保留其积分/目标 */
                    for (unsigned i = 0; i < GC_AXES; ++i)
                        if (gc->move_mask & (1u << i)) {
                            gc->hold_pos[i] = phys_abs(gc, i);
                            gc->ref[i] = gc->hold_pos[i];
                            gc->vref[i] = 0.0f;
                            gc->hold_drift_us[i] = 0u;
                        }
                    gc->hold_mask |= gc->move_mask;
                    gc->move_mask = 0u;
                    gc->state = GC_ST_HOLD;
                }
                if (!feedback_ok_active(gc, mask, now_us)) { gc_fault(gc, GC_FAULT_FEEDBACK, axis_in); return; }
                const bool starting = (gc->state != GC_ST_JOG);
                if (starting) {
                    gc->hold_mask &= (uint8_t)~mask;
                    gc->move_mask = mask;
                    gc->jog_axis = axis_in;
                    gc->jog_dir = dir_in;
                    gc->jog_start_us = now_us;
                    gc->stall_latched = false;
                    for (unsigned i = 0; i < GC_AXES; ++i) {
                        if (mask & (1u << i)) {
                            gc->vref[i] = 0.0f;
                            gc->ref[i] = phys_abs(gc, i);
                            gc->hold_drift_us[i] = 0u;
                            gc->stall_us[i] = 0u;
                            gc->dir_bad_us[i] = 0u;
                            float ff_init = (dir_in > 0) ? gc->ff_up[i] : -gc->ff_down[i];
                            gc->speed_integral[i] = clampf(gc->last_u[i] - ff_init, -gc->current_param, gc->current_param);
                        }
                    }
                    gc->state = GC_ST_JOG;
                }
                gc->jog_rpm = (int32_t)clampf((float)rpm_in, 1.0f, gc->rpm_param);
                const float jc = clampf((float)current_in, 100.0f, gc->current_param);
                gc->jog_current = (int32_t)jc;
                gc->active_ilim = jc;
                for (unsigned i = 0; i < GC_AXES; ++i)
                    if (mask & (1u << i)) gc->axis_ilim[i] = jc;
            }
        }
    }

    /* ---- 活动轴基本保护（三轴独立，含保持轴） ---- */
    const uint8_t active = (uint8_t)(gc->hold_mask | gc->move_mask);
    if (active == 0u) return;
    if (!feedback_ok_active(gc, active, now_us)) { gc_fault(gc, GC_FAULT_FEEDBACK, 0); return; }
    for (unsigned i = 0; i < GC_AXES; ++i) {
        if (!(active & (1u << i))) continue;
        if (gc->temp[i] >= 80) { gc_fault(gc, GC_FAULT_TEMP, (int32_t)i); return; }
        const float lim = axis_ilim_eff(gc, i);
        if (abs(gc->raw_current[i]) > (int32_t)lim + 1200) { gc_fault(gc, GC_FAULT_OVERLOAD, (int32_t)i); return; }
    }
    /* 定点/停止/保持运行中按实测位置核对各轴端点余量；越界按保护处理 */
    for (unsigned i = 0; i < GC_AXES; ++i) {
        if (!(active & (1u << i))) continue;
        float lo, hi;
        if (!axis_limit_range(gc, i, &lo, &hi)) continue;
        const float p = phys_abs(gc, i);
        if ((gc->limit_bypass_lo & (1u << i)) && p >= lo - GC_LIMIT_BAND)
            gc->limit_bypass_lo &= (uint8_t)~(1u << i);
        if ((gc->limit_bypass_hi & (1u << i)) && p <= hi + GC_LIMIT_BAND)
            gc->limit_bypass_hi &= (uint8_t)~(1u << i);
        if (p > hi + GC_LIMIT_MARGIN && !(gc->limit_bypass_hi & (1u << i))) {
            gc_fault(gc, GC_FAULT_LIMIT, (int32_t)i); return;
        }
        if (p < lo - GC_LIMIT_MARGIN && !(gc->limit_bypass_lo & (1u << i))) {
            gc_fault(gc, GC_FAULT_LIMIT, (int32_t)i); return;
        }
    }
    if ((active & 0x3u) == 0x3u) {
        gc->lift_diff_now = (phys_abs(gc, 0) - phys_abs(gc, 1)) - gc->lift_diff_base;
#if !defined(GC_SYNC_DISABLED)
        if (fabsf(gc->lift_diff_now) > gc->sync_limit) {
            gc_fault(gc, GC_FAULT_SKEW, (int32_t)lroundf(gc->lift_diff_now));
            return;
        }
#endif
    } else {
        gc->lift_diff_now = 0.0f;
    }

    /* ---- 状态机：STOPPING/JOG/MOVE 轨迹与保持分组 ---- */
    if (gc->state == GC_ST_STOPPING) {
        bool stopped = true;
        for (unsigned i = 0; i < GC_AXES; ++i) {
            if (!(gc->move_mask & (1u << i))) continue;
            const float dv = GC_DECEL_CPS2 * dt;
            if (gc->vref[i] > 0.0f) gc->vref[i] = fmaxf(0.0f, gc->vref[i] - dv);
            else if (gc->vref[i] < 0.0f) gc->vref[i] = fminf(0.0f, gc->vref[i] + dv);
            if (fabsf(gc->vref[i]) > GC_STOP_V || fabsf(gc->v_phys[i]) > 120.0f) stopped = false;
        }
        if (stopped && gc->move_mask != 0u) {
            for (unsigned i = 0; i < GC_AXES; ++i) {
                if (gc->move_mask & (1u << i)) {
                    gc->hold_pos[i] = phys_abs(gc, i);
                    gc->ref[i] = gc->hold_pos[i];
                    gc->vref[i] = 0.0f;
                    gc->hold_drift_us[i] = 0u;
                    gc->move_stable_us[i] = 0u;
                    /* 从STOPPING进入HOLD：不沿用停稳前的last_u（可能反向/偏弱），
                     * 清零保持积分，由hold_ff+保持PI重新建立支撑，避免停机后下沉。 */
                    gc->hold_integral[i] = 0.0f;
                }
            }
            gc->hold_reinit_mask &= (uint8_t)~gc->move_mask;
            gc->hold_mask |= gc->move_mask;
            gc->move_mask = 0u;
            gc->state = GC_ST_HOLD;
        }
    } else if (gc->state == GC_ST_JOG) {
        float v_allow = (float)gc->jog_rpm * COUNTS_PER_RPM;
        bool block = false;
        for (unsigned i = 0; i < GC_AXES; ++i) {
            if (!(gc->move_mask & (1u << i))) continue;
            if (gc->zero_valid) {
                const float pos = phys_abs(gc, i);
                bool has = false;
                float lo = 0.0f, hi = 0.0f;
                if (i < 2 && (gc->limit_mask & 1u)) { has = true; lo = (float)gc->lift_low[i]; hi = (float)gc->lift_high[i]; }
                else if (i == 2 && (gc->limit_mask & 2u)) { has = true; lo = (float)gc->ext_min; hi = (float)gc->ext_max; }
                if (has) {
                    if ((gc->jog_dir > 0 && pos >= hi - GC_LIMIT_BAND) ||
                        (gc->jog_dir < 0 && pos <= lo + GC_LIMIT_BAND)) block = true;
                    const float rem = gc->jog_dir > 0 ? hi - pos : pos - lo;
                    float usable = rem - GC_LIMIT_BAND;
                    if (usable < 0.0f) usable = 0.0f;
                    const float vs = sqrtf(2.0f * GC_BRAKE_PLAN_CPS2 * usable);
                    if (vs < v_allow) v_allow = vs;
                    if ((gc->jog_dir > 0 && pos > hi + GC_LIMIT_MARGIN) ||
                        (gc->jog_dir < 0 && pos < lo - GC_LIMIT_MARGIN)) {
                        gc_fault(gc, GC_FAULT_LIMIT, (int32_t)i);
                        return;
                    }
                }
            }
        }
        if (block) v_allow = 0.0f;
        for (unsigned i = 0; i < GC_AXES; ++i) {
            if (!(gc->move_mask & (1u << i))) continue;
            float vtg = (float)gc->jog_dir * v_allow;
            if (gc->temp[i] >= 55) vtg *= 0.5f;
            const float dv = GC_ACCEL_CPS2 * dt;
            if (gc->vref[i] < vtg) gc->vref[i] = fminf(vtg, gc->vref[i] + dv);
            else if (gc->vref[i] > vtg) gc->vref[i] = fmaxf(vtg, gc->vref[i] - dv);
            gc->ref[i] += gc->vref[i] * dt;
        }
    } else if (gc->state == GC_ST_MOVE) {
        gc->move_elapsed_us += dt_us;
        bool all_done = true;
        const float vmax_rpm = gc->rpm_param * COUNTS_PER_RPM;
        if (gc->move_group == 0u && gc->lift_sync_active && gc->move_mask == 0x3u) {
            /* 左右升降同步：归一化共同进度 + 各自请求目标插值；相对规划参考误差同步；
             * 冻结只停共同进度并限制领先侧制动/落后侧追赶，不反向拉回。 */
            float refp[2], errp[2];
            for (unsigned i = 0; i < 2; ++i) {
                refp[i] = gc->lift_sync_start[i] + gc->lift_progress * gc->lift_sync_delta[i];
                gc->move_ref[i] = refp[i];
                errp[i] = phys_abs(gc, i) - refp[i]; /* 正=领先，负=落后 */
            }
            const float e_sync = fabsf(errp[0] - errp[1]);
            gc->lift_sync_err = e_sync;
            /* 提前制动：按当前沿程实际速度差估算减速期间还会增加的同步差 */
            float lead_extra = 0.0f;
            {
                const float dir0 = (gc->lift_sync_delta[0] >= 0.0f) ? 1.0f : -1.0f;
                const float dir1 = (gc->lift_sync_delta[1] >= 0.0f) ? 1.0f : -1.0f;
                const float va0 = dir0 * gc->v_phys[0]; /* 沿进度方向速度 */
                const float va1 = dir1 * gc->v_phys[1];
                const float lead_v = (fabsf(errp[0]) >= fabsf(errp[1])) ? va0 : va1;
                const float lag_v = (fabsf(errp[0]) >= fabsf(errp[1])) ? va1 : va0;
                if (lead_v > lag_v && lead_v > 0.0f) {
                    const float lv = fmaxf(lead_v, 0.0f), gv = fmaxf(lag_v, 0.0f);
                    lead_extra = (lv * lv - gv * gv) / (2.0f * GC_ACCEL_CPS2);
                }
            }
            const float e_pred = e_sync + lead_extra;
            const float hard = fmaxf(gc->sync_limit, 50.0f);
            float stop = fminf(0.75f * hard, hard - 5.0f);
            if (stop < 20.0f) stop = 20.0f;
            float slow = fminf(0.25f * hard, 0.5f * stop);
            float scale = 1.0f;
            if (e_pred >= stop) scale = 0.0f;
            else if (e_pred > slow) scale = 1.0f - 0.75f * (e_pred - slow) / (stop - slow);
            float lag_max = fmaxf(fabsf(errp[0]), fabsf(errp[1]));
            if (lag_max > 2000.0f) {
                float a = 1.0f - (lag_max - 2000.0f) / 3000.0f;
                if (a < 0.0f) a = 0.0f;
                if (a < scale) scale = a;
            }
            /* 按各轴剩余目标/端点制动/加速度约束规划共同进度速度 */
            float pdot_max = 1.0e9f, pdot_acc = 1.0e9f;
            for (unsigned i = 0; i < 2; ++i) {
                const float ad = fabsf(gc->lift_sync_delta[i]);
                if (ad < 0.5f) continue;
                const float rem_i = ad * fmaxf(0.0f, 1.0f - gc->lift_progress);
                float vcap = fminf(vmax_rpm, sqrtf(2.0f * GC_BRAKE_PLAN_CPS2 * fmaxf(rem_i, 1.0f)));
                float lo, hi;
                if (axis_limit_range(gc, i, &lo, &hi)) {
                    const float dir = (gc->lift_sync_delta[i] > 0.0f) ? 1.0f : -1.0f;
                    const float p = phys_abs(gc, i);
                    const float ep_rem = (dir > 0.0f) ? ((hi - GC_LIMIT_BAND) - p) : (p - (lo + GC_LIMIT_BAND));
                    const float v_ep = sqrtf(2.0f * GC_BRAKE_PLAN_CPS2 * fmaxf(ep_rem, 0.0f));
                    if (v_ep < vcap) vcap = v_ep;
                }
                pdot_max = fminf(pdot_max, vcap / ad);
                pdot_acc = fminf(pdot_acc, GC_ACCEL_CPS2 / ad);
            }
            if (pdot_max > 1.0e8f) { gc->lift_progress = 1.0f; pdot_max = 0.0f; pdot_acc = 1.0f; }
            if (gc->lift_progress >= 1.0f - 1.0e-6f) pdot_max = 0.0f;
            float pdot_des = pdot_max * scale;
            if (scale <= 0.0f) {
                gc->lift_vprogress = 0.0f; /* 冻结：参考实际增量严格为0 */
            } else {
                float step_p = pdot_acc * dt;
                if (step_p < 0.0f) step_p = 0.0f;
                if (gc->lift_vprogress < pdot_des - step_p) gc->lift_vprogress += step_p;
                else if (gc->lift_vprogress > pdot_des + step_p) gc->lift_vprogress -= step_p;
                else gc->lift_vprogress = pdot_des;
                if (gc->lift_vprogress < 0.0f) gc->lift_vprogress = 0.0f;
            }
            float new_prog = gc->lift_progress + gc->lift_vprogress * dt;
            if (new_prog >= 1.0f) { new_prog = 1.0f; gc->lift_vprogress = 0.0f; }
            if (new_prog < 0.0f) { new_prog = 0.0f; gc->lift_vprogress = 0.0f; }
            gc->lift_progress = new_prog;
            gc->lift_sync_ref = gc->lift_progress; /* 兼容字段：归一化进度 */
            gc->lift_sync_vref = gc->lift_vprogress;
            const float catch_cap = fmaxf(1500.0f, 0.25f * vmax_rpm);
            for (unsigned i = 0; i < 2; ++i) {
                const float pos = phys_abs(gc, i);
                const float ref_i = gc->lift_sync_start[i] + gc->lift_progress * gc->lift_sync_delta[i];
                gc->move_ref[i] = ref_i;
                const float delta_i = gc->lift_sync_delta[i];
                float vdes;
                if (fabsf(delta_i) < 0.5f) {
                    const float err = ref_i - pos;
                    vdes = clampf(gc->pos_kp[i] * err - gc->pos_kd[i] * gc->v_phys[i], -vmax_rpm, vmax_rpm);
                } else {
                    const float dir = (delta_i > 0.0f) ? 1.0f : -1.0f;
                    const float err_along = dir * (pos - ref_i); /* 正=领先 */
                    const float v_along = dir * gc->v_phys[i];
                    const float feed_along = gc->lift_vprogress * fabsf(delta_i);
                    float vdes_along = feed_along - gc->pos_kp[i] * err_along - gc->pos_kd[i] * v_along;
                    const float hi = fminf(vmax_rpm, feed_along + catch_cap);
                    if (vdes_along > hi) vdes_along = hi;
                    const bool ref_done_now = gc->lift_progress >= 1.0f - 1.0e-5f;
                    if (ref_done_now && err_along > GC_MOVE_POS_TOL && vdes_along < 0.0f) {
                        /* 到位后小误差受控反向纠偏（有界），避免无法回到到位窗或反复拉扯 */
                        if (vdes_along < -catch_cap) vdes_along = -catch_cap;
                    } else if (vdes_along < 0.0f) {
                        vdes_along = 0.0f; /* 行程中领先侧最多停住，不反向拉扯 */
                    }
                    vdes = dir * vdes_along;
                }
                if (gc->vref[i] * vdes < 0.0f) gc->speed_integral[i] = 0.0f;
                const float step = GC_ACCEL_CPS2 * dt;
                if (gc->vref[i] < vdes - step) gc->vref[i] += step;
                else if (gc->vref[i] > vdes + step) gc->vref[i] -= step;
                else gc->vref[i] = vdes;
                const float err_final = gc->move_target[i] - pos;
                const bool ref_done = gc->lift_progress >= 1.0f - 1.0e-5f;
                const bool stable = ref_done && (fabsf(err_final) <= GC_MOVE_POS_TOL) &&
                                    (fabsf(gc->v_phys[i]) <= GC_MOVE_VEL_TOL);
                if (stable) gc->move_stable_us[i] += dt_us;
                else gc->move_stable_us[i] = 0u;
                if (gc->move_stable_us[i] >= GC_MOVE_STABLE_US) gc->move_done_mask |= (uint8_t)(1u << i);
                else gc->move_done_mask &= (uint8_t)~(1u << i);
                if (gc->move_stable_us[i] < GC_MOVE_STABLE_US) all_done = false;
            }
        } else {
            for (unsigned i = 0; i < GC_AXES; ++i) {
                if (!(gc->move_mask & (1u << i))) continue;
                const float pos = phys_abs(gc, i);
                const float err = gc->move_target[i] - pos;
                const bool stable = (fabsf(err) <= GC_MOVE_POS_TOL) && (fabsf(gc->v_phys[i]) <= GC_MOVE_VEL_TOL);
                if (stable) gc->move_stable_us[i] += dt_us;
                else gc->move_stable_us[i] = 0u;
                if (gc->move_stable_us[i] >= GC_MOVE_STABLE_US) gc->move_done_mask |= (uint8_t)(1u << i);
                else gc->move_done_mask &= (uint8_t)~(1u << i);
                if (gc->move_stable_us[i] < GC_MOVE_STABLE_US) all_done = false;
                float vmax = fminf(vmax_rpm, sqrtf(2.0f * GC_BRAKE_PLAN_CPS2 * fmaxf(fabsf(err), 1.0f)));
                {
                    float lo, hi;
                    if (axis_limit_range(gc, i, &lo, &hi)) {
                        const float ep_rem = (err >= 0.0f) ? ((hi - GC_LIMIT_BAND) - pos) : (pos - (lo + GC_LIMIT_BAND));
                        const float v_ep = sqrtf(2.0f * GC_BRAKE_PLAN_CPS2 * fmaxf(ep_rem, 0.0f));
                        if (v_ep < vmax) vmax = v_ep;
                    }
                }
                const float vdes = clampf(gc->pos_kp[i] * err - gc->pos_kd[i] * gc->v_phys[i], -vmax, vmax);
                if (gc->vref[i] * vdes < 0.0f) gc->speed_integral[i] = 0.0f;
                const float step = GC_ACCEL_CPS2 * dt;
                if (gc->vref[i] < vdes - step) gc->vref[i] += step;
                else if (gc->vref[i] > vdes + step) gc->vref[i] -= step;
                else gc->vref[i] = vdes;
                if (fabsf(pos) > fabsf((float)GC_MAX_RPM * COUNTS_PER_RPM)) { /* 防溢出占位 */ }
            }
        }
        if (all_done) {
            gc->move_done_mask = gc->move_mask;
            for (unsigned i = 0; i < GC_AXES; ++i) {
                if (gc->move_mask & (1u << i)) {
                    gc->hold_pos[i] = gc->move_target[i]; /* 保持原始请求终点 */
                    gc->ref[i] = gc->hold_pos[i];
                    gc->vref[i] = 0.0f;
                    gc->hold_drift_us[i] = 0u;
                    gc->move_stable_us[i] = 0u;
                }
            }
            gc->hold_reinit_mask |= gc->move_mask;
            gc->hold_mask |= gc->move_mask;
            gc->move_mask = 0u;
            gc->state = GC_ST_HOLD;
            gc->move_result = GC_MOVE_RES_DONE;
            gc->lift_sync_active = 0;
        } else if (gc->move_elapsed_us >= gc->move_timeout_us) {
            gc->move_result = GC_MOVE_RES_TIMEOUT;
            gc->state = GC_ST_STOPPING;
            gc->lift_sync_active = 0;
        }
    }

    const uint8_t act2 = (uint8_t)(gc->hold_mask | gc->move_mask);
    if (act2 == 0u) return;

    /* ---- 同步修正只在电流控制层一次生效（升降MOVE外环除外） ---- */
    float sync_term[GC_AXES] = {0.0f, 0.0f, 0.0f};
#if !defined(GC_SYNC_DISABLED)
    if ((act2 & 0x3u) == 0x3u && !(gc->state == GC_ST_MOVE && gc->move_mask == 0x3u)) {
        const float corr = GC_SYNC_K * gc->lift_diff_now;
        sync_term[0] = -corr;
        sync_term[1] = +corr;
    }
#endif

    /* ---- 各轴输出 ---- */
    bool stall_stop = false;
    for (unsigned i = 0; i < GC_AXES; ++i) {
        if (!(act2 & (1u << i))) continue;
        const float lim = axis_ilim_eff(gc, i);
        const float pos = phys_abs(gc, i);
        const bool is_hold = (gc->hold_mask & (1u << i)) != 0u;
        const float vp = gc->v_phys[i];
        float kff = 0.0f, pi = 0.0f, u = 0.0f;
        if (is_hold) {
            const float err = gc->hold_pos[i] - pos;
            gc->ref[i] = gc->hold_pos[i];
            gc->vref[i] = 0.0f;
            if (fabsf(err) > GC_HOLD_TOL) {
                gc->hold_drift_us[i] += dt_us;
                if (gc->hold_drift_us[i] >= 500000u) { gc_fault(gc, GC_FAULT_HOLD_LOST, (int32_t)i); return; }
            } else gc->hold_drift_us[i] = 0u;
            const float prop = gc->hold_kp[i] * err + gc->hold_kv[i] * (0.0f - vp);
            if (gc->hold_reinit_mask & (1u << i)) {
                /* 模式切换连续衔接：首拍输出等于上一拍last_u（自适应基线+手动微调+积分+阻尼） */
                gc->hold_integral[i] = clampf(gc->last_u[i] - prop - sync_term[i] - gc->hold_ff[i] - gc->hold_learned[i], -lim, lim);
                gc->hold_reinit_mask &= (uint8_t)~(1u << i);
            }
            gc->hold_integral[i] = clampf(gc->hold_integral[i] + gc->hold_ki[i] * err * dt, -lim, lim);
            /* 自适应保持基线：只在HOLD稳定时把保持积分缓慢转移到learned（保持总输出不变），
             * 不在MOVE瞬态采样，避免下降/加速段错误基线导致HOLD上漂或起步冲突 */
            if (fabsf(err) < GC_HOLD_TOL && fabsf(vp) < 300.0f) {
                const float tr = gc->hold_integral[i] * 0.005f;
                gc->hold_learned[i] = clampf(gc->hold_learned[i] + tr, -lim, lim);
                gc->hold_integral[i] -= tr;
            }
            pi = prop + gc->hold_integral[i];
            kff = 0.0f;
            u = pi + sync_term[i] + gc->hold_ff[i] + gc->hold_learned[i];
        } else {
            const float err_v = gc->vref[i] - vp;
            kff = gc->vel_kff[i] * gc->vref[i];
            const float kp_term = gc->vel_kp[i] * err_v;
            float ff_ramp = 1.0f;
            if (gc->state == GC_ST_MOVE) {
                ff_ramp = fminf(1.0f, (float)gc->move_elapsed_us / (float)GC_FF_START_RAMP_US);
                ff_ramp *= ff_ramp; /* 平滑起步，避免 6000raw 前馈瞬间冲击 */
            }
            const float ff_cur = ff_ramp * ((gc->vref[i] > 1.0f) ? gc->ff_up[i] :
                                 ((gc->vref[i] < -1.0f) ? -gc->ff_down[i] : 0.0f));
            const float ff_kp_sync = kff + kp_term + sync_term[i] + ff_cur;
            float integ = clampf(gc->speed_integral[i] + gc->vel_ki[i] * err_v * dt, -lim, lim);
            /* 抗积分饱和：输出顶到限幅时回算积分，避免饱和期间积分继续累积 */
            float u_try = ff_kp_sync + integ;
            if (u_try > lim) integ = clampf(lim - ff_kp_sync, -lim, lim);
            else if (u_try < -lim) integ = clampf(-lim - ff_kp_sync, -lim, lim);
            gc->speed_integral[i] = integ;
            pi = kp_term + integ;
            u = kff + pi + sync_term[i] + ff_cur;
        }
        {
            float lo, hi;
            if (axis_limit_range(gc, i, &lo, &hi)) {
                const float pp = phys_abs(gc, i);
                if (pp >= hi - GC_LIMIT_BAND && !(gc->limit_bypass_hi & (1u << i)) && u > 0.0f) u = 0.0f;
                if (pp <= lo + GC_LIMIT_BAND && !(gc->limit_bypass_lo & (1u << i)) && u < 0.0f) u = 0.0f;
            }
        }
        const float raw_before = (float)gc->sign[i] * u;
        float raw_after = clampf(raw_before, -lim, lim);
        if (raw_after > 16383.0f) raw_after = 16383.0f;
        if (raw_after < -16383.0f) raw_after = -16383.0f;
        gc->out_current[i] = (uint16_t)(int16_t)lroundf(raw_after);
        gc->last_u[i] = (float)gc->sign[i] * raw_after;
        gc->log_target[i] = is_hold ? gc->hold_pos[i] :
            (gc->state == GC_ST_MOVE ? ((i < 2u && gc->move_group == 0u && gc->lift_sync_active) ?
                                        gc->move_ref[i] : gc->move_target[i]) : gc->ref[i]);
        gc->log_kff[i] = (float)gc->sign[i] * kff;
        gc->log_pi[i] = (float)gc->sign[i] * pi;
        gc->log_sync[i] = (float)gc->sign[i] * sync_term[i];
        gc->log_u_before[i] = raw_before;
        gc->log_u_after[i] = raw_after;

        if (!is_hold) {
            const float demand = fabsf(gc->vref[i]);
            const bool saturated = fabsf(raw_after) >= GC_STALL_HOLD_FRAC * lim;
            const float along = gc->vref[i] >= 0.0f ? vp : -vp;
            if (demand > 500.0f && saturated && along < GC_STALL_SPEED) {
                gc->stall_us[i] += dt_us;
                if (gc->stall_us[i] >= GC_STALL_MS * 1000u) stall_stop = true;
            } else gc->stall_us[i] = 0u;
        }
        if (gc->state == GC_ST_JOG && (gc->move_mask & (1u << i)) &&
            (uint32_t)(now_us - gc->jog_start_us) > 300000u &&
            vp * (float)gc->jog_dir < -GC_DIR_TOL) {
            gc->dir_bad_us[i] += dt_us;
            if (gc->dir_bad_us[i] >= 200000u) { gc_fault(gc, GC_FAULT_DIRECTION, (int32_t)i); return; }
        } else if (gc->state == GC_ST_JOG) {
            gc->dir_bad_us[i] = 0u;
        }
    }
    if (stall_stop && (gc->state == GC_ST_JOG || gc->state == GC_ST_MOVE)) {
        if (gc->state == GC_ST_MOVE) gc->move_result = GC_MOVE_RES_ABORTED;
        gc->state = GC_ST_STOPPING;
        gc->need_fresh_cmd = true;
        gc->stall_latched = true;
        for (unsigned i = 0; i < GC_AXES; ++i) {
            if (gc->move_mask & (1u << i)) {
                gc->vref[i] = 0.0f;
                gc->integral[i] = 0.0f;
                gc->speed_integral[i] = 0.0f;
                gc->stall_us[i] = 0u;
                gc->out_current[i] = 0u;
            }
        }
    }
    gc->out_current[3] = 0;
}
#endif /* GC_POSITION_POLICY */
