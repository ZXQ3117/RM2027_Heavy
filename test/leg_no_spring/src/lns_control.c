#include "lns_control.h"
#include "lns_site.h"
#include <math.h>
#include <string.h>

#define DT_US ((uint32_t)LNS_TICK_US)
#define DT_S  (LNS_TICK_US * 1e-6f)
#define PI_F  3.14159265358979323846f

#ifdef LNS_HOST_TEST
uint32_t lns_host_high_torque_ms = LNS_HIGH_TORQUE_MS;
uint32_t lns_host_high_torque_total_ms = LNS_HIGH_TORQUE_TOTAL_MS;
#define LNS_HT_LIMIT_US (lns_host_high_torque_ms * 1000u)
#define LNS_HT_TOTAL_LIMIT_US (lns_host_high_torque_total_ms * 1000u)
#else
#define LNS_HT_LIMIT_US (LNS_HIGH_TORQUE_MS * 1000u)
#define LNS_HT_TOTAL_LIMIT_US (LNS_HIGH_TORQUE_TOTAL_MS * 1000u)
#endif

static const uint8_t reg_rids[LNS_REG_COUNT] = LNS_REG_RIDS;
static const uint8_t detail_rids[LNS_DETAIL_COUNT] = LNS_DETAIL_RIDS;
#define BOOT_REG_COUNT (LNS_REG_COUNT + LNS_DETAIL_COUNT)
static uint8_t boot_rid(unsigned i)
{
    return i < LNS_REG_COUNT ? reg_rids[i] : detail_rids[i - LNS_REG_COUNT];
}

static bool lns_isfinite(float x) { return isfinite(x); }
static float clampf(float x, float lo, float hi) { return x < lo ? lo : x > hi ? hi : x; }
static uint8_t dev_side_mask(uint8_t device)
{
    if (device == LNS_ID_LEFT) return 1u;
    if (device == LNS_ID_RIGHT) return 2u;
    return 0u;
}
static uint8_t active_mask(const LnsControl *c)
{
    if (c->mode_latched == 1u) return 1u;
    if (c->mode_latched == 2u) return 2u;
    return 3u;
}
static bool side_active(const LnsControl *c, unsigned i)
{
    return (active_mask(c) & (1u << i)) != 0u;
}

/* 单轴 0.5 N·m 空载诊断（用户明确暂不做功率测量）不要求功率采样链路；
 * 其他任何运动（尤其双腿 8.5 N·m 承重）仍必须有有效新鲜功率测量。 */
static bool single_diag(const LnsControl *c)
{
    return c->gear_idx_latched <= 3u && c->mode_latched != 0u;
}
/* 统一控制坐标符号：正常/伸腿为 lns_sign；单轴空载收腿/上抬反号，
 * 使现有正向状态机等价执行物理反向低力矩点动。 */
static float coord_sign(const LnsControl *c, unsigned i)
{
    return lns_sign(i) * (c->dir_latched ? -1.0f : 1.0f);
}
static bool dual_retract(const LnsControl *c)
{
    return c->mode_latched == 0u && c->gear_idx_latched == 4u && c->dir_latched != 0u;
}
/* 标定模式（LNS_CALIB_ABS_TARGET）：每侧按自身绝对机械端减2°裕量独立设定收腿目标，
 * 适应车体左偏/右偏造成的起始姿态差；同步判据改为跟踪计划参考差。 */
static float retract_target_i(const LnsControl *c, unsigned i)
{
#ifdef LNS_CALIB_ABS_TARGET
    float t = c->abs_limit[i] - LNS_RETRACT_ABS_MARGIN_RAD - LNS_RETRACT_ARRIVE_TOL_RAD;
    /* travel=8（选项末位）表示本档最大安全行程：各侧到各自绝对目标；
     * 其余行程档仍按名义角度对每侧限幅，便于低压/小行程测试。 */
    if (c->travel_latched < (LNS_TRAVEL_OPTIONS - 1u)) {
        const float trav = lns_travel_rad(c->travel_latched);
        if (trav < t) t = trav;
    }
    if (t < 1e-4f) t = 1e-4f;
    return t;
#else
    (void)i;
    return c->target_rad;
#endif
}
static float retract_xdiff_sync(const LnsControl *c)
{
#ifdef LNS_CALIB_ABS_TARGET
    return fabsf((c->x[0] - c->x[1]) - (c->xref[0] - c->xref[1]));
#else
    return fabsf(c->x[0] - c->x[1]);
#endif
}
static bool power_required(const LnsControl *c)
{
    /* TASK-015：本专项只有7/8关节带动力，行走六轴功率衰减/缺失不再作为关节运动门禁；
     * 关节独立功耗监测按自身策略记录，不参与行走50W预算。 */
    (void)c;
    return false;
}
static float raw_to_pos(uint32_t raw)
{
    return ((2.0f * (float)(raw & 0xffffu) / 65535.0f) - 1.0f) * LNS_PMAX_RAD;
}
/* 收腿目标坐标：按实测绝对目标码和当前起点计算各活动侧行程，取较慢侧为共同目标。 */
static float retract_target_from(const LnsControl *c, const float *pos)
{
    float tgt = 1e9f;
    for (unsigned i = 0; i < 2; ++i) {
        if (!side_active(c, i)) continue;
        const float pt = raw_to_pos(i ? LNS_RETRACT_TARGET_RAW_RIGHT
                                      : LNS_RETRACT_TARGET_RAW_LEFT);
        const float xt = coord_sign(c, i) * (pt - pos[i]);
        if (xt < tgt) tgt = xt;
    }
    return tgt > 1e8f ? 0.0f : tgt;
}
static float stage_speed_limit(const LnsControl *c)
{
    float v = lns_speed_limit(c->speed_tier_latched);
    if (single_diag(c) && v > LNS_SINGLE_SPEED_RADPS) v = LNS_SINGLE_SPEED_RADPS;
    return v;
}
static float side_torque_limit(const LnsControl *c, unsigned i)
{
    float lim = c->d.gear_limit_nm;
    if (dual_retract(c)) {
        const float per = i ? LNS_RETRACT_LIMIT_RIGHT_NM : LNS_RETRACT_LIMIT_LEFT_NM;
        if (per < lim) lim = per;
    }
    return lim;
}
static bool radio_fresh(const LnsRadioIn *r, uint32_t now_us)
{
    if (!r || !r->valid) return false;
    const uint32_t now_ms = now_us / 1000u;
    return (uint32_t)(now_ms - r->stamp_ms) < (LNS_RADIO_TIMEOUT_US / 1000u);
}

const char *lns_stage_name(uint8_t stage)
{
    switch (stage) {
    case LNS_STAGE_BOOT: return "BOOT";
    case LNS_STAGE_PREFLIGHT: return "PREFLIGHT";
    case LNS_STAGE_ENABLE_CAPTURE: return "ENABLE_CAPTURE";
    case LNS_STAGE_WAIT_RUN: return "WAIT_RUN";
    case LNS_STAGE_PRELOAD: return "PRELOAD";
    case LNS_STAGE_EXTEND: return "EXTEND";
    case LNS_STAGE_HOLD: return "HOLD";
    case LNS_STAGE_LOWER: return "LOWER";
    case LNS_STAGE_SETTLE: return "SETTLE";
    case LNS_STAGE_DISABLING: return "DISABLING";
    case LNS_STAGE_DONE: return "DONE";
    case LNS_STAGE_FAULT: return "FAULT";
    default: return "?";
    }
}

const char *lns_reason_name(uint8_t reason)
{
    static const char *const names[LNS_REASON_COUNT] = {
        "OK", "CONFIG", "SITE", "REGISTER", "TIMEOUT_REG", "POLL", "WHEELS", "BUS",
        "BUS_OFF", "FIFO", "PROTOCOL", "UNEXPECTED_FRAME", "LINK_TIMEOUT", "REPLY",
        "TX", "RADIO_LOST", "SA_DOWN", "STICK", "GEAR_CHANGE", "RADIO_EVENT",
        "DM_FAULT", "DM_STATE", "FEEDBACK", "JUMP", "SPEED", "LIMIT", "REVERSE",
        "SKEW", "FOLLOW", "STALL", "TORQUE", "OVERLOAD", "TEMP_STOP", "VOLTAGE",
        "DRIFT", "HOLD_LOST", "PHASE_TIMEOUT", "TOTAL_TIMEOUT", "PAUSE_TIMEOUT",
        "WAIT_TIMEOUT", "STOP_UNCONFIRMED", "STOP_NOT_QUIET", "GEAR", "INTERNAL",
        "HIGH_TORQUE", "POWER_LIMIT", "POWER_INVALID", "PRELOAD_TIMEOUT",
        "PRELOAD_LIMIT", "ATTITUDE", "ROLL", "MODE", "LOWER_FOLLOW", "LIMIT_PRED"
    };
    return reason < LNS_REASON_COUNT ? names[reason] : "?";
}

bool lns_control_active(const LnsControl *c)
{
    if (!c) return false;
    return c->stage == LNS_STAGE_WAIT_RUN || c->stage == LNS_STAGE_PRELOAD ||
           c->stage == LNS_STAGE_EXTEND || c->stage == LNS_STAGE_HOLD ||
           c->stage == LNS_STAGE_LOWER || c->stage == LNS_STAGE_SETTLE;
}

static void fill_snapshot(const LnsControl *c, LnsEvent *e)
{
    const bool dual_r = c->mode_latched == 0u && c->gear_idx_latched == 4u &&
                        c->dir_latched != 0u;
    float kd = (c->stage == LNS_STAGE_LOWER || c->stage == LNS_STAGE_SETTLE)
                   ? LNS_KD_LOWER_NM_PER_RADPS : LNS_KD_NM_PER_RADPS;
    if (dual_r && (c->stage == LNS_STAGE_EXTEND || c->stage == LNS_STAGE_HOLD))
        kd = LNS_RETRACT_KD_NM_PER_RADPS;
    for (unsigned i = 0; i < 2; ++i) {
        e->pd_term[i] = LNS_KP_NM_PER_RAD * (c->xref[i] - c->x[i]) +
                        kd * (c->vref[i] - c->v[i]);
        e->sync_term[i] = 0.0f; /* TASK-005 删除同步减矩叠加 */
        e->pred_stop[i] = c->x[i] + c->v[i] * LNS_STOP_DELAY_S +
                          (c->v[i] * fabsf(c->v[i])) / (2.0f * LNS_DECEL_RADPS2);
        float w = c->target_rad + LNS_WINDOW_EXTRA_RAD;
        if (dual_r) {
            const float cap = c->abs_limit[i] - LNS_RETRACT_ABS_MARGIN_RAD;
            if (cap < w) w = cap;
        }
        e->wmax[i] = w;
        e->wmin[i] = dual_r ? -LNS_RETRACT_LOWER_WINDOW_RAD : -LNS_HOME_TOL_RAD;
        e->abs_limit[i] = c->abs_limit[i];
    }
    e->diff_rad = fabsf(c->x[0] - c->x[1]);
    e->target_rad = c->target_rad;
    e->power_valid = c->d.power_valid ? 1u : 0u;
    e->attitude_valid = c->d.attitude_valid ? 1u : 0u;
    e->power_bypass = (dual_r && LNS_RETRACT_POWER_BYPASS) ? 1u : 0u;
    e->limit_pred = (c->d.first_fault == LNS_RSN_LIMIT_PRED) ? 1u : 0u;
    for (unsigned i = 0; i < 2; ++i) {
        float sl = c->d.gear_limit_nm;
        if (dual_r) {
            const float per = i ? LNS_RETRACT_LIMIT_RIGHT_NM : LNS_RETRACT_LIMIT_LEFT_NM;
            if (per < sl) sl = per;
        }
        e->side_limit_nm[i] = sl;
    }
}
static void fill_event(LnsControl *c, LnsEvent *e, uint32_t now_us, const LnsFeedback *fb)
{
    if (!e) return;
    const LnsDiag *d = &c->d;
    memset(e, 0, sizeof *e);
    e->us = now_us;
    e->stage = d->stage;
    e->reason = d->first_fault;
    e->flags = d->flags | ((uint32_t)d->paused << 8) | ((uint32_t)c->failed << 9) |
               ((uint32_t)c->fault_latched << 10) | ((uint32_t)c->stopped << 11);
    e->gear = d->gear;
    e->step = d->step;
    e->fault_side = d->fault_side;
    e->first_fault = d->first_fault;
    e->paused = d->paused;
    e->batch = c->pending_kind;
    for (unsigned i = 0; i < 2; ++i) {
        e->q[i] = d->x[i];
        e->qref[i] = d->xref[i];
        e->v[i] = d->v[i];
        e->u[i] = d->u_cmd[i];
        e->fb[i] = d->fb_torque[i];
        e->ff[i] = d->ff[i];
        e->raw_pos[i] = d->raw_pos[i];
        e->status[i] = fb ? fb->leg[i].status : 0;
        e->temps[i] = fb ? fb->leg[i].mos_temp : 0;
        e->temps[i + 2] = fb ? fb->leg[i].rotor_temp : 0;
    }
    fill_snapshot(c, e);
}

static void record_event(LnsControl *c, uint32_t now_us, const LnsFeedback *fb)
{
    LnsEvent e;
    fill_event(c, &e, now_us, fb);
    c->last_event = e;
    if (!c->d.first_fault && !c->fault_latched) return;
    if (c->fault_event.us == 0 || (c->fault_latched && c->fault_event.reason == 0))
        c->fault_event = e;
    ++c->event_count;
}

static void sync_diag(LnsControl *c, uint32_t now_us, const LnsFeedback *fb)
{
    LnsDiag *d = &c->d;
    d->stage = (uint8_t)c->stage;
    d->paused = c->paused;
    d->gear = c->gear_idx_latched;
    d->step = c->step;
    d->round = c->round;
    if (c->cfg_valid) d->gear_limit_nm = lns_gear_nm(c->gear_idx_latched);
    d->target_rad = c->target_rad > 0.0f ? c->target_rad : lns_travel_rad(c->travel_latched);
    d->speed_tier = c->speed_tier_latched;
    d->travel_idx = c->travel_latched;
    d->mode = c->mode_latched;
    d->us = now_us;
    d->run_us = c->run_start_us ? now_us - c->run_start_us : 0;
    d->hold_elapsed_ms = c->hold_elapsed_us / 1000u;
    d->wait_elapsed_ms = c->wait_us;
    d->pause_us = c->paused ? now_us - c->pause_start_us : 0;
    d->flags = (uint16_t)((c->failed ? 1u : 0u) | (c->fault_latched ? 2u : 0u) |
                          (c->closing ? 4u : 0u) | (c->stopped ? 8u : 0u) |
                          (c->paused ? 16u : 0u) | (c->unconfirmed ? 32u : 0u) |
                          (d->warn ? 64u : 0u) | (c->power_freeze ? 128u : 0u) |
                          (c->inv_done ? 256u : 0u) | (c->temp_warn[0] ? 512u : 0u) |
                          (c->temp_warn[1] ? 1024u : 0u) |
                          (d->torque_track_warn[0] ? 2048u : 0u) |
                          (d->torque_track_warn[1] ? 4096u : 0u) |
                          (c->stop_pose_bad ? 8192u : 0u));
    d->warn = c->temp_warn[0] || c->temp_warn[1];
    for (unsigned i = 0; i < 2; ++i) {
        d->x[i] = c->x[i];
        d->xref[i] = c->xref[i];
        d->v[i] = c->v[i];
        d->u_cmd[i] = c->u_cmd[i];
        d->u_sent[i] = c->u_sent[i];
        d->u_wire[i] = c->u_wire[i];
        d->ff[i] = c->ff[i];
        d->fb_torque[i] = c->fb_torque[i];
        d->p_start[i] = c->p_start[i];
        d->x_peak[i] = c->x_peak[i];
        d->x_min[i] = c->x_min[i];
        d->raw_pos[i] = c->raw_pos[i];
        d->hold_ref[i] = c->hold_ref[i];
        if (fb && fb->leg[i].valid) d->raw_pos[i] = fb->leg[i].raw_pos;
    }
}

void lns_control_init(LnsControl *c, uint8_t site_mask)
{
    if (!c) return;
    memset(c, 0, sizeof *c);
    c->site_mask = site_mask;
    c->last_enabled = true;
    c->stage = LNS_STAGE_BOOT;
    sync_diag(c, 0, NULL);
}

void lns_control_reset(LnsControl *c, uint8_t site_mask) { lns_control_init(c, site_mask); }

static void clear_run(LnsControl *c)
{
    c->fault_latched = c->failed = c->pass_pending = false;
    c->closing = c->stop_poll = c->stopped = c->finalized = c->unconfirmed = false;
    c->paused = false;
    c->sd_wait = true;
    c->stop_round = 0;
    c->attempt_mask = c->disabled_mask = 0;
    c->fd_errors = 0;
    c->have_prev = false;
    c->wheel_base_valid = false;
    c->ref_r = 0.0f;
    c->ref_v = 0.0f;
    c->arrive_us = c->settle_us = c->diff_us = c->hold_elapsed_us = 0;
    c->active_us = c->pause_start_us = 0;
    c->stage_start_us = 0;
    c->power_freeze = false;
    c->event_count = 0;
    c->fault_event = (LnsEvent){0};
    c->last_event = (LnsEvent){0};
    c->d.first_fault = 0;
    c->d.fault_side = 0;
    c->d.pass = 0;
    c->d.protocol_errors = 0;
    c->d.frame_count = c->d.control_frames = c->d.stop_frames = 0;
    c->d.reply_dur_us = c->d.reply_max_us = 0;
    c->d.hold_elapsed_ms = c->d.wait_elapsed_ms = c->d.pause_us = 0;
    c->d.power_w = 0.0f;
    c->d.power_valid = false;
    c->d.attitude_valid = false;
    for (unsigned i = 0; i < 2; ++i) {
        c->x[i] = c->xref[i] = c->v[i] = c->u_cmd[i] = 0.0f;
        c->u_wire[i] = c->ff[i] = c->fb_torque[i] = 0.0f;
        c->x_peak[i] = c->x_min[i] = 0.0f;
        c->hold_ref[i] = 0.0f;
        c->vref[i] = 0.0f;
        c->responded[i] = false;
        c->temp_warn[i] = false;
        c->stall_armed[i] = false;
        c->stall_us[i] = c->follow_us[i] = c->overload_us[i] = 0;
        c->high_torque_us[i] = 0;
        c->track_warn_us[i] = c->lower_follow_us[i] = c->preload_us[i] = 0;
        c->speed_trip_us[i] = 0;
        c->u_sent[i] = 0.0f;
        c->d.u_goal[i] = 0.0f;
        c->d.u_sent[i] = 0.0f;
        c->d.torque_track_warn[i] = false;
        c->stop_anchor_x[i] = 0.0f;
        c->pause_x[i] = 0.0f;
        c->start_x[i] = 0.0f;
        c->pause_x[i] = 0.0f;
        c->hold_x[i] = 0.0f;
        c->stall_mark[i] = 0.0f;
        c->stop_anchor_x[i] = 0.0f;
        c->lower_mark[i] = 0.0f;
        c->ff_hold[i] = 0.0f;
        c->prev_pos[i] = 0.0f;
        c->prev_stamp_us[i] = 0;
        c->p_start[i] = 0.0f;
        c->raw_pos[i] = 0;
    }
    c->frac = 0.0f;
    c->rate = 0.0f;
    c->captured = false;
    c->stop_anchor_valid = false;
    c->stop_anchor_wheel_valid = false;
    for (unsigned i = 0; i < 4; ++i) c->stop_anchor_wheel[i] = 0;
    c->stop_pose_bad = 0;
    c->stop_pose_reason = 0;
    c->roll_stop_us = c->pitch_dev_us = 0;
    c->wait_us = 0;
    c->gear_idx_latched = c->speed_tier_latched = 0;
    c->travel_latched = 0;
    c->mode_latched = 0;
    c->dir_latched = 0;
    c->smooth_latched = false;
    c->limit_pred_mask = 0;
    c->power_used = false;
    c->cfg_valid = false;
    for (unsigned i = 0; i < 4; ++i) {
        c->quiet_win[i] = false;
        c->quiet_low[i] = c->quiet_high[i] = 0;
        c->inv_win[i] = false;
        c->inv_low[i] = c->inv_high[i] = 0;
    }
}

static void preflight_fail(LnsControl *c, LnsReason why, uint8_t side, uint32_t now_us,
                           const LnsFeedback *fb)
{
    c->d.first_fault = (uint8_t)why;
    c->d.fault_side = side;
    c->stage = LNS_STAGE_BOOT;
    c->step = 0;
    c->round = 0;
    c->pending = false;
    c->closing = false;
    c->fault_latched = false;
    c->failed = false;
    c->radio_armed = false;
    c->cfg_valid = false;
    c->last_enabled = true;
    c->last_proceed = false;
    sync_diag(c, now_us, fb);
    record_event(c, now_us, fb);
}

static void capture_stop_anchor(LnsControl *c, const LnsFeedback *fb)
{
    c->stop_anchor_valid = c->captured;
    c->stop_pose_bad = 0;
    c->stop_pose_reason = 0;
    for (unsigned i = 0; i < 2; ++i) c->stop_anchor_x[i] = c->x[i];
    if (c->captured && c->wheel_base_valid && fb) {
        c->stop_anchor_wheel_valid = true;
        for (unsigned i = 0; i < 4; ++i) c->stop_anchor_wheel[i] = fb->wheel[i].cum_counts;
    } else {
        c->stop_anchor_wheel_valid = false;
    }
}

static void hard_fault(LnsControl *c, LnsReason why, uint8_t side, uint32_t now_us,
                       const LnsFeedback *fb)
{
    if (c->stage == LNS_STAGE_DISABLING || c->stage == LNS_STAGE_FAULT ||
        c->stage == LNS_STAGE_DONE) return;
    if (!c->d.first_fault) {
        c->d.first_fault = (uint8_t)why;
        c->d.fault_side = side;
    }
    c->fault_latched = true;
    c->failed = true;
    c->pass_pending = false;
    c->closing = true;
    c->stop_poll = false;
    c->stopped = false;
    c->finalized = false;
    c->unconfirmed = false;
    c->paused = false;
    c->disabled_mask = 0;
    c->quiet_rounds = 0;
    c->closing_start_us = now_us;
    capture_stop_anchor(c, fb);
    c->stage = LNS_STAGE_FAULT;
    c->step = 0;
    c->round = 0;
    if (c->attempt_mask == 0) c->attempt_mask = active_mask(c);
    sync_diag(c, now_us, fb);
    record_event(c, now_us, fb);
}

static void begin_disabling(LnsControl *c, bool pass, uint32_t now_us, const LnsFeedback *fb)
{
    c->pass_pending = pass && !c->failed && !c->fault_latched;
    c->closing = true;
    c->stop_poll = false;
    c->stopped = false;
    c->finalized = false;
    c->unconfirmed = false;
    c->paused = false;
    c->disabled_mask = 0;
    c->quiet_rounds = 0;
    c->closing_start_us = now_us;
    capture_stop_anchor(c, fb);
    c->stage = c->fault_latched ? LNS_STAGE_FAULT : LNS_STAGE_DISABLING;
    c->step = 0;
    c->round = 0;
    sync_diag(c, now_us, fb);
    record_event(c, now_us, fb);
}

/* 进入受控回落（重力辅助收腿 + 正支撑/制动力矩）。
 * why==LNS_OK 表示正常完成保持后的回落，否则记录失败原因并标记未完成。 */
static void begin_lower(LnsControl *c, LnsReason why, uint8_t side, uint32_t now_us,
                        const LnsFeedback *fb)
{
    if (why != LNS_OK) {
        c->failed = true;
        c->pass_pending = false;
        if (!c->d.first_fault) {
            c->d.first_fault = (uint8_t)why;
            c->d.fault_side = side;
        }
    }
    c->stage = LNS_STAGE_LOWER;
    c->step = 0;
    c->round = 0;
    c->active_us = 0;
    c->settle_us = 0;
    c->arrive_us = 0;
    c->hold_elapsed_us = 0;
    c->stage_start_us = now_us;
    c->paused = false;
    c->pause_start_us = 0;
    c->frac = 1.0f;
    c->rate = 0.0f;
    c->ref_v = 0.0f;
    float max_start = 0.0f;
    for (unsigned i = 0; i < 2; ++i) {
        float s0 = side_active(c, i) ? c->x[i] : 0.0f;
        if (!lns_isfinite(s0) || s0 < 0.0f) s0 = 0.0f;
        c->start_x[i] = s0;
        if (s0 > max_start) max_start = s0;
        c->xref[i] = s0;
        c->vref[i] = 0.0f;
        if (c->smooth_latched && fabsf(c->u_sent[i]) > 0.05f) {
            float sl = side_torque_limit(c, i);
            c->ff_hold[i] = clampf(c->u_sent[i], 0.0f, sl);
        } else {
            c->ff_hold[i] = c->ff[i];
        }
        c->sm_lower_T = 0.0f;
        c->sm_z = 0.0f;
        c->sm_alpha = 1.0f;
        float budget = c->ff_hold[i] / LNS_RETRACT_RELEASE_MIN_NMPS * 1e6f +
                       (float)LNS_RETRACT_RELEASE_MARGIN_MS * 1000.0f;
        c->release_budget_us[i] = (uint32_t)budget;
        c->release_us[i] = 0;
        c->x_min[i] = c->x[i];
        c->lower_mark[i] = c->x[i];
        c->lower_follow_us[i] = 0;
        c->stall_armed[i] = false;
        c->stall_us[i] = 0;
        c->follow_us[i] = 0;
    }
    c->ref_r = max_start;
    c->ref_v = 0.0f;
    if (max_start <= 1e-6f) c->frac = 0.0f;
    sync_diag(c, now_us, fb);
    record_event(c, now_us, fb);
}

static void enter_preflight(LnsControl *c, uint32_t now_us, const LnsRadioIn *r,
                            const LnsFeedback *fb)
{
    clear_run(c);
    c->radio_armed = false;
    c->last_enabled = true;
    c->gear_idx_latched = r->gear_idx;
    c->speed_tier_latched = r->speed_tier;
    c->travel_latched = r->travel_idx;
    c->mode_latched = r->mode;
    c->dir_latched = r->dir_retract ? 1u : 0u;
    c->smooth_latched = r->smooth ? true : false;
    c->cfg_valid = (r->gear_idx < LNS_GEAR_COUNT) &&
                   (r->speed_tier < LNS_SPEED_TIERS) &&
                   (r->travel_idx < LNS_TRAVEL_OPTIONS) &&
                   (r->mode <= 2u) && (r->dir_retract <= 1u);
    c->base_breaks = r->breaks;
    c->base_lost = r->lost;
    c->base_sticks = r->stick_events;
    c->step = 0;
    c->round = 0;
    c->stage = LNS_STAGE_PREFLIGHT;
    c->stage_start_us = now_us;
    c->run_start_us = now_us;
    c->total_start_us = now_us;
    c->enable_start_us = 0;
    c->last_proceed = false;
    for (unsigned i = 0; i < 4; ++i) {
        c->inv_win[i] = false;
        c->inv_low[i] = c->inv_high[i] = 0;
    }
    sync_diag(c, now_us, fb);
    record_event(c, now_us, fb);
}

/* ---------- 帧/计划构造 ---------- */
static void frame_reg(LnsPlanFrame *f, uint8_t device, uint8_t rid)
{
    memset(f, 0, sizeof *f);
    f->kind = LNS_FK_REG_READ;
    f->device = device;
    f->rid = rid;
    f->id = 0x7ffu;
    f->dlc = 4u;
    f->expect = 0;
    f->data[0] = device;
    f->data[1] = 0;
    f->data[2] = 0x33u;
    f->data[3] = rid;
}
static void frame_poll(LnsPlanFrame *f, uint8_t device, uint8_t expect)
{
    memset(f, 0, sizeof *f);
    f->kind = LNS_FK_STATUS_POLL;
    f->device = device;
    f->id = 0x7ffu;
    f->dlc = 8u;
    f->expect = expect;
    f->data[0] = device;
    f->data[2] = 0xccu;
}
static void frame_special(LnsPlanFrame *f, uint8_t device, bool enable)
{
    memset(f, 0, sizeof *f);
    f->kind = enable ? LNS_FK_ENABLE : LNS_FK_DISABLE;
    f->device = device;
    f->id = device;
    f->dlc = 8u;
    f->expect = enable ? 1u : 0u;
    memset(f->data, 0xff, 7);
    f->data[7] = enable ? 0xfcu : 0xfdu;
}
static void build_reg_pair(LnsPlan *p, LnsBatchKind kind, uint8_t rid)
{
    memset(p, 0, sizeof *p);
    p->batch_kind = (uint8_t)kind;
    p->count = 2;
    frame_reg(&p->frame[0], LNS_ID_LEFT, rid);
    frame_reg(&p->frame[1], LNS_ID_RIGHT, rid);
}
static void build_poll_all(LnsPlan *p, LnsBatchKind kind)
{
    memset(p, 0, sizeof *p);
    p->batch_kind = (uint8_t)kind;
#if LNS_TRACKS_PRESENT
    static const uint8_t order[4] = {LNS_TRACK_ID_LEFT, LNS_ID_LEFT,
                                     LNS_TRACK_ID_RIGHT, LNS_ID_RIGHT};
    p->count = 4;
    for (unsigned i = 0; i < 4; ++i) frame_poll(&p->frame[i], order[i], 0u);
#else
    frame_poll(&p->frame[0], LNS_ID_LEFT, 0u);
    frame_poll(&p->frame[1], LNS_ID_RIGHT, 0u);
    p->count = 2;
#endif
}
static void build_enable_poll(LnsControl *c, LnsPlan *p)
{
    memset(p, 0, sizeof *p);
    p->batch_kind = LNS_BK_ENABLE;
    if (c->mode_latched == 1u) {
        p->count = 2;
        frame_special(&p->frame[0], LNS_ID_LEFT, true);
        frame_poll(&p->frame[1], LNS_ID_LEFT, 1u);
    } else if (c->mode_latched == 2u) {
        p->count = 2;
        frame_special(&p->frame[0], LNS_ID_RIGHT, true);
        frame_poll(&p->frame[1], LNS_ID_RIGHT, 1u);
    } else {
        p->count = 4;
        frame_special(&p->frame[0], LNS_ID_LEFT, true);
        frame_poll(&p->frame[1], LNS_ID_LEFT, 1u);
        frame_special(&p->frame[2], LNS_ID_RIGHT, true);
        frame_poll(&p->frame[3], LNS_ID_RIGHT, 1u);
    }
}
static void frame_control(LnsPlanFrame *f, unsigned side, float u_progress,
                          float limit, bool *ok)
{
    memset(f, 0, sizeof *f);
    f->kind = LNS_FK_CONTROL;
    f->device = lns_device(side);
    f->id = lns_device(side);
    f->dlc = 8;
    f->expect = 1;
    const float wire = lns_sign(side) * u_progress;
    if (!lns_mit_encode_control(side, wire, limit, f->data)) *ok = false;
}
static bool build_control_plan(LnsControl *c, LnsPlan *p)
{
    memset(p, 0, sizeof *p);
    p->batch_kind = LNS_BK_CONTROL;
    p->torque_limit_nm = c->d.gear_limit_nm;
#if LNS_TRACKS_PRESENT
    p->count = 4;
    bool ok = true;
    if (c->mode_latched == 1u) {
        frame_control(&p->frame[0], 0, c->u_wire[0] / lns_sign(0), p->torque_limit_nm, &ok);
        frame_poll(&p->frame[1], LNS_TRACK_ID_LEFT, 0u);
        frame_poll(&p->frame[2], LNS_TRACK_ID_RIGHT, 0u);
        frame_poll(&p->frame[3], LNS_ID_RIGHT, 0u);
    } else if (c->mode_latched == 2u) {
        frame_control(&p->frame[0], 1, c->u_wire[1] / lns_sign(1), p->torque_limit_nm, &ok);
        frame_poll(&p->frame[1], LNS_TRACK_ID_LEFT, 0u);
        frame_poll(&p->frame[2], LNS_TRACK_ID_RIGHT, 0u);
        frame_poll(&p->frame[3], LNS_ID_LEFT, 0u);
    } else {
        frame_control(&p->frame[0], 0, c->u_wire[0] / lns_sign(0), p->torque_limit_nm, &ok);
        frame_control(&p->frame[1], 1, c->u_wire[1] / lns_sign(1), p->torque_limit_nm, &ok);
        frame_poll(&p->frame[2], LNS_TRACK_ID_LEFT, 0u);
        frame_poll(&p->frame[3], LNS_TRACK_ID_RIGHT, 0u);
    }
#else
    p->count = 2;
    bool ok = true;
    if (c->mode_latched == 1u) {
        frame_control(&p->frame[0], 0, c->u_wire[0] / lns_sign(0), p->torque_limit_nm, &ok);
        frame_poll(&p->frame[1], LNS_ID_RIGHT, 0u);
    } else if (c->mode_latched == 2u) {
        frame_control(&p->frame[0], 1, c->u_wire[1] / lns_sign(1), p->torque_limit_nm, &ok);
        frame_poll(&p->frame[1], LNS_ID_LEFT, 0u);
    } else {
        frame_control(&p->frame[0], 0, c->u_wire[0] / lns_sign(0), p->torque_limit_nm, &ok);
        frame_control(&p->frame[1], 1, c->u_wire[1] / lns_sign(1), p->torque_limit_nm, &ok);
    }
#endif
    return ok;
}
static void build_disable_plan(LnsControl *c, LnsPlan *p)
{
    memset(p, 0, sizeof *p);
    p->batch_kind = LNS_BK_DISABLE;
    const uint8_t missing = (uint8_t)(c->attempt_mask & ~c->disabled_mask);
    uint8_t order[2];
    unsigned n = 0;
    const bool left = missing & 1u, right = missing & 2u;
    if (left && right) {
        if (c->stop_round & 1u) { order[n++] = LNS_ID_RIGHT; order[n++] = LNS_ID_LEFT; }
        else { order[n++] = LNS_ID_LEFT; order[n++] = LNS_ID_RIGHT; }
    } else if (left) order[n++] = LNS_ID_LEFT;
    else if (right) order[n++] = LNS_ID_RIGHT;
    p->count = (uint8_t)n;
    for (unsigned i = 0; i < n; ++i) frame_special(&p->frame[i], order[i], false);
}

static bool consume_pending(LnsControl *c, LnsLink *link, uint8_t *err, uint8_t *dev)
{
    *err = 0; *dev = 0;
    if (!c->pending) return true;
    if (c->pending_kind == LNS_BK_DISABLE) {
        /* TASK-021: ack_mask bit=id-1；左腿ID4→bit3, 右腿ID3→bit2；映射到物理侧 bit0左/bit1右 */
        if (link->ack_mask & (1u << (LNS_ID_LEFT - 1u))) c->disabled_mask |= 1u;
        if (link->ack_mask & (1u << (LNS_ID_RIGHT - 1u))) c->disabled_mask |= 2u;
        if (link->error) { ++c->fd_errors; *err = link->error; }
        if (link->phase != LNS_LINK_IDLE) lns_link_abort(link, LNS_RSN_LINK_TIMEOUT, 0, 0);
        link->error = 0; link->error_mask = 0; link->ack_mask = 0;
        c->pending = false;
        return true;
    }
    if (link->error) {
        *err = link->error; *dev = link->error_device;
        link->error = 0;
    } else if (link->phase != LNS_LINK_IDLE) {
        lns_link_abort(link, LNS_RSN_LINK_TIMEOUT, 0, 0);
        *err = LNS_RSN_LINK_TIMEOUT;
    } else if (!link->receipt_valid || link->receipt_kind != c->pending_kind ||
               link->receipt_start_us != c->pending_start_us) {
        *err = LNS_RSN_LINK_TIMEOUT;
    } else if ((link->receipt_mask & c->pending_mask) != c->pending_mask) {
        *err = LNS_RSN_REPLY;
        const uint8_t miss = c->pending_mask & ~link->receipt_mask;
        for (unsigned i = 0; i < 4; ++i)
            if (miss & (1u << i)) { *dev = (uint8_t)(i + 1u); break; }
    } else if (link->last_dur_us > c->d.reply_max_us) {
        c->d.reply_max_us = link->last_dur_us;
    }
    if (link->receipt_valid && link->receipt_start_us == c->pending_start_us)
        c->d.reply_dur_us = link->last_dur_us;
    c->pending = false;
    return *err == 0;
}

static bool reg_expected(unsigned side, uint8_t rid, uint32_t value)
{
    const uint8_t device = lns_device(side);
    float fv;
    memcpy(&fv, &value, sizeof fv);
    switch (rid) {
    case 8: return value == device;
    case 7: return value == 0u;
    case 10: return value == 1u;
    case 14: return value == 0x30323037u;
    case 21: return fv == LNS_PMAX_RAD;
    case 22: return fv == (side ? LNS_VMAX_RIGHT_RADPS : LNS_VMAX_LEFT_RADPS);
    case 23: return fv == LNS_TMAX_NM;
    case 9: return value == LNS_TIMEOUT_EXPECT_RAW;
    default: return false;
    }
}

static float wheel_metres(const LnsFeedback *fb, unsigned i, int32_t base)
{
    const float dcounts = (float)(fb->wheel[i].cum_counts - base);
    return dcounts / 8192.0f * 2.0f * PI_F * LNS_WHEEL_RADIUS_M / LNS_WHEEL_REDUCTION;
}

static bool wheels_ok(LnsControl *c, const LnsFeedback *fb, uint32_t now_us, bool check_travel)
{
#if !LNS_WHEELS_PRESENT
    (void)c; (void)fb; (void)now_us; (void)check_travel;
    return true;
#else
    if (fb->wheel_trip) return false;
    for (unsigned i = 0; i < LNS_WHEEL_COUNT; ++i) {
        const LnsWheelSample *w = &fb->wheel[i];
        if (!w->valid || w->fault || !lns_isfinite(w->speed_rpm)) return false;
        if (now_us - w->stamp_us > 5000u) return false;
        if (fabsf(w->speed_rpm) > LNS_WHEEL_SPEED_TRIP_RPM) return false;
    }
    /* 按用户要求临时放宽：双腿收腿观察模式暂不判四轮位移/侧差上限，
     * 仍保留轮反馈有效性、故障、轮速、温度等检查。 */
    if (check_travel && c->wheel_base_valid) {
        const float max_travel = dual_retract(c) ? LNS_RETRACT_WHEEL_MAX_TRAVEL_M
                                                 : LNS_WHEEL_MAX_TRAVEL_M;
        const float side_diff = dual_retract(c) ? LNS_RETRACT_WHEEL_SIDE_DIFF_M
                                                : LNS_WHEEL_SIDE_DIFF_M;
        float d[4];
        for (unsigned i = 0; i < LNS_WHEEL_COUNT; ++i) {
            d[i] = wheel_metres(fb, i, c->wheel_base[i]);
            if (!lns_isfinite(d[i]) || fabsf(d[i]) > max_travel) return false;
        }
        /* 轮序候选：0/1 左前后、2/3 右前后（现场核对）；检查左右差与同侧前后相对滚量。 */
        const float dl = 0.5f * (d[0] + d[1]);
        const float dr = 0.5f * (d[2] + d[3]);
        if (fabsf(dl - dr) > side_diff) return false;
        if (fabsf(d[0] - d[1]) > side_diff) return false;
        if (fabsf(d[2] - d[3]) > side_diff) return false;
    }
    return true;
#endif
}

static bool env_power_fresh(const LnsEnv *env, uint32_t now_us)
{
    if (!env) return false;
    const LnsPowerSample *p = &env->power;
    if (!p->valid || !lns_isfinite(p->power_w) || !lns_isfinite(p->voltage_v) ||
        !lns_isfinite(p->current_a)) return false;
    if ((int32_t)(now_us - p->stamp_us) < 0) return false;
    if (now_us - p->stamp_us > LNS_POWER_STALE_US) return false;
    return true;
}

static bool env_bus_voltage_ok(const LnsEnv *env, uint32_t now_us, bool require_power)
{
    if (!env) return false;
    if (!env->bus_ok || env->bus_off || env->fifo_overflow) return false;
    if (!env->adc_valid || !lns_isfinite(env->supply_v)) return false;
    if (env->supply_v < LNS_VOLTAGE_MIN_V || env->supply_v > LNS_VOLTAGE_MAX_V) return false;
    if (require_power) {
        const LnsPowerSample *p = &env->power;
        if (!p->valid || !lns_isfinite(p->power_w) || !lns_isfinite(p->voltage_v) ||
            !lns_isfinite(p->current_a)) return false;
        if ((int32_t)(now_us - p->stamp_us) < 0) return false;
        if (now_us - p->stamp_us > LNS_POWER_STALE_US) return false;
    }
    return true;
}

static LnsReason radio_reason(const LnsControl *c, const LnsRadioIn *r, uint32_t now_us)
{
    if (!radio_fresh(r, now_us)) return LNS_RSN_RADIO_LOST;
    if (!r->enabled) return LNS_RSN_SA_DOWN;
    if (!r->sticks_centered || r->stick_events != c->base_sticks) return LNS_RSN_STICK;
    if (r->gear_idx != c->gear_idx_latched || r->speed_tier != c->speed_tier_latched ||
        r->travel_idx != c->travel_latched || r->mode != c->mode_latched ||
        (r->dir_retract ? 1u : 0u) != c->dir_latched ||
        (r->smooth ? 1u : 0u) != (c->smooth_latched ? 1u : 0u))
        return LNS_RSN_GEAR_CHANGE;
    if (r->breaks != c->base_breaks || r->lost != c->base_lost) return LNS_RSN_RADIO_EVENT;
    return LNS_OK;
}

static bool leg_sample_ok(const LnsMotorSample *s, uint32_t now_us, uint32_t min_stamp,
                          bool expect_enabled)
{
    if (!s->valid || !lns_isfinite(s->position_rad) || !lns_isfinite(s->speed_radps) ||
        !lns_isfinite(s->torque_nm)) return false;
    if (s->stamp_us < min_stamp || s->stamp_us > now_us ||
        now_us - s->stamp_us > 2u * LNS_TICK_US) return false;
    if (expect_enabled) {
        if (s->status != 1u || !s->enabled || s->fault) return false;
    } else {
        if (s->status != 0u || s->enabled || s->fault) return false;
    }
    if (!s->mos_temp || !s->rotor_temp) return false;
    return true;
}

/* 按 |v|*T + v^2/(2a)+margin <= remaining 反求安全速度上限。 */
static float braking_speed(float remaining, float margin)
{
    const float d = remaining - margin;
    if (!(d > 0.0f) || !(LNS_DECEL_RADPS2 > 0.0f)) return 0.0f;
    const float T = LNS_STOP_DELAY_S;
    const float disc = T * T + 2.0f * d / LNS_DECEL_RADPS2;
    const float v = LNS_DECEL_RADPS2 * (sqrtf(disc) - T);
    return v > 0.0f ? v : 0.0f;
}

static float diff_slow(const LnsControl *c)
{ return dual_retract(c) ? LNS_RETRACT_DIFF_SLOW_RAD : LNS_DIFF_SLOW_RAD; }
static float diff_stop(const LnsControl *c)
{ return dual_retract(c) ? LNS_RETRACT_DIFF_STOP_RAD : LNS_DIFF_STOP_RAD; }
static float diff_hard(const LnsControl *c)
{ return dual_retract(c) ? LNS_RETRACT_DIFF_HARD_RAD : LNS_DIFF_HARD_RAD; }
static float window_min(const LnsControl *c)
{
    return dual_retract(c) ? -LNS_RETRACT_LOWER_WINDOW_RAD : -LNS_HOME_TOL_RAD;
}
/* 每侧软窗口上沿：单次目标+2° 与绝对机械限位裕量相交（TASK-005）。 */
static float window_max_i(const LnsControl *c, unsigned i)
{
    float w = retract_target_i(c, i) + LNS_WINDOW_EXTRA_RAD;
    if (dual_retract(c)) {
        const float cap = c->abs_limit[i] - LNS_RETRACT_ABS_MARGIN_RAD;
        if (cap < w) w = cap;
    }
    return w;
}
static float window_max(const LnsControl *c)
{
    float w = window_max_i(c, 0);
    const float w1 = window_max_i(c, 1);
    if (w1 < w) w = w1;
    return w;
}
static void apply_retract_target(LnsControl *c)
{
    for (unsigned i = 0; i < 2; ++i) c->abs_limit[i] = 1.95f;
    if (!dual_retract(c)) return;
    float cap_min = 1e9f;
    for (unsigned i = 0; i < 2; ++i) {
        const uint32_t raw = i ? LNS_RETRACT_TARGET_RAW_RIGHT : LNS_RETRACT_TARGET_RAW_LEFT;
        const float p_abs = raw_to_pos((uint16_t)raw);
        const float d = coord_sign(c, i) * (p_abs - c->p_start[i]);
        c->abs_limit[i] = d > 0.0f ? d : 0.0f;
        /* 目标与软窗口上沿分离：绝对限位裕量之外再留端点到位/制动余量 */
        const float cap = c->abs_limit[i] - LNS_RETRACT_ABS_MARGIN_RAD -
                          LNS_RETRACT_ARRIVE_TOL_RAD;
        if (cap < cap_min) cap_min = cap;
    }
#ifdef LNS_CALIB_ABS_TARGET
    c->target_rad = retract_target_i(c, 0) > retract_target_i(c, 1)
                        ? retract_target_i(c, 0) : retract_target_i(c, 1);
    return;
#endif
    float tgt = lns_travel_rad(c->travel_latched);
    if (tgt > cap_min) tgt = cap_min;
    if (tgt < 1e-4f) tgt = 1e-4f;
    c->target_rad = tgt;
}

/* 通用带电保护：所有阶段（含暂停/回落）持续生效。 */
static bool active_checks(LnsControl *c, uint32_t now_us, const LnsRadioIn *r,
                          const LnsEnv *env, LnsFeedback *fb, uint32_t pend_start)
{
    if (c->fault_latched) return false;
    if (fb->dm_trip) { hard_fault(c, LNS_RSN_DM_FAULT, 3, now_us, fb); return false; }
    if (fb->wheel_trip) { hard_fault(c, LNS_RSN_WHEELS, 0, now_us, fb); return false; }
    const LnsReason rr = radio_reason(c, r, now_us);
    if (rr != LNS_OK) { hard_fault(c, rr, 0, now_us, fb); return false; }
    if (!env || !env->bus_ok || env->bus_off) {
        hard_fault(c, (env && env->bus_off) ? LNS_RSN_BUS_OFF : LNS_RSN_BUS, 0, now_us, fb);
        return false;
    }
    if (env->fifo_overflow) { hard_fault(c, LNS_RSN_FIFO, 0, now_us, fb); return false; }
    if (!env->adc_valid || !lns_isfinite(env->supply_v) ||
        env->supply_v < LNS_VOLTAGE_MIN_V || env->supply_v > LNS_VOLTAGE_MAX_V) {
        hard_fault(c, LNS_RSN_VOLTAGE, 0, now_us, fb);
        return false;
    }
    const bool need_power = power_required(c);
    const bool pwr_fresh = env_power_fresh(env, now_us);
    if (need_power) {
        if (!env_bus_voltage_ok(env, now_us, true)) {
            hard_fault(c, LNS_RSN_POWER_INVALID, 0, now_us, fb);
            return false;
        }
    } else if (!env_bus_voltage_ok(env, now_us, false)) {
        hard_fault(c, LNS_RSN_POWER_INVALID, 0, now_us, fb);
        return false;
    }
    /* 有效且新鲜的功率样本在所有模式（含缺测旁路观察模式）都执行 40/46/50 W 预算 */
    if (pwr_fresh) {
        c->d.power_w = env->power.power_w;
        c->d.power_valid = true;
        c->power_used = true;
        /* TASK-015：本专项全模式仅7/8关节，不执行底盘六轴40/46/50W预算或冻结 */
        c->power_freeze = false;
    } else if (need_power) {
        hard_fault(c, LNS_RSN_POWER_INVALID, 0, now_us, fb);
        return false;
    } else {
        /* TASK-015：关节测量缺失/失效只记录无效，不作为关节运动门禁 */
        c->d.power_valid = false;
        c->d.power_w = 0.0f;
        c->power_freeze = false;
    }

    if (!wheels_ok(c, fb, now_us, true)) {
        hard_fault(c, LNS_RSN_WHEELS, 0, now_us, fb);
        return false;
    }
    for (unsigned i = 0; i < 2; ++i) {
        const bool act = side_active(c, i);
        const LnsMotorSample *s = &fb->leg[i];
        if (!leg_sample_ok(s, now_us, pend_start, act)) {
            hard_fault(c, LNS_RSN_FEEDBACK, (uint8_t)(1u << i), now_us, fb);
            return false;
        }
        if (c->have_prev) {
            if (s->stamp_us <= c->prev_stamp_us[i]) {
                hard_fault(c, LNS_RSN_FEEDBACK, (uint8_t)(1u << i), now_us, fb);
                return false;
            }
            const uint32_t dt = s->stamp_us - c->prev_stamp_us[i];
            const float allowed = lns_speed_trip(c->speed_tier_latched) * (float)dt * 1e-6f +
                                  LNS_JUMP_NOISE_RAD;
            if (fabsf(s->position_rad - c->prev_pos[i]) > allowed) {
                hard_fault(c, LNS_RSN_JUMP, (uint8_t)(1u << i), now_us, fb);
                return false;
            }
        }
    }
    for (unsigned i = 0; i < 2; ++i) {
        const LnsMotorSample *s = &fb->leg[i];
        const float sign = coord_sign(c, i);
        const float x = sign * (s->position_rad - c->p_start[i]);
        const float v = sign * s->speed_radps;
        const float tfb = sign * s->torque_nm;
        c->x[i] = x;
        c->v[i] = v;
        c->fb_torque[i] = tfb;
        c->raw_pos[i] = s->raw_pos;
        if (!side_active(c, i)) continue;
        if (!lns_isfinite(x) || !lns_isfinite(v) || !lns_isfinite(tfb)) {
            hard_fault(c, LNS_RSN_FEEDBACK, (uint8_t)(1u << i), now_us, fb);
            return false;
        }
        const uint8_t temp = s->mos_temp > s->rotor_temp ? s->mos_temp : s->rotor_temp;
        if (temp >= LNS_TEMP_STOP_C) {
            hard_fault(c, LNS_RSN_TEMP_STOP, (uint8_t)(1u << i), now_us, fb);
            return false;
        }
        if (temp >= LNS_TEMP_WARN_C) c->temp_warn[i] = true;
        else if (temp + LNS_TEMP_RESUME_HYST_C <= LNS_TEMP_WARN_C) c->temp_warn[i] = false;
        const float av = fabsf(v);
        if (dual_retract(c) && (c->stage == LNS_STAGE_LOWER || c->stage == LNS_STAGE_SETTLE)) {
            /* TASK-005：回落使用独立速度保护，>0.6 rad/s 持续 40 ms 故障；>0.4 由控制制动。 */
            if (av > LNS_RETURN_SPEED_TRIP_RADPS) {
                c->speed_trip_us[i] += DT_US;
                if (c->speed_trip_us[i] >= LNS_RETURN_SPEED_TRIP_MS * 1000u) {
                    hard_fault(c, LNS_RSN_SPEED, (uint8_t)(1u << i), now_us, fb);
                    return false;
                }
            } else c->speed_trip_us[i] = 0;
        } else {
            if (av > lns_speed_severe(c->speed_tier_latched)) {
                hard_fault(c, LNS_RSN_SPEED, (uint8_t)(1u << i), now_us, fb);
                return false;
            }
            if (av > lns_speed_trip(c->speed_tier_latched)) {
                c->speed_trip_us[i] += DT_US;
                if (c->speed_trip_us[i] >= 40u * 1000u) {
                    hard_fault(c, LNS_RSN_SPEED, (uint8_t)(1u << i), now_us, fb);
                    return false;
                }
            } else c->speed_trip_us[i] = 0;
        }
        const float at = fabsf(tfb);
        const float lim = side_torque_limit(c, i);
        if (at > lim + LNS_SEVERE_MARGIN_NM) {
            hard_fault(c, LNS_RSN_TORQUE, (uint8_t)(1u << i), now_us, fb);
            return false;
        }
        if (at > lim + LNS_OVERLOAD_MARGIN_NM) {
            c->overload_us[i] += DT_US;
            if (c->overload_us[i] >= LNS_OVERLOAD_MS * 1000u) {
                hard_fault(c, LNS_RSN_OVERLOAD, (uint8_t)(1u << i), now_us, fb);
                return false;
            }
        } else c->overload_us[i] = 0;
        /* TASK-006：高力矩累计保护（实际发送或可信反馈 >= 本侧有效限幅 80%） */
        if (c->stage == LNS_STAGE_PRELOAD || c->stage == LNS_STAGE_EXTEND ||
            c->stage == LNS_STAGE_HOLD || c->stage == LNS_STAGE_LOWER ||
            c->stage == LNS_STAGE_SETTLE) {
            const bool ht = fabsf(c->u_sent[i]) >= LNS_HIGH_TORQUE_FRACTION * lim ||
                            fabsf(tfb) >= LNS_HIGH_TORQUE_FRACTION * lim;
            if (ht) {
                c->high_torque_us[i] += DT_US;
                c->high_torque_total_us[i] += DT_US;
                if (c->high_torque_us[i] >= LNS_HT_LIMIT_US ||
                    c->high_torque_total_us[i] >= LNS_HT_TOTAL_LIMIT_US) {
                    if (c->stage == LNS_STAGE_LOWER || c->stage == LNS_STAGE_SETTLE) {
                        /* 已在受控回落/卸载阶段：记录失败但继续支撑安全的回落流程 */
                        c->failed = true;
                        if (!c->d.first_fault) {
                            c->d.first_fault = LNS_RSN_HIGH_TORQUE;
                            c->d.fault_side = (uint8_t)(1u << i);
                        }
                        c->high_torque_us[i] = 0;
            c->high_torque_total_us[i] = 0;
                    } else {
                        begin_lower(c, LNS_RSN_HIGH_TORQUE, (uint8_t)(1u << i), now_us, fb);
                        return false;
                    }
                }
            } else c->high_torque_us[i] = 0;
        } else c->high_torque_us[i] = 0;
        float stop_disp = v * LNS_STOP_DELAY_S;
        stop_disp += (v * fabsf(v)) / (2.0f * LNS_DECEL_RADPS2);
        const float x_stop = x + stop_disp;
        const float wmax_i = window_max_i(c, i);
        const bool actual_out = x > wmax_i || x < window_min(c);
        /* 回落端预测越过自然下垂端下沿属于正常制动/挡块交接，由控制制动处理；
         * 实际越界仍故障锁存。 */
        const bool lower_home = dual_retract(c) &&
                                (c->stage == LNS_STAGE_LOWER || c->stage == LNS_STAGE_SETTLE) &&
                                x >= window_min(c) && x <= LNS_HANDOVER_ZONE_RAD;
        const bool pred_out = x_stop > wmax_i ||
                              (x_stop < window_min(c) && !lower_home);
        if (actual_out) {
            hard_fault(c, LNS_RSN_LIMIT, (uint8_t)(1u << i), now_us, fb);
            return false;
        }
        if (pred_out) {
            if (dual_retract(c) &&
                (c->stage == LNS_STAGE_EXTEND || c->stage == LNS_STAGE_HOLD)) {
                /* 预测接近边界：立即施加受控制动/冻结推进，持续超过宽限才故障 */
                c->limit_pred_mask |= (uint8_t)(1u << i);
                c->limit_pred_us[i] += DT_US;
                if (c->limit_pred_us[i] >= LNS_LIMIT_PRED_GRACE_MS * 1000u) {
                    hard_fault(c, LNS_RSN_LIMIT_PRED, (uint8_t)(1u << i), now_us, fb);
                    return false;
                }
            } else {
                hard_fault(c, LNS_RSN_LIMIT_PRED, (uint8_t)(1u << i), now_us, fb);
                return false;
            }
        } else { c->limit_pred_us[i] = 0; c->limit_pred_mask &= (uint8_t)~(1u << i); }
        const float sent_abs = fabsf(c->u_sent[i]);
        if (sent_abs >= LNS_STALL_FRACTION * lim && at < LNS_STALL_FB_RATIO * sent_abs) {
            c->track_warn_us[i] += DT_US;
            if (c->track_warn_us[i] >= LNS_TRACK_WARN_MS * 1000u)
                c->d.torque_track_warn[i] = true;
        } else c->track_warn_us[i] = 0;
    }
    /* 姿态链：仅在 IMU 数据有效且新鲜时参与保护；未标定前只记录。 */
    if (env->attitude.valid && lns_isfinite(env->attitude.pitch_rad) &&
        lns_isfinite(env->attitude.roll_rad) &&
        (int32_t)(now_us - env->attitude.stamp_us) >= 0 &&
        now_us - env->attitude.stamp_us <= LNS_POWER_STALE_US) {
        c->d.attitude_valid = true;
        c->d.pitch_rad = env->attitude.pitch_rad;
        c->d.roll_rad = env->attitude.roll_rad;
        const float roll = fabsf(env->attitude.roll_rad);
        if (roll >= LNS_ROLL_SEVERE_RAD) {
            hard_fault(c, LNS_RSN_ROLL, 0, now_us, fb);
            return false;
        }
        if (roll >= LNS_ROLL_STOP_RAD) {
            c->roll_stop_us += DT_US;
            if (c->roll_stop_us >= LNS_ROLL_STOP_MS * 1000u) {
                begin_lower(c, LNS_RSN_ROLL, 0, now_us, fb);
                return false;
            }
        } else c->roll_stop_us = 0;
        float xsum = 0.0f; unsigned n = 0;
        for (unsigned i = 0; i < 2; ++i)
            if (side_active(c, i)) { xsum += c->x[i]; ++n; }
        const float xavg = n ? xsum / (float)n : 0.0f;
        const float expected = LNS_PITCH_COEF * xavg;
        const float dev = fabsf(env->attitude.pitch_rad - expected);
        if (dev > LNS_PITCH_DEV_RAD) {
            c->pitch_dev_us += DT_US;
            if (c->pitch_dev_us >= LNS_PITCH_DEV_MS * 1000u) {
                hard_fault(c, LNS_RSN_ATTITUDE, 0, now_us, fb);
                return false;
            }
        } else c->pitch_dev_us = 0;
    } else {
        c->d.attitude_valid = false;
        c->roll_stop_us = c->pitch_dev_us = 0;
    }
    for (unsigned i = 0; i < 2; ++i) {
        c->prev_stamp_us[i] = fb->leg[i].stamp_us;
        c->prev_pos[i] = fb->leg[i].position_rad;
    }
    c->have_prev = true;
    return true;
}

static void compute_control_output(LnsControl *c)
{
    for (unsigned i = 0; i < 2; ++i) {
        const float lim = side_torque_limit(c, i);
        if (!side_active(c, i)) {
            c->d.u_goal[i] = 0.0f;
            c->u_cmd[i] = 0.0f;
            c->u_wire[i] = 0.0f;
            continue;
        }
        float kd = (c->stage == LNS_STAGE_LOWER || c->stage == LNS_STAGE_SETTLE)
                       ? LNS_KD_LOWER_NM_PER_RADPS : LNS_KD_NM_PER_RADPS;
        if (dual_retract(c) && (c->stage == LNS_STAGE_EXTEND || c->stage == LNS_STAGE_HOLD))
            kd = LNS_RETRACT_KD_NM_PER_RADPS;
        float raw = LNS_KP_NM_PER_RAD * (c->xref[i] - c->x[i]) +
                    kd * (c->vref[i] - c->v[i]) + c->ff[i];
        if (!lns_isfinite(raw)) raw = 0.0f;
        /* TASK-005：删除 200 N·m/rad 叠加同步减矩；同步由共同/独立参考与位置速度反馈实现。 */
        /* TASK-006：1.5° 减速带内领先侧限速（超速时主动制动） */
        if (dual_retract(c) && c->stage == LNS_STAGE_EXTEND && !c->smooth_latched &&
            side_active(c, 0) && side_active(c, 1)) {
            const float diff_s = c->x[0] - c->x[1];
            if (fabsf(diff_s) >= LNS_SYNC_PRE_SLOW_RAD) {
                const unsigned lead_s = diff_s > 0.0f ? 0u : 1u;
                if (i == lead_s && c->v[i] > LNS_SYNC_LEAD_VMAX_RADPS) {
                    float brk = LNS_SYNC_LEAD_KV_NM_PER_RADPS *
                                (c->v[i] - LNS_SYNC_LEAD_VMAX_RADPS);
                    brk = clampf(brk, 0.0f, LNS_SYNC_LEAD_BRAKE_MAX_NM);
                    raw -= brk;
                }
            }
        }
        /* TASK-018：平滑收腿实际速度超过剩余距离安全包络时施加有界制动 */
        if (dual_retract(c) && c->smooth_latched && c->stage == LNS_STAGE_EXTEND) {
            float rem_tgt = retract_target_i(c, i) - c->x[i];
            if (rem_tgt < LNS_RETRACT_ARRIVE_TOL_RAD) rem_tgt = LNS_RETRACT_ARRIVE_TOL_RAD;
            const float rem_win = window_max_i(c, i) - c->x[i];
            float v_safe = fminf(braking_speed(rem_tgt, LNS_STOP_MARGIN_RAD),
                                 braking_speed(rem_win, LNS_STOP_MARGIN_RAD));
            if (c->v[i] > v_safe) {
                float brk = LNS_ENVELOPE_BRAKE_KV_NM_PER_RADPS * (c->v[i] - v_safe);
                brk = clampf(brk, 0.0f, LNS_ENVELOPE_BRAKE_MAX_NM);
                raw -= brk;
            }
        }
        /* TASK-006：追赶领先侧已有速度/动量时，按冻结保持参考快速主动制动 */
        if (dual_retract(c) && c->stage == LNS_STAGE_EXTEND && c->catchup_active &&
            !c->smooth_latched && i == c->catchup_lead) {
            const float vf = c->v[i] > 0.05f ? (c->v[i] - 0.05f) : 0.0f;
            const float over = c->x[i] - c->catchup_hold[i];
            float brake = 0.0f;
            if (over > 0.0f) brake += LNS_CATCHUP_BRAKE_KP_NM_PER_RAD * over;
            brake += LNS_CATCHUP_BRAKE_KV_NM_PER_RADPS * vf;
            brake = clampf(brake, 0.0f, LNS_CATCHUP_BRAKE_MAX_NM);
            raw -= brake;
        }
        if (dual_retract(c) && c->stage == LNS_STAGE_LOWER &&
            c->v[i] < -LNS_RETURN_SPEED_BRAKE_RADPS) {
            /* 回落实际速度超过 0.4 rad/s 时施加正支撑制动，抑制重力自由加速。 */
            raw += LNS_RETURN_BRAKE_KV_NM_PER_RADPS *
                   (-c->v[i] - LNS_RETURN_SPEED_BRAKE_RADPS);
        }
        if (dual_retract(c) && c->stage == LNS_STAGE_LOWER && !c->smooth_latched &&
            side_active(c, 0) && side_active(c, 1)) {
            const float xdiff_l = retract_xdiff_sync(c);
            if (xdiff_l >= diff_slow(c)) {
                const unsigned o = i ^ 1u;
                float corr = LNS_RETURN_SYNC_KP_NM_PER_RAD * (c->x[o] - c->x[i]) +
                             LNS_RETURN_SYNC_KD_NM_PER_RADPS * (c->v[o] - c->v[i]);
                corr = clampf(corr, -LNS_RETURN_SYNC_MAX_NM, LNS_RETURN_SYNC_MAX_NM);
                raw += corr;
            }
        }
        /* 按实际位置的主动制动回退（双腿收腿）：接近/超过目标时额外施加反向制动，
         * 不依赖参考轨迹提前量，用于抑制实际位置过冲和动量。 */
        if (dual_retract(c) && (c->stage == LNS_STAGE_EXTEND || c->stage == LNS_STAGE_HOLD)) {
            const float near_thr = retract_target_i(c, i) - LNS_RETRACT_BRAKE_DIST_RAD;
            const float vfwd = c->v[i] > 0.0f ? c->v[i] : 0.0f;
            /* 平滑模式弱化重复端前制动，保留过冲制动；旧模式保持原端前制动 */
            if (!c->smooth_latched && c->x[i] < retract_target_i(c, i) && c->x[i] >= near_thr &&
                vfwd > LNS_RETRACT_BRAKE_MIN_SPEED_RADPS) {
                const float over = c->x[i] - near_thr;
                raw -= LNS_RETRACT_BRAKE_KV_NM_PER_RADPS * vfwd +
                       LNS_RETRACT_BRAKE_KP_NM_PER_RAD * over;
            }
            if (c->x[i] >= retract_target_i(c, i)) {
                const float overshoot = c->x[i] - retract_target_i(c, i);
                raw -= LNS_RETRACT_OVERSHOOT_KP_NM_PER_RAD * overshoot +
                       LNS_RETRACT_OVERSHOOT_KV_NM_PER_RADPS * vfwd;
            }
        }
        /* TASK-007：预测接近窗口边界时实际施加受控制动 */
        if (c->limit_pred_mask & (1u << i)) {
            const float vf = c->v[i] > 0.0f ? c->v[i] : 0.0f;
            raw -= LNS_PRED_BRAKE_KV_NM_PER_RADPS * vf;
        }
        c->d.u_goal[i] = raw;
        float target = clampf(raw, -lim, lim);
        if (c->stage == LNS_STAGE_LOWER) {
            /* 承重双腿回落以正支撑/制动力矩为主，仅允许小反向回拉；
             * 单轴空载诊断需要正反向低力矩点动，允许反向至当前选档。 */
            const float pull = single_diag(c) ? lim
                                              : fminf(LNS_LOWER_REVERSE_MAX_NM, lim);
            target = clampf(raw, -pull, lim);
        } else if (c->stage == LNS_STAGE_SETTLE) {
            /* 卸载：不再反向拉腿 */
            target = clampf(raw, 0.0f, lim);
        }
        float slew = LNS_SLEW_NMPS;
        if (dual_retract(c) && (c->stage == LNS_STAGE_EXTEND || c->stage == LNS_STAGE_HOLD) &&
            c->x[i] >= retract_target_i(c, i) - LNS_RETRACT_BRAKE_DIST_RAD)
            slew = LNS_RETRACT_BRAKE_SLEW_NMPS;
        else if (dual_retract(c) && c->stage == LNS_STAGE_LOWER &&
                 c->v[i] < -LNS_RETURN_SPEED_BRAKE_RADPS)
            slew = LNS_RETURN_BRAKE_SLEW_NMPS;
        else if (dual_retract(c) && c->stage == LNS_STAGE_EXTEND &&
                 side_active(c, 0) && side_active(c, 1) &&
                 retract_xdiff_sync(c) >= LNS_SYNC_PRE_SLOW_RAD &&
                 i == (c->x[0] > c->x[1] ? 0u : 1u) &&
                 c->v[i] > LNS_SYNC_LEAD_VMAX_RADPS)
            slew = LNS_RETURN_BRAKE_SLEW_NMPS;
        else if (dual_retract(c) && c->stage == LNS_STAGE_EXTEND && c->catchup_active &&
                 i == c->catchup_lead && c->v[i] > 0.05f)
            slew = LNS_RETURN_BRAKE_SLEW_NMPS;
        else if ((c->limit_pred_mask & (1u << i)) && c->smooth_latched)
            slew = LNS_RETURN_BRAKE_SLEW_NMPS;
        const float step = slew * DT_S;
        float u = c->u_cmd[i];
        if (target > u + step) u += step;
        else if (target < u - step) u -= step;
        else u = target;
        u = clampf(u, -lim, lim);
        c->u_cmd[i] = u;
        c->u_wire[i] = coord_sign(c, i) * u;
    }
}

static void reverse_track_up(LnsControl *c, uint8_t *sides)
{
    uint8_t bad = 0;
    const float tol = dual_retract(c) ? LNS_RETRACT_REVERSE_TOL_RAD : LNS_REVERSE_TOL_RAD;
    for (unsigned i = 0; i < 2; ++i) {
        if (!side_active(c, i)) continue;
        if (c->x[i] > c->x_peak[i]) c->x_peak[i] = c->x[i];
        if (c->x_peak[i] - c->x[i] > tol) bad |= (uint8_t)(1u << i);
    }
    if (sides) *sides = bad;
}

static void reverse_track_lower(LnsControl *c, uint8_t *sides)
{
    uint8_t bad = 0;
    const float tol = dual_retract(c) ? LNS_RETRACT_REVERSE_TOL_RAD : LNS_REVERSE_TOL_RAD;
    for (unsigned i = 0; i < 2; ++i) {
        if (!side_active(c, i)) continue;
        if (c->x[i] < c->x_min[i]) c->x_min[i] = c->x[i];
        if (c->x[i] - c->x_min[i] > tol) bad |= (uint8_t)(1u << i);
    }
    if (sides) *sides = bad;
}

/* 共同参考推进（PRELOAD/EXTEND 共用）。
 * TASK-005：只按较慢侧剩余行程与参考自身剩余减速；端前减速只在接近目标时生效；
 * 双腿收腿领先侧接近/到达目标后独立保持目标位置，让较慢侧继续完成剩余行程。 */
static void advance_common_ref(LnsControl *c, float goal, float v_base_cap, float factor)
{
    float min_x = 1e9f, max_x = -1e9f;
    for (unsigned i = 0; i < 2; ++i) {
        if (!side_active(c, i)) continue;
        if (c->x[i] < min_x) min_x = c->x[i];
        if (c->x[i] > max_x) max_x = c->x[i];
    }
    if (min_x > 1e8f) { min_x = 0.0f; max_x = 0.0f; }
    float v_cap = v_base_cap;
    const float rem_ref = goal - c->ref_r;
    if (dual_retract(c)) {
        float rem_slow = goal - min_x;
        if (rem_slow < LNS_RETRACT_ARRIVE_TOL_RAD)
            rem_slow = LNS_RETRACT_ARRIVE_TOL_RAD; /* 慢侧已到位/略过目标时允许参考走到目标 */
        const float v_goal = fminf(braking_speed(rem_ref, 0.0f),
                                   braking_speed(rem_slow, 0.0f));
        const float ref_pos = fmaxf(c->ref_r, min_x);
        const float v_win = braking_speed(window_max(c) - ref_pos, LNS_STOP_MARGIN_RAD);
        v_cap = fminf(v_cap, fminf(v_goal, v_win));
        /* 仅当参考进入目标前最后 SLOW_DIST 时应用端前减速上限 */
        if (rem_ref < LNS_RETRACT_SLOW_DIST_RAD) {
            float v_slow;
            if (rem_ref <= 0.0f) v_slow = 0.0f;
            else {
                v_slow = LNS_RETRACT_SLOW_SPEED_RADPS * rem_ref / LNS_RETRACT_SLOW_DIST_RAD;
                if (v_slow < LNS_RETRACT_END_SPEED_RADPS) v_slow = LNS_RETRACT_END_SPEED_RADPS;
            }
            if (v_slow < v_cap) v_cap = v_slow;
        }
    } else {
        if (max_x < c->ref_r) max_x = c->ref_r;
        const float rem_actual = goal - max_x;
        const float v_goal = fminf(braking_speed(rem_ref, 0.0f),
                                   braking_speed(rem_actual, 0.0f));
        const float v_win = braking_speed(window_max(c) - max_x, LNS_STOP_MARGIN_RAD);
        v_cap = fminf(v_cap, fminf(v_goal, v_win));
    }
    v_cap *= factor;
    if (!(v_cap > 0.0f)) v_cap = 0.0f;
    const float da = LNS_ACCEL_RADPS2 * DT_S;
    float vnew = c->ref_v;
    if (vnew < v_cap) vnew = fminf(v_cap, vnew + da);
    else if (vnew > v_cap) vnew = fmaxf(v_cap, vnew - da);
    if (!(vnew > 0.0f)) vnew = 0.0f;
    const float old_r = c->ref_r;
    float r_next = old_r + vnew * DT_S;
    if (r_next > goal) r_next = goal;
    const float lead_cap = min_x + LNS_LEAD_MAX_RAD;
    if (r_next > lead_cap) r_next = lead_cap;
    if (r_next < 0.0f) r_next = 0.0f;
    /* TASK-006：慢侧回退时允许参考合法下降（受速率限制），不能用旧参考覆盖夹紧值 */
    if (r_next < old_r) {
        const float max_down = LNS_REF_RETREAT_RADPS * DT_S;
        if (old_r - r_next > max_down) r_next = old_r - max_down;
    }
    const float vr = (r_next - old_r) / DT_S;
    c->ref_v = vr > 0.0f ? vr : 0.0f;
    c->ref_r = r_next;
    for (unsigned i = 0; i < 2; ++i) {
        if (!side_active(c, i)) {
            c->xref[i] = 0.0f;
            c->vref[i] = 0.0f;
        } else if (dual_retract(c) &&
                   c->x[i] >= c->target_rad - LNS_RETRACT_ARRIVE_TOL_RAD) {
            /* 领先侧/已到目标侧：独立保持本侧目标位置，不随共同参考回落 */
            c->xref[i] = c->target_rad;
            c->vref[i] = 0.0f;
        } else {
            c->xref[i] = r_next;
            c->vref[i] = vr;
        }
    }
}

static void ff_ramp(LnsControl *c, bool allow)
{
    const float lim = c->d.gear_limit_nm;
    for (unsigned i = 0; i < 2; ++i) {
        if (!side_active(c, i)) { c->ff[i] = 0.0f; continue; }
        if (!allow || c->temp_warn[i] || c->power_freeze) continue;
        const float err = c->xref[i] - c->x[i];
        if (dual_retract(c)) {
            /* TASK-005：两侧相同预载斜率 4 N·m/s → 响应后只对低速落后侧以
             * 0.8 N·m/s 缓慢修正，保持已建立的重力补偿；负误差时回退前馈。 */
            const float slim = side_torque_limit(c, i);
            const float rate = i ? LNS_RETRACT_FF_RATE_RIGHT_NMPS
                                 : LNS_RETRACT_FF_RATE_LEFT_NMPS;
            if (err > 0.0f) {
                if (!c->responded[i]) {
                    c->ff[i] = fminf(slim, c->ff[i] + rate * DT_S);
                } else {
                    float trim = i ? LNS_RETRACT_TRIM_RIGHT_NMPS
                                   : LNS_RETRACT_TRIM_LEFT_NMPS;
                    if (c->x[i] >= retract_target_i(c, i) - LNS_RETRACT_SLOW_DIST_RAD)
                        trim = LNS_RETRACT_END_TRIM_NMPS;
                    c->ff[i] = fminf(slim, c->ff[i] + trim * DT_S);
                }
            } else if (err < -LNS_FF_ERR_RAD) {
                /* 运动中领先侧只缓慢撤前馈，避免支撑突然塌掉导致回退 */
                c->ff[i] = fmaxf(0.0f, c->ff[i] - LNS_RETRACT_FF_BACKOFF_NMPS * DT_S);
            }
            continue;
        }
        const float vref_eff = c->vref[i] > c->ref_v ? c->vref[i] : c->ref_v;
        const float overspeed_margin = 0.02f;
        const bool overspeed = (c->stage == LNS_STAGE_EXTEND || c->stage == LNS_STAGE_HOLD) &&
                               (c->v[i] > vref_eff + overspeed_margin);
        const bool tracking_ok = c->responded[i] && fabsf(c->v[i]) > 0.10f &&
                                 fabsf(c->v[i] - c->vref[i]) < 0.05f;
        if (err > 0.0f && !overspeed) {
            float rate = LNS_FF_RATE_NMPS;
            if (c->responded[i]) rate = LNS_FF_RATE_AFTER_NMPS;
            if (c->responded[i] && err <= LNS_FF_ERR_RAD) continue;
            if (tracking_ok) continue;
            c->ff[i] = fminf(lim, c->ff[i] + rate * DT_S);
        } else if (err < -LNS_FF_ERR_RAD || overspeed) {
            c->ff[i] = fmaxf(0.0f, c->ff[i] - LNS_FF_DOWN_NMPS * DT_S);
        }
    }
}


/* ===== TASK-008 全程五次多项式 + 经验拟合前馈（架空无簧） ===== */
static float quintic_S(float z)
{
    if (z <= 0.0f) return 0.0f;
    if (z >= 1.0f) return 1.0f;
    return z * z * z * (10.0f + z * (-15.0f + 6.0f * z));
}
static float quintic_dS(float z)
{
    if (z <= 0.0f || z >= 1.0f) return 0.0f;
    float z2 = z * z;
    return 30.0f * z2 * (1.0f - z) * (1.0f - z);
}
/* 起始非零速度 v0 的连续边界基函数：h(0)=0,h'(0)=1,h''(0)=0,h(1)=h'(1)=h''(1)=0 */
static float quintic_H(float z)
{
    if (z <= 0.0f) return 0.0f;
    if (z >= 1.0f) return 0.0f;
    float z2 = z * z, z3 = z2 * z;
    return z - 6.0f * z3 + 8.0f * z3 * z - 3.0f * z3 * z2;
}
static float quintic_dH(float z)
{
    if (z <= 0.0f) return 1.0f;
    if (z >= 1.0f) return 0.0f;
    float z2 = z * z, z3 = z2 * z, z4 = z3 * z;
    return 1.0f - 18.0f * z2 + 32.0f * z3 - 15.0f * z4;
}
static float quintic_ddS(float z)
{
    if (z <= 0.0f || z >= 1.0f) return 0.0f;
    return 60.0f * z - 180.0f * z * z + 120.0f * z * z * z;
}
static float quintic_ddH(float z)
{
    if (z <= 0.0f || z >= 1.0f) return 0.0f;
    return -36.0f * z + 96.0f * z * z - 60.0f * z * z * z;
}
static float smooth_fit_ff(uint32_t raw, unsigned i, bool lowering)
{
    /* TASK-012：独立轮验证后定型的新系数（CODEX-012 候选），按各侧各方向实测角域夹紧 */
    const int base = i ? (int)LNS_SMOOTH_FIT_BASE_RAW_RIGHT : (int)LNS_SMOOTH_FIT_BASE_RAW_LEFT;
    const int r = (int)(raw & 0xffffu);
    const float codes = i ? (float)(r - base) : (float)(base - r);
    float th = codes * (25.0f / 65535.0f) * 57.2957795f;
    float th_max;
    float a, b;
    if (lowering) {
        a = i ? 0.521839f : 0.900696f;
        b = i ? 0.028811f : 0.028681f;
        th_max = i ? 53.51f : 55.54f;
    } else {
        /* TASK-013 混合定型：左收腿新候选；右收腿回退旧系数（避免右侧停走循环） */
        if (i) {
            a = 3.2879f; b = 0.044881f; th_max = 54.04f;
        } else {
            a = 2.537994f; b = 0.041929f; th_max = 56.59f;
        }
    }
    if (th < 0.0f) th = 0.0f;
    if (th > th_max) th = th_max;
    return a + b * th;
}
static void smooth_begin_extend(LnsControl *c)
{
    float maxd = 1e-4f;
    for (unsigned i = 0; i < 2; ++i) {
        c->sm_start[i] = side_active(c, i) ? c->x[i] : 0.0f;
        float v0 = side_active(c, i) ? c->v[i] : 0.0f;
        if (!(v0 > 0.0f)) v0 = 0.0f;
        c->sm_v0[i] = v0;
        c->xref[i] = c->sm_start[i];
        c->vref[i] = v0;
        const float d = fabsf(retract_target_i(c, i) - c->sm_start[i]);
        if (d > maxd) maxd = d;
    }
    float vlim = stage_speed_limit(c);
    if (!(vlim > 0.05f)) vlim = 0.3f;
    c->sm_T = 1.875f * maxd / vlim * LNS_SMOOTH_T_MARGIN;
    if (c->sm_T < 0.5f) c->sm_T = 0.5f;
    /* 两侧共用捕获起始速度，使共同相位的 H 项不引入额外左右参考差 */
    if (side_active(c, 0) && side_active(c, 1)) {
        const float vc = fminf(c->sm_v0[0], c->sm_v0[1]);
        c->sm_v0[0] = c->sm_v0[1] = vc;
    }
    /* TASK-010：起始速度项幅值受名义速度与几何余量约束，避免 v0*T*H 造成参考前跳/非单调 */
    for (unsigned i = 0; i < 2; ++i) {
        float vmax0 = 0.5f * vlim;
        const float dx = fabsf(retract_target_i(c, i) - c->sm_start[i]);
        const float vgeom = dx > 1e-4f ? 0.10f * dx / (c->sm_T * 0.17f) : 0.0f;
        if (vmax0 > vgeom) vmax0 = vgeom;
        if (c->sm_v0[i] > vmax0) c->sm_v0[i] = vmax0;
        /* TASK-011：以最终公共/限幅后的 sm_v0 同步两侧初始参考速度 */
        c->vref[i] = c->sm_v0[i];
    }
    c->sm_z = 0.0f;
    c->sm_alpha = 1.0f;
}
static void smooth_extend_step(LnsControl *c, uint32_t now_us, const LnsFeedback *fb)
{
    if (!(c->sm_T > 0.0f)) smooth_begin_extend(c);
    const uint8_t act = active_mask(c);
    const unsigned nact = (act == 3u) ? 2u : 1u;
    const float xdiff = nact == 2u ? retract_xdiff_sync(c) : 0.0f;
    if (nact == 2u && xdiff >= diff_hard(c)) {
        hard_fault(c, LNS_RSN_SKEW, c->x[0] > c->x[1] ? 1u : 2u, now_us, fb);
        return;
    }
    const bool warn = c->temp_warn[0] || c->temp_warn[1];
    float alpha_t = 1.0f;
    if (warn || c->power_freeze || c->limit_pred_mask || c->reverse_brake_us > 0)
        alpha_t = 0.0f;
    /* 实际速度超过名义档位时连续柔和降速 */
    {
        const float vnom = stage_speed_limit(c);
        for (unsigned i = 0; i < 2; ++i) {
            if (!side_active(c, i)) continue;
            const float vv = fabsf(c->v[i]);
            if (vv > vnom) {
                float a = 1.0f - (vv - vnom) / 0.35f;
                if (a < 0.0f) a = 0.0f;
                if (a < alpha_t) alpha_t = a;
            }
        }
    }
    if (nact == 2u) {
        if (xdiff >= diff_stop(c)) alpha_t = 0.0f;
        else if (xdiff >= diff_slow(c))
            alpha_t *= 1.0f - 0.75f * (xdiff - diff_slow(c)) /
                                  (diff_stop(c) - diff_slow(c));
    }
    /* 慢侧实际滞后参考时平滑降低相位速率 */
    float max_lag = 0.0f;
    for (unsigned i = 0; i < 2; ++i)
        if (side_active(c, i)) {
            const float lag = c->xref[i] - c->x[i];
            if (lag > max_lag) max_lag = lag;
        }
    if (max_lag > 0.0087266463f) {
        float a = 1.0f - (max_lag - 0.0087266463f) / LNS_SMOOTH_LAG_FULL_RAD;
        if (a < 0.0f) a = 0.0f;
        if (a < alpha_t) alpha_t = a;
    }
    /* TASK-018：按每侧剩余安全距离/软窗计算可行制动包络，限制相位推进 */
    const float da_max = LNS_SMOOTH_ALPHA_RATE * DT_S;
    float alpha_env = alpha_t;
    {
        const float S0 = quintic_S(c->sm_z);
        (void)S0;
        const float Sp0 = quintic_dS(c->sm_z);
        const float Hd0 = quintic_dH(c->sm_z);
        for (unsigned i = 0; i < 2; ++i) {
            if (!side_active(c, i)) continue;
            const float dx = retract_target_i(c, i) - c->sm_start[i];
            const float geom = dx * Sp0 + c->sm_v0[i] * c->sm_T * Hd0;
            if (geom <= 1e-6f) continue;
            float rem_tgt = retract_target_i(c, i) - c->x[i];
            if (rem_tgt < LNS_RETRACT_ARRIVE_TOL_RAD) rem_tgt = LNS_RETRACT_ARRIVE_TOL_RAD;
            const float rem_win = window_max_i(c, i) - c->x[i];
            float v_safe = fminf(braking_speed(rem_tgt, LNS_STOP_MARGIN_RAD),
                                 braking_speed(rem_win, LNS_STOP_MARGIN_RAD));
            if (!(v_safe > 0.0f)) v_safe = 0.0f;
            const float a_max = v_safe * c->sm_T / geom;
            if (a_max < alpha_env) alpha_env = a_max;
        }
        if (alpha_env < 0.0f) alpha_env = 0.0f;
    }
    const float alpha_prev = c->sm_alpha;
    if (c->sm_alpha < alpha_env) c->sm_alpha = fminf(alpha_env, c->sm_alpha + da_max);
    else if (c->sm_alpha > alpha_env) c->sm_alpha = fmaxf(alpha_env, c->sm_alpha - da_max * 8.0f);
    /* 制动包络优先：超包络时立即降低相位速率，不等缓慢5/s */
    if (c->sm_alpha > alpha_env) c->sm_alpha = alpha_env;
    const float alpha_dot = (c->sm_alpha - alpha_prev) / DT_S;
    c->sm_z += c->sm_alpha * DT_S / c->sm_T;
    if (c->sm_z > 1.0f) c->sm_z = 1.0f;
    const float S = quintic_S(c->sm_z);
    const float Sp = quintic_dS(c->sm_z);
    const float Sdd = quintic_ddS(c->sm_z);
    const float Hb = quintic_H(c->sm_z);
    const float Hd = quintic_dH(c->sm_z);
    const float Hdd = quintic_ddH(c->sm_z);
    for (unsigned i = 0; i < 2; ++i) {
        if (!side_active(c, i)) {
            c->xref[i] = 0.0f; c->vref[i] = 0.0f; c->sm_aref[i] = 0.0f; continue;
        }
        const float dx = retract_target_i(c, i) - c->sm_start[i];
        const float v0T = c->sm_v0[i] * c->sm_T;
        const float dz_dt = c->sm_alpha / c->sm_T;
        /* TASK-010：固定几何项，α 只调节相位推进 dz/dt=α/T，保证 x/v/a 数学一致 */
        c->xref[i] = c->sm_start[i] + dx * S + v0T * Hb;
        const float dS_dt = (dx * Sp + v0T * Hd) * dz_dt;
        c->vref[i] = dS_dt;
        c->sm_aref[i] = (dx * Sdd + v0T * Hdd) * dz_dt * dz_dt +
                        (dx * Sp + v0T * Hd) * alpha_dot / c->sm_T;
    }
    /* 连续拟合前馈 + 有界慢修正 */
    for (unsigned i = 0; i < 2; ++i) {
        if (!side_active(c, i)) { c->ff[i] = 0.0f; continue; }
        if (warn || c->power_freeze) continue;
        const float slim = side_torque_limit(c, i);
        float fit = smooth_fit_ff(c->raw_pos[i], i, false);
        if (fit < 0.0f) fit = 0.0f;
        if (fit > slim) fit = slim;
        const float err = c->xref[i] - c->x[i];
        /* 有界慢速闭环修正（积分型，避免与拟合目标斜坡互相抵消） */
        if (err > LNS_FF_ERR_RAD && c->ff[i] < slim - 1e-3f)
            c->sm_trim[i] = fminf(1.2f, c->sm_trim[i] + 0.5f * DT_S);
        else if (err < -LNS_FF_ERR_RAD)
            c->sm_trim[i] = fmaxf(-3.0f, c->sm_trim[i] - 0.8f * DT_S);
        float desired = fit + c->sm_trim[i];
        if (desired < 0.0f) desired = 0.0f;
        if (desired > slim) desired = slim;
        if (c->ff[i] < desired)
            c->ff[i] = fminf(desired, c->ff[i] + LNS_SMOOTH_FF_SLEW_UP_NMPS * DT_S);
        else
            c->ff[i] = fmaxf(desired, c->ff[i] - LNS_SMOOTH_FF_SLEW_DOWN_NMPS * DT_S);
    }
    /* 保留堵转保护 */
    for (unsigned i = 0; i < 2; ++i) {
        if (!side_active(c, i)) continue;
        const bool request = (c->xref[i] - c->x[i]) > 0.0002f;
        const bool near_limit = fabsf(c->u_sent[i]) >=
                                LNS_STALL_FRACTION * side_torque_limit(c, i);
        if (request && near_limit) {
            if (!c->stall_armed[i]) {
                c->stall_armed[i] = true;
                c->stall_mark[i] = c->x[i];
                c->stall_us[i] = 0;
            } else if (c->x[i] - c->stall_mark[i] >= LNS_STALL_MOVE_RAD) {
                c->stall_mark[i] = c->x[i];
                c->stall_us[i] = 0;
            } else {
                c->stall_us[i] += DT_US;
                if (c->stall_us[i] >= LNS_STALL_MS * 1000u) {
                    begin_lower(c, LNS_RSN_STALL, (uint8_t)(1u << i), now_us, fb);
                    return;
                }
            }
        } else { c->stall_armed[i] = false; c->stall_us[i] = 0; }
    }
    const float arrive_tol = LNS_RETRACT_ARRIVE_TOL_RAD;
    bool near = c->sm_z >= 0.999999f;
    for (unsigned i = 0; i < 2; ++i) {
        if (!side_active(c, i)) continue;
        if (fabsf(c->x[i] - retract_target_i(c, i)) > arrive_tol ||
            fabsf(c->v[i]) > LNS_ARRIVE_SPEED_RADPS) near = false;
    }
    if (near) c->arrive_us += DT_US; else c->arrive_us = 0;
    if (c->arrive_us >= LNS_ARRIVE_MS * 1000u) {
        c->stage = LNS_STAGE_HOLD;
        c->hold_elapsed_us = 0;
        c->stage_start_us = now_us;
        for (unsigned i = 0; i < 2; ++i) {
            c->hold_x[i] = c->x[i];
            c->hold_ref[i] = retract_target_i(c, i);
            c->xref[i] = side_active(c, i) ? retract_target_i(c, i) : 0.0f;
            c->vref[i] = 0.0f;
        }
        sync_diag(c, now_us, fb);
        record_event(c, now_us, fb);
        compute_control_output(c);
        return;
    }
    compute_control_output(c);
    sync_diag(c, now_us, fb);
}

static void smooth_lower_step(LnsControl *c, uint32_t now_us, const LnsFeedback *fb)
{
    if (!(c->sm_lower_T > 0.0f)) {
        float max_s = 0.001f;
        for (unsigned i = 0; i < 2; ++i)
            if (fabsf(c->start_x[i]) > max_s) max_s = fabsf(c->start_x[i]);
        float vlim = LNS_RETURN_SPEED_TARGET_RADPS;
        if (!(vlim > 0.05f)) vlim = 0.3f;
        c->sm_lower_T = 1.875f * max_s / vlim * LNS_SMOOTH_T_MARGIN;
        if (c->sm_lower_T < 0.5f) c->sm_lower_T = 0.5f;
        c->sm_lower_us = 0;
        c->sm_z = 0.0f;
        c->sm_alpha = 1.0f;
        for (unsigned i = 0; i < 2; ++i) {
            c->xref[i] = c->start_x[i];
            c->vref[i] = 0.0f;
        }
    }
    c->sm_lower_us += DT_US;
    const uint8_t act = active_mask(c);
    const unsigned nact = (act == 3u) ? 2u : 1u;
    const float xdiff = nact == 2u ? retract_xdiff_sync(c) : 0.0f;
    const float lower_hard = dual_retract(c) ? LNS_RETRACT_LOWER_DIFF_HARD_RAD : diff_hard(c);
    if (nact == 2u && xdiff >= lower_hard) {
        hard_fault(c, LNS_RSN_SKEW, c->x[0] > c->x[1] ? 1u : 2u, now_us, fb);
        return;
    }
    const bool warn = c->temp_warn[0] || c->temp_warn[1];
    float alpha_t = 1.0f;
    if (warn || c->power_freeze) alpha_t = 0.0f;
    if (nact == 2u) {
        if (xdiff >= diff_stop(c)) alpha_t *= 0.3f;
        else if (xdiff >= diff_slow(c))
            alpha_t *= 1.0f - 0.5f * (xdiff - diff_slow(c)) /
                                  (diff_stop(c) - diff_slow(c));
    }
    float max_lag = 0.0f;
    for (unsigned i = 0; i < 2; ++i)
        if (side_active(c, i)) {
            const float lag = c->x[i] - c->xref[i];
            if (lag > max_lag) max_lag = lag;
        }
    if (max_lag > 0.0087266463f) {
        float a = 1.0f - (max_lag - 0.0087266463f) / LNS_SMOOTH_LAG_FULL_RAD;
        if (a < 0.0f) a = 0.0f;
        if (a < alpha_t) alpha_t = a;
    }
    const float da_max = LNS_SMOOTH_ALPHA_RATE * DT_S;
    if (c->sm_alpha < alpha_t) c->sm_alpha = fminf(alpha_t, c->sm_alpha + da_max);
    else if (c->sm_alpha > alpha_t) c->sm_alpha = fmaxf(alpha_t, c->sm_alpha - da_max);
    c->sm_z += c->sm_alpha * DT_S / c->sm_lower_T;
    if (c->sm_z > 1.0f) c->sm_z = 1.0f;
    const float S = quintic_S(c->sm_z);
    const float Sp = quintic_dS(c->sm_z);
    float zblend = (float)c->sm_lower_us /
                   ((float)LNS_SMOOTH_LOWER_BLEND_MS * 1000.0f);
    if (zblend > 1.0f) zblend = 1.0f;
    const float w = zblend * zblend * (3.0f - 2.0f * zblend);
    for (unsigned i = 0; i < 2; ++i) {
        if (!side_active(c, i)) continue;
        c->xref[i] = c->start_x[i] * (1.0f - S);
        c->vref[i] = -c->start_x[i] * Sp * c->sm_alpha / c->sm_lower_T;
        if (!(warn || c->power_freeze)) {
            const float slim = side_torque_limit(c, i);
            float fit = smooth_fit_ff(c->raw_pos[i], i, true);
            if (fit < 0.0f) fit = 0.0f;
            if (fit > slim) fit = slim;
            float desired = (1.0f - w) * c->ff_hold[i] + w * fit;
            /* 仅在已到 home 相位、实际处于承托交接区且速度安全时开始受控卸载 */
            bool handover = c->sm_z >= 0.999999f &&
                            fabsf(c->x[i]) <= LNS_HANDOVER_ZONE_RAD &&
                            fabsf(c->v[i]) <= LNS_RETURN_SPEED_TRIP_RADPS;
            if (handover) desired = 0.0f;
            if (c->ff[i] < desired)
                c->ff[i] = fminf(desired, c->ff[i] + LNS_SMOOTH_FF_SLEW_DOWN_NMPS * DT_S);
            else
                c->ff[i] = fmaxf(desired, c->ff[i] - LNS_SMOOTH_FF_SLEW_DOWN_NMPS * DT_S);
        }
        /* TASK-009：恢复平滑回程独立跟随保护（有界释放豁免 + 请求/净进展） */
        if (c->lower_mark[i] - c->x[i] >= LNS_LOWER_FOLLOW_MOVE_RAD) {
            c->lower_mark[i] = c->x[i];
            c->lower_follow_us[i] = 0;
        } else if (c->ff[i] > 0.20f && c->release_us[i] < c->release_budget_us[i]) {
            c->release_us[i] += DT_US;
            c->lower_mark[i] = c->x[i];
            c->lower_follow_us[i] = 0;
        } else if (warn || c->power_freeze ||
                   (nact == 2u && xdiff >= diff_stop(c)) ||
                   (c->sm_z >= 0.999999f &&
                    fabsf(c->x[i]) <= LNS_HANDOVER_ZONE_RAD &&
                    fabsf(c->v[i]) <= LNS_RETURN_SPEED_TRIP_RADPS)) {
            /* 同步等待/功率降额/端点正常保持不计入跟随失败 */
            c->lower_follow_us[i] = 0;
        } else if (c->x[i] - c->xref[i] >= 0.5f * LNS_LEAD_MAX_RAD) {
            /* 中段 z<1 与端点 z=1 均执行有界跟随计时 */
            c->lower_follow_us[i] += DT_US;
            if (c->lower_follow_us[i] >= LNS_LOWER_FOLLOW_MS * 1000u) {
                hard_fault(c, LNS_RSN_LOWER_FOLLOW, (uint8_t)(1u << i), now_us, fb);
                return;
            }
        } else {
            c->lower_follow_us[i] = 0;
        }
    }
    c->frac = 1.0f - S;
    bool lowered = c->sm_z >= 0.999999f;
    for (unsigned i = 0; i < 2; ++i) {
        if (!side_active(c, i)) continue;
        if (fabsf(c->x[i]) > LNS_HOME_TOL_RAD ||
            fabsf(c->v[i]) > LNS_ARRIVE_SPEED_RADPS) lowered = false;
    }
    if (lowered) {
        c->stage = LNS_STAGE_SETTLE;
        c->settle_us = 0;
        c->stage_start_us = now_us;
        sync_diag(c, now_us, fb);
        record_event(c, now_us, fb);
    }
    compute_control_output(c);
    sync_diag(c, now_us, fb);
}

static void active_stage(LnsControl *c, uint32_t now_us, const LnsRadioIn *r,
                         const LnsEnv *env, LnsFeedback *fb, LnsLink *link,
                         bool had_pending, bool pending_result, uint8_t perr, uint8_t pdev,
                         uint32_t pend_start, bool space_up_edge)
{
    if (link) {
        for (unsigned i = 0; i < 2; ++i)
            if (link->sent_mask & (1u << i))
                c->u_sent[i] = coord_sign(c, i) * link->sent_wire_torque[i];
    }
    if (had_pending && !pending_result) {
        hard_fault(c, (LnsReason)perr, dev_side_mask(pdev), now_us, fb);
        return;
    }
    if (!had_pending && c->stage != LNS_STAGE_WAIT_RUN) {
        hard_fault(c, LNS_RSN_FEEDBACK, 0, now_us, fb);
        return;
    }
    if (!active_checks(c, now_us, r, env, fb, pend_start)) return;
    if (c->enable_start_us && now_us - c->enable_start_us > LNS_TOTAL_MAX_MS * 1000u) {
        hard_fault(c, LNS_RSN_TOTAL_TIMEOUT, 0, now_us, fb);
        return;
    }
    /* 功率接近上限：停止抬升并受控回落到 home（除非已在回落/卸载） */
    if (power_required(c) && env_power_fresh(env, now_us) &&
        env->power.power_w >= LNS_POWER_LOWER_W &&
        c->stage != LNS_STAGE_LOWER && c->stage != LNS_STAGE_SETTLE) {
        begin_lower(c, LNS_RSN_POWER_LIMIT, 0, now_us, fb);
        return;
    }

    if (c->stage == LNS_STAGE_WAIT_RUN) {
        {
            const uint32_t wms = (now_us - c->wait_start_us) / 1000u;
            c->wait_us = (uint8_t)(wms > 255u ? 255u : wms);
        }
        for (unsigned i = 0; i < 2; ++i)
            if (side_active(c, i) && fabsf(c->x[i]) > LNS_HOME_TOL_RAD) {
                hard_fault(c, LNS_RSN_DRIFT, (uint8_t)(1u << i), now_us, fb);
                return;
            }
        if (space_up_edge) {
            c->stage = LNS_STAGE_PRELOAD;
            c->step = 0;
            c->round = 0;
            c->active_us = 0;
            c->preload_us[0] = c->preload_us[1] = 0;
            c->ref_r = 0.0f;
            c->ref_v = 0.0f;
            for (unsigned i = 0; i < 2; ++i) {
                c->xref[i] = 0.0f;
                c->vref[i] = 0.0f;
                c->responded[i] = false;
                c->ff[i] = 0.0f;
                c->stall_armed[i] = false;
                c->stall_us[i] = 0;
                c->follow_us[i] = 0;
                c->lower_follow_us[i] = 0;
                c->x_peak[i] = c->x[i] > 0.0f ? c->x[i] : 0.0f;
                c->x_min[i] = c->x[i] < 0.0f ? c->x[i] : 0.0f;
            }
            c->stage_start_us = now_us;
            sync_diag(c, now_us, fb);
            record_event(c, now_us, fb);
        } else if (now_us - c->wait_start_us >= LNS_WAIT_TIMEOUT_MS * 1000u) {
            begin_disabling(c, false, now_us, fb);
            if (!c->d.first_fault) {
                c->d.first_fault = LNS_RSN_WAIT_TIMEOUT;
                c->d.fault_side = 0;
            }
            c->failed = true;
            sync_diag(c, now_us, fb);
            record_event(c, now_us, fb);
            return;
        }
        compute_control_output(c);
        sync_diag(c, now_us, fb);
        return;
    }

    /* 暂停：冻结参考、保持必要承重输出；新空格沿恢复，超时受控回落到 home 并标未完成 */
    if (c->stage == LNS_STAGE_PRELOAD || c->stage == LNS_STAGE_EXTEND ||
        c->stage == LNS_STAGE_HOLD) {
        const bool permit = r->proceed && !r->sd_transition;
        if (!permit && !c->paused) {
            c->paused = true;
            c->pause_start_us = now_us;
            c->ref_v = 0.0f;
            c->rate = 0.0f;
            for (unsigned i = 0; i < 2; ++i) {
                c->pause_x[i] = c->x[i];
                c->vref[i] = 0.0f;
            }
            sync_diag(c, now_us, fb);
            record_event(c, now_us, fb);
        } else if (c->paused && space_up_edge) {
            c->paused = false;
            c->pause_start_us = 0;
            if (c->stage == LNS_STAGE_PRELOAD || c->stage == LNS_STAGE_EXTEND) {
                float mn = 1e9f;
                for (unsigned i = 0; i < 2; ++i)
                    if (side_active(c, i) && c->x[i] < mn) mn = c->x[i];
                if (mn > 1e8f) mn = 0.0f;
                c->ref_r = mn;
                c->ref_v = 0.0f;
                for (unsigned i = 0; i < 2; ++i) {
                    c->xref[i] = side_active(c, i) ? mn : 0.0f;
                    c->vref[i] = 0.0f;
                    c->stall_armed[i] = false;
                    c->stall_us[i] = 0;
                    c->follow_us[i] = 0;
                }
            } else if (c->stage == LNS_STAGE_HOLD) {
                for (unsigned i = 0; i < 2; ++i) {
                    c->hold_x[i] = c->x[i];
                    c->vref[i] = 0.0f;
                }
            } else if (c->stage == LNS_STAGE_LOWER) {
                float f = 1.0f;
                for (unsigned i = 0; i < 2; ++i) {
                    if (!side_active(c, i) || c->start_x[i] <= 1e-6f) continue;
                    float fi = c->x[i] / c->start_x[i];
                    if (fi < 0.0f) fi = 0.0f;
                    if (fi > 1.0f) fi = 1.0f;
                    if (fi < f) f = fi;
                }
                c->frac = f;
                c->rate = 0.0f;
                for (unsigned i = 0; i < 2; ++i) {
                    c->xref[i] = side_active(c, i) ? c->start_x[i] * f : 0.0f;
                    c->vref[i] = 0.0f;
                    c->lower_follow_us[i] = 0;
                    c->lower_mark[i] = c->x[i];
                }
                c->ref_r = fmaxf(c->xref[0], c->xref[1]);
            } else {
                for (unsigned i = 0; i < 2; ++i) c->vref[i] = 0.0f;
            }
            sync_diag(c, now_us, fb);
            record_event(c, now_us, fb);
        }
    }
    if (c->paused) {
        for (unsigned i = 0; i < 2; ++i) {
            if (side_active(c, i) && fabsf(c->x[i] - c->pause_x[i]) > LNS_PAUSE_DRIFT_RAD) {
                if (c->stage != LNS_STAGE_LOWER && c->stage != LNS_STAGE_SETTLE)
                    begin_lower(c, LNS_RSN_HOLD_LOST, (uint8_t)(1u << i), now_us, fb);
                else
                    hard_fault(c, LNS_RSN_HOLD_LOST, (uint8_t)(1u << i), now_us, fb);
                return;
            }
        }
        if (now_us - c->pause_start_us >= LNS_PAUSE_MAX_MS * 1000u) {
            c->paused = false;
            begin_lower(c, LNS_RSN_PAUSE_TIMEOUT, 0, now_us, fb);
            return;
        }
        /* 暂停期间仍计算 PD/支撑输出并限制总力矩/变化率 */
        compute_control_output(c);
        sync_diag(c, now_us, fb);
        return;
    }

    if (c->stage == LNS_STAGE_PRELOAD || c->stage == LNS_STAGE_EXTEND ||
        c->stage == LNS_STAGE_HOLD) {
        uint8_t bad = 0;
        reverse_track_up(c, &bad);
        if (bad) { hard_fault(c, LNS_RSN_REVERSE, bad, now_us, fb); return; }
        if (dual_retract(c) && c->stage == LNS_STAGE_EXTEND) {
            uint8_t brake = 0;
            for (unsigned i = 0; i < 2; ++i) {
                if (!side_active(c, i)) continue;
                const float rev = c->x_peak[i] - c->x[i];
                if (rev > LNS_RETRACT_REVERSE_BRAKE_RAD) {
                    brake |= (uint8_t)(1u << i);
                    if (rev > c->reverse_correct[i]) c->reverse_correct[i] = rev;
                }
            }
            if (brake) {
                c->reverse_brake_us += DT_US;
                if (c->reverse_brake_us >= LNS_RETRACT_REVERSE_BRAKE_MS * 1000u) {
                    begin_lower(c, LNS_RSN_REVERSE, brake, now_us, fb);
                    return;
                }
            } else {
                c->reverse_brake_us = 0;
            }
        } else {
            c->reverse_brake_us = 0;
        }
    }
    const uint8_t act = active_mask(c);
    const unsigned nact = (act == 3u) ? 2u : 1u;
    const float freeze_speed = lns_speed_freeze(c->speed_tier_latched);
    bool speed_freeze = false;
    for (unsigned i = 0; i < 2; ++i)
        if (side_active(c, i) && fabsf(c->v[i]) > freeze_speed) speed_freeze = true;

    if (c->stage == LNS_STAGE_PRELOAD) {
        c->active_us += DT_US;
        for (unsigned i = 0; i < 2; ++i) c->preload_us[i] = c->active_us;
        if (c->active_us >= LNS_PRELOAD_MAX_MS * 1000u) {
            bool at_limit = false;
            for (unsigned i = 0; i < 2; ++i)
                if (side_active(c, i) &&
                    fabsf(c->u_sent[i]) >= LNS_STALL_FRACTION * side_torque_limit(c, i))
                    at_limit = true;
            begin_lower(c, at_limit ? LNS_RSN_PRELOAD_LIMIT : LNS_RSN_PRELOAD_TIMEOUT,
                        0, now_us, fb);
            return;
        }
        const bool warn = c->temp_warn[0] || c->temp_warn[1];
        const bool freeze = warn || c->power_freeze || speed_freeze;
        const float goal = fminf(c->target_rad, LNS_PRELOAD_REQ_RAD);
        float factor = 1.0f;
        if (freeze) factor = 0.0f;
        if (warn) c->ref_v = 0.0f;
        if (warn) {
            for (unsigned i = 0; i < 2; ++i) c->vref[i] = 0.0f;
        } else {
            advance_common_ref(c, goal, stage_speed_limit(c), factor);
        }
        ff_ramp(c, !warn);
        bool all_resp = true;
        for (unsigned i = 0; i < 2; ++i) {
            if (!side_active(c, i)) continue;
            if (c->x[i] >= LNS_PRELOAD_RESPOND_RAD) c->responded[i] = true;
            if (!c->responded[i]) all_resp = false;
        }
        if (all_resp) {
            c->stage = LNS_STAGE_EXTEND;
            c->active_us = 0;
            c->arrive_us = 0;
            c->diff_us = 0;
            c->stage_start_us = now_us;
            c->sm_T = 0.0f;
            c->sm_lower_T = 0.0f;
            if (c->smooth_latched) smooth_begin_extend(c);
            sync_diag(c, now_us, fb);
            record_event(c, now_us, fb);
        }
        compute_control_output(c);
        sync_diag(c, now_us, fb);
        return;
    }

    if (c->stage == LNS_STAGE_EXTEND) {
        c->active_us += DT_US;
        if (c->active_us >= LNS_EXTEND_MAX_MS * 1000u) {
            begin_lower(c, LNS_RSN_PHASE_TIMEOUT, 0, now_us, fb);
            return;
        }
        if (c->smooth_latched) { smooth_extend_step(c, now_us, fb); return; }
        float xdiff = 0.0f;
        if (nact == 2u) xdiff = fabsf(c->x[0] - c->x[1]);
        if (nact == 2u && xdiff >= diff_hard(c)) {
            uint8_t lead = c->x[0] > c->x[1] ? 1u : 2u;
            hard_fault(c, LNS_RSN_SKEW, lead, now_us, fb);
            return;
        }
        bool catchup = false;
        if (dual_retract(c)) {
            /* TASK-006：显式追赶锁存：>=3° 进入，<1.5° 才恢复；中间带保持锁存；
             * 领先侧反转时重新锁存；功率/速度/温度冻结优先级最高。 */
            if (c->catchup_active) {
                const uint8_t lead = (c->catchup_lead <= 1u) ? c->catchup_lead : 0u;
                const uint8_t lag = lead ^ 1u;
                if (c->x[lag] > c->x[lead] + 1e-4f) {
                    c->catchup_lead = lag;
                    c->catchup_hold[lag] = fminf(fmaxf(c->x_peak[lag], c->x[lag]), c->target_rad);
                }
                /* 保持参考只允许随领先侧实际位置缓慢上移锁存（不拉回、不主动前推） */
                {
                    const uint8_t lc = (c->catchup_lead <= 1u) ? c->catchup_lead : 0u;
                    if (c->x[lc] > c->catchup_hold[lc])
                        c->catchup_hold[lc] = fminf(c->x[lc], c->target_rad);
                }
                if (nact == 2u && xdiff < diff_slow(c)) {
                    c->catchup_active = false;
                    c->catchup_us = 0;
                    catchup = false;
                } else {
                    c->catchup_us += DT_US;
                    if (c->catchup_us >= LNS_RETRACT_CATCHUP_MS * 1000u) {
                        const uint8_t lside = c->x[0] > c->x[1] ? 1u : 2u;
                        begin_lower(c, LNS_RSN_SKEW, lside, now_us, fb);
                        return;
                    }
                    catchup = true;
                }
            } else if (nact == 2u && xdiff >= diff_stop(c)) {
                const uint8_t lead0 = c->x[0] > c->x[1] ? 0u : 1u;
                c->catchup_active = true;
                c->catchup_us = 0;
                c->catchup_lead = lead0;
                c->catchup_hold[lead0] = fminf(c->x_peak[lead0], c->target_rad);
                c->catchup_hold[lead0 ^ 1u] = c->xref[lead0 ^ 1u];
                catchup = true;
            }
        } else if (nact == 2u && xdiff >= diff_stop(c)) {
            c->diff_us += DT_US;
            if (c->diff_us >= LNS_DIFF_LOCK_MS * 1000u) {
                uint8_t lead = c->x[0] > c->x[1] ? 1u : 2u;
                begin_lower(c, LNS_RSN_SKEW, lead, now_us, fb);
                return;
            }
        } else if (nact == 2u && xdiff < diff_slow(c)) {
            c->diff_us = 0;
        }
        float factor = 1.0f;
        if (nact == 2u && xdiff >= diff_slow(c) && xdiff < diff_stop(c))
            factor = 1.0f - 0.5f * (xdiff - diff_slow(c)) /
                              (diff_stop(c) - diff_slow(c));
        if (xdiff >= diff_stop(c) && !dual_retract(c)) factor = 0.0f;
        const bool warn = c->temp_warn[0] || c->temp_warn[1];
        const bool freeze = warn || c->power_freeze || speed_freeze;
        /* 冻结/反向制动/追赶优先级：共同推进一律暂停，不能被同步分支改回非零 */
        if (freeze || c->reverse_brake_us > 0 || catchup) factor = 0.0f;
        float vcap = stage_speed_limit(c);
        if (env->attitude.valid && fabsf(env->attitude.roll_rad) >= LNS_ROLL_SLOW_RAD)
            vcap = fminf(vcap, 0.3f);
        if (warn) c->ref_v = 0.0f;
        if (warn) {
            for (unsigned i = 0; i < 2; ++i) c->vref[i] = 0.0f;
        } else {
            advance_common_ref(c, c->target_rad, vcap, factor);
            if (dual_retract(c) && c->reverse_brake_us > 0) {
                for (unsigned i = 0; i < 2; ++i) {
                    if (!side_active(c, i)) continue;
                    if (c->x_peak[i] - c->x[i] > LNS_RETRACT_REVERSE_BRAKE_RAD) {
                        c->xref[i] = c->x_peak[i];
                        c->vref[i] = 0.0f;
                    }
                }
            }
            if (catchup) {
                const unsigned lead = (c->catchup_lead <= 1u) ? c->catchup_lead : 0u;
                const unsigned lag = lead ^ 1u;
                /* 领先侧按冻结参考独立保持；落后侧参考按每拍速度、本侧实际 lead 与目标有界斜坡 */
                c->xref[lead] = c->catchup_hold[lead];
                c->vref[lead] = 0.0f;
                const float old_lag_ref = c->xref[lag];
                float tgt = fminf(c->target_rad, c->catchup_hold[lead] - LNS_LEAD_MAX_RAD);
                if (tgt < 0.0f) tgt = 0.0f;
                if (tgt < old_lag_ref) tgt = old_lag_ref;
                const float own_cap = c->x[lag] + LNS_LEAD_MAX_RAD;
                if (tgt > own_cap) tgt = own_cap;
                if (!freeze) {
                    const float step = vcap * DT_S;
                    if (tgt > old_lag_ref + step) tgt = old_lag_ref + step;
                } else {
                    tgt = old_lag_ref;
                }
                c->xref[lag] = tgt;
                c->vref[lag] = (tgt - old_lag_ref) / DT_S;
            }
        }
        ff_ramp(c, !warn);
        /* 堵转：真实 TXOK 已发量化力矩达到选档 95% 且有效运动请求存在时，
         * 约 1 s 同向净进展不足 0.2° 判堵转（端点/暂停静止保持不计）。 */
        for (unsigned i = 0; i < 2; ++i) {
            if (!side_active(c, i)) continue;
            const bool request = (c->xref[i] - c->x[i]) > 0.0002f;
            const bool near_limit = fabsf(c->u_sent[i]) >=
                                    LNS_STALL_FRACTION * side_torque_limit(c, i);
            if (request && near_limit) {
                if (!c->stall_armed[i]) {
                    c->stall_armed[i] = true;
                    c->stall_mark[i] = c->x[i];
                    c->stall_us[i] = 0;
                } else if (c->x[i] - c->stall_mark[i] >= LNS_STALL_MOVE_RAD) {
                    c->stall_mark[i] = c->x[i];
                    c->stall_us[i] = 0;
                } else {
                    c->stall_us[i] += DT_US;
                    if (c->stall_us[i] >= LNS_STALL_MS * 1000u) {
                        begin_lower(c, LNS_RSN_STALL, (uint8_t)(1u << i), now_us, fb);
                        return;
                    }
                }
            } else {
                c->stall_armed[i] = false;
                c->stall_us[i] = 0;
            }
        }
        const float arrive_tol = dual_retract(c) ? LNS_RETRACT_ARRIVE_TOL_RAD
                                                 : LNS_ARRIVE_TOL_RAD;
        /* 末端参考被超前夹紧时允许在到位容差内判定到位，避免 0.5° 夹紧导致
         * 实际已在 0.7° 到位带内但参考永远到不了目标的死锁。 */
        bool near = (c->target_rad - c->ref_r) <=
                    (dual_retract(c) ? arrive_tol : 1e-4f);
        for (unsigned i = 0; i < 2; ++i) {
            if (!side_active(c, i)) continue;
            if (fabsf(c->x[i] - c->target_rad) > arrive_tol ||
                fabsf(c->v[i]) > LNS_ARRIVE_SPEED_RADPS) near = false;
        }
        if (near) c->arrive_us += DT_US;
        else c->arrive_us = 0;
        if (c->arrive_us >= LNS_ARRIVE_MS * 1000u) {
            c->stage = LNS_STAGE_HOLD;
            c->hold_elapsed_us = 0;
            c->stage_start_us = now_us;
            for (unsigned i = 0; i < 2; ++i) {
                c->hold_x[i] = c->x[i];
                c->hold_ref[i] = c->target_rad;
                c->xref[i] = side_active(c, i) ? c->target_rad : 0.0f;
                c->vref[i] = 0.0f;
            }
            sync_diag(c, now_us, fb);
            record_event(c, now_us, fb);
        }
        compute_control_output(c);
        sync_diag(c, now_us, fb);
        return;
    }

    if (c->stage == LNS_STAGE_HOLD) {
        c->hold_elapsed_us += DT_US;
        for (unsigned i = 0; i < 2; ++i) {
            if (!side_active(c, i)) continue;
            c->xref[i] = retract_target_i(c, i);
            c->vref[i] = 0.0f;
            if (fabsf(c->x[i] - c->hold_x[i]) > LNS_HOLD_DRIFT_RAD) {
                begin_lower(c, LNS_RSN_HOLD_LOST, (uint8_t)(1u << i), now_us, fb);
                return;
            }
        }
        if (c->hold_elapsed_us >= LNS_HOLD_MS * 1000u) {
            begin_lower(c, LNS_OK, 0, now_us, fb);
            return;
        }
        compute_control_output(c);
        sync_diag(c, now_us, fb);
        return;
    }

    if (c->stage == LNS_STAGE_LOWER || c->stage == LNS_STAGE_SETTLE) {
        c->active_us += DT_US;
        if (c->active_us >= LNS_LOWER_MAX_MS * 1000u) {
            hard_fault(c, LNS_RSN_PHASE_TIMEOUT, 0, now_us, fb);
            return;
        }
        uint8_t bad = 0;
        reverse_track_lower(c, &bad);
        if (bad) { hard_fault(c, LNS_RSN_REVERSE, bad, now_us, fb); return; }
        const float xdiff = nact == 2u ? retract_xdiff_sync(c) : 0.0f;
        const float lower_hard = dual_retract(c) ? LNS_RETRACT_LOWER_DIFF_HARD_RAD
                                                 : diff_hard(c);
        if (nact == 2u && xdiff >= lower_hard) {
            hard_fault(c, LNS_RSN_SKEW, c->x[0] > c->x[1] ? 1u : 2u, now_us, fb);
            return;
        }
        if (c->stage == LNS_STAGE_LOWER) {
            if (c->smooth_latched) { smooth_lower_step(c, now_us, fb); return; }
            const float max_s = fmaxf(c->start_x[0], c->start_x[1]);
            if (c->frac > 0.0f && max_s > 1e-6f) {
                float lower_speed = LNS_LOWER_SPEED_RADPS;
                if (single_diag(c) && lower_speed > LNS_SINGLE_LOWER_SPEED_RADPS)
                    lower_speed = LNS_SINGLE_LOWER_SPEED_RADPS;
                if (dual_retract(c) && lower_speed > 0.30f) lower_speed = 0.30f;
                float rate_cap = lower_speed / max_s;
                for (unsigned i = 0; i < 2; ++i) {
                    if (!side_active(c, i) || c->start_x[i] <= 1e-6f) continue;
                    const float rem = c->start_x[i] * c->frac;
                    float v_lim = lower_speed;
                    if (rem <= LNS_LOWER_NEAR_DIST_RAD) v_lim = LNS_LOWER_NEAR_SPEED_RADPS;
                    const float v_br = braking_speed(rem, 0.0f);
                    const float v_win = braking_speed(rem + LNS_HOME_TOL_RAD, LNS_STOP_MARGIN_RAD);
                    float v_i = fminf(v_lim, fminf(v_br, v_win));
                    if (!(v_i > 0.0f)) v_i = 0.0f;
                    const float cap_i = v_i / c->start_x[i];
                    if (cap_i < rate_cap) rate_cap = cap_i;
                }
                if (nact == 2u && xdiff >= diff_stop(c))
                    rate_cap *= 0.30f; /* 失败回落中不得永久冻结参考，保留减差能力 */
                else if (nact == 2u && xdiff >= diff_slow(c))
                    rate_cap *= 1.0f - 0.5f * (xdiff - diff_slow(c)) /
                                           (diff_stop(c) - diff_slow(c));
                const float max_dr = LNS_ACCEL_RADPS2 * DT_S / max_s;
                float rate = c->rate;
                if (rate < rate_cap) rate = fminf(rate_cap, rate + max_dr);
                else if (rate > rate_cap) rate = fmaxf(rate_cap, rate - max_dr);
                if (!(rate > 0.0f)) rate = 0.0f;
                float nf = c->frac - rate * DT_S;
                if (nf < 0.0f) nf = 0.0f;
                if (nf * max_s < 1e-5f) nf = 0.0f;
                c->frac = nf;
                c->rate = rate;
            } else {
                c->frac = 0.0f;
                c->rate = 0.0f;
            }
            for (unsigned i = 0; i < 2; ++i) {
                const float old_ref = c->xref[i];
                float nref = side_active(c, i) ? c->start_x[i] * c->frac : 0.0f;
                /* 回落参考不超前实际超过 0.5°（与收腿超前夹紧对称），避免长行程
                 * 回落时参考跑得比实际快很多而误判 LOWER_FOLLOW；实际卡住时
                 * 参考停止并由 LOWER 超时/保护接管。 */
                if (side_active(c, i) &&
                    c->x[i] - LNS_LEAD_MAX_RAD > nref)
                    nref = c->x[i] - LNS_LEAD_MAX_RAD;
                if (nref > old_ref) nref = old_ref;
                if (nref < 0.0f) nref = 0.0f;
                c->xref[i] = nref;
                c->vref[i] = (nref - old_ref) / DT_S;
                if (side_active(c, i)) {
                    /* 承重双腿保留支撑补偿，由下降参考经 PD 减小总力矩让重力
                     * 辅助回落；单轴空载诊断无重力辅助，前馈随回程比例减小并
                     * 允许低力矩反向主动回程。 */
                    if (single_diag(c)) {
                        /* 单轴空载无重力辅助：前馈随回程参考比例衰减并允许低力矩反向 */
                        const float target_ff = c->ff_hold[i] * c->frac;
                        c->ff[i] = fminf(c->ff[i], target_ff);
                        if (c->ff[i] < 0.0f) c->ff[i] = 0.0f;
                    } else if (dual_retract(c)) {
                        /* 双腿收腿观察：参考下降阶段保留支撑；参考到 home(frac=0) 后
                         * 以受控速率把支撑前馈卸载到零，让位置环/重力平稳落到 home，
                         * 不再一步清零导致自由落体或恒支撑悬停。 */
                        if (c->frac > 1e-6f) c->ff[i] = c->ff_hold[i];
                        else {
                            /* 回落同步：下降领先（x 较小）侧保留更多支撑、滞后（x 较大）
                             * 侧更快释放前馈，防止轻载侧先落到底造成角差超限。 */
                            float rate = LNS_RETRACT_LOWER_FF_RATE_NMPS;
                            if (nact == 2u && xdiff >= diff_slow(c)) {
                                const float other = c->x[i ^ 1u];
                                rate = c->x[i] < other ? 0.0f : 3.0f;
                            }
                            c->ff[i] = fmaxf(0.0f, c->ff[i] - rate * DT_S);
                        }
                    } else {
                        c->ff[i] = c->ff_hold[i];
                    }
                }
                if (!side_active(c, i)) continue;
                /* 回落跟随检查：参考被实际超前夹紧且 0.5 s 内实际回程进展不足 0.1°
                 * 判 LOWER_FOLLOW；恢复调试配置 2 s 内下降 ≥0.05° 重置计时。 */
                if (c->lower_mark[i] - c->x[i] >= LNS_LOWER_FOLLOW_MOVE_RAD) {
                    c->lower_mark[i] = c->x[i];
                    c->lower_follow_us[i] = 0;
                } else if (dual_retract(c) && c->ff[i] > 0.20f &&
                           c->release_us[i] < c->release_budget_us[i]) {
                    /* 仅在有界前馈释放过渡期内暂停跟随计时，超时后仍受独立跟随保护 */
                    c->release_us[i] += DT_US;
                    c->lower_mark[i] = c->x[i];
                    c->lower_follow_us[i] = 0;
                } else if (c->x[i] - c->xref[i] >= 0.5f * LNS_LEAD_MAX_RAD) {
                    c->lower_follow_us[i] += DT_US;
                    if (c->lower_follow_us[i] >= LNS_LOWER_FOLLOW_MS * 1000u) {
                        hard_fault(c, LNS_RSN_LOWER_FOLLOW, (uint8_t)(1u << i), now_us, fb);
                        return;
                    }
                } else {
                    c->lower_follow_us[i] = 0;
                }
            }
            c->ref_r = fmaxf(c->xref[0], c->xref[1]);
            bool lowered = c->frac <= 1e-6f;
            const float home_tol = single_diag(c) ? LNS_SINGLE_RETURN_TOL_RAD : LNS_HOME_TOL_RAD;
            for (unsigned i = 0; i < 2; ++i) {
                if (!side_active(c, i)) continue;
                if (fabsf(c->x[i]) > home_tol ||
                    fabsf(c->v[i]) > LNS_ARRIVE_SPEED_RADPS) lowered = false;
            }
            if (lowered) {
                c->stage = LNS_STAGE_SETTLE;
                c->settle_us = 0;
                c->stage_start_us = now_us;
                sync_diag(c, now_us, fb);
                record_event(c, now_us, fb);
            }
        } else { /* SETTLE：承托接管后卸载正支撑补偿 */
            for (unsigned i = 0; i < 2; ++i) {
                if (side_active(c, i)) {
                    c->xref[i] = 0.0f;
                    c->vref[i] = 0.0f;
                    c->ff[i] = fmaxf(0.0f, c->ff[i] - LNS_SLEW_NMPS * DT_S);
                }
            }
            bool stable = true;
            const float settle_tol = single_diag(c) ? LNS_SINGLE_RETURN_TOL_RAD : LNS_HOME_TOL_RAD;
            const float unload_nm = dual_retract(c) ? LNS_RETRACT_UNLOAD_TORQUE_NM
                                                    : LNS_UNLOAD_TORQUE_NM;
            for (unsigned i = 0; i < 2; ++i) {
                if (!side_active(c, i)) continue;
                const float fb_lim = dual_retract(c) ? unload_nm : LNS_UNLOAD_FB_NM;
                if (fabsf(c->x[i]) > settle_tol ||
                    fabsf(c->v[i]) > LNS_ARRIVE_SPEED_RADPS ||
                    fabsf(c->u_cmd[i]) > unload_nm ||
                    fabsf(c->u_sent[i]) > unload_nm ||
                    fabsf(c->fb_torque[i]) > fb_lim ||
                    c->ff[i] > 0.05f) stable = false;
            }
            if (stable) c->settle_us += DT_US;
            else c->settle_us = 0;
            if (c->settle_us >= LNS_SETTLE_MS * 1000u) {
                const bool pass = !c->failed && !c->fault_latched && !c->d.first_fault;
                c->pass_pending = pass;
                begin_disabling(c, pass, now_us, fb);
                return;
            }
        }
        compute_control_output(c);
        sync_diag(c, now_us, fb);
        return;
    }

    compute_control_output(c);
    sync_diag(c, now_us, fb);
}

static bool verify_reg_pair(LnsControl *c, const LnsLink *link, uint8_t rid,
                            uint8_t *bad_side)
{
    (void)c;
    bool ok = true;
    for (unsigned i = 0; i < 2; ++i) {
        const uint8_t device = lns_device(i);
        const unsigned k = device - 1u;
        if (!(link->reg_valid_mask & (1u << k)) || link->reg_rid[k] != rid ||
            !reg_expected(i, rid, link->reg_value[k])) {
            ok = false;
            *bad_side |= (uint8_t)(1u << i);
        }
    }
    return ok;
}

static bool quiet_window_step(bool *win, uint16_t *low, uint16_t *high, uint16_t raw)
{
    if (!*win) { *win = true; *low = *high = raw; return true; }
    if (raw < *low) *low = raw;
    if (raw > *high) *high = raw;
    return (uint16_t)(*high - *low) <= 1u;
}
static bool quiet_window_step_track(bool *win, uint16_t *low, uint16_t *high, uint16_t raw)
{
    if (!*win) { *win = true; *low = *high = raw; return true; }
    if (raw < *low) *low = raw;
    if (raw > *high) *high = raw;
    return (uint16_t)(*high - *low) <= 16u;
}

static LnsReason verify_poll_samples(LnsControl *c, LnsFeedback *fb, uint32_t now_us,
                                     uint32_t min_stamp, bool preflight)
{
    #define POLLFAIL(dev, code) do { c->mismatches = ((uint32_t)(dev) << 8) | (uint32_t)(code); \
        return LNS_RSN_POLL; } while (0)
    if (fb->dm_trip) return LNS_RSN_DM_FAULT;
#if LNS_TRACKS_PRESENT
    for (unsigned i = 0; i < 2; ++i) {
        const LnsMotorSample *s = &fb->track[i];
        if (!s->valid || s->stamp_us < min_stamp || now_us - s->stamp_us > 2u * LNS_TICK_US)
            POLLFAIL(5 + i, 1);
        if (s->status != 0u || s->enabled || s->fault) POLLFAIL(5 + i, 2);
        if (!s->mos_temp || !s->rotor_temp || s->mos_temp >= LNS_TEMP_STOP_C ||
            s->rotor_temp >= LNS_TEMP_STOP_C) POLLFAIL(5 + i, 3);
        if (!lns_isfinite(s->speed_radps) || fabsf(s->speed_radps) >= LNS_TRACK_QUIET_RADPS)
            POLLFAIL(5 + i, 4);
        if (preflight && !quiet_window_step_track(&c->inv_win[i], &c->inv_low[i],
                                                  &c->inv_high[i], s->raw_pos))
            POLLFAIL(5 + i, 5);
    }
#endif
    for (unsigned i = 0; i < 2; ++i) {
        const LnsMotorSample *s = &fb->leg[i];
        if (!s->valid || s->stamp_us < min_stamp || now_us - s->stamp_us > 2u * LNS_TICK_US)
            POLLFAIL(7 + i, 1);
        if (s->status != 0u || s->enabled || s->fault) POLLFAIL(7 + i, 2);
        if (!s->mos_temp || !s->rotor_temp || s->mos_temp >= LNS_TEMP_STOP_C ||
            s->rotor_temp >= LNS_TEMP_STOP_C) POLLFAIL(7 + i, 3);
        if (!lns_isfinite(s->speed_radps) || fabsf(s->speed_radps) >= LNS_LEG_QUIET_RADPS)
            POLLFAIL(7 + i, 4);
        if (preflight && !quiet_window_step(&c->inv_win[i + 2], &c->inv_low[i + 2],
                                            &c->inv_high[i + 2], s->raw_pos))
            POLLFAIL(7 + i, 5);
    }
    if (!wheels_ok(c, fb, now_us, false)) return LNS_RSN_WHEELS;
    #undef POLLFAIL
    return LNS_OK;
}

static void preflight_stage(LnsControl *c, uint32_t now_us, const LnsRadioIn *r,
                            const LnsEnv *env, LnsFeedback *fb, LnsLink *link,
                            bool had_pending, bool pending_result, uint8_t perr, uint8_t pdev,
                            uint32_t pend_start)
{
    if (had_pending) {
        const uint8_t action = c->pending_action;
        const uint8_t step = c->pending_step;
        if (!pending_result) {
            preflight_fail(c, (LnsReason)(perr ? perr : LNS_RSN_REPLY),
                           dev_side_mask(pdev), now_us, fb);
            return;
        }
        if (action == LNS_ACT_REG) {
            uint8_t bad = 0;
            const uint8_t rid = reg_rids[step];
            if (!verify_reg_pair(c, link, rid, &bad)) {
                preflight_fail(c, rid == LNS_TIMEOUT_RID ? LNS_RSN_TIMEOUT_REG : LNS_RSN_REGISTER,
                               bad, now_us, fb);
                return;
            }
            ++c->step;
        } else if (action == LNS_ACT_PRE_POLL) {
            const LnsReason why = verify_poll_samples(c, fb, now_us, pend_start, true);
            if (why != LNS_OK) { preflight_fail(c, why, 0, now_us, fb); return; }
            ++c->step;
        }
    }
    const LnsReason rr = radio_reason(c, r, now_us);
    if (rr != LNS_OK) { preflight_fail(c, rr, 0, now_us, fb); return; }
    if (r->proceed || r->sd_transition) {
        preflight_fail(c, LNS_RSN_RADIO_EVENT, 0, now_us, fb);
        return;
    }
    if (!env || !env->bus_ok || env->bus_off) {
        preflight_fail(c, (env && env->bus_off) ? LNS_RSN_BUS_OFF : LNS_RSN_BUS, 0, now_us, fb);
        return;
    }
    if (env->fifo_overflow) { preflight_fail(c, LNS_RSN_FIFO, 0, now_us, fb); return; }
    if (!env->adc_valid || !lns_isfinite(env->supply_v) ||
        env->supply_v < LNS_VOLTAGE_MIN_V || env->supply_v > LNS_VOLTAGE_MAX_V) {
        preflight_fail(c, LNS_RSN_VOLTAGE, 0, now_us, fb);
        return;
    }
    if (!env_bus_voltage_ok(env, now_us, power_required(c))) {
        preflight_fail(c, LNS_RSN_POWER_INVALID, 0, now_us, fb);
        return;
    }
    if (!wheels_ok(c, fb, now_us, false)) {
        preflight_fail(c, LNS_RSN_WHEELS, 0, now_us, fb);
        return;
    }
    if (c->step >= (uint8_t)(LNS_REG_COUNT + LNS_PREFLIGHT_ROUNDS)) {
        const uint8_t site_req = power_required(c) ? LNS_SITE_REQUIRED
            : (uint8_t)(LNS_SITE_REQUIRED & ~LNS_SITE_POWER_LINK);
        if ((c->site_mask & site_req) != site_req) {
            preflight_fail(c, LNS_RSN_SITE, 0, now_us, fb);
            return;
        }
        if (!c->cfg_valid || c->gear_idx_latched >= LNS_GEAR_COUNT ||
            c->speed_tier_latched >= LNS_SPEED_TIERS ||
            c->travel_latched >= LNS_TRAVEL_OPTIONS || c->mode_latched > 2u) {
            preflight_fail(c, LNS_RSN_CONFIG, 0, now_us, fb);
            return;
        }
        if (!((1u << c->gear_idx_latched) & LNS_ALLOWED_GEAR_MASK)) {
            preflight_fail(c, LNS_RSN_GEAR, 0, now_us, fb);
            return;
        }
        /* 档位与模式不得混用：0.5/1.5/2.5 N·m 单轴空载档仅单轴；8.5 N·m 仅双腿 */
        const bool dual_dir_ok = (c->mode_latched == 0u && c->dir_latched != 0u &&
                                  c->gear_idx_latched == 4u);
        if ((c->gear_idx_latched <= 3u && c->mode_latched == 0u) ||
            (c->gear_idx_latched == 4u && c->mode_latched != 0u) ||
            (c->mode_latched == 0u && c->dir_latched != 0u && !dual_dir_ok)) {
            preflight_fail(c, LNS_RSN_MODE, 0, now_us, fb);
            return;
        }
        if (c->smooth_latched && !dual_dir_ok) {
            /* TASK-009：平滑拟合仅适用于架空双腿收腿 gear4/mode0/dir1 */
            preflight_fail(c, LNS_RSN_MODE, 0, now_us, fb);
            return;
        }
#ifdef LNS_CALIB_ABS_TARGET
        if (!dual_dir_ok || !c->smooth_latched) {
            preflight_fail(c, LNS_RSN_MODE, 0, now_us, fb);
            return;
        }
#endif
        float target = lns_travel_rad(c->travel_latched);
        if (single_diag(c) && target > LNS_SINGLE_TRAVEL_MAX_RAD)
            target = LNS_SINGLE_TRAVEL_MAX_RAD;
        if (dual_retract(c)) {
            float pos[2] = {fb->leg[0].position_rad, fb->leg[1].position_rad};
            const float lim_it = retract_target_from(c, pos);
            if (target > lim_it - LNS_RETRACT_ABS_MARGIN_RAD)
                target = lim_it - LNS_RETRACT_ABS_MARGIN_RAD;
            if (target > 1.95f) target = 1.95f;
        }
        if (!(target > 0.0f && target < 2.0f) || LNS_HOME_TOL_RAD <= 0.0f) {
            preflight_fail(c, LNS_RSN_CONFIG, 0, now_us, fb);
            return;
        }
        c->d.gear_limit_nm = lns_gear_nm(c->gear_idx_latched);
        c->target_rad = target;
        c->attempt_mask = active_mask(c);
        c->stage = LNS_STAGE_ENABLE_CAPTURE;
        c->step = 0;
        c->round = 0;
        c->disabled_mask = 0;
        c->enable_start_us = now_us;
        c->stage_start_us = now_us;
        for (unsigned i = 0; i < 2; ++i) {
            c->u_cmd[i] = c->u_wire[i] = c->ff[i] = 0.0f;
            c->vref[i] = 0.0f;
            c->x[i] = c->xref[i] = c->v[i] = c->fb_torque[i] = 0.0f;
            c->x_peak[i] = c->x_min[i] = 0.0f;
            c->raw_pos[i] = 0;
            c->hold_ref[i] = 0.0f;
        }
        sync_diag(c, now_us, fb);
        record_event(c, now_us, fb);
    }
}

static void enable_capture_stage(LnsControl *c, uint32_t now_us, const LnsRadioIn *r,
                                 const LnsEnv *env, LnsFeedback *fb, LnsLink *link,
                                 bool had_pending, bool pending_result, uint8_t perr, uint8_t pdev,
                                 uint32_t pend_start)
{
    (void)link;
    if (had_pending) {
        if (!pending_result) {
            hard_fault(c, (LnsReason)(perr ? perr : LNS_RSN_REPLY),
                       dev_side_mask(pdev), now_us, fb);
            return;
        }
        for (unsigned i = 0; i < 2; ++i) {
            const LnsMotorSample *s = &fb->leg[i];
            if (!side_active(c, i)) continue;
            if (!leg_sample_ok(s, now_us, pend_start, true) ||
                s->mos_temp >= LNS_TEMP_STOP_C || s->rotor_temp >= LNS_TEMP_STOP_C) {
                hard_fault(c, LNS_RSN_FEEDBACK, (uint8_t)(1u << i), now_us, fb);
                return;
            }
        }
        for (unsigned i = 0; i < 2; ++i) {
            c->p_start[i] = fb->leg[i].position_rad;
            c->have_prev = true;
            c->prev_stamp_us[i] = fb->leg[i].stamp_us;
            c->prev_pos[i] = fb->leg[i].position_rad;
            c->x[i] = c->xref[i] = c->v[i] = 0.0f;
        }
        for (unsigned i = 0; i < 2; ++i) {
            c->u_cmd[i] = c->u_wire[i] = c->ff[i] = 0.0f;
            c->fb_torque[i] = coord_sign(c, i) * fb->leg[i].torque_nm;
            c->x_peak[i] = c->x_min[i] = 0.0f;
            c->raw_pos[i] = fb->leg[i].raw_pos;
            c->hold_ref[i] = 0.0f;
            c->responded[i] = false;
            c->vref[i] = 0.0f;
            c->overload_us[i] = c->follow_us[i] = c->stall_us[i] = 0;
            c->high_torque_us[i] = 0;
            c->high_torque_total_us[i] = 0;
            c->lower_follow_us[i] = c->speed_trip_us[i] = 0;
            c->reverse_correct[i] = 0.0f;
            c->reverse_brake_us = 0;
            c->catchup_us = 0;
            c->catchup_active = false;
            c->release_us[i] = 0;
            c->limit_pred_us[i] = 0;
            c->release_budget_us[i] = 0;
            c->catchup_hold[i] = 0.0f;
            c->sm_start[i] = 0.0f;
            c->sm_vref[i] = 0.0f;
            c->sm_aref[i] = 0.0f;
            c->sm_trim[i] = 0.0f;
            c->temp_warn[i] = (fb->leg[i].mos_temp >= LNS_TEMP_WARN_C ||
                               fb->leg[i].rotor_temp >= LNS_TEMP_WARN_C);
        }
        for (unsigned i = 0; i < LNS_WHEEL_COUNT; ++i)
            c->wheel_base[i] = fb->wheel[i].cum_counts;
        c->wheel_base_valid = true;
        c->captured = true;
        c->limit_pred_mask = 0;
        c->sm_T = 0.0f;
        c->sm_lower_T = 0.0f;
        c->power_used = false;
        apply_retract_target(c);
        c->stage = LNS_STAGE_WAIT_RUN;
        c->step = 0;
        c->round = 0;
        c->stage_start_us = now_us;
        c->wait_start_us = now_us;
        c->wait_us = 0;
        c->sd_wait = true;
        c->last_proceed = false;
        c->ref_r = 0.0f;
        c->ref_v = 0.0f;
        c->d.gear_limit_nm = lns_gear_nm(c->gear_idx_latched);
        sync_diag(c, now_us, fb);
        record_event(c, now_us, fb);
        return;
    }
    const LnsReason rr = radio_reason(c, r, now_us);
    if (rr != LNS_OK) { preflight_fail(c, rr, 0, now_us, fb); return; }
    if (r->proceed || r->sd_transition) {
        preflight_fail(c, LNS_RSN_RADIO_EVENT, 0, now_us, fb);
        return;
    }
    if (!env || !env->bus_ok || env->bus_off || env->fifo_overflow ||
        !env_bus_voltage_ok(env, now_us, power_required(c))) {
        preflight_fail(c, env && (!env->bus_ok || env->bus_off || env->fifo_overflow)
                           ? LNS_RSN_BUS : LNS_RSN_POWER_INVALID, 0, now_us, fb);
        return;
    }
    if (!wheels_ok(c, fb, now_us, false)) {
        preflight_fail(c, LNS_RSN_WHEELS, 0, now_us, fb);
        return;
    }
}

static void stop_stage(LnsControl *c, uint32_t now_us, const LnsRadioIn *r,
                       const LnsEnv *env, LnsFeedback *fb, LnsLink *link,
                       bool had_pending, bool pending_result, uint8_t perr, uint8_t pdev,
                       uint32_t pend_start)
{
    (void)env; (void)pdev; (void)perr;
    if (c->finalized) {
        if (radio_fresh(r, now_us) && !r->enabled) {
            c->stage = LNS_STAGE_BOOT;
            c->step = 0; c->round = 0;
            c->pending = false; c->closing = false;
            c->fault_latched = false; c->failed = false;
            c->stopped = false; c->finalized = false;
            c->unconfirmed = false; c->radio_armed = true;
            c->last_enabled = false; c->last_proceed = false;
            c->boot_step = 0; c->sd_wait = false;
            for (unsigned i = 0; i < 4; ++i) { c->inv_win[i] = false; c->quiet_win[i] = false; }
            sync_diag(c, now_us, fb);
            record_event(c, now_us, fb);
        }
        return;
    }
    if (had_pending) {
        if (c->pending_action == LNS_ACT_STOP_POLL) {
            if (!pending_result) {
                c->quiet_rounds = 0;
                for (unsigned i = 0; i < 4; ++i) c->quiet_win[i] = false;
            } else {
                bool good = true;
                for (unsigned i = 0; i < 2; ++i) {
                    const LnsMotorSample *s = &fb->leg[i];
                    if (!s->valid || s->stamp_us < pend_start ||
                        now_us - s->stamp_us > 2u * LNS_TICK_US ||
                        s->status != 0u || s->enabled || s->fault ||
                        !lns_isfinite(s->position_rad) || !lns_isfinite(s->speed_radps) ||
                        !lns_isfinite(s->torque_nm)) { good = false; continue; }
                    const float sign = coord_sign(c, i);
                    const float x = sign * (s->position_rad - c->p_start[i]);
                    const float v = sign * s->speed_radps;
                    c->x[i] = x; c->v[i] = v;
                    c->fb_torque[i] = sign * s->torque_nm;
                    c->raw_pos[i] = s->raw_pos;
                    if (x > c->x_peak[i]) c->x_peak[i] = x;
                    if (x < c->x_min[i]) c->x_min[i] = x;
                    /* CODEX-003：先记录位置与锚点最大偏移/越界，再判静止，避免高速下落时
                     * 因 continue 跳过窗口/锚点检查而漏记。 */
                    if (x > window_max(c) || x < window_min(c)) {
                        c->stop_pose_bad |= (uint8_t)(1u << i);
                        if (!c->stop_pose_reason) c->stop_pose_reason = LNS_RSN_LIMIT;
                    } else if (c->stop_anchor_valid &&
                               fabsf(x - c->stop_anchor_x[i]) > LNS_STOP_ANCHOR_TOL_RAD) {
                        c->stop_pose_bad |= (uint8_t)(1u << i);
                        if (!c->stop_pose_reason) c->stop_pose_reason = LNS_RSN_DRIFT;
                    }
                    if (fabsf(v) >= LNS_LEG_QUIET_RADPS) { good = false; continue; }
                    if (!quiet_window_step(&c->quiet_win[i + 2], &c->quiet_low[i + 2],
                                           &c->quiet_high[i + 2], s->raw_pos)) good = false;
                }
#if LNS_TRACKS_PRESENT
                for (unsigned i = 0; i < 2; ++i) {
                    const LnsMotorSample *s = &fb->track[i];
                    if (!s->valid || s->stamp_us < pend_start ||
                        now_us - s->stamp_us > 2u * LNS_TICK_US ||
                        s->status != 0u || s->enabled || s->fault ||
                        !lns_isfinite(s->speed_radps) ||
                        fabsf(s->speed_radps) >= LNS_TRACK_QUIET_RADPS) good = false;
                    else if (!quiet_window_step_track(&c->quiet_win[i], &c->quiet_low[i],
                                                      &c->quiet_high[i], s->raw_pos)) good = false;
                }
#endif
                if (!wheels_ok(c, fb, now_us, true)) {
                    c->stop_pose_bad |= active_mask(c);
                    if (!c->stop_pose_reason) c->stop_pose_reason = LNS_RSN_WHEELS;
                }
#if LNS_WHEELS_PRESENT
                if (c->stop_anchor_wheel_valid) {
                    for (unsigned i = 0; i < LNS_WHEEL_COUNT; ++i) {
                        if (!fb->wheel[i].valid) { good = false; continue; }
                        const float metres = wheel_metres(fb, i, c->stop_anchor_wheel[i]);
                        if (fabsf(metres) > LNS_WHEEL_MAX_TRAVEL_M) {
                            c->stop_pose_bad |= active_mask(c);
                            if (!c->stop_pose_reason) c->stop_pose_reason = LNS_RSN_WHEELS;
                        }
                    }
                }
#endif
                if (good) { if (c->quiet_rounds < 255u) ++c->quiet_rounds; }
                else {
                    c->quiet_rounds = 0;
                    for (unsigned i = 0; i < 4; ++i) c->quiet_win[i] = false;
                }
                if (c->quiet_rounds >= LNS_STILL_ROUNDS) {
                    c->stopped = true;
                    c->unconfirmed = false;
                    const bool pass = c->pass_pending && !c->failed && !c->fault_latched &&
                                      c->stop_pose_bad == 0u;
                    c->d.pass = pass ? 1u : 0u;
                    if (!pass && !c->d.first_fault) {
                        c->d.first_fault = c->stop_pose_bad ? c->stop_pose_reason
                                                            : LNS_RSN_STOP_NOT_QUIET;
                        c->d.fault_side = c->stop_pose_bad;
                    }
                    if (!pass && c->stop_pose_bad) { c->failed = true; c->fault_latched = true; }
                    c->stage = c->fault_latched ? LNS_STAGE_FAULT : LNS_STAGE_DONE;
                    c->finalized = true;
                    c->closing = false;
                    sync_diag(c, now_us, fb);
                    record_event(c, now_us, fb);
                }
            }
        }
    }
    if (!c->stopped && c->closing_start_us &&
        now_us - c->closing_start_us > 1000u * 1000u && !c->unconfirmed) {
        c->unconfirmed = true;
        if (!c->d.first_fault) {
            c->d.first_fault = LNS_RSN_STOP_UNCONFIRMED;
            c->d.fault_side = (uint8_t)(c->attempt_mask & ~c->disabled_mask);
        }
        if (c->stage == LNS_STAGE_DISABLING) {
            c->fault_latched = true; c->failed = true;
            c->stage = LNS_STAGE_FAULT;
        }
        sync_diag(c, now_us, fb);
        record_event(c, now_us, fb);
    }
    if (c->disabled_mask == c->attempt_mask && c->attempt_mask != 0u) c->stop_poll = true;
    (void)link;
}

static void done_stage(LnsControl *c, uint32_t now_us, const LnsRadioIn *r,
                       const LnsFeedback *fb)
{
    if (radio_fresh(r, now_us) && !r->enabled) {
        c->stage = LNS_STAGE_BOOT;
        c->step = 0; c->round = 0;
        c->pending = false; c->closing = false;
        c->fault_latched = false; c->failed = false;
        c->stopped = false; c->finalized = false;
        c->unconfirmed = false; c->radio_armed = true;
        c->last_enabled = false; c->last_proceed = false;
        c->boot_step = 0; c->sd_wait = false;
        sync_diag(c, now_us, fb);
        record_event(c, now_us, fb);
    }
}

static void boot_stage(LnsControl *c, uint32_t now_us, const LnsRadioIn *r,
                       const LnsEnv *env, LnsFeedback *fb, LnsLink *link,
                       bool had_pending, bool pending_result, uint8_t perr,
                       uint32_t pend_start)
{
    (void)env; (void)fb;
    if (had_pending) {
        if (!pending_result) {
            c->inv_reason = (LnsReason)(perr ? perr : LNS_RSN_REPLY);
            c->inv_done = false;
        } else if (c->pending_step == (uint8_t)(BOOT_REG_COUNT + 1u)) {
            c->inv_reason = LNS_OK;
            c->inv_done = true;
        }
        ++c->boot_step;
        const unsigned cycle = BOOT_REG_COUNT + 1u; /* regs pairs then one poll all */
        if (c->boot_step >= cycle) c->boot_step = 0;
        if (c->boot_step == BOOT_REG_COUNT)
            for (unsigned i = 0; i < 4; ++i) c->inv_win[i] = false;
    }
    if (had_pending && pending_result && c->pending_action == LNS_ACT_BOOT_REG &&
        c->pending_step < BOOT_REG_COUNT && link) {
        if (c->pending_step < LNS_REG_COUNT) {
            const unsigned idx = c->pending_step;
            const uint8_t rid = reg_rids[idx];
            for (unsigned side = 0; side < 2; ++side) {
                const unsigned k = lns_device(side) - 1u;
                if ((link->reg_valid_mask & (1u << k)) && link->reg_rid[k] == rid) {
                    c->core_value[side][idx] = link->reg_value[k];
                    c->core_valid[side] |= (uint8_t)(1u << idx);
                }
            }
        } else {
            const unsigned idx = (unsigned)(c->pending_step - LNS_REG_COUNT);
            if (idx < LNS_DETAIL_COUNT) {
                const uint8_t rid = detail_rids[idx];
                for (unsigned side = 0; side < 2; ++side) {
                    const unsigned k = lns_device(side) - 1u;
                    if ((link->reg_valid_mask & (1u << k)) && link->reg_rid[k] == rid) {
                        c->detail_value[side][idx] = link->reg_value[k];
                        c->detail_valid[side] |= (uint8_t)(1u << idx);
                    }
                }
            }
        }
    }
    if (had_pending && pending_result && c->pending_action == LNS_ACT_BOOT_POLL) {
        const LnsReason why = verify_poll_samples(c, fb, now_us, pend_start, true);
        if (why != LNS_OK) { c->inv_reason = why; c->inv_done = false; }
    }
    if (!radio_fresh(r, now_us)) return;
    if (!r->enabled) {
        c->radio_armed = true;
        c->last_enabled = false;
        c->last_proceed = r->proceed && !r->sd_transition;
        return;
    }
    const bool edge = c->radio_armed && !c->last_enabled;
    c->last_enabled = true;
    if (edge && !r->proceed && !r->sd_transition && r->sticks_centered) {
        enter_preflight(c, now_us, r, fb);
        c->last_proceed = false;
    }
    (void)link;
}

static void build_next_plan(LnsControl *c, uint32_t now_us, const LnsFeedback *fb,
                            LnsLink *link)
{
    if (c->pending) return;
    LnsPlan p;
    memset(&p, 0, sizeof p);
    uint8_t action = LNS_ACT_NONE, mask = 0, step = c->step;
    bool have = false;
    switch (c->stage) {
    case LNS_STAGE_BOOT:
        if (c->boot_step < BOOT_REG_COUNT) {
            build_reg_pair(&p, LNS_BK_REG, boot_rid(c->boot_step));
            action = LNS_ACT_BOOT_REG; mask = LNS_MASK_LEGS;
        } else {
            build_poll_all(&p, LNS_BK_POLL);
            action = LNS_ACT_BOOT_POLL; mask = LNS_MASK_POLL;
        }
        step = c->boot_step;
        have = true;
        break;
    case LNS_STAGE_PREFLIGHT:
        if (c->step < LNS_REG_COUNT) {
            build_reg_pair(&p, LNS_BK_REG, reg_rids[c->step]);
            action = LNS_ACT_REG; mask = LNS_MASK_LEGS; have = true;
        } else if (c->step < LNS_REG_COUNT + LNS_PREFLIGHT_ROUNDS) {
            build_poll_all(&p, LNS_BK_POLL);
            action = LNS_ACT_PRE_POLL; mask = LNS_MASK_POLL; have = true;
        }
        step = c->step;
        break;
    case LNS_STAGE_ENABLE_CAPTURE:
        if (c->step == 0) {
            build_enable_poll(c, &p);
            action = LNS_ACT_ENABLE;
            mask = (uint8_t)(((active_mask(c) & 1u) ? lns_dev_bit(LNS_ID_LEFT) : 0u) |
                             ((active_mask(c) & 2u) ? lns_dev_bit(LNS_ID_RIGHT) : 0u));
            step = 0; have = true;
        }
        break;
    case LNS_STAGE_WAIT_RUN:
    case LNS_STAGE_PRELOAD:
    case LNS_STAGE_EXTEND:
    case LNS_STAGE_HOLD:
    case LNS_STAGE_LOWER:
    case LNS_STAGE_SETTLE:
        if (!build_control_plan(c, &p)) {
            c->d.protocol_errors++;
            hard_fault(c, LNS_RSN_PROTOCOL, 0, now_us, fb);
            return;
        }
        action = LNS_ACT_CONTROL;
        mask = LNS_MASK_POLL; /* 履带查询 + 关节控制/另一侧失能查询 */
        step = 0; have = true;
        break;
    case LNS_STAGE_DISABLING:
    case LNS_STAGE_FAULT:
        if (c->finalized) break;
        if (c->disabled_mask != c->attempt_mask && c->attempt_mask != 0u) {
            build_disable_plan(c, &p);
            if (p.count == 0) break;
            action = LNS_ACT_DISABLE; mask = 0; step = 0; have = true;
            ++c->stop_round;
        } else if (c->attempt_mask != 0u) {
            build_poll_all(&p, LNS_BK_POLL);
            action = LNS_ACT_STOP_POLL; mask = LNS_MASK_POLL; step = 0; have = true;
        }
        break;
    case LNS_STAGE_DONE:
    default:
        break;
    }
    if (!have) return;
    if (!lns_link_begin(link, &p, now_us)) {
        c->d.protocol_errors++;
        const uint8_t bad = link->error_device;
        lns_link_abort(link, LNS_RSN_PROTOCOL, bad, 0);
        hard_fault(c, LNS_RSN_PROTOCOL, dev_side_mask(bad), now_us, fb);
        return;
    }
    c->pending = true;
    c->pending_kind = p.batch_kind;
    c->pending_mask = mask;
    c->pending_start_us = now_us;
    c->pending_action = action;
    c->pending_step = step;
    c->d.frame_count += p.count;
    if (p.batch_kind == LNS_BK_CONTROL) { c->d.control_frames += p.count; c->step = 0; }
    if (p.batch_kind == LNS_BK_DISABLE) c->d.stop_frames += p.count;
}

void lns_control_tick(LnsControl *c, uint32_t now_us, const LnsRadioIn *radio,
                      const LnsEnv *env, LnsFeedback *fb, LnsLink *link)
{
    if (!c || !radio || !env || !fb || !link) return;
    c->d.us = now_us;
    ++c->d.tick_count;
    bool space_up_edge = false;
    if (radio_fresh(radio, now_us)) {
        const bool up = radio->proceed && !radio->sd_transition;
        if (up && !c->last_proceed) space_up_edge = true;
        c->last_proceed = up;
    }
    const bool had_pending = c->pending;
    uint8_t perr = 0, pdev = 0;
    const uint32_t pend_start = c->pending_start_us;
    const bool pending_result = consume_pending(c, link, &perr, &pdev);
    if (!had_pending && link->error) {
        const uint8_t lerr = link->error;
        const uint8_t ldev = link->error_device;
        link->error = 0; link->error_device = 0;
        if (c->stage == LNS_STAGE_ENABLE_CAPTURE || lns_control_active(c))
            hard_fault(c, (LnsReason)lerr, dev_side_mask(ldev), now_us, fb);
        else ++c->d.protocol_errors;
    }
    if (c->stage == LNS_STAGE_BOOT) {
        boot_stage(c, now_us, radio, env, fb, link, had_pending, pending_result, perr, pend_start);
    } else if (c->stage == LNS_STAGE_PREFLIGHT) {
        preflight_stage(c, now_us, radio, env, fb, link, had_pending, pending_result, perr, pdev, pend_start);
    } else if (c->stage == LNS_STAGE_ENABLE_CAPTURE) {
        enable_capture_stage(c, now_us, radio, env, fb, link, had_pending, pending_result, perr, pdev, pend_start);
    } else if (c->stage == LNS_STAGE_WAIT_RUN || c->stage == LNS_STAGE_PRELOAD ||
               c->stage == LNS_STAGE_EXTEND || c->stage == LNS_STAGE_HOLD ||
               c->stage == LNS_STAGE_LOWER || c->stage == LNS_STAGE_SETTLE) {
        active_stage(c, now_us, radio, env, fb, link, had_pending, pending_result, perr, pdev,
                     pend_start, space_up_edge);
    } else if (c->stage == LNS_STAGE_DISABLING || c->stage == LNS_STAGE_FAULT) {
        stop_stage(c, now_us, radio, env, fb, link, had_pending, pending_result, perr, pdev, pend_start);
    } else if (c->stage == LNS_STAGE_DONE) {
        done_stage(c, now_us, radio, fb);
    }
    sync_diag(c, now_us, fb);
    if (!c->pending) build_next_plan(c, now_us, fb, link);
    sync_diag(c, now_us, fb);
}
