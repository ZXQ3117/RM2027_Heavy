#include "lns_log.h"
#include <math.h>
#include <string.h>

volatile LnsRecord lns_record;
static bool log_frozen;
bool lns_log_is_frozen(void) { return log_frozen; }

static int16_t clamp_i16(float v)
{
    if (!(v > -32767.0f)) return -32767;
    if (!(v < 32767.0f)) return 32767;
    return (int16_t)lroundf(v);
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
void lns_log_init(uint32_t now_us, uint32_t reset_csr, uint8_t site_mask)
{
    volatile LnsRecord *r = &lns_record;
    r->magic = 0;
    r->version = LNS_RECORD_VERSION;
    r->size = sizeof(LnsRecord);
    r->site_mask = site_mask;
    r->reset_csr = reset_csr;
    r->begin_us = now_us;
    r->last_us = now_us;
    r->ticks = 0;
    r->sample_total = r->sample_head = 0;
    r->event_total = r->event_head = 0;
    r->max_reply_us = 0;
    r->max_wire_cmN[0] = r->max_wire_cmN[1] = 0;
    r->max_fb_cmN[0] = r->max_fb_cmN[1] = 0;
    r->rxq_peak = 0;
    r->worst_tick_us = 0;
    r->max_rebound_e4[0] = r->max_rebound_e4[1] = 0;
    r->max_power_cW = r->max_current_cA = 0;
    r->max_roll_cdeg = r->max_pitch_cdeg = 0;
    r->final_stage = UINT32_MAX;
    r->final_reason = UINT32_MAX;
    r->final_pass = UINT32_MAX;
    r->final_fault_side = UINT32_MAX;
    r->magic = LNS_RECORD_MAGIC;
}

static uint8_t log_info(const LnsControl *c)
{
    uint8_t v = 0;
    if (c->d.gear < 3u) v |= c->d.gear;
    if (c->paused) v |= 1u << 2;
    if (c->d.warn) v |= 1u << 3;
    if (c->failed) v |= 1u << 4;
    if (c->fault_latched) v |= 1u << 5;
    if (c->closing) v |= 1u << 6;
    if (c->finalized) v |= 1u << 7;
    return v;
}

void lns_log_tick(LnsControl *c, uint32_t now_us, const LnsFeedback *fb,
                  const LnsEnv *env)
{
    if (!c || !fb || !env) return;
    static uint32_t run_key;
    volatile LnsRecord *r = &lns_record;
    /* TASK-009：新轮开始（enable_start_us 变化）时重置本轮环形与统计，避免混入上一轮 */
    if (c->enable_start_us != 0u && c->enable_start_us != run_key) {
        run_key = c->enable_start_us;
        log_frozen = false;
        r->begin_us = now_us;
        r->last_us = now_us;
        r->ticks = 0;
        r->sample_total = r->sample_head = 0;
        r->event_total = r->event_head = 0;
        r->max_reply_us = 0;
        r->max_wire_cmN[0] = r->max_wire_cmN[1] = 0;
        r->max_fb_cmN[0] = r->max_fb_cmN[1] = 0;
        r->rxq_peak = 0;
        r->worst_tick_us = 0;
        r->max_rebound_e4[0] = r->max_rebound_e4[1] = 0;
        r->max_power_cW = r->max_current_cA = 0;
        r->max_roll_cdeg = r->max_pitch_cdeg = 0;
        r->final_stage = r->final_reason = r->final_pass = r->final_fault_side = UINT32_MAX;
    }
    if (log_frozen) {
        if (c->stage == LNS_STAGE_WAIT_RUN && !c->finalized) log_frozen = false;
        else return; /* TASK-007：轮次结束后冻结记录，BOOT 不再覆盖末尾数据 */
    }
    const LnsDiag *d = &c->d;
    static uint32_t prev_key;
    static bool have_prev;
    static uint32_t tick_div;
    ++tick_div;
    uint32_t key = ((uint32_t)d->stage & 15u) |
                   (((uint32_t)d->first_fault & 63u) << 4) |
                   (((uint32_t)d->fault_side & 3u) << 10) |
                   (((uint32_t)d->gear & 7u) << 12) |
                   ((uint32_t)log_info(c) << 15);
    bool sample_forced = false;
    if (!have_prev || key != prev_key) {
        have_prev = true;
        prev_key = key;
        sample_forced = true;
        const uint32_t h = r->event_head;
        LnsEvent *e = (LnsEvent *)&r->event[h];
        memset((void *)e, 0, sizeof *e);
        e->us = now_us;
        e->stage = d->stage;
        e->reason = d->first_fault;
        e->flags = d->flags;
        e->batch = c->pending_kind;
        e->ack = c->disabled_mask;
        e->gear = (uint8_t)d->gear;
        e->step = c->step;
        e->fault_side = d->fault_side;
        e->first_fault = (uint8_t)d->first_fault;
        e->paused = d->paused;
        for (unsigned i = 0; i < 2; ++i) {
            e->q[i] = c->x[i];
            e->qref[i] = c->xref[i];
            e->v[i] = c->v[i];
            e->u[i] = c->u_cmd[i];
            e->fb[i] = c->fb_torque[i];
            e->ff[i] = c->ff[i];
            e->raw_pos[i] = c->raw_pos[i];
            e->status[i] = fb->leg[i].status;
            e->temps[i] = fb->leg[i].mos_temp;
            e->temps[i + 2] = fb->leg[i].rotor_temp;
        }
        e->supply_mv = env->adc_valid ? (int32_t)lroundf(env->supply_v * 1000.0f) : -1;
        fill_snapshot(c, e);
        e->radio = (uint32_t)(c->last_enabled) | ((uint32_t)c->last_proceed << 1) |
                   ((uint32_t)c->paused << 2) | ((uint32_t)c->stopped << 3) |
                   ((uint32_t)c->failed << 4) | ((uint32_t)c->fault_latched << 5) |
                   ((uint32_t)c->d.power_valid << 6) | ((uint32_t)c->d.attitude_valid << 7) |
                   ((uint32_t)c->mode_latched << 8) | ((uint32_t)c->travel_latched << 10) |
                   ((uint32_t)c->speed_tier_latched << 14); /* TASK-020: 3位速度档 bit14..16 */
        r->event_head = (h + 1u) % LNS_EVENTS;
        r->event_total++;
    }
    /* TASK-011：常态采样 4ms→16ms(2048拍覆盖32.768s)，阶段/故障/最终转换强制采样；
     * 事件、保护检查和控制仍保持4ms。 */
    /* TASK-012：4 ms统计与16 ms常态采样拆分，非采样拍峰值/控制拍数也计入 */
    r->ticks++;
    r->last_us = now_us;
    if (d->reply_dur_us > r->max_reply_us) r->max_reply_us = d->reply_dur_us;
    for (unsigned i = 0; i < 2; ++i) {
        const int32_t wmag_all = (int32_t)lroundf(fabsf(c->u_sent[i]) * 100.0f);
        const int32_t fmag_all = (int32_t)lroundf(fabsf(c->fb_torque[i]) * 100.0f);
        if (wmag_all > r->max_wire_cmN[i]) r->max_wire_cmN[i] = wmag_all;
        if (fmag_all > r->max_fb_cmN[i]) r->max_fb_cmN[i] = fmag_all;
        if (c->stop_anchor_valid) {
            const int32_t reb_all = (int32_t)lroundf(fabsf(c->x[i] - c->stop_anchor_x[i]) * 1e4f);
            if (reb_all > r->max_rebound_e4[i]) r->max_rebound_e4[i] = reb_all;
        }
    }
    {
        const float pwr_all = (env->power.valid && isfinite(env->power.power_w)) ? env->power.power_w : 0.0f;
        const float cur_all = (env->power.valid && isfinite(env->power.current_a)) ? env->power.current_a : 0.0f;
        const float roll_all = d->attitude_valid && isfinite(d->roll_rad) ? d->roll_rad : 0.0f;
        const float pitch_all = d->attitude_valid && isfinite(d->pitch_rad) ? d->pitch_rad : 0.0f;
        const int32_t pm = (int32_t)lroundf(fabsf(pwr_all) * 100.0f);
        const int32_t cm = (int32_t)lroundf(fabsf(cur_all) * 100.0f);
        const int32_t rm = (int32_t)lroundf(fabsf(roll_all) * 57.2957795f * 100.0f);
        const int32_t ptm = (int32_t)lroundf(fabsf(pitch_all) * 57.2957795f * 100.0f);
        if (pm > r->max_power_cW) r->max_power_cW = pm;
        if (cm > r->max_current_cA) r->max_current_cA = cm;
        if (rm > r->max_roll_cdeg) r->max_roll_cdeg = rm;
        if (ptm > r->max_pitch_cdeg) r->max_pitch_cdeg = ptm;
    }
    const bool hi_rate = (c->stage == LNS_STAGE_EXTEND && c->active_us < 4500000u);
    if (!(sample_forced || c->finalized || hi_rate || (tick_div % 4u) == 0u)) return;
    const uint16_t h = (uint16_t)(r->sample_head % LNS_LOG_SAMPLES);
    volatile LnsLogSample *s = &r->sample[h];
    s->us = now_us;
    s->raw_pos[0] = c->raw_pos[0];
    s->raw_pos[1] = c->raw_pos[1];
    for (unsigned i = 0; i < 2; ++i) {
        s->x_e4[i] = clamp_i16(c->x[i] * 1e4f);
        s->ref_e4[i] = clamp_i16(c->xref[i] * 1e4f);
        s->v_mrads[i] = clamp_i16(c->v[i] * 1e3f);
        s->goal_cmN[i] = clamp_i16(d->u_goal[i] * 100.0f);
        s->cmd_cmN[i] = clamp_i16(c->u_cmd[i] * 100.0f);
        s->sent_cmN[i] = clamp_i16(c->u_sent[i] * 100.0f);
        s->fb_cmN[i] = clamp_i16(c->fb_torque[i] * 100.0f);
    }
    const float pwr = (env->power.valid && isfinite(env->power.power_w)) ? env->power.power_w : 0.0f;
    const float cur = (env->power.valid && isfinite(env->power.current_a)) ? env->power.current_a : 0.0f;
    const float vbus = (env->adc_valid && isfinite(env->supply_v)) ? env->supply_v : 0.0f;
    const float roll = d->attitude_valid && isfinite(d->roll_rad) ? d->roll_rad : 0.0f;
    s->power_cW = clamp_i16(pwr * 100.0f);
    s->vbus_cV = clamp_i16(vbus * 100.0f);
    s->current_cA = clamp_i16(cur * 100.0f);
    s->roll_cdeg = clamp_i16(roll * 57.2957795f * 100.0f);
    s->stage = (uint8_t)d->stage;
    s->fault = (uint8_t)d->first_fault;
    s->info = log_info(c);
    s->status = (uint8_t)((fb->leg[0].status & 3u) | ((fb->leg[1].status & 3u) << 2) |
                          ((fb->leg[0].valid ? 1u : 0u) << 4) |
                          ((fb->leg[1].valid ? 1u : 0u) << 5) |
                          ((d->power_valid ? 1u : 0u) << 6) |
                          ((d->attitude_valid ? 1u : 0u) << 7));
    r->sample_head = (r->sample_head + 1u) % LNS_LOG_SAMPLES;
    r->sample_total++;
    r->last_us = now_us;
    if (d->reply_dur_us > r->max_reply_us) r->max_reply_us = d->reply_dur_us;
    if (c->finalized) {
        log_frozen = true;
        r->final_stage = d->stage;
        r->final_reason = d->first_fault;
        r->final_pass = d->pass;
        r->final_fault_side = d->fault_side;
    }
}
