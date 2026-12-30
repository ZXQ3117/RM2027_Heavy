#include "lns_link.h"
#include "DM_ControlMode.h"
#include <math.h>
#include <string.h>

static bool zeros(const uint8_t *b, unsigned n)
{
    for (unsigned i = 0; i < n; ++i) if (b[i]) return false;
    return true;
}

void lns_link_init(LnsLink *l)
{
    if (!l) return;
    memset(l, 0, sizeof *l);
    l->phase = LNS_LINK_IDLE;
}

void lns_link_reset(LnsLink *l)
{
    if (!l) return;
    lns_link_init(l);
}

bool lns_link_idle(const LnsLink *l)
{
    return l && l->phase == LNS_LINK_IDLE;
}

static DM_MITRangeTypeDef range_for(unsigned device)
{
    if (device == LNS_ID_LEFT)
        return (DM_MITRangeTypeDef){LNS_PMAX_RAD, LNS_VMAX_LEFT_RADPS, LNS_TMAX_NM};
    return (DM_MITRangeTypeDef){LNS_PMAX_RAD, LNS_VMAX_RIGHT_RADPS, LNS_TMAX_NM};
}

static float decode_signed(unsigned raw, unsigned full, float scale)
{
    return ((2.0f * raw - full) / full) * scale;
}

static void decode_mit_fields(const uint8_t *d, float *p, float *v, float *kp,
                              float *kd, float *tau)
{
    const DM_MITRangeTypeDef r = {LNS_PMAX_RAD, 10.0f, LNS_TMAX_NM};
    const unsigned pos = ((unsigned)d[0] << 8) | d[1];
    const unsigned vel = ((unsigned)d[2] << 4) | (d[3] >> 4);
    const unsigned kp_raw = ((unsigned)(d[3] & 15u) << 8) | d[4];
    const unsigned kd_raw = ((unsigned)d[5] << 4) | (d[6] >> 4);
    const unsigned tq = ((unsigned)(d[6] & 15u) << 8) | d[7];
    *p = decode_signed(pos, 65535u, r.PositionMaxRad);
    *v = decode_signed(vel, 4095u, r.VelocityMaxRadps);
    *kp = 500.0f * (float)kp_raw / 4095.0f;
    *kd = 5.0f * (float)kd_raw / 4095.0f;
    *tau = decode_signed(tq, 4095u, r.TorqueMaxNm);
}

bool lns_mit_encode_control(unsigned side, float wire_torque_nm, float limit_nm,
                            uint8_t data[8])
{
    if (!data || !isfinite(wire_torque_nm) || !isfinite(limit_nm) ||
        !(limit_nm > 0.0f) || limit_nm > LNS_TMAX_NM ||
        !isfinite(lns_sign(side)) || fabsf(wire_torque_nm) > limit_nm ||
        side > 1u) return false;
    const DM_MITRangeTypeDef r = range_for(lns_device(side));
    DM_MITCommandTypeDef cmd = {.PositionRad = 0.0f, .VelocityRadps = 0.0f,
                                .Kp = 0.0f, .Kd = 0.0f, .TorqueNm = wire_torque_nm};
    if (!DM_EncodeMIT(&r, &cmd, data)) return false;
    /* 解码真实线上量化值；向内收缩直到不超过限幅。 */
    float decoded = 0.0f;
    for (unsigned guard = 0; guard < 8u; ++guard) {
        if (!lns_mit_decode_control(data, &decoded)) return false;
        if (fabsf(decoded) <= limit_nm) return true;
        unsigned tq = ((unsigned)(data[6] & 15u) << 8) | data[7];
        if (decoded > 0.0f) {
            if (!tq) return false;
            --tq;
        } else {
            if (tq >= 4095u) return false;
            ++tq;
        }
        data[6] = (uint8_t)((data[6] & 0xf0u) | (tq >> 8));
        data[7] = (uint8_t)tq;
    }
    return false;
}

bool lns_mit_decode_control(const uint8_t data[8], float *wire_torque_nm)
{
    if (!data || !wire_torque_nm) return false;
    float p, v, kp, kd, tau;
    decode_mit_fields(data, &p, &v, &kp, &kd, &tau);
    *wire_torque_nm = tau;
    return true;
}

bool lns_mit_valid_control_frame(const LnsPlanFrame *f, float limit_nm)
{
    if (!f || f->kind != LNS_FK_CONTROL || f->dlc != 8u ||
        (f->id != LNS_ID_LEFT && f->id != LNS_ID_RIGHT) || f->id != f->device ||
        !isfinite(limit_nm) || limit_nm <= 0.0f || limit_nm > LNS_TMAX_NM) return false;
    const uint8_t *d = f->data;
    /* Kp/Kd 字段必须为零；位置/速度字段给零位零速，不形成特殊指令。 */
    const unsigned kp_raw = ((unsigned)(d[3] & 15u) << 8) | d[4];
    const unsigned kd_raw = ((unsigned)d[5] << 4) | (d[6] >> 4);
    if (kp_raw != 0u || kd_raw != 0u) return false;
    if ((d[0] == 0xffu && d[1] == 0xffu) || d[2] == 0xffu) return false;
    float p, v, kp, kd, tau;
    decode_mit_fields(d, &p, &v, &kp, &kd, &tau);
    if (kp != 0.0f || kd != 0.0f) return false;
    if (fabsf(p) > LNS_QUANT_RAD || fabsf(v) > 2.0f * 10.0f / 4095.0f) return false;
    return isfinite(tau) && fabsf(tau) <= limit_nm;
}

static bool valid_device(uint8_t d)
{
    return d == LNS_ID_LEFT || d == LNS_ID_RIGHT ||
           d == LNS_TRACK_ID_LEFT || d == LNS_TRACK_ID_RIGHT;
}

static bool rid_allowed(uint8_t rid)
{
    static const uint8_t core[LNS_REG_COUNT] = LNS_REG_RIDS;
    static const uint8_t detail[LNS_DETAIL_COUNT] = LNS_DETAIL_RIDS;
    for (unsigned i = 0; i < LNS_REG_COUNT; ++i)
        if (core[i] == rid) return true;
    for (unsigned i = 0; i < LNS_DETAIL_COUNT; ++i)
        if (detail[i] == rid) return true;
    return false;
}

static bool frame_valid(const LnsPlanFrame *f, const LnsPlan *p, uint8_t *bad)
{
    const uint8_t *d = f->data;
    if (!f || !valid_device(f->device) || f->id > 0x7ffu || f->dlc > 8u) {
        if (bad) *bad = f ? f->device : 0;
        return false;
    }
    switch (f->kind) {
    case LNS_FK_CONTROL:
        if ((f->device != LNS_ID_LEFT && f->device != LNS_ID_RIGHT) ||
            !lns_mit_valid_control_frame(f, p->torque_limit_nm)) {
            if (bad) *bad = f->device;
            return false;
        }
        if (f->expect != 1u) { if (bad) *bad = f->device; return false; }
        return true;
    case LNS_FK_ENABLE:
    case LNS_FK_DISABLE: {
        const uint8_t tail = f->kind == LNS_FK_ENABLE ? 0xfcu : 0xfdu;
        if ((f->device != LNS_ID_LEFT && f->device != LNS_ID_RIGHT) ||
            f->id != f->device || f->dlc != 8u ||
            memcmp(d, "\xff\xff\xff\xff\xff\xff\xff", 7) || d[7] != tail ||
            f->expect != (f->kind == LNS_FK_ENABLE ? 1u : 0u)) {
            if (bad) *bad = f->device;
            return false;
        }
        return true;
    }
    case LNS_FK_REG_READ:
        if ((f->device != LNS_ID_LEFT && f->device != LNS_ID_RIGHT) ||
            !rid_allowed(f->rid) || f->id != 0x7ffu || f->dlc != 4u ||
            d[0] != f->device || d[1] != 0u || d[2] != 0x33u || d[3] != f->rid ||
            !zeros(d + 4, 4) || f->expect != 0u) {
            if (bad) *bad = f->device;
            return false;
        }
        return true;
    case LNS_FK_STATUS_POLL:
        if (f->id != 0x7ffu || f->dlc != 8u || d[0] != f->device || d[1] != 0u ||
            d[2] != 0xccu || !zeros(d + 3, 5) || f->expect > 1u) {
            if (bad) *bad = f->device;
            return false;
        }
        return true;
    default:
        if (bad) *bad = f->device;
        return false;
    }
}

bool lns_limit_allowed(float limit_nm)
{
    if (!isfinite(limit_nm)) return false;
    for (unsigned g = 0; g < LNS_GEAR_COUNT; ++g) {
        if (!((1u << g) & LNS_ALLOWED_GEAR_MASK)) continue;
        if (fabsf(limit_nm - lns_gear_nm(g)) < 1e-4f) return true;
    }
    return false;
}

static bool devices_are(const LnsPlan *p, const uint8_t *order, unsigned n)
{
    if (p->count != n) return false;
    for (unsigned i = 0; i < n; ++i)
        if (p->frame[i].device != order[i]) return false;
    return true;
}

static bool plan_rules(const LnsPlan *p, uint8_t *bad_dev)
{
    static const uint8_t reg_order[2] = {LNS_ID_LEFT, LNS_ID_RIGHT};
#if LNS_TRACKS_PRESENT
    static const uint8_t poll_order[4] = {LNS_TRACK_ID_LEFT, LNS_ID_LEFT,
                                          LNS_TRACK_ID_RIGHT, LNS_ID_RIGHT};
#else
    static const uint8_t poll_order[2] = {LNS_ID_LEFT, LNS_ID_RIGHT};
#endif
    switch (p->batch_kind) {
    case LNS_BK_CONTROL: {
        if (!lns_limit_allowed(p->torque_limit_nm) ||
            p->count != (LNS_TRACKS_PRESENT ? 4u : 2u)) {
            if (bad_dev) *bad_dev = p->count ? p->frame[0].device : 0;
            return false;
        }
        const uint8_t d0 = p->frame[0].device;
        if ((d0 != LNS_ID_LEFT && d0 != LNS_ID_RIGHT) ||
            p->frame[0].kind != LNS_FK_CONTROL || p->frame[0].expect != 1u) {
            if (bad_dev) *bad_dev = d0;
            return false;
        }
#if LNS_TRACKS_PRESENT
        unsigned ci = 1;
        if (p->frame[1].kind == LNS_FK_CONTROL) {
            /* 双腿固定序列 [control7, control8, poll5, poll6] */
            if (d0 != LNS_ID_LEFT || p->frame[1].device != LNS_ID_RIGHT ||
                p->frame[1].expect != 1u) {
                if (bad_dev) *bad_dev = p->frame[1].device;
                return false;
            }
            ci = 2;
            if (p->frame[2].device != LNS_TRACK_ID_LEFT ||
                p->frame[3].device != LNS_TRACK_ID_RIGHT) {
                if (bad_dev) *bad_dev = p->frame[2].device;
                return false;
            }
        } else {
            /* 单轴固定序列 [controlX, poll5, poll6, poll(other leg expect0)] */
            const uint8_t other = d0 == LNS_ID_LEFT ? LNS_ID_RIGHT : LNS_ID_LEFT;
            if (p->frame[1].device != LNS_TRACK_ID_LEFT ||
                p->frame[2].device != LNS_TRACK_ID_RIGHT ||
                p->frame[3].device != other) {
                if (bad_dev) *bad_dev = p->frame[1].device;
                return false;
            }
            ci = 1;
        }
        if (p->frame[ci].kind != LNS_FK_STATUS_POLL || p->frame[ci].expect != 0u ||
            p->frame[ci + 1].kind != LNS_FK_STATUS_POLL || p->frame[ci + 1].expect != 0u ||
            (ci == 1 && (p->frame[3].kind != LNS_FK_STATUS_POLL ||
                         p->frame[3].expect != 0u))) {
            if (bad_dev) *bad_dev = p->frame[ci].device;
            return false;
        }
#else
        if (p->frame[1].kind == LNS_FK_CONTROL) {
            if (d0 != LNS_ID_LEFT || p->frame[1].device != LNS_ID_RIGHT ||
                p->frame[1].expect != 1u) {
                if (bad_dev) *bad_dev = p->frame[1].device;
                return false;
            }
        } else {
            const uint8_t other = d0 == LNS_ID_LEFT ? LNS_ID_RIGHT : LNS_ID_LEFT;
            if (p->frame[1].kind != LNS_FK_STATUS_POLL || p->frame[1].expect != 0u ||
                p->frame[1].device != other) {
                if (bad_dev) *bad_dev = p->frame[1].device;
                return false;
            }
        }
#endif
        return true;
    }
    case LNS_BK_ENABLE:
        if (p->count == 4 &&
            p->frame[0].device == LNS_ID_LEFT && p->frame[0].kind == LNS_FK_ENABLE &&
            p->frame[1].device == LNS_ID_LEFT && p->frame[1].kind == LNS_FK_STATUS_POLL &&
            p->frame[1].expect == 1u &&
            p->frame[2].device == LNS_ID_RIGHT && p->frame[2].kind == LNS_FK_ENABLE &&
            p->frame[3].device == LNS_ID_RIGHT && p->frame[3].kind == LNS_FK_STATUS_POLL &&
            p->frame[3].expect == 1u) return true;
        if (p->count == 2 &&
            (p->frame[0].device == LNS_ID_LEFT || p->frame[0].device == LNS_ID_RIGHT) &&
            p->frame[0].kind == LNS_FK_ENABLE &&
            p->frame[1].device == p->frame[0].device &&
            p->frame[1].kind == LNS_FK_STATUS_POLL && p->frame[1].expect == 1u) return true;
        if (bad_dev) *bad_dev = p->count ? p->frame[0].device : 0;
        return false;
    case LNS_BK_DISABLE:
        if (p->count < 1 || p->count > 2) {
            if (bad_dev) *bad_dev = 0;
            return false;
        }
        if (p->count == 2 && p->frame[0].device == p->frame[1].device) {
            if (bad_dev) *bad_dev = p->frame[0].device;
            return false;
        }
        for (unsigned i = 0; i < p->count; ++i)
            if (p->frame[i].kind != LNS_FK_DISABLE) {
                if (bad_dev) *bad_dev = p->frame[i].device;
                return false;
            }
        return true;
    case LNS_BK_REG:
        if (!devices_are(p, reg_order, 2) ||
            p->frame[0].kind != LNS_FK_REG_READ || p->frame[1].kind != LNS_FK_REG_READ ||
            p->frame[0].rid != p->frame[1].rid) {
            if (bad_dev) *bad_dev = p->count ? p->frame[0].device : 0;
            return false;
        }
        return true;
    case LNS_BK_POLL: {
        const unsigned n = LNS_TRACKS_PRESENT ? 4u : 2u;
        if (!devices_are(p, poll_order, n)) {
            if (bad_dev) *bad_dev = p->count ? p->frame[0].device : 0;
            return false;
        }
        for (unsigned i = 0; i < n; ++i)
            if (p->frame[i].kind != LNS_FK_STATUS_POLL || p->frame[i].expect != 0u) {
                if (bad_dev) *bad_dev = p->frame[i].device;
                return false;
            }
        return true;
    }
    default:
        if (bad_dev) *bad_dev = 0;
        return false;
    }
}

bool lns_plan_valid(const LnsPlan *p, uint8_t *bad_device)
{
    if (bad_device) *bad_device = 0;
    if (!p || p->count == 0 || p->count > LNS_PLAN_MAX ||
        p->batch_kind == LNS_BK_NONE) return false;
    for (unsigned i = 0; i < p->count; ++i)
        if (!frame_valid(&p->frame[i], p, bad_device)) return false;
    if (!plan_rules(p, bad_device)) return false;
    return true;
}

static void finish(LnsLink *l, uint32_t now_us)
{
    l->phase = LNS_LINK_IDLE;
    l->receipt_valid = true;
    l->receipt_kind = l->plan.batch_kind;
    l->receipt_mask = l->plan.batch_kind == LNS_BK_DISABLE ? l->ack_mask : l->reply_mask;
    l->receipt_start_us = l->start_us;
    l->receipt_done_us = now_us;
    const uint32_t dur = now_us - l->start_us;
    l->last_dur_us = dur;
    if (dur > l->longest_us) l->longest_us = dur;
}

static void advance(LnsLink *l, uint32_t now_us)
{
    l->retries = 0;
    if (++l->index < l->plan.count) {
        l->phase = LNS_LINK_NEXT;
    } else {
        finish(l, now_us);
    }
}

void lns_link_abort(LnsLink *l, uint8_t reason, uint8_t device, uint8_t mask)
{
    if (!l) return;
    l->error = reason;
    l->error_device = device;
    l->error_mask = mask;
    l->phase = LNS_LINK_IDLE;
    l->receipt_valid = false;
}

bool lns_link_begin(LnsLink *l, const LnsPlan *plan, uint32_t now_us)
{
    if (!l || l->phase != LNS_LINK_IDLE || !plan) return false;
    uint8_t bad = 0;
    if (!lns_plan_valid(plan, &bad)) {
        lns_link_abort(l, LNS_RSN_PROTOCOL, bad, 0);
        return false;
    }
    l->plan = *plan;
    l->index = 0;
    l->retries = 0;
    l->phase = LNS_LINK_NEXT;
    l->start_us = now_us;
    l->submitted_us = l->tx_done_us = 0;
    l->rejected = false;
    l->ack_mask = l->reply_mask = l->missed_slots = 0;
    l->reg_valid_mask = 0;
    l->sent_mask = 0;
    l->sent_wire_torque[0] = l->sent_wire_torque[1] = 0.0f;
    l->receipt_valid = false;
    l->receipt_kind = 0;
    l->receipt_mask = 0;
    l->error = 0;
    l->error_device = l->error_mask = 0;
    return true;
}

const LnsPlanFrame *lns_link_submit(LnsLink *l, uint32_t now_us)
{
    if (!l || l->phase != LNS_LINK_NEXT || l->index >= l->plan.count) return NULL;
    if (now_us - l->start_us >= LNS_BATCH_US) {
        lns_link_abort(l, LNS_RSN_LINK_TIMEOUT, l->plan.frame[l->index].device, 0);
        return NULL;
    }
    l->submitted_us = now_us;
    l->phase = LNS_LINK_TX;
    return &l->plan.frame[l->index];
}

bool lns_link_tx_ok(LnsLink *l, uint32_t now_us)
{
    if (!l || l->phase != LNS_LINK_TX) return false;
    if (now_us - l->start_us >= LNS_BATCH_US) return false;
    l->tx_done_us = now_us;
    {
        const LnsPlanFrame *f = &l->plan.frame[l->index];
        if (f->kind == LNS_FK_CONTROL) {
            float tau = 0.0f;
            if (lns_mit_decode_control(f->data, &tau)) {
                const unsigned side = f->device == LNS_ID_RIGHT ? 1u : 0u;
                l->sent_wire_torque[side] = tau;
                l->sent_mask |= (uint8_t)(1u << side);
            }
        }
    }
    l->phase = LNS_LINK_RX;
    return true;
}

bool lns_link_arbitration(LnsLink *l, uint8_t flags, uint32_t now_us)
{
    /* 仲裁丢失表示本帧从未上总线，可由同一批内重试。C620 0x201-0x204 周期反馈
     * 优先级高于 0x7FF 请求/低数值控制帧，原 3 次重试在单轴批次偶发耗尽会误报 TX；
     * 放宽到 16 次，仍严格受 4 ms 批次超时和 NART=1（不会驱动层自动重发）约束。 */
    if (!l || l->phase != LNS_LINK_TX || flags != 5u || l->retries >= 16u ||
        now_us - l->start_us >= LNS_BATCH_US)
        return false;
    ++l->retries;
    l->phase = LNS_LINK_NEXT;
    return true;
}

void lns_link_progress(LnsLink *l, uint32_t now_us)
{
    if (!l || l->phase == LNS_LINK_IDLE) return;
    if (now_us - l->start_us >= LNS_BATCH_US) {
        lns_link_abort(l, LNS_RSN_LINK_TIMEOUT, l->plan.frame[l->index].device, 0);
        return;
    }
    if (l->phase == LNS_LINK_RX && l->plan.frame[l->index].kind == LNS_FK_DISABLE &&
        now_us - l->submitted_us >= LNS_OFF_SLOT_US) {
        l->missed_slots |= (uint8_t)(1u << (l->plan.frame[l->index].device - 1u));
        advance(l, now_us);
    }
}

void lns_decode_dm_sample(unsigned device, const uint8_t data[8],
                          LnsMotorSample *s, uint32_t now_us)
{
    if (!s || !data) return;
    const bool is_track = (device == LNS_TRACK_ID_LEFT || device == LNS_TRACK_ID_RIGHT);
    const float vmax = is_track ? LNS_TRACK_VMAX_RADPS : 10.0f;
    const float tmax = is_track ? LNS_TRACK_TMAX_NM : LNS_TMAX_NM;
    const unsigned status = data[0] >> 4;
    const unsigned pos = ((unsigned)data[1] << 8) | data[2];
    const unsigned vel = ((unsigned)data[3] << 4) | (data[4] >> 4);
    const unsigned tq = ((unsigned)(data[4] & 15u) << 8) | data[5];
    *s = (LnsMotorSample){
        .valid = true,
        .enabled = status == 1u,
        .fault = status > 1u,
        .status = (uint8_t)status,
        .mos_temp = data[6],
        .rotor_temp = data[7],
        .raw_pos = (uint16_t)pos,
        .raw_torque = (uint16_t)tq,
        .position_rad = decode_signed(pos, 65535u, LNS_PMAX_RAD),
        .speed_radps = decode_signed(vel, 4095u, vmax),
        .torque_nm = decode_signed(tq, 4095u, tmax),
        .stamp_us = now_us
    };
}

void lns_decode_wheel(LnsFeedback *fb, const LnsFrame *f, uint32_t now_us)
{
    if (!fb || !f || f->bus != LNS_BUS || f->dlc != 8u ||
        f->id < LNS_WHEEL_FEEDBACK_BASE ||
        f->id >= LNS_WHEEL_FEEDBACK_BASE + LNS_WHEEL_COUNT) return;
    const unsigned i = f->id - LNS_WHEEL_FEEDBACK_BASE;
    const uint8_t *d = f->data;
    const uint16_t angle = (uint16_t)(((unsigned)d[0] << 8) | d[1]);
    const int raw_rpm = (int)(((unsigned)d[2] << 8) | d[3]);
    const int rpm = raw_rpm < 32768 ? raw_rpm : raw_rpm - 65536;
    const int raw_cur = (int)(((unsigned)d[4] << 8) | d[5]);
    const int cur = raw_cur < 32768 ? raw_cur : raw_cur - 65536;
    LnsWheelSample *w = &fb->wheel[i];
    if (angle >= 8192u) { w->valid = false; w->fault = true; fb->wheel_trip |= 1u << i; return; }
    const int32_t prev = w->cum_counts;
    const int32_t delta = (int32_t)((uint16_t)((angle + 8192u - (w->raw_angle & 8191u)) & 8191u));
    const int32_t step = delta > 4096 ? delta - 8192 : delta;
    w->cum_counts = w->valid ? prev + step : 0;
    w->raw_angle = angle;
    w->speed_rpm = (float)rpm;
    w->current_raw = (int16_t)cur;
    w->temp_c = d[6];
    w->stamp_us = now_us;
    w->fault = !d[6] || d[6] >= LNS_WHEEL_TEMP_TRIP_C || cur < -1650 || cur > 1650;
    w->valid = true;
    if (w->fault) fb->wheel_trip |= 1u << i;
}

static bool ambiguous(const uint8_t *d, uint8_t device)
{
    return d[0] == device && d[1] == 0u &&
           (d[2] == 0x33u || d[2] == 0x55u || d[2] == 0xaau);
}

uint8_t lns_link_reply(LnsLink *l, LnsFeedback *fb, const LnsFrame *f, uint32_t now_us)
{
    if (!l || !fb || !f) return LNS_RSN_INTERNAL;
    if (l->phase != LNS_LINK_RX || l->index >= l->plan.count) {
        l->error = LNS_RSN_UNEXPECTED_FRAME;
        l->error_device = f->data[0] & 15u;
        l->error_mask = 1u;
        return LNS_RSN_UNEXPECTED_FRAME;
    }
    if (now_us - l->start_us >= LNS_BATCH_US) {
        l->error = LNS_RSN_LINK_TIMEOUT;
        l->error_device = l->plan.frame[l->index].device;
        return LNS_RSN_LINK_TIMEOUT;
    }
    /* 到达时间必须对应当前在途请求：不得早于本帧提交。 */
    if (l->submitted_us == 0u || (int32_t)(now_us - l->submitted_us) < 0)
        return LNS_RSN_REPLY;
    const LnsPlanFrame *pf = &l->plan.frame[l->index];
    const uint8_t *d = f->data;
    if (f->bus != LNS_BUS || f->id != LNS_MASTER_ID || f->dlc != 8u)
        return LNS_RSN_REPLY;
    uint8_t why = 0;
    if (pf->kind == LNS_FK_REG_READ) {
        if (d[0] != pf->device || d[1] != 0u || d[2] != 0x33u || d[3] != pf->rid)
            why = LNS_RSN_REPLY;
        else {
            uint32_t value;
            memcpy(&value, d + 4, 4);
            const unsigned i = pf->device - 1u;
            l->reg_value[i] = value;
            l->reg_rid[i] = pf->rid;
            l->reg_valid_mask |= (uint8_t)(1u << i);
            l->last_device = pf->device;
            l->last_status = 0;
            memcpy(l->last_reply, d, 8);
            l->last_reply_us = now_us;
            l->reply_mask |= (uint8_t)(1u << i);
            advance(l, now_us);
            return 0;
        }
    } else {
        if ((d[0] & 15u) != pf->device || ambiguous(d, pf->device))
            why = LNS_RSN_REPLY;
        else {
            const uint8_t status = d[0] >> 4;
            if (status != pf->expect || status > 1u) why = LNS_RSN_DM_STATE;
            else {
                if (pf->kind == LNS_FK_STATUS_POLL || pf->kind == LNS_FK_CONTROL ||
                    pf->kind == LNS_FK_ENABLE || pf->kind == LNS_FK_DISABLE) {
                    LnsMotorSample *s = NULL;
                    if (pf->device == LNS_ID_LEFT) s = &fb->leg[0];
                    else if (pf->device == LNS_ID_RIGHT) s = &fb->leg[1];
                    else if (pf->device == LNS_TRACK_ID_LEFT) s = &fb->track[0];
                    else if (pf->device == LNS_TRACK_ID_RIGHT) s = &fb->track[1];
                    if (!s) why = LNS_RSN_PROTOCOL;
                    else lns_decode_dm_sample(pf->device, d, s, now_us);
                }
                if (!why) {
                    const unsigned i = pf->device - 1u;
                    l->reply_mask |= (uint8_t)(1u << i);
                    if (pf->kind == LNS_FK_DISABLE) {
                        l->ack_mask |= (uint8_t)(1u << i);
                        fb->fd_replies |= (uint8_t)(1u << i);
                    }
                    l->last_device = pf->device;
                    l->last_status = status;
                    memcpy(l->last_reply, d, 8);
                    l->last_reply_us = now_us;
                    advance(l, now_us);
                    return 0;
                }
            }
        }
    }
    /* 非法应答：非失能批次立即作废；失能批次继续等本槽超时/后续轴。 */
    l->rejected = true;
    l->last_device = pf->device;
    l->last_reply_us = now_us;
    return why ? why : LNS_RSN_REPLY;
}
