/* TASK-004 无气弹簧后腿伸腿专项主机故障注入回归（纯离线）。 */
#include "lns_control.h"
#include "lns_keyboard.h"
#include "lns_link.h"
#include "lns_site.h"
#include "lns_log.h"
#include "lns_power.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define CHECK(c) do { if (!(c)) { \
    fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); exit(1); } } while (0)
#define CHECK_MSG(c, ...) do { if (!(c)) { \
    fprintf(stderr, "FAIL %s:%d: %s | ", __FILE__, __LINE__, #c); \
    fprintf(stderr, __VA_ARGS__); fprintf(stderr, "\n"); exit(1); } } while (0)

static const float P_START[2] = {1.482f, -2.056f};
extern uint32_t lns_host_high_torque_ms;
extern uint32_t lns_host_high_torque_total_ms;

typedef struct {
    LnsControl ctrl;
    LnsLink link;
    LnsFeedback fb;
    LnsRadioIn radio;
    LnsEnv env;
    uint32_t now_us, tick_count;
    float x[2], v[2], u_prog[2], wire_torque[2];
    float load[2];
    float inertia_s[2], fric[2];
    bool enabled[2], has_torque[2], locked[2];
    float inertia, damping;
    uint8_t mos_temp[2], rotor_temp[2];
    uint8_t track_mos_temp[2], track_rotor_temp[2];
    bool fake_x_en;
    float fake_x[2], fake_v[2];
    float power_w;
    bool attitude_valid;
    float roll_rad, pitch_rad;
    bool power_valid;
    uint32_t power_stale_us;
    uint32_t sent_frames, control_sent, enable_sent[2], disable_sent[2], reg_sent, poll_sent;
    float max_abs_wire[2], max_abs_step[2], prev_wire[2];
    bool prev_wire_valid[2];
    uint32_t control_frames_for[2];
    float lower_min_cmd[2], lower_max_cmd[2];
    float final_ff[2], settle_max_ff;
    bool saw_stage_lower;
    bool disable_miss[2];
    bool no_reply_control[2];
    bool wrong_status_control[2];
    uint32_t fault_tick;
    int fault_kind;
    bool fault_done;
    bool allow_wheel_inject;
    bool allow_negative;
} Bench;

enum { F_NONE=0, F_NO_REPLY_LEFT=1, F_NO_REPLY_RIGHT=2, F_WRONG_STATUS=3,
       F_JUMP=4, F_SEVERE_TORQUE=5, F_TEMP=6, F_WHEEL_SIDE=7, F_VOLTAGE=8,
       F_BAD_REG=9, F_POLL_MISS_TRACK=10 };

static void bench_init(Bench *b, uint8_t site, uint8_t gear, uint8_t speed,
                       uint8_t travel, uint8_t mode)
{
    memset(b, 0, sizeof *b);
    lns_link_init(&b->link);
    lns_control_init(&b->ctrl, site);
    b->inertia = 0.50f;
    b->inertia_s[0] = b->inertia_s[1] = b->inertia;
    b->damping = 8.0f;
    b->power_w = 12.0f;
    b->power_valid = true;
    b->env.bus_ok = true;
    b->env.adc_valid = true;
    b->env.supply_v = 24.0f;
    for (unsigned i = 0; i < 2; ++i) {
        b->mos_temp[i] = 30;
        b->rotor_temp[i] = 31;
        b->fb.leg[i].valid = true;
        b->fb.leg[i].status = 0;
        b->fb.track[i].valid = true;
        b->fb.track[i].status = 0;
        b->fb.track[i].mos_temp = 25;
        b->fb.track[i].rotor_temp = 26;
        b->track_mos_temp[i] = 25;
        b->track_rotor_temp[i] = 26;
        b->fb.track[i].raw_pos = 33000 + i;
        b->fb.track[i].position_rad = 0.1f;
    }
    for (unsigned i = 0; i < LNS_WHEEL_COUNT; ++i) {
        b->fb.wheel[i].valid = true;
        b->fb.wheel[i].temp_c = 30;
        b->fb.wheel[i].raw_angle = 100 + i;
    }
    b->radio.valid = true;
    b->radio.enabled = false;
    b->radio.proceed = false;
    b->radio.sticks_centered = true;
    b->radio.gear_idx = gear;
    b->radio.speed_tier = speed;
    b->radio.travel_idx = travel;
    b->radio.mode = mode;
    b->radio.good = 1;
    for (unsigned i = 0; i < 2; ++i) { b->load[i] = 0.0f; b->lower_min_cmd[i] = 1e9f; }
}

static void refresh_common(Bench *b)
{
    for (unsigned i = 0; i < LNS_WHEEL_COUNT; ++i) {
        b->fb.wheel[i].stamp_us = b->now_us;
        b->fb.wheel[i].speed_rpm = 0.0f;
        b->fb.wheel[i].fault = false;
    }
    b->fb.wheel_trip = 0;
    b->radio.stamp_ms = b->now_us / 1000u;
    b->radio.good++;
    b->env.supply_v = 24.0f;
    b->env.adc_valid = true;
    b->env.bus_ok = true;
    b->env.bus_off = false;
    b->env.fifo_overflow = false;
    b->env.power.valid = b->power_valid;
    b->env.power.power_w = b->power_w;
    b->env.power.voltage_v = 24.0f;
    b->env.power.current_a = b->power_w / 24.0f;
    b->env.power.stamp_us = b->now_us - b->power_stale_us;
    b->env.attitude.valid = b->attitude_valid;
    b->env.attitude.stamp_us = b->now_us;
    b->env.attitude.roll_rad = b->roll_rad;
    b->env.attitude.pitch_rad = b->pitch_rad;
}

static void sim_advance(Bench *b, float dt)
{
    for (unsigned i = 0; i < 2; ++i) {
        if (b->locked[i]) { b->v[i] = 0.0f; continue; }
        const float u = (b->enabled[i] && b->has_torque[i]) ? b->u_prog[i] : 0.0f;
        float ld;
        if (b->allow_negative) {
            /* 收腿方向：物理伸腿坐标 x<0 为离开下垂 home；重力/机构负载朝向 home(+x) */
            ld = b->x[i] < 0.0f ? -b->load[i] : 0.0f;
        } else {
            ld = b->x[i] > 0.0f ? b->load[i] : 0.0f;
        }
        float net = u - ld;
        if (b->fric[i] > 0.0f) {
            if (fabsf(b->v[i]) < 0.002f && fabsf(net) <= b->fric[i]) {
                b->v[i] = 0.0f;
                continue;
            }
            net -= copysignf(b->fric[i], fabsf(b->v[i]) > 0.002f ? b->v[i] : net);
        }
        const float J = b->inertia_s[i] > 0.0f ? b->inertia_s[i] : b->inertia;
        const float acc = (net - b->damping * b->v[i]) / J;
        b->v[i] += acc * dt;
        b->x[i] += b->v[i] * dt;
        if (b->allow_negative) {
            if (b->x[i] > 0.0f) { b->x[i] = 0.0f; if (b->v[i] > 0.0f) b->v[i] = 0.0f; }
        } else {
            if (b->x[i] < 0.0f) { b->x[i] = 0.0f; if (b->v[i] < 0.0f) b->v[i] = 0.0f; }
        }
    }
}

static void encode_dm(Bench *b, const LnsPlanFrame *f, LnsFrame *rep)
{
    const uint8_t device = f->device;
    unsigned status = 0;
    float pos_motor = 0, vel_motor = 0, tq_motor = 0;
    uint8_t mos = 25, rotor = 26;
    if (device == LNS_ID_LEFT || device == LNS_ID_RIGHT) {
        const unsigned i = device == LNS_ID_RIGHT ? 1u : 0u;
        status = (b->enabled[i] && f->expect == 1u) ? 1u :
                 (f->kind == LNS_FK_DISABLE ? 0u : (b->enabled[i] ? 1u : 0u));
        if (f->kind == LNS_FK_DISABLE) status = 0u;
        if (b->wrong_status_control[i] && f->kind == LNS_FK_CONTROL) status = 0u;
        const float x = b->fake_x_en ? b->fake_x[i] : b->x[i];
        const float v = b->fake_x_en ? b->fake_v[i] : b->v[i];
        pos_motor = P_START[i] + lns_sign(i) * x;
        vel_motor = lns_sign(i) * v;
        tq_motor = b->wire_torque[i];
        if (b->fault_kind == F_SEVERE_TORQUE && b->tick_count >= b->fault_tick && i == 0)
            tq_motor = lns_sign(i) * (b->ctrl.d.gear_limit_nm + 4.5f);
        if (b->fault_kind == F_JUMP && b->tick_count >= b->fault_tick && i == 0)
            pos_motor += 0.05f;
        mos = b->mos_temp[i];
        rotor = b->rotor_temp[i];
        if (b->fault_kind == F_TEMP && b->tick_count >= b->fault_tick && i == 1) mos = 80;
    }
    unsigned pos = (unsigned)llroundf((pos_motor / LNS_PMAX_RAD + 1.0f) * 32767.5f);
    if (pos > 65535u) pos = 65535u;
    unsigned vel = (unsigned)llroundf((vel_motor / 10.0f + 1.0f) * 2047.5f);
    if (vel > 4095u) vel = 4095u;
    unsigned tq = (unsigned)llroundf((tq_motor / LNS_TMAX_NM + 1.0f) * 2047.5f);
    if (tq > 4095u) tq = 4095u;
    if (device == LNS_TRACK_ID_LEFT || device == LNS_TRACK_ID_RIGHT) {
        const unsigned ti = device == LNS_TRACK_ID_RIGHT ? 1u : 0u;
        pos = b->fb.track[ti].raw_pos;
        vel = 2048; tq = 2048;
        status = 0;
        mos = b->track_mos_temp[ti];
        rotor = b->track_rotor_temp[ti];
    }
    rep->data[0] = (uint8_t)((status << 4) | device);
    rep->data[1] = (uint8_t)(pos >> 8);
    rep->data[2] = (uint8_t)pos;
    rep->data[3] = (uint8_t)(vel >> 4);
    rep->data[4] = (uint8_t)(((vel & 15u) << 4) | (tq >> 8));
    rep->data[5] = (uint8_t)tq;
    rep->data[6] = mos;
    rep->data[7] = rotor;
}

static void reg_value(Bench *b, uint8_t device, uint8_t rid, uint32_t *out)
{
    if (rid == 8) *out = device;
    else if (rid == 7) *out = 0;
    else if (rid == 10) *out = 1;
    else if (rid == 14) *out = LNS_SW_VERSION;
    else if (rid == 21) { float v = LNS_PMAX_RAD; memcpy(out, &v, 4); }
    else if (rid == 22) {
        float v = device == LNS_ID_LEFT ? LNS_VMAX_LEFT_RADPS : LNS_VMAX_RIGHT_RADPS;
        memcpy(out, &v, 4);
    } else if (rid == 23) { float v = LNS_TMAX_NM; memcpy(out, &v, 4); }
    else if (rid == 9) *out = LNS_TIMEOUT_EXPECT_RAW;
    else *out = 0x12345678u;
    if (b->fault_kind == F_BAD_REG && b->tick_count >= b->fault_tick &&
        device == LNS_ID_LEFT && rid == 22) { float v = 30.0f; memcpy(out, &v, 4); }
}

static void bench_step(Bench *b)
{
    ++b->tick_count;
    const uint32_t now = b->now_us;
    sim_advance(b, (float)LNS_TICK_US * 1e-6f);
    refresh_common(b);
    if (b->fault_kind == F_VOLTAGE && b->tick_count >= b->fault_tick)
        b->env.supply_v = 18.0f;
    if (b->fault_kind == F_WHEEL_SIDE && b->tick_count >= b->fault_tick) {
        b->fb.wheel[0].cum_counts = 20000;
    }
    b->env.bus_ok = true;
    lns_control_tick(&b->ctrl, now, &b->radio, &b->env, &b->fb, &b->link);
    if (b->ctrl.stage == LNS_STAGE_LOWER) {
        b->saw_stage_lower = true;
        for (unsigned i = 0; i < 2; ++i) {
            if (b->ctrl.u_cmd[i] < b->lower_min_cmd[i]) b->lower_min_cmd[i] = b->ctrl.u_cmd[i];
            if (b->ctrl.u_cmd[i] > b->lower_max_cmd[i]) b->lower_max_cmd[i] = b->ctrl.u_cmd[i];
        }
    }
    if (b->ctrl.stage == LNS_STAGE_SETTLE) {
        for (unsigned i = 0; i < 2; ++i)
            if (b->ctrl.ff[i] > b->settle_max_ff) b->settle_max_ff = b->ctrl.ff[i];
    }
    uint32_t t = now;
    unsigned guard = 0;
    while (b->link.phase != LNS_LINK_IDLE && guard++ < 64) {
        if (b->link.phase == LNS_LINK_NEXT) {
            const LnsPlanFrame *f = lns_link_submit(&b->link, t);
            if (!f) break;
            ++b->sent_frames;
            bool skip = false;
            if (f->kind == LNS_FK_CONTROL) {
                const unsigned i = f->device == LNS_ID_RIGHT ? 1u : 0u;
                float wire = 0;
                CHECK(lns_mit_decode_control(f->data, &wire));
                CHECK(lns_mit_valid_control_frame(f, b->ctrl.d.gear_limit_nm));
                b->wire_torque[i] = wire;
                b->u_prog[i] = lns_sign(i) * wire;
                b->has_torque[i] = true;
                b->max_abs_wire[i] = fmaxf(b->max_abs_wire[i], fabsf(wire));
                if (b->prev_wire_valid[i]) {
                    const float step = fabsf(wire - b->prev_wire[i]);
                    if (step > b->max_abs_step[i]) b->max_abs_step[i] = step;
                }
                b->prev_wire[i] = wire; b->prev_wire_valid[i] = true;
                ++b->control_sent;
                ++b->control_frames_for[i];
                if ((b->fault_kind == F_NO_REPLY_LEFT && i == 0) ||
                    (b->fault_kind == F_NO_REPLY_RIGHT && i == 1))
                    if (b->tick_count >= b->fault_tick) skip = true;
            } else if (f->kind == LNS_FK_ENABLE) {
                const unsigned i = f->device == LNS_ID_RIGHT ? 1u : 0u;
                b->enabled[i] = true; b->has_torque[i] = false;
                b->wire_torque[i] = 0; b->u_prog[i] = 0; b->prev_wire_valid[i] = false;
                ++b->enable_sent[i];
                CHECK((b->ctrl.site_mask & (uint8_t)(LNS_SITE_REQUIRED & ~LNS_SITE_POWER_LINK)) == (uint8_t)(LNS_SITE_REQUIRED & ~LNS_SITE_POWER_LINK));
            } else if (f->kind == LNS_FK_DISABLE) {
                const unsigned i = f->device == LNS_ID_RIGHT ? 1u : 0u;
                b->enabled[i] = false; b->has_torque[i] = false;
                b->wire_torque[i] = 0; b->u_prog[i] = 0; b->prev_wire_valid[i] = false;
                ++b->disable_sent[i];
                CHECK(f->data[7] == 0xfdu && f->id == f->device && f->dlc == 8);
                if (b->disable_miss[i]) skip = true;
            } else if (f->kind == LNS_FK_REG_READ) {
                ++b->reg_sent;
                CHECK(f->id == 0x7ff && f->dlc == 4 && f->data[2] == 0x33);
            } else if (f->kind == LNS_FK_STATUS_POLL) {
                ++b->poll_sent;
                if (b->fault_kind == F_POLL_MISS_TRACK && b->tick_count >= b->fault_tick &&
                    f->device == LNS_TRACK_ID_LEFT) skip = true;
            } else CHECK(0 && "unknown frame kind");
            t += 80u;
            CHECK(lns_link_tx_ok(&b->link, t));
            if (skip) { lns_link_progress(&b->link, now + LNS_BATCH_US); break; }
            t += 120u;
            LnsFrame rep; memset(&rep, 0, sizeof rep);
            rep.bus = LNS_BUS; rep.id = LNS_MASTER_ID; rep.dlc = 8;
            if (f->kind == LNS_FK_REG_READ) {
                uint32_t val = 0; reg_value(b, f->device, f->rid, &val);
                memcpy(rep.data, f->data, 4); memcpy(rep.data + 4, &val, 4);
            } else {
                encode_dm(b, f, &rep);
            }
            uint8_t what = lns_link_reply(&b->link, &b->fb, &rep, t);
            if (what) {
                if (f->kind == LNS_FK_DISABLE) { lns_link_progress(&b->link, now + LNS_BATCH_US); break; }
                lns_link_abort(&b->link, what, f->device, 0);
                break;
            }
        } else {
            lns_link_progress(&b->link, t);
            if (b->link.phase == LNS_LINK_RX) {
                t += LNS_OFF_SLOT_US + 10u;
                lns_link_progress(&b->link, t);
                if (b->link.phase == LNS_LINK_RX) break;
            } else t += 50u;
        }
    }
    lns_link_progress(&b->link, now + LNS_BATCH_US);
    if (b->link.phase != LNS_LINK_IDLE)
        lns_link_abort(&b->link, LNS_RSN_LINK_TIMEOUT, 0, 0);
    b->now_us += LNS_TICK_US;
}

static void set_t(Bench *b, bool on) { b->radio.enabled = on; }
static void set_space(Bench *b, bool on) { b->radio.proceed = on; }

static bool wait_stage(Bench *b, LnsStage st, unsigned max_ticks)
{
    for (unsigned i = 0; i < max_ticks; ++i) {
        if (b->ctrl.stage == st) return true;
        bench_step(b);
    }
    return b->ctrl.stage == st;
}
static void arm_to_wait(Bench *b)
{
    for (unsigned i = 0; i < 4; ++i) bench_step(b);
    CHECK(b->ctrl.stage == LNS_STAGE_BOOT);
    set_t(b, true);
    bool ok = wait_stage(b, LNS_STAGE_WAIT_RUN, 120);
    CHECK_MSG(ok, "arm: stage=%s reason=%s step=%u mode=%u gear=%u mis=0x%x",
              lns_stage_name(b->ctrl.stage), lns_reason_name(b->ctrl.d.first_fault),
              b->ctrl.step, b->ctrl.mode_latched, b->ctrl.gear_idx_latched, (unsigned)b->ctrl.mismatches);
}
static bool run_until_final(Bench *b, unsigned max_ticks, bool *saw_preload,
                            bool *saw_extend, bool *saw_hold, bool *saw_lower,
                            bool *saw_settle)
{
    for (unsigned i = 0; i < max_ticks; ++i) {
        if (b->ctrl.finalized) return true;
        if (saw_preload && b->ctrl.stage == LNS_STAGE_PRELOAD) *saw_preload = true;
        if (saw_extend && b->ctrl.stage == LNS_STAGE_EXTEND) *saw_extend = true;
        if (saw_hold && b->ctrl.stage == LNS_STAGE_HOLD) *saw_hold = true;
        if (saw_lower && b->ctrl.stage == LNS_STAGE_LOWER) *saw_lower = true;
        if (saw_settle && b->ctrl.stage == LNS_STAGE_SETTLE) *saw_settle = true;
        bench_step(b);
    }
    return b->ctrl.finalized;
}
static void check_final(Bench *b, bool pass, LnsReason reason, const char *tag)
{
    CHECK_MSG(b->ctrl.finalized, "%s: not finalized stage=%s reason=%s x=%g,%g",
              tag, lns_stage_name(b->ctrl.stage), lns_reason_name(b->ctrl.d.first_fault),
              b->ctrl.x[0], b->ctrl.x[1]);
    CHECK_MSG(b->ctrl.d.pass == (pass ? 1u : 0u),
              "%s: pass=%u expected=%d reason=%s side=%u stage=%s x=%g,%g peak=%g,%g",
              tag, b->ctrl.d.pass, pass ? 1 : 0, lns_reason_name(b->ctrl.d.first_fault),
              b->ctrl.d.fault_side, lns_stage_name(b->ctrl.stage), b->ctrl.x[0], b->ctrl.x[1],
              b->ctrl.d.x_peak[0], b->ctrl.d.x_peak[1]);
    CHECK_MSG(b->ctrl.d.first_fault == (uint8_t)reason,
              "%s: reason=%s expected=%s stage=%s x=%g,%g peak=%g,%g",
              tag, lns_reason_name(b->ctrl.d.first_fault), lns_reason_name(reason),
              lns_stage_name(b->ctrl.stage), b->ctrl.x[0], b->ctrl.x[1],
              b->ctrl.d.x_peak[0], b->ctrl.d.x_peak[1]);
    CHECK(!b->enabled[0] && !b->enabled[1]);
    for (unsigned i = 0; i < 2; ++i) {
        CHECK_MSG(b->max_abs_wire[i] <= b->ctrl.d.gear_limit_nm + 1e-3f,
                  "%s: max wire %g > %g", tag, b->max_abs_wire[i], b->ctrl.d.gear_limit_nm);
        const float slew_allow = fmaxf(LNS_SLEW_NMPS, LNS_RETRACT_BRAKE_SLEW_NMPS);
        CHECK_MSG(b->max_abs_step[i] <= slew_allow * (LNS_TICK_US * 1e-6f) +
                  2.0f * LNS_TMAX_NM / 4095.0f + 0.002f,
                  "%s side%u: max step %g", tag, i, b->max_abs_step[i]);
    }
}

static void scenario_normal_dual(void)
{
    Bench b;
    bench_init(&b, LNS_SITE_REQUIRED, 4, 0, 0, 0); /* 8.5 N·m, dual, 5° */
    b.load[0] = b.load[1] = 5.8f;
    arm_to_wait(&b);
    set_space(&b, true);
    bool preload=false, extend=false, hold=false, lower=false, settle=false;
    const bool fin = run_until_final(&b, 8000, &preload, &extend, &hold, &lower, &settle);
    CHECK_MSG(fin, "normal: stage=%s reason=%s x=%g,%g pass=%u",
              lns_stage_name(b.ctrl.stage), lns_reason_name(b.ctrl.d.first_fault),
              b.ctrl.x[0], b.ctrl.x[1], b.ctrl.d.pass);
    check_final(&b, true, LNS_OK, "normal-dual");
    CHECK(preload && extend && hold && lower && settle);
    CHECK(b.ctrl.d.x_peak[0] > 0.07f && b.ctrl.d.x_peak[1] > 0.07f);
    CHECK(b.enable_sent[0] == 1 && b.enable_sent[1] == 1);
    CHECK(b.disable_sent[0] >= 1 && b.disable_sent[1] >= 1);
    /* 回落以正支撑/制动力矩为主，仅允许不超过小上限的反向回拉；承托交接后 ff 卸载 */
    CHECK(b.saw_stage_lower);
    for (unsigned i = 0; i < 2; ++i) {
        CHECK_MSG(b.lower_min_cmd[i] >= -LNS_LOWER_REVERSE_MAX_NM - 1e-3f,
                  "lower min cmd side%u=%g", i, b.lower_min_cmd[i]);
        CHECK_MSG(b.lower_max_cmd[i] > 1.0f, "lower support side%u=%g", i, b.lower_max_cmd[i]);
        CHECK_MSG(b.ctrl.ff[i] <= 0.05f, "final ff side%u=%g", i, b.ctrl.ff[i]);
    }
    CHECK(b.settle_max_ff >= 0.0f);
    printf("ok normal dual loaded: peak x=%.4f,%.4f hold_ms=%u wire_max=%.2f,%.2f step=%.4f control=%u\n",
           b.ctrl.d.x_peak[0], b.ctrl.d.x_peak[1], b.ctrl.d.hold_elapsed_ms,
           b.max_abs_wire[0], b.max_abs_wire[1], fmaxf(b.max_abs_step[0], b.max_abs_step[1]),
           b.control_sent);
}

static void scenario_single_unloaded(void)
{
    for (uint8_t mode = 1; mode <= 2; ++mode) {
        Bench b;
        bench_init(&b, LNS_SITE_REQUIRED,
                   0, 0, 0, mode); /* 0.5 N·m, single axis，正式配置需功率测量有效 */
        b.load[0] = b.load[1] = 0.0f;
        arm_to_wait(&b);
        set_space(&b, true);
        const bool fin = run_until_final(&b, 3000, NULL, NULL, NULL, NULL, NULL);
        CHECK_MSG(fin, "single mode%u: stage=%s reason=%s x=%g,%g",
                  mode, lns_stage_name(b.ctrl.stage),
                  lns_reason_name(b.ctrl.d.first_fault), b.ctrl.x[0], b.ctrl.x[1]);
        check_final(&b, true, LNS_OK, mode == 1 ? "single-left" : "single-right");
        if (mode == 1) {
            CHECK(b.enable_sent[0] == 1 && b.enable_sent[1] == 0);
            CHECK(b.control_frames_for[0] > 100 && b.control_frames_for[1] == 0);
            CHECK(b.ctrl.d.x_peak[0] > 0.04f && b.ctrl.d.x_peak[0] <= LNS_SINGLE_TRAVEL_MAX_RAD + 0.02f);
        } else {
            CHECK(b.enable_sent[1] == 1 && b.enable_sent[0] == 0);
            CHECK(b.control_frames_for[1] > 100 && b.control_frames_for[0] == 0);
            CHECK(b.ctrl.d.x_peak[1] > 0.04f && b.ctrl.d.x_peak[1] <= LNS_SINGLE_TRAVEL_MAX_RAD + 0.02f);
        }
        printf("ok single mode%u unloaded low torque\n", mode);
    }
    /* 单轴反向收腿/上抬：坐标反号，架空下垂姿态应向上运动 */
    {
        Bench b;
        bench_init(&b, LNS_SITE_REQUIRED, 0, 0, 0, 1);
        b.load[0] = b.load[1] = 0.0f;
        b.radio.dir_retract = 1;
        b.allow_negative = true;
        arm_to_wait(&b);
        set_space(&b, true);
        const bool fin = run_until_final(&b, 3000, NULL, NULL, NULL, NULL, NULL);
        CHECK_MSG(fin, "single retract: stage=%s reason=%s x=%g",
                  lns_stage_name(b.ctrl.stage), lns_reason_name(b.ctrl.d.first_fault), b.ctrl.x[0]);
        check_final(&b, true, LNS_OK, "single-left-retract");
        CHECK(b.ctrl.d.x_peak[0] > 0.04f && b.ctrl.d.x_peak[0] <= LNS_SINGLE_TRAVEL_MAX_RAD + 0.02f);
        printf("ok single retract/up direction\n");
    }
}

static void scenario_power_budget(void)
{
    /* TASK-015：leg_no_spring 只有7/8关节带动力，行走功率缺失/超限不作为关节门禁 */
    {
        Bench b;
        bench_init(&b, LNS_SITE_REQUIRED, 4, 0, 0, 0);
        b.load[0] = b.load[1] = 5.0f;
        b.power_valid = false;
        arm_to_wait(&b);
        set_space(&b, true);
        bool fin = run_until_final(&b, 8000, NULL, NULL, NULL, NULL, NULL);
        CHECK_MSG(fin, "joint-no-power: stage=%s reason=%s",
                  lns_stage_name(b.ctrl.stage), lns_reason_name(b.ctrl.d.first_fault));
        check_final(&b, true, LNS_OK, "joint-no-power");
        printf("ok task015 joint motion without walking power gate\n");
    }
    {
        Bench b;
        bench_init(&b, LNS_SITE_REQUIRED, 4, 0, 0, 0);
        b.load[0] = b.load[1] = 5.0f;
        b.power_w = 47.0f; /* 即使旧 env.power 47W，也不触发关节冻结/回落 */
        arm_to_wait(&b);
        set_space(&b, true);
        bool fin = run_until_final(&b, 8000, NULL, NULL, NULL, NULL, NULL);
        CHECK_MSG(fin, "joint-47w: stage=%s reason=%s",
                  lns_stage_name(b.ctrl.stage), lns_reason_name(b.ctrl.d.first_fault));
        check_final(&b, true, LNS_OK, "joint-47w");
        printf("ok task015 joint mode ignores chassis 47W threshold\n");
    }
    {
        Bench b;
        bench_init(&b, LNS_SITE_REQUIRED, 4, 0, 0, 0);
        b.load[0] = b.load[1] = 5.0f;
        b.power_w = 52.0f;
        arm_to_wait(&b);
        set_space(&b, true);
        bool fin = run_until_final(&b, 8000, NULL, NULL, NULL, NULL, NULL);
        CHECK_MSG(fin, "joint-52w: stage=%s reason=%s",
                  lns_stage_name(b.ctrl.stage), lns_reason_name(b.ctrl.d.first_fault));
        check_final(&b, true, LNS_OK, "joint-52w");
        printf("ok task015 joint mode ignores chassis >50W threshold\n");
    }
}

static void scenario_pause_and_loader(void)
{
    /* 正常暂停：冻结参考、保持承重，新空格沿恢复并完成 */
    {
        Bench b;
        bench_init(&b, LNS_SITE_REQUIRED, 4, 0, 0, 0);
        b.load[0] = b.load[1] = 5.8f;
        arm_to_wait(&b);
        set_space(&b, true);
        CHECK(wait_stage(&b, LNS_STAGE_EXTEND, 1500));
        for (unsigned i = 0; i < 40; ++i) bench_step(&b);
        set_space(&b, false);
        bench_step(&b);
        CHECK(b.ctrl.paused);
        const float ref = b.ctrl.ref_r;
        const float ff = b.ctrl.ff[0];
        for (unsigned i = 0; i < 50; ++i) bench_step(&b);
        CHECK(fabsf(b.ctrl.ref_r - ref) < 1e-5f);
        CHECK(fabsf(b.ctrl.ff[0] - ff) < 0.05f);
        CHECK(b.ctrl.ff[0] > 1.0f); /* 保持必要承重输出 */
        set_space(&b, true);
        bool fin = run_until_final(&b, 8000, NULL, NULL, NULL, NULL, NULL);
        CHECK(fin);
        check_final(&b, true, LNS_OK, "pause-resume");
    }
    /* 暂停超时：受控回落且标记未完成，不恢复旧动作 */
    {
        Bench b;
        bench_init(&b, LNS_SITE_REQUIRED, 4, 0, 0, 0);
        b.load[0] = b.load[1] = 5.8f;
        arm_to_wait(&b);
        set_space(&b, true);
        CHECK(wait_stage(&b, LNS_STAGE_EXTEND, 1500));
        for (unsigned i = 0; i < 40; ++i) bench_step(&b);
        set_space(&b, false);
        bool saw_lower = false;
        for (unsigned i = 0; i < 2000 && !b.ctrl.finalized; ++i) {
            bench_step(&b);
            if (b.ctrl.stage == LNS_STAGE_LOWER) saw_lower = true;
        }
        CHECK(saw_lower);
        check_final(&b, false, LNS_RSN_PAUSE_TIMEOUT, "pause-timeout-lower");
        CHECK(!b.ctrl.fault_latched);
    }
    /* 预载超时/限矩不动：锁定两轴 -> PRELOAD_LIMIT 回落失败 */
    {
        Bench b;
        bench_init(&b, LNS_SITE_REQUIRED, 4, 0, 0, 0);
        b.load[0] = b.load[1] = 5.8f;
        b.locked[0] = b.locked[1] = true;
        arm_to_wait(&b);
        set_space(&b, true);
        bool fin = run_until_final(&b, 3000, NULL, NULL, NULL, NULL, NULL);
        CHECK(fin);
        check_final(&b, false, LNS_RSN_PRELOAD_LIMIT, "preload-limit");
        CHECK(!b.ctrl.fault_latched);
    }
    printf("ok pause/resume/timeout & preload limit\n");
}

static void scenario_faults(void)
{
    /* 控制阶段单轴无应答 -> 硬故障双轴失能 */
    {
        Bench b;
        bench_init(&b, LNS_SITE_REQUIRED, 4, 0, 0, 0);
        b.load[0] = b.load[1] = 5.8f;
        arm_to_wait(&b);
        set_space(&b, true);
        CHECK(wait_stage(&b, LNS_STAGE_EXTEND, 1500));
        b.fault_kind = F_NO_REPLY_RIGHT;
        b.fault_tick = b.tick_count + 2;
        bool fin = run_until_final(&b, 2000, NULL, NULL, NULL, NULL, NULL);
        CHECK(fin);
        check_final(&b, false, LNS_RSN_LINK_TIMEOUT, "control-no-reply-right");
        CHECK(b.ctrl.fault_latched);
        CHECK(b.ctrl.d.fault_side == 2u);
        CHECK(b.disable_sent[0] >= 1 && b.disable_sent[1] >= 1);
    }
    /* 各种保护：跳变/严重过载/温度/轮位移/电压/寄存器 */
    struct { int kind; LnsReason reason; const char *tag; } cases[] = {
        {F_JUMP, LNS_RSN_JUMP, "jump"},
        {F_SEVERE_TORQUE, LNS_RSN_TORQUE, "severe-torque"},
        {F_TEMP, LNS_RSN_TEMP_STOP, "temp-stop"},
        {F_WHEEL_SIDE, LNS_RSN_WHEELS, "wheel-side"},
        {F_VOLTAGE, LNS_RSN_VOLTAGE, "voltage"},
    };
    for (unsigned c = 0; c < sizeof cases / sizeof cases[0]; ++c) {
        Bench b;
        bench_init(&b, LNS_SITE_REQUIRED, 4, 0, 0, 0);
        b.load[0] = b.load[1] = 5.8f;
        arm_to_wait(&b);
        set_space(&b, true);
        CHECK(wait_stage(&b, LNS_STAGE_EXTEND, 1500));
        b.fault_kind = cases[c].kind;
        b.fault_tick = b.tick_count + 2;
        bool fin = run_until_final(&b, 3000, NULL, NULL, NULL, NULL, NULL);
        CHECK_MSG(fin, "%s not final stage=%s reason=%s", cases[c].tag,
                  lns_stage_name(b.ctrl.stage), lns_reason_name(b.ctrl.d.first_fault));
        check_final(&b, false, cases[c].reason, cases[c].tag);
        CHECK(b.ctrl.fault_latched);
    }
    /* 预检寄存器错误/站点未确认 */
    {
        Bench b;
        bench_init(&b, LNS_SITE_REQUIRED, 4, 0, 0, 0);
        b.fault_kind = F_BAD_REG; b.fault_tick = 1;
        for (unsigned i = 0; i < 4; ++i) bench_step(&b);
        set_t(&b, true);
        for (unsigned i = 0; i < 50; ++i) bench_step(&b);
        CHECK(b.ctrl.stage == LNS_STAGE_BOOT);
        CHECK(b.ctrl.d.first_fault == LNS_RSN_REGISTER);
        CHECK(b.enable_sent[0] == 0);
    }
    {
        Bench b;
        bench_init(&b, 0, 4, 0, 0, 0);
        for (unsigned i = 0; i < 4; ++i) bench_step(&b);
        set_t(&b, true);
        for (unsigned i = 0; i < 60; ++i) bench_step(&b);
        CHECK(b.ctrl.stage == LNS_STAGE_BOOT);
        CHECK(b.ctrl.d.first_fault == LNS_RSN_SITE);
        CHECK(b.enable_sent[0] == 0 && b.enable_sent[1] == 0);
    }
    /* 档位/模式混用拒绝 */
    {
        Bench b;
        bench_init(&b, LNS_SITE_REQUIRED, 0, 0, 0, 0); /* 0.5 Nm 双腿混用 */
        for (unsigned i = 0; i < 4; ++i) bench_step(&b);
        set_t(&b, true);
        for (unsigned i = 0; i < 60; ++i) bench_step(&b);
        CHECK(b.ctrl.stage == LNS_STAGE_BOOT && b.ctrl.d.first_fault == LNS_RSN_MODE);
    }
    /* 姿态：横滚 7° 硬故障；前倾偏离 >3° 150ms 硬故障 */
    {
        Bench b;
        bench_init(&b, LNS_SITE_REQUIRED, 4, 0, 0, 0);
        b.load[0] = b.load[1] = 5.8f;
        arm_to_wait(&b);
        set_space(&b, true);
        CHECK(wait_stage(&b, LNS_STAGE_EXTEND, 1500));
        b.attitude_valid = true; b.roll_rad = 0.12f; b.pitch_rad = 0.0f;
        bool fin = run_until_final(&b, 500, NULL, NULL, NULL, NULL, NULL);
        CHECK(fin);
        check_final(&b, false, LNS_RSN_ROLL, "roll-hard");
    }
    {
        Bench b;
        bench_init(&b, LNS_SITE_REQUIRED, 4, 0, 0, 0);
        b.load[0] = b.load[1] = 5.8f;
        arm_to_wait(&b);
        set_space(&b, true);
        CHECK(wait_stage(&b, LNS_STAGE_EXTEND, 1500));
        b.attitude_valid = true; b.roll_rad = 0.0f; b.pitch_rad = 0.2f;
        bool fin = run_until_final(&b, 2000, NULL, NULL, NULL, NULL, NULL);
        CHECK(fin);
        check_final(&b, false, LNS_RSN_ATTITUDE, "pitch-deviation");
    }
    printf("ok faults: reply/jump/torque/temp/wheel/voltage/register/site/mode/attitude\n");
}

static void scenario_plan_and_keyboard(void)
{
    /* 控制计划严格序列 */
    LnsPlan p; uint8_t bad = 0;
    memset(&p, 0, sizeof p);
    p.batch_kind = LNS_BK_CONTROL; p.count = 4; p.torque_limit_nm = 8.5f;
    p.frame[0] = (LnsPlanFrame){.kind=LNS_FK_CONTROL,.device=LNS_ID_LEFT,.id=LNS_ID_LEFT,.dlc=8,.expect=1};
    p.frame[1] = (LnsPlanFrame){.kind=LNS_FK_CONTROL,.device=LNS_ID_RIGHT,.id=LNS_ID_RIGHT,.dlc=8,.expect=1};
    p.frame[2] = (LnsPlanFrame){.kind=LNS_FK_STATUS_POLL,.device=LNS_TRACK_ID_LEFT,.id=0x7ff,.dlc=8,.data={LNS_TRACK_ID_LEFT,0,0xcc}};
    p.frame[3] = (LnsPlanFrame){.kind=LNS_FK_STATUS_POLL,.device=LNS_TRACK_ID_RIGHT,.id=0x7ff,.dlc=8,.data={LNS_TRACK_ID_RIGHT,0,0xcc}};
    CHECK(lns_mit_encode_control(0, 1.0f, 8.5f, p.frame[0].data));
    CHECK(lns_mit_encode_control(1, -1.0f, 8.5f, p.frame[1].data));
    CHECK(lns_plan_valid(&p, &bad));
    p.torque_limit_nm = 2.0f; /* 非档位限幅 2.0 N·m 不允许 */
    CHECK(!lns_plan_valid(&p, &bad));
    p.torque_limit_nm = 8.5f;
    p.frame[0].id = LNS_ID_RIGHT; CHECK(!lns_plan_valid(&p, &bad));
    /* 单轴：控制7 + 查询5/6 + 查询8(expect0) */
    LnsPlan sp; memset(&sp, 0, sizeof sp);
    sp.batch_kind = LNS_BK_CONTROL; sp.count = 4; sp.torque_limit_nm = 0.5f;
    sp.frame[0] = (LnsPlanFrame){.kind=LNS_FK_CONTROL,.device=LNS_ID_LEFT,.id=LNS_ID_LEFT,.dlc=8,.expect=1};
    CHECK(lns_mit_encode_control(0, 0.1f, 0.5f, sp.frame[0].data));
    sp.frame[1] = (LnsPlanFrame){.kind=LNS_FK_STATUS_POLL,.device=LNS_TRACK_ID_LEFT,.id=0x7ff,.dlc=8,.data={LNS_TRACK_ID_LEFT,0,0xcc}};
    sp.frame[2] = (LnsPlanFrame){.kind=LNS_FK_STATUS_POLL,.device=LNS_TRACK_ID_RIGHT,.id=0x7ff,.dlc=8,.data={LNS_TRACK_ID_RIGHT,0,0xcc}};
    sp.frame[3] = (LnsPlanFrame){.kind=LNS_FK_STATUS_POLL,.device=LNS_ID_RIGHT,.id=0x7ff,.dlc=8,.expect=0,.data={LNS_ID_RIGHT,0,0xcc}};
    CHECK(lns_plan_valid(&sp, &bad));
    sp.frame[3].expect = 1; CHECK(!lns_plan_valid(&sp, &bad));
    /* 寄存器白名单：详细 RID 允许、0xee 拒绝 */
    LnsPlan rp; memset(&rp, 0, sizeof rp);
    rp.batch_kind = LNS_BK_REG; rp.count = 2;
    for (unsigned i = 0; i < 2; ++i) {
        const uint8_t dev = i ? LNS_ID_RIGHT : LNS_ID_LEFT;
        rp.frame[i] = (LnsPlanFrame){.kind=LNS_FK_REG_READ,.device=dev,.rid=1,.id=0x7ff,.dlc=4,
                                     .data={dev,0,0x33,1,0,0,0,0}};
    }
    CHECK(lns_plan_valid(&rp, &bad));
    rp.frame[0].rid = 0xee; rp.frame[1].rid = 0xee;
    rp.frame[0].data[3] = 0xee; rp.frame[1].data[3] = 0xee;
    CHECK(!lns_plan_valid(&rp, &bad));

    /* 键盘 32 位输入 + 配置字：失能可选档/速度/行程/模式，ARM 锁存后改变拒绝 */
    LnsKeyboard k; LnsRadioIn r;
    lns_keyboard_init(&k);
    #define KW(seq,arm,keys) (((uint32_t)(seq)<<24)|(1u<<12)|((arm)?LNS_YK_ARM:0u)|(uint32_t)(keys))
    lns_keyboard_sample(&k, KW(1,0,0), lns_keyboard_config(1,0,0,0,0), 100, &r);
    CHECK(r.valid && !r.enabled && r.gear_idx==1 && r.mode==0 && r.travel_idx==0);
    lns_keyboard_sample(&k, KW(2,0,0), lns_keyboard_config(0,2,1,2,0), 116, &r);
    CHECK(r.valid && r.gear_idx==0 && r.speed_tier==2 && r.travel_idx==1 && r.mode==2);
    lns_keyboard_sample(&k, KW(3,1,0), lns_keyboard_config(0,2,1,2,0), 132, &r);
    CHECK(r.valid && r.enabled);
    lns_keyboard_sample(&k, KW(4,1,0), lns_keyboard_config(1,2,1,2,0), 148, &r);
    CHECK(!r.valid && k.bad>=1);
    #undef KW
    printf("ok plan validation & keyboard config latch/lock\n");
}

static void scenario_stall_sync_and_stop_pose(void)
{
    /* EXTEND 阶段锁定双轴：真实已发力矩达到 95% 档位且 1 s 净进展 <0.2° -> STALL 回落失败 */
    {
        Bench b;
        bench_init(&b, LNS_SITE_REQUIRED, 4, 0, 0, 0);
        b.load[0] = b.load[1] = 5.8f;
        arm_to_wait(&b);
        set_space(&b, true);
        CHECK(wait_stage(&b, LNS_STAGE_EXTEND, 1500));
        b.locked[0] = b.locked[1] = true;
        bool fin = run_until_final(&b, 4000, NULL, NULL, NULL, NULL, NULL);
        CHECK(fin);
        check_final(&b, false, LNS_RSN_STALL, "extend-stall");
        CHECK(!b.ctrl.fault_latched);
    }
    /* 双腿同步差超过当前放宽硬阈值（15°）立即重大失同步 */
    {
        Bench b;
        bench_init(&b, LNS_SITE_REQUIRED, 4, 0, 2, 0); /* 30° 行程窗口容纳 15° 同步硬阈值 */
        b.load[0] = b.load[1] = 5.8f;
        arm_to_wait(&b);
        set_space(&b, true);
        CHECK(wait_stage(&b, LNS_STAGE_EXTEND, 1500));
        for (unsigned i = 0; i < 40; ++i) bench_step(&b);
        b.fake_x_en = true;
        b.fake_x[0] = b.x[0]; b.fake_x[1] = b.x[1];
        b.fake_v[0] = b.fake_v[1] = 0.0f;
        bool done = false;
        for (unsigned i = 0; i < 150 && !done; ++i) {
            b.fake_x[0] += 0.0025f;
            bench_step(&b);
            if (b.ctrl.fault_latched) done = true;
        }
        CHECK_MSG(done, "skew not triggered diff=%g", b.fake_x[0] - b.fake_x[1]);
        bool fin = run_until_final(&b, 3000, NULL, NULL, NULL, NULL, NULL);
        CHECK(fin);
        check_final(&b, false, LNS_RSN_SKEW, "skew-hard");
        CHECK(b.ctrl.fault_latched);
    }
    /* 失能后位置异常（-0.02 rad 低于 home 窗口下限）持续：必须 pass=0 并判姿态异常 */
    {
        Bench b;
        bench_init(&b, LNS_SITE_REQUIRED, 4, 0, 0, 0);
        b.load[0] = b.load[1] = 5.8f;
        arm_to_wait(&b);
        set_space(&b, true);
        for (unsigned i = 0; i < 4000 && b.ctrl.stage != LNS_STAGE_DISABLING; ++i) bench_step(&b);
        CHECK(b.ctrl.stage == LNS_STAGE_DISABLING);
        b.fake_x_en = true;
        b.fake_x[0] = b.fake_x[1] = -0.02f;
        b.fake_v[0] = b.fake_v[1] = 0.0f;
        bool fin = run_until_final(&b, 2000, NULL, NULL, NULL, NULL, NULL);
        CHECK(fin);
        CHECK_MSG(b.ctrl.d.pass == 0u, "post-disable bad pose pass=%u", b.ctrl.d.pass);
        CHECK_MSG(b.ctrl.d.first_fault == LNS_RSN_LIMIT ||
                  b.ctrl.d.first_fault == LNS_RSN_DRIFT,
                  "post-disable bad pose reason=%s", lns_reason_name(b.ctrl.d.first_fault));
        CHECK(b.ctrl.stop_pose_bad == 3u);
    }
    /* 回落长期无法跟随：锁定一侧，参考下降但实际不跟随 -> LOWER_FOLLOW 硬故障 */
    {
        Bench b;
        bench_init(&b, LNS_SITE_REQUIRED, 4, 0, 0, 0);
        b.load[0] = b.load[1] = 5.8f;
        arm_to_wait(&b);
        set_space(&b, true);
        CHECK(wait_stage(&b, LNS_STAGE_LOWER, 4000));
        b.locked[0] = b.locked[1] = true; /* 两轴均不跟随回落参考（同步差不触发） */
        bool fin = run_until_final(&b, 3000, NULL, NULL, NULL, NULL, NULL);
        CHECK(fin);
        check_final(&b, false, LNS_RSN_LOWER_FOLLOW, "lower-follow");
        CHECK(b.ctrl.fault_latched);
        CHECK(b.ctrl.d.fault_side != 0u);
    }
    printf("ok stall/skew/post-disable pose/lower-follow\n");
}


/* TASK-005 双腿收腿真实模式（gear4 mode0 dir1）回归：绝对限位、速率档、
 * 不对称惯量/静摩擦/重力、左右负载互换、先到侧保持、回落重力与终点。 */
static void dual_retract_init(Bench *b, uint8_t travel, uint8_t speed)
{
    bench_init(b, (uint8_t)(LNS_SITE_REQUIRED & ~LNS_SITE_POWER_LINK),
               4, speed, travel, 0);
    b->radio.dir_retract = 1;
    b->allow_negative = true;
    b->power_valid = false; /* 用户临时授权：双腿收腿观察旁路功率测量 */
    b->inertia_s[0] = 0.45f; b->inertia_s[1] = 0.70f;
    b->load[0] = 1.0f; b->load[1] = 3.0f;
    b->fric[0] = 0.3f; b->fric[1] = 0.8f;
}

static void scenario_dual_retract(void)
{
    /* 1) 10° 递进档、1.0 rad/s 速度档：验证不再被 0.2 rad/s v_slow bug 全程限速，
     * 不对称负载/惯量/静摩擦下完整往返且先到/慢侧参考有界。 */
    {
        Bench b;
        dual_retract_init(&b, 1, 1); /* travel=10°, speed=1.0 */
        b.damping = 0.8f; b.inertia_s[0] = 0.10f; b.inertia_s[1] = 0.15f;
        b.load[0] = 0.2f; b.load[1] = 0.3f;
        b.fric[0] = 0.0f; b.fric[1] = 0.0f;
        arm_to_wait(&b);
        CHECK(b.ctrl.target_rad > 0.17f && b.ctrl.target_rad < 0.176f);
        CHECK(b.ctrl.abs_limit[0] > 0.5f && b.ctrl.abs_limit[1] > 0.5f);
        set_space(&b, true);
        bool preload=false, extend=false, hold=false, lower=false, settle=false;
        float max_ref_v = 0.0f;
        float max_diff = 0.0f;
        unsigned ticks = 0;
        for (; ticks < 6000 && !b.ctrl.finalized; ++ticks) {
            bench_step(&b);
            if (b.ctrl.stage == LNS_STAGE_EXTEND) {
                if (b.ctrl.ref_v > max_ref_v) max_ref_v = b.ctrl.ref_v;
                const float d = fabsf(b.ctrl.x[0] - b.ctrl.x[1]);
                if (d > max_diff) max_diff = d;
            }
            if (b.ctrl.stage == LNS_STAGE_PRELOAD) preload = true;
            if (b.ctrl.stage == LNS_STAGE_EXTEND) extend = true;
            if (b.ctrl.stage == LNS_STAGE_HOLD) hold = true;
            if (b.ctrl.stage == LNS_STAGE_LOWER) lower = true;
            if (b.ctrl.stage == LNS_STAGE_SETTLE) settle = true;
        }
        CHECK_MSG(b.ctrl.finalized, "dual-retract: stage=%s reason=%s x=%.5f,%.5f ref=%.5f/%.5f v=%.4f,%.4f xref=%.5f,%.5f tgt=%.5f arr=%u pass=%u",
                  lns_stage_name(b.ctrl.stage), lns_reason_name(b.ctrl.d.first_fault),
                  b.ctrl.x[0], b.ctrl.x[1], b.ctrl.ref_r, b.ctrl.ref_v,
                  b.ctrl.v[0], b.ctrl.v[1], b.ctrl.xref[0], b.ctrl.xref[1], b.ctrl.target_rad,
                  b.ctrl.arrive_us, b.ctrl.d.pass);
        check_final(&b, true, LNS_OK, "dual-retract-10deg");
        CHECK(preload && extend && hold && lower && settle);
        CHECK_MSG(max_ref_v > 0.30f, "v_slow bug? max_ref_v=%g", max_ref_v);
        CHECK_MSG(max_diff <= LNS_RETRACT_DIFF_HARD_RAD, "dual max diff=%g", max_diff);
        for (unsigned i = 0; i < 2; ++i) {
            const float slim = i ? LNS_RETRACT_LIMIT_RIGHT_NM : LNS_RETRACT_LIMIT_LEFT_NM;
            CHECK_MSG(b.max_abs_wire[i] <= slim + 1e-3f,
                      "dual retract wire limit side%u=%g", i, b.max_abs_wire[i]);
            CHECK_MSG(b.max_abs_step[i] <= LNS_RETRACT_BRAKE_SLEW_NMPS * (LNS_TICK_US * 1e-6f) +
                      2.0f * LNS_TMAX_NM / 4095.0f + 0.002f,
                      "dual retract step side%u=%g", i, b.max_abs_step[i]);
        }
        printf("ok dual retract 10deg asym load: max_ref_v=%.3f max_diff=%.4f ticks=%u\n",
               max_ref_v, max_diff, ticks);
    }
    /* 2) 左右负载中途互换：领先侧切换后仍须在同步带内并完成 5° 行程 */
    {
        Bench b;
        dual_retract_init(&b, 0, 0); /* 5°, 0.6 rad/s */
        b.load[0] = 0.8f; b.load[1] = 1.8f;
        b.fric[0] = 0.10f; b.fric[1] = 0.30f;
        arm_to_wait(&b);
        set_space(&b, true);
        bool swapped = false; bool extend = false;
        for (unsigned k = 0; k < 4000 && !b.ctrl.finalized; ++k) {
            bench_step(&b);
            if (b.ctrl.stage == LNS_STAGE_EXTEND) {
                extend = true;
                if (!swapped && b.ctrl.x[0] > 0.02f) {
                    /* 中途交换：左变重、右变轻，模拟机械/姿态负载互换 */
                    b.load[0] = 1.8f; b.load[1] = 0.8f;
                    b.fric[0] = 0.30f; b.fric[1] = 0.10f;
                    swapped = true;
                }
            }
        }
        CHECK_MSG(b.ctrl.finalized, "load-swap: stage=%s reason=%s x=%g,%g",
                  lns_stage_name(b.ctrl.stage), lns_reason_name(b.ctrl.d.first_fault),
                  b.ctrl.x[0], b.ctrl.x[1]);
        check_final(&b, true, LNS_OK, "dual-retract-load-swap");
        CHECK(swapped && extend);
        printf("ok dual retract load swap 5deg\n");
    }
    /* 3) 慢侧几乎达限：领先侧到目标保持，另一侧仍需完成接近目标（10°档） */
    {
        Bench b;
        dual_retract_init(&b, 1, 0);
        b.load[0] = 0.5f; b.load[1] = 3.2f; /* 右重载（约64%限幅），速度慢 */
        b.fric[0] = 0.1f; b.fric[1] = 0.4f;
        arm_to_wait(&b);
        set_space(&b, true);
        bool fin = run_until_final(&b, 8000, NULL, NULL, NULL, NULL, NULL);
        CHECK_MSG(fin, "slow-side: stage=%s reason=%s x=%g,%g peak=%g,%g",
                  lns_stage_name(b.ctrl.stage), lns_reason_name(b.ctrl.d.first_fault),
                  b.ctrl.x[0], b.ctrl.x[1],
                  b.ctrl.d.x_peak[0], b.ctrl.d.x_peak[1]);
        check_final(&b, true, LNS_OK, "dual-retract-slow-side");
        CHECK(b.ctrl.d.x_peak[1] > 0.15f);
        printf("ok dual retract slow side reaches target peak=%.4f,%.4f\n",
               b.ctrl.d.x_peak[0], b.ctrl.d.x_peak[1]);
    }
    /* 4) 单侧失联：双腿收腿 EXTEND 中右腿停止回复须立即故障锁存并双轴失能 */
    {
        Bench b;
        dual_retract_init(&b, 0, 0);
        arm_to_wait(&b);
        set_space(&b, true);
        CHECK(wait_stage(&b, LNS_STAGE_EXTEND, 1500));
        for (unsigned i = 0; i < 20; ++i) bench_step(&b);
        b.fault_kind = F_NO_REPLY_RIGHT;
        b.fault_tick = b.tick_count + 1;
        bool fin = run_until_final(&b, 2000, NULL, NULL, NULL, NULL, NULL);
        CHECK(fin);
        CHECK(b.ctrl.fault_latched);
        CHECK(!b.ctrl.d.pass);
        CHECK(!b.enabled[0] && !b.enabled[1]);
        printf("ok dual retract single side loss latched\n");
    }
    /* 5) 绝对限位裁剪：选择 20° 但绝对目标只允许较小行程时 target 必须被裁剪 */
    {
        Bench b;
        dual_retract_init(&b, 3, 0); /* 20° 请求 */
        arm_to_wait(&b);
        const float lim = fminf(b.ctrl.abs_limit[0], b.ctrl.abs_limit[1]);
        const float cap = lim - LNS_RETRACT_ABS_MARGIN_RAD;
        const float want = lns_travel_rad(3);
        CHECK(b.ctrl.target_rad <= cap + 1e-4f);
        CHECK_MSG(b.ctrl.target_rad <= want, "target=%g want=%g cap=%g", b.ctrl.target_rad, want, cap);
        CHECK(b.ctrl.target_rad > 0.1f);
        printf("ok dual retract absolute target cap: abs=%.3f,%.3f target=%.4f\n",
               b.ctrl.abs_limit[0], b.ctrl.abs_limit[1], b.ctrl.target_rad);
    }
}


/* TASK-006 补充回归：累计高力矩、60°绝对限位裁剪、旁路模式下有效功率仍执行预算 */
static void scenario_task006(void)
{
    /* 1) 累计高力矩：默认配置 5 s 过长，本用例用测试变量缩短到 1 s */
    {
        Bench b;
        lns_host_high_torque_ms = 1000u;
        bench_init(&b, LNS_SITE_REQUIRED, 4, 0, 0, 0);
        b.load[0] = b.load[1] = 7.0f;
        arm_to_wait(&b);
        set_space(&b, true);
        bool fin = run_until_final(&b, 4000, NULL, NULL, NULL, NULL, NULL);
        CHECK_MSG(fin, "ht: stage=%s reason=%s", lns_stage_name(b.ctrl.stage),
                  lns_reason_name(b.ctrl.d.first_fault));
        CHECK_MSG(b.ctrl.d.first_fault == LNS_RSN_HIGH_TORQUE,
                  "ht reason=%s", lns_reason_name(b.ctrl.d.first_fault));
        CHECK(b.ctrl.d.pass == 0u);
        CHECK(!b.enabled[0] && !b.enabled[1]);
        lns_host_high_torque_ms = LNS_HIGH_TORQUE_MS;
        printf("ok task006 high-torque cumulative protection\n");
    }
    /* 2) 60° 请求必须被绝对限位-1.5°裕量裁剪 */
    {
        Bench b;
        dual_retract_init(&b, 8, 0);
        arm_to_wait(&b);
        const float cap = fminf(b.ctrl.abs_limit[0], b.ctrl.abs_limit[1]) - LNS_RETRACT_ABS_MARGIN_RAD;
        CHECK(b.ctrl.target_rad <= cap + 1e-4f);
        CHECK(b.ctrl.target_rad < lns_travel_rad(8) - 1e-3f);
        printf("ok task006 absolute clip 60deg -> target=%.4f cap=%.4f\n", b.ctrl.target_rad, cap);
    }
    /* 3) 双腿收腿功率旁路仅允许缺测；一旦有效新鲜功率>=46W仍应受控回落 */
    {
        Bench b;
        bench_init(&b, (uint8_t)(LNS_SITE_REQUIRED & ~LNS_SITE_POWER_LINK), 4, 0, 0, 0);
        b.radio.dir_retract = 1;
        b.allow_negative = true;
        b.load[0] = b.load[1] = 1.0f;
        b.power_valid = true;
        b.power_w = 47.0f;
        arm_to_wait(&b);
        set_space(&b, true);
        bool fin = run_until_final(&b, 3000, NULL, NULL, NULL, NULL, NULL);
        CHECK_MSG(fin, "joint-power: stage=%s reason=%s", lns_stage_name(b.ctrl.stage),
                  lns_reason_name(b.ctrl.d.first_fault));
        /* TASK-014：关节支路47W不属于底盘六轴50W预算，不应触发底盘限功率 */
        CHECK_MSG(b.ctrl.d.first_fault == LNS_OK && b.ctrl.d.pass == 1u,
                  "joint-power reason=%s pass=%u", lns_reason_name(b.ctrl.d.first_fault), b.ctrl.d.pass);
        CHECK(!b.enabled[0] && !b.enabled[1]);
        printf("ok task014 joint power 47W does not trigger chassis 50W limit\n");
    }
    /* 4) 累计高力矩（连续阈值很大，总累计阈值 1 s） */
    {
        Bench b;
        lns_host_high_torque_ms = 60000u;
        lns_host_high_torque_total_ms = 1000u;
        bench_init(&b, LNS_SITE_REQUIRED, 4, 0, 0, 0);
        b.load[0] = b.load[1] = 7.0f;
        arm_to_wait(&b);
        set_space(&b, true);
        bool fin = run_until_final(&b, 6000, NULL, NULL, NULL, NULL, NULL);
        CHECK_MSG(fin, "ht-total: stage=%s reason=%s", lns_stage_name(b.ctrl.stage),
                  lns_reason_name(b.ctrl.d.first_fault));
        CHECK_MSG(b.ctrl.d.first_fault == LNS_RSN_HIGH_TORQUE,
                  "ht-total reason=%s", lns_reason_name(b.ctrl.d.first_fault));
        /* 连续阈值60s远大于用例时长，HIGH_TORQUE只能由累计预算触发 */
        lns_host_high_torque_ms = LNS_HIGH_TORQUE_MS;
        lns_host_high_torque_total_ms = LNS_HIGH_TORQUE_TOTAL_MS;
        printf("ok task007 cumulative high-torque total budget\n");
    }
    /* 5) 预测越界先进入 LIMIT_PRED 制动宽限，不再立即 LIMIT */
    {
        Bench b;
        bench_init(&b, LNS_SITE_REQUIRED, 4, 0, 0, 0);
        b.load[0] = b.load[1] = 5.8f;
        arm_to_wait(&b);
        set_space(&b, true);
        CHECK(wait_stage(&b, LNS_STAGE_EXTEND, 1500));
        for (unsigned i = 0; i < 30; ++i) bench_step(&b);
        b.fake_x_en = true;
        b.fake_x[0] = b.ctrl.x[0];
        b.fake_x[1] = b.ctrl.x[1];
        b.fake_v[0] = b.fake_v[1] = 0.5f;
        unsigned ticks = 0; bool done = false;
        for (; ticks < 600 && !done; ++ticks) {
            b.fake_x[0] += 0.0005f; b.fake_x[1] += 0.0005f;
            bench_step(&b);
            if (b.ctrl.fault_latched) done = true;
        }
        CHECK_MSG(done, "pred-brake not final");
        CHECK_MSG(b.ctrl.d.first_fault == LNS_RSN_LIMIT_PRED,
                  "pred-brake reason=%s ticks=%u", lns_reason_name(b.ctrl.d.first_fault), ticks);
        CHECK_MSG(ticks >= 40, "pred-brake should grace/brake not immediate, ticks=%u", ticks);
        printf("ok task007 predicted-limit braking grace ticks=%u\n", ticks);
    }

}

/* TASK-008 平滑连续轨迹 + TASK-007 功率有效后丢失回归 */
static void scenario_smooth_and_power_loss(void)
{
    {
        Bench b;
        dual_retract_init(&b, 0, 0);
        b.radio.smooth = 1;
        b.load[0] = 2.8f; b.load[1] = 3.2f;
        b.fric[0] = 0.1f; b.fric[1] = 0.3f;
        arm_to_wait(&b);
        CHECK(b.ctrl.smooth_latched);
        set_space(&b, true);
        float max_ff_step = 0.0f, prev_ff[2] = {0, 0};
        bool have_prev = false;
        for (unsigned k = 0; k < 8000 && !b.ctrl.finalized; ++k) {
            bench_step(&b);
            if (b.ctrl.stage == LNS_STAGE_EXTEND) {
                if (have_prev) {
                    for (unsigned i = 0; i < 2; ++i) {
                        const float d = fabsf(b.ctrl.ff[i] - prev_ff[i]);
                        if (d > max_ff_step) max_ff_step = d;
                    }
                }
                prev_ff[0] = b.ctrl.ff[0]; prev_ff[1] = b.ctrl.ff[1]; have_prev = true;
            }
        }
        CHECK_MSG(b.ctrl.finalized, "smooth: stage=%s reason=%s x=%.5f,%.5f tgt=%.5f z=%.5f a=%.3f T=%.3f xref=%.5f,%.5f v=%.4f,%.4f ff=%.3f,%.3f",
                  lns_stage_name(b.ctrl.stage), lns_reason_name(b.ctrl.d.first_fault),
                  b.ctrl.x[0], b.ctrl.x[1], b.ctrl.target_rad, b.ctrl.sm_z, b.ctrl.sm_alpha,
                  b.ctrl.sm_T, b.ctrl.xref[0], b.ctrl.xref[1], b.ctrl.v[0], b.ctrl.v[1],
                  b.ctrl.ff[0], b.ctrl.ff[1]);
        check_final(&b, true, LNS_OK, "smooth-5deg");
        CHECK(b.ctrl.d.x_peak[0] > 0.07f && b.ctrl.d.x_peak[1] > 0.07f);
        CHECK_MSG(max_ff_step <= 6.0f * (LNS_TICK_US * 1e-6f) + 0.002f,
                  "smooth ff step too large %g", max_ff_step);
        printf("ok task008 smooth quintic trajectory pass ff_step=%.4f\n", max_ff_step);
    }
    {
        Bench b;
        dual_retract_init(&b, 0, 0);
        b.power_valid = true;
        b.power_w = 12.0f;
        arm_to_wait(&b);
        set_space(&b, true);
        CHECK(wait_stage(&b, LNS_STAGE_EXTEND, 1500));
        for (unsigned i = 0; i < 30; ++i) bench_step(&b);
        b.power_valid = false; /* 使用过有效功率后失效 */
        bool fin = run_until_final(&b, 5000, NULL, NULL, NULL, NULL, NULL);
        CHECK_MSG(fin, "power-loss: stage=%s reason=%s", lns_stage_name(b.ctrl.stage),
                  lns_reason_name(b.ctrl.d.first_fault));
        /* TASK-015：关节测量失效不阻断关节动作 */
        CHECK_MSG(b.ctrl.d.first_fault == LNS_OK && b.ctrl.d.pass == 1u,
                  "power-loss reason=%s pass=%u", lns_reason_name(b.ctrl.d.first_fault), b.ctrl.d.pass);
        printf("ok task015 joint power loss does not gate joint motion\n");
    }
    /* 6) 平滑模式非法组合必须被固件预检拒绝（仅 gear4/mode0/dir1 适用） */
    {
        Bench b;
        bench_init(&b, LNS_SITE_REQUIRED, 4, 0, 0, 0); /* dir=0 接地普通双腿 */
        b.radio.smooth = 1;
        for (unsigned i = 0; i < 4; ++i) bench_step(&b);
        set_t(&b, true);
        for (unsigned i = 0; i < 120; ++i) bench_step(&b);
        CHECK(b.ctrl.stage == LNS_STAGE_BOOT);
        CHECK_MSG(b.ctrl.d.first_fault == LNS_RSN_MODE,
                  "smooth-illegal reason=%s", lns_reason_name(b.ctrl.d.first_fault));
        CHECK(b.enable_sent[0] == 0 && b.enable_sent[1] == 0);
        printf("ok task009 illegal smooth configuration rejected\n");
    }

    /* TASK-009：平滑模式约54°最大安全行程长回归 */
    {
        Bench b;
        dual_retract_init(&b, 8, 3); /* travel 8=60°请求，按绝对限位裁剪 */
        b.radio.smooth = 1;
        b.load[0] = 2.8f; b.load[1] = 3.2f;
        b.fric[0] = 0.1f; b.fric[1] = 0.3f;
        arm_to_wait(&b);
        set_space(&b, true);
        bool fin = false;
        for (unsigned k = 0; k < 9000 && !b.ctrl.finalized; ++k) {
            const float deg0 = b.ctrl.x[0] * 57.2957795f;
            const float deg1 = b.ctrl.x[1] * 57.2957795f;
            b.load[0] = 2.6163f + 0.039860f * deg0 - 0.5f;
            b.load[1] = 3.2879f + 0.044881f * deg1 - 0.5f;
            bench_step(&b);
        }
        fin = b.ctrl.finalized;
        CHECK_MSG(fin, "smooth-max: stage=%s reason=%s x=%.4f,%.4f ref=%.4f,%.4f z=%.4f a=%.3f T=%.2f v0=%.3f,%.3f ff=%.2f,%.2f trim=%.2f,%.2f",
                  lns_stage_name(b.ctrl.stage), lns_reason_name(b.ctrl.d.first_fault),
                  b.ctrl.x[0], b.ctrl.x[1], b.ctrl.xref[0], b.ctrl.xref[1], b.ctrl.sm_z,
                  b.ctrl.sm_alpha, b.ctrl.sm_T, b.ctrl.sm_v0[0], b.ctrl.sm_v0[1],
                  b.ctrl.ff[0], b.ctrl.ff[1], b.ctrl.sm_trim[0], b.ctrl.sm_trim[1]);
        check_final(&b, true, LNS_OK, "smooth-max-54deg");
        CHECK(b.ctrl.target_rad > 0.8f && b.ctrl.target_rad < 1.05f);
        CHECK(b.ctrl.d.x_peak[0] > 0.8f && b.ctrl.d.x_peak[1] > 0.8f);
        printf("ok task009 smooth long travel %.3f rad pass\n", b.ctrl.target_rad);
    }


}

/* TASK-011：16ms常态采样覆盖完整轮次、转换强制样本、finalized冻结 */
static void scenario_log_long(void)
{
    Bench b;
    dual_retract_init(&b, 0, 0);
    lns_log_init(b.now_us, 0, b.ctrl.site_mask);
    arm_to_wait(&b);
    unsigned calls = 0;
    for (unsigned i = 0; i < 200; ++i) {
        bench_step(&b); lns_log_tick(&b.ctrl, b.now_us, &b.fb, &b.env); ++calls;
    }
    set_space(&b, true);
    bool seen_done = false;
    for (unsigned i = 0; i < 9000 && !b.ctrl.finalized; ++i) {
        bench_step(&b);
        lns_log_tick(&b.ctrl, b.now_us, &b.fb, &b.env);
        ++calls;
    }
    CHECK(b.ctrl.finalized);
    seen_done = true;
    const uint32_t total = lns_record.sample_total;
    /* 16ms常态 + 事件强制采样 + EXTEND前3s 4ms高率：样本数大于 calls/4+事件 */
    CHECK_MSG(total >= calls / 4u && total <= calls,
              "total=%u calls=%u", total, calls);
    CHECK_MSG(lns_record.ticks == calls, "record ticks=%u calls=%u", lns_record.ticks, calls);
    const uint32_t ticks = calls;
    /* 冻结：结束后继续调用不应覆盖/增加样本 */
    for (unsigned i = 0; i < 50; ++i) { b.ctrl.stage = LNS_STAGE_BOOT; lns_log_tick(&b.ctrl, b.now_us + i * 4000u, &b.fb, &b.env); }
    CHECK_MSG(lns_record.sample_total == total, "log not frozen total=%u now=%u", total, lns_record.sample_total);
    CHECK(seen_done);
    printf("ok task011 16ms long log samples=%u ticks=%u frozen\n", total, ticks);
}

/* TASK-014：六轴底盘50W与关节独立功耗域隔离回归 */
static void scenario_power_domains(void)
{
    LnsPowerModel m = {0};
    m.calibrated_chassis = true; m.calibrated_joint = true;
    m.idle_chassis_w = 3.0f;
    m.b_w = 1.0f; m.a_w = 0.0f; m.c_w = 0.0f;
    m.b_d = 1.0f; m.a_d = 0.0f; m.c_d = 0.0f;
    m.b_j = 1.0f; m.a_j = 0.0f; m.c_j = 0.0f;
    m.work_w = 40.0f; m.limit_w = 50.0f;
    LnsWheelPowerInput wheels[4] = {0};
    for (int i = 0; i < 4; ++i) { wheels[i].current_raw = 1000.0f; wheels[i].rpm = 5000.0f; } /* 每个5W → 20W */
    LnsDmPowerInput tracks[2] = {0};
    for (int i = 0; i < 2; ++i) { tracks[i].torque_nm = 1.0f; tracks[i].speed_radps = 6.0f; } /* 每个6W → 12W */
    LnsDmPowerInput joints[2] = {0};
    for (int i = 0; i < 2; ++i) { joints[i].torque_nm = 1.0f; joints[i].speed_radps = 15.0f; } /* 每个15W → 30W */
    LnsPowerSample2 cm = {0}, jm = {0};
    LnsPowerDomainResult ch, jt;
    lns_power_eval_chassis(&m, wheels, tracks, joints, &cm, &jm, 1000000u, &ch, &jt);
    CHECK_MSG(fabsf(ch.estimated_w - 35.0f) < 1e-3f, "ch est=%g", ch.estimated_w);
    CHECK_MSG(fabsf(jt.estimated_w - 30.0f) < 1e-3f, "jt est=%g", jt.estimated_w);
    CHECK(fabsf(ch.scale - 1.0f) < 1e-6f); /* 行走35<40不受关节30W影响 */
    CHECK(!ch.over_limit && !ch.over_work);
    /* 关节独立：无硬限，55W关节不触发行走限功率 */
    for (int i = 0; i < 2; ++i) joints[i].speed_radps = 30.0f; /* 30W each →60W */
    lns_power_eval_chassis(&m, wheels, tracks, joints, &cm, &jm, 1000000u, &ch, &jt);
    CHECK(fabsf(jt.estimated_w - 60.0f) < 1e-3f);
    CHECK_MSG(fabsf(ch.estimated_w - 35.0f) < 1e-3f && fabsf(ch.scale - 1.0f) < 1e-6f,
              "ch unused joint: %g/%g", ch.estimated_w, ch.scale);
    /* 行走自身52W（四轮10W each+履带6W each+静耗3W）必须限功率 */
    for (int i = 0; i < 4; ++i) { wheels[i].current_raw = 2000.0f; wheels[i].rpm = 5000.0f; } /* 10W each →40 */
    tracks[0].torque_nm = 1.5f; tracks[1].torque_nm = 1.5f; /* 9W each => total61 exceeds */
    lns_power_eval_chassis(&m, wheels, tracks, joints, &cm, &jm, 1000000u, &ch, &jt);
    CHECK_MSG(ch.estimated_w > 50.0f && ch.over_limit && ch.scale < 1.0f && ch.limited_w <= 40.5f,
              "ch over: est=%g scale=%g lim=%g", ch.estimated_w, ch.scale, ch.limited_w);
    /* 实测行走 52W 即使模型较低也超50硬限 */
    LnsWheelPowerInput wheels20[4] = {0};
    for (int i = 0; i < 4; ++i) { wheels20[i].current_raw = 1000.0f; wheels20[i].rpm = 5000.0f; }
    tracks[0].torque_nm = 1.0f; tracks[1].torque_nm = 1.0f;
    cm.measured_valid = true; cm.fresh = true; cm.stamp_us = 1000000u; cm.power_w = 52.0f;
    cm.voltage_v = 24.0f; cm.current_a = 52.0f / 24.0f;
    lns_power_eval_chassis(&m, wheels20, tracks, joints, &cm, &jm, 1000000u, &ch, &jt);
    CHECK(ch.over_limit && ch.scale == 0.0f);
    /* U=0,I=0,P=52 不一致：不能作为有效实测 */
    LnsPowerSample2 bad = cm; bad.voltage_v = 0.0f; bad.current_a = 0.0f;
    lns_power_eval_chassis(&m, wheels20, tracks, joints, &bad, &jm, 1000000u, &ch, &jt);
    CHECK(!ch.measured_valid);
    /* 实测行走过期不使模型失效/不影响关节 */
    cm.stamp_us = 500000u;
    lns_power_eval_chassis(&m, wheels20, tracks, joints, &cm, &jm, 1000000u, &ch, &jt);
    CHECK(!ch.measured_valid && ch.model_valid && jt.model_valid);
    /* 零速高力矩非零损耗（a_d>0） */
    m.a_j = 0.05f; m.idle_joint_w = 1.0f;
    joints[0].torque_nm = 6.0f; joints[0].speed_radps = 0.0f;
    joints[1].torque_nm = -6.0f; joints[1].speed_radps = 0.0f;
    lns_power_eval_chassis(&m, wheels20, tracks, joints, &cm, &jm, 1000000u, &ch, &jt);
    CHECK_MSG(jt.estimated_w > 1.0f && jt.A > 0.0f, "zero-speed torque loss: %g", jt.estimated_w);
    /* TASK-015：速度损耗固定项、线性缩放/零需求、固定项超预算、NaN输入 */
    CHECK_MSG(fabsf(lns_power_scale(3.0f, 0.0f, 58.0f, 37.0f) - 37.0f / 58.0f) < 1e-5f, "linear scale");
    CHECK(fabsf(lns_power_scale(3.0f, 0.0f, 0.0f, 10.0f) - 1.0f) < 1e-6f);
    CHECK(lns_power_scale(3.0f, 0.0f, 58.0f, 0.0f) == 0.0f);
    {
        LnsPowerModel mc = m; /* 标定模型：只有速度损耗 c_w=0.6，四轮v=5 → 固定60W+静耗3W */
        mc.idle_chassis_w = 3.0f; mc.b_w = 0.0f; mc.a_w = 0.0f; mc.c_w = 0.6f;
        mc.b_d = 0.0f; mc.a_d = 0.0f; mc.c_d = 0.0f;
        LnsDmPowerInput zero_tr[2] = {0};
        LnsDmPowerInput zero_jt[2] = {0};
        LnsPowerSample2 none2 = {0};
        lns_power_eval_chassis(&mc, wheels20, zero_tr, zero_jt, &none2, &none2, 1000000u, &ch, &jt);
        CHECK_MSG(fabsf(ch.fixed_w - 63.0f) < 1e-3f, "fixed=%g", ch.fixed_w);
        CHECK_MSG(fabsf(ch.A) < 1e-6f, "A=%g", ch.A);
        CHECK_MSG(ch.scale == 0.0f && ch.over_work && fabsf(ch.limited_w - 63.0f) < 1e-3f,
                  "fixed over: scale=%g lim=%g", ch.scale, ch.limited_w);
    }
    {
        LnsWheelPowerInput nanw[4] = {0};
        for (int i = 0; i < 4; ++i) { nanw[i].current_raw = 1000.0f; nanw[i].rpm = NAN; }
        lns_power_eval_chassis(&m, nanw, tracks, joints, &cm, &jm, 1000000u, &ch, &jt);
        CHECK(!ch.model_valid);
    }
    /* 未标定且实测缺失：模型无效且行走不允许新增请求 */
    LnsPowerModel mu = {0};
    LnsPowerSample2 none = {0};
    lns_power_eval_chassis(&mu, wheels20, tracks, joints, &none, &none, 1000000u, &ch, &jt);
    CHECK(!ch.model_valid && !ch.measured_valid && ch.scale == 0.0f && ch.limited_w == 0.0f);
    CHECK(!jt.model_valid && !jt.measured_valid && jt.estimated_w == 0.0f);
    /* TASK-016：分域独立性/无效模型不产NaN/UIP严格一致/裁判限额缩放 */
    {
        LnsPowerModel md = m; md.calibrated_chassis = true; md.calibrated_joint = true;
        md.b_w = 1; md.a_w = 0; md.c_w = 0; md.b_d = 1; md.a_d = 0; md.c_d = 0;
        md.b_j = 1; md.a_j = 0; md.c_j = 0; md.idle_chassis_w = 3; md.idle_joint_w = 0;
        md.work_w = 40; md.limit_w = 50; md.referee_limit_w = 0;
        LnsWheelPowerInput wok[4] = {0}; for (int i=0;i<4;i++){wok[i].current_raw=1000;wok[i].rpm=5000;}
        LnsDmPowerInput tr0[2] = {0}, jt0[2] = {0};
        for (int i = 0; i < 2; ++i) {
            tr0[i].torque_nm = 1.0f; tr0[i].speed_radps = 6.0f;
            jt0[i].torque_nm = 1.0f; jt0[i].speed_radps = 15.0f;
        }
        LnsPowerSample2 no={0}; LnsPowerDomainResult a,b;
        LnsWheelPowerInput wnan[4]; for (int i=0;i<4;i++){wnan[i].current_raw=1000;wnan[i].rpm=NAN;}
        lns_power_eval_chassis(&md, wnan, tr0, jt0, &no, &no, 1000000u, &a, &b);
        CHECK(!a.model_valid && b.model_valid);
        LnsPowerModel mj = md; mj.idle_joint_w = NAN;
        lns_power_eval_chassis(&mj, wok, tr0, jt0, &no, &no, 1000000u, &a, &b);
        CHECK(a.model_valid && !b.model_valid);
        /* 模型无效但有效实测45W：实测反馈模式、无NaN */
        LnsPowerModel mi = md; mi.calibrated_chassis = false;
        LnsPowerSample2 cm45 = {.measured_valid=true,.fresh=true,.stamp_us=1000000u,.voltage_v=24,.current_a=45.0f/24.0f,.power_w=45.0f};
        lns_power_eval_chassis(&mi, wok, tr0, jt0, &cm45, &no, 1000000u, &a, &b);
        CHECK(!a.model_valid && a.measured_valid && a.measured_only);
        CHECK(isfinite(a.scale) && isfinite(a.limited_w) && !a.limited_model_valid && a.over_work);
        /* U*I=52 与功率字段42不一致 → 实测无效 */
        LnsPowerSample2 cmbad = {.measured_valid=true,.fresh=true,.stamp_us=1000000u,.voltage_v=24,.current_a=52.0f/24.0f,.power_w=42.0f};
        lns_power_eval_chassis(&md, wok, tr0, jt0, &cmbad, &no, 1000000u, &a, &b);
        CHECK(!a.measured_valid);
        /* 裁判限额35W：work缩放为28、lower=32.2 */
        LnsPowerModel mr = md; mr.referee_limit_w = 35.0f;
        /* 直接检查阈值缩放：低需求 */
        LnsWheelPowerInput wl[4] = {0}; for (int i=0;i<4;i++){wl[i].current_raw=100;wl[i].rpm=5000;} /* 0.5W*4=2 */
        lns_power_eval_chassis(&mr, wl, tr0, jt0, &no, &no, 1000000u, &a, &b);
        CHECK_MSG(fabsf(a.work_w_eff-28.0f)<1e-3f && fabsf(a.limit_w_eff-35.0f)<1e-3f && fabsf(a.lower_w_eff-32.2f)<1e-3f,
                  "ref thresholds %g/%g/%g", a.work_w_eff, a.lower_w_eff, a.limit_w_eff);
    }
    /* TASK-016：真实反馈轴状态参与域有效性 */
    {
        LnsPowerModel ms = mu; ms.calibrated_chassis = true; ms.calibrated_joint = true;
        ms.idle_chassis_w = 3; ms.b_w = 1; ms.b_d = 1; ms.b_j = 1;
        ms.work_w = 40; ms.limit_w = 50;
        LnsWheelPowerInput ws[4]; LnsDmPowerInput trs[2], jts[2];
        for (int i=0;i<4;i++) { ws[i] = (LnsWheelPowerInput){1000,5000,true,true,false,true,1000000u}; }
        for (int i=0;i<2;i++) { trs[i] = (LnsDmPowerInput){1,6,true,true,false,true,1000000u};
                                 jts[i] = (LnsDmPowerInput){1,15,true,true,false,true,1000000u}; }
        ws[1].fault = true;
        lns_power_eval_chassis(&ms, ws, trs, jts, &none, &none, 1000000u, &ch, &jt);
        CHECK(!ch.model_valid && jt.model_valid);
        ws[1].fault = false; jts[0].stamp_us = 900000u; /* 过期100ms */
        lns_power_eval_chassis(&ms, ws, trs, jts, &none, &none, 1000000u, &ch, &jt);
        CHECK(ch.model_valid && !jt.model_valid);
        printf("ok task016 per-axis feedback status gates own domain\n");
    }
    /* TASK-017：有符号回馈、确认失能轴、上限夹紧50、测量冲突禁推进 */
    {
        LnsPowerModel mb = m; mb.b_j = 1; mb.a_j = 0; mb.c_j = 0;
        LnsDmPowerInput trb[2] = {0}, jtb[2] = {0};
        for (int i=0;i<2;i++){ trb[i]=(LnsDmPowerInput){1,6,true,true,false,true,1000000u};
                               jtb[i]=(LnsDmPowerInput){1,15,true,true,false,true,1000000u}; }
        LnsWheelPowerInput wb[4]; for (int i=0;i<4;i++) wb[i]=(LnsWheelPowerInput){1000,5000,true,true,false,true,1000000u};
        /* 单腿诊断另一轴确认失能（enabled=false 但反馈有效）不应使活动域失效 */
        jtb[1].enabled = false; jtb[1].stamp_us = 0;
        LnsPowerSample2 noneb = {0}; LnsPowerDomainResult rb, rj;
        lns_power_eval_chassis(&mb, wb, trb, jtb, &noneb, &noneb, 1000000u, &rb, &rj);
        CHECK(rj.model_valid);
        /* 负功率保留符号，正耗电为0，预算不给回馈额度 */
        LnsPowerSample2 reg = {.measured_valid=true,.fresh=true,.stamp_us=1000000u,.voltage_v=24,.current_a=-20.0f/24.0f,.power_w=-20.0f};
        LnsWheelPowerInput wz[4] = {0};
        for (int i=0;i<4;i++) wz[i]=(LnsWheelPowerInput){1000,5000,true,true,false,true,1000000u};
        lns_power_eval_chassis(&mb, wz, trb, jtb, &reg, &noneb, 1000000u, &rb, &rj);
        CHECK(rb.measured_valid && rb.measured_signed_w == -20.0f && rb.measured_w == 0.0f && rb.measured_reg_max_w == 20.0f);
        /* 配置上限60夹紧到50，工作40 */
        LnsPowerModel m60 = mb; m60.limit_w = 60.0f; m60.work_w = 48.0f;
        lns_power_eval_chassis(&m60, wz, trb, jtb, &noneb, &noneb, 1000000u, &rb, &rj);
        CHECK(fabsf(rb.limit_w_eff - 50.0f) < 1e-3f && fabsf(rb.work_w_eff - 40.0f) < 1e-3f);
        /* 已接入测量源但UIP冲突：禁止新增推进 */
        LnsPowerSample2 cmconf = {.measured_valid=true,.fresh=true,.stamp_us=1000000u,.voltage_v=24,.current_a=52.0f/24.0f,.power_w=42.0f};
        lns_power_eval_chassis(&mb, wz, trb, jtb, &cmconf, &noneb, 1000000u, &rb, &rj);
        CHECK(rb.measurement_conflict && rb.scale == 0.0f && rb.limited_w == 0.0f && rb.over_limit);
        printf("ok task017 signed/disabled-axis/limit50/measurement-conflict boundaries\n");
    }
    printf("ok task014 six-axis 50W chassis & isolated joint power regression\n");
}

/* TASK-020：MC02 五速度档（含0.6）+ config v2 + CAN3 错总线/旧应答拒绝 */
static void scenario_task020_speed_can3(void)
{
    CHECK(fabsf(lns_speed_limit(0u) - 0.5f) < 1e-6f);
    CHECK(fabsf(lns_speed_limit(1u) - 1.0f) < 1e-6f);
    CHECK(fabsf(lns_speed_limit(2u) - 1.5f) < 1e-6f);
    CHECK(fabsf(lns_speed_limit(3u) - 0.3f) < 1e-6f);
    CHECK(fabsf(lns_speed_limit(4u) - 0.6f) < 1e-6f);
    CHECK(LNS_SPEED_TIERS == 5u);
    LnsKeyboard k; LnsRadioIn r; lns_keyboard_init(&k);
    #define KW2(seq,arm,keys) (((uint32_t)(seq)<<24)|(1u<<12)|((arm)?LNS_YK_ARM:0u)|(uint32_t)(keys))
    /* 失能配置 0.6 rad/s (tier4)、gear4、收腿、平滑 */
    uint32_t cfg = lns_keyboard_config_ex(4, 4, 0, 0, 1, 1);
    CHECK((cfg >> 24) == LNS_DAP_CONFIG_VERSION);
    lns_keyboard_sample(&k, KW2(1,0,0), cfg, 100, &r);
    CHECK(r.valid && r.speed_tier == 4u && r.gear_idx == 4u && r.dir_retract == 1u && r.smooth == 1u);
    /* T 解锁锁存后改变速度档拒绝 */
    lns_keyboard_sample(&k, KW2(2,1,0), cfg, 116, &r);
    CHECK(r.valid && r.enabled && r.speed_tier == 4u);
    lns_keyboard_sample(&k, KW2(3,1,0), lns_keyboard_config_ex(4, 0, 0, 0, 1, 1), 132, &r);
    CHECK(!r.valid);
    lns_keyboard_init(&k);
    /* 旧 v1 无版本配置字拒绝；非法速度5拒绝 */
    uint32_t old_v1 = (4u & 7u) | ((3u & 3u) << 3) | (1u << 12);
    lns_keyboard_sample(&k, KW2(1,0,0), old_v1, 200, &r);
    CHECK(!r.valid);
    uint32_t bad_speed = (lns_keyboard_config_ex(4, 0, 0, 0, 1, 1) & ~(7u << 3)) | (5u << 3);
    lns_keyboard_sample(&k, KW2(2,0,0), bad_speed, 216, &r);
    CHECK(!r.valid);
    #undef KW2

    /* lns_link 仅接受 CAN3(LNS_BUS=3)、Master0、当前设备/寄存器、提交后到达的读参应答 */
    LnsLink l; lns_link_init(&l); LnsFeedback fb; memset(&fb, 0, sizeof fb);
    l.phase = LNS_LINK_RX; l.index = 0; l.plan.batch_kind = LNS_BK_REG; l.plan.count = 1;
    l.plan.frame[0] = (LnsPlanFrame){.kind=LNS_FK_REG_READ,.device=LNS_ID_LEFT,.rid=8,.id=0x7ff,.dlc=4,
                                     .expect=0,.data={LNS_ID_LEFT,0,0x33,8,0,0,0,0}};
    l.start_us = 0; l.submitted_us = 1000;
    LnsFrame fr; memset(&fr, 0, sizeof fr);
    fr.id = LNS_MASTER_ID; fr.dlc = 8; fr.data[0] = LNS_ID_LEFT; fr.data[1] = 0; fr.data[2] = 0x33; fr.data[3] = 8;
    fr.data[4] = 0x34; fr.data[5] = 0x12;
    fr.bus = 1; CHECK(lns_link_reply(&l, &fb, &fr, 1200) != 0 && l.index == 0); /* 错总线 */
    fr.bus = LNS_BUS; fr.data[0] = LNS_ID_RIGHT; CHECK(lns_link_reply(&l, &fb, &fr, 1200) != 0 && l.index == 0);
    fr.data[0] = LNS_ID_LEFT; fr.data[3] = 9; CHECK(lns_link_reply(&l, &fb, &fr, 1200) != 0 && l.index == 0);
    fr.data[3] = 8; CHECK(lns_link_reply(&l, &fb, &fr, 999) != 0 && l.index == 0); /* 旧时标 */
    CHECK(lns_link_reply(&l, &fb, &fr, 1200) == 0 &&
          l.reg_valid_mask == (1u << (LNS_ID_LEFT - 1u)) &&
          l.reg_value[LNS_ID_LEFT - 1u] == 0x1234u);
    /* TASK-021 最终编号：左4右3、左履带2右履带1；物理左右与旧方向映射不变 */
    CHECK(LNS_ID_LEFT == 4u && LNS_ID_RIGHT == 3u);
    CHECK(LNS_TRACK_ID_LEFT == 2u && LNS_TRACK_ID_RIGHT == 1u);
    CHECK(LNS_SIGN_LEFT > 0.0f && LNS_SIGN_RIGHT < 0.0f);
    printf("ok task020 five speed tiers/v2 config/CAN3 bus & timestamp match\n");
}


/* TASK-025：软件过温故障统一 80°C（保留 55°C 预警/降额），覆盖 79/80°C 边界、双字段、双侧、运动/预检与轮温 */
static void scenario_temp80_boundary(void)
{
    /* 79°C 不触发 80°C 过温故障：运动中双关节 MOS/转子 79 仅进入原 55°C 预警冻结，
     * 不锁存 TEMP_STOP；降回 30°C 后可恢复并正常完成 */
    {
        Bench b;
        bench_init(&b, LNS_SITE_REQUIRED, 4, 0, 0, 0);
        b.load[0] = b.load[1] = 5.8f;
        arm_to_wait(&b);
        set_space(&b, true);
        CHECK(wait_stage(&b, LNS_STAGE_EXTEND, 1500));
        for (unsigned i = 0; i < 40; ++i) bench_step(&b);
        for (unsigned i = 0; i < 2; ++i) { b.mos_temp[i] = 79; b.rotor_temp[i] = 79; }
        for (unsigned i = 0; i < 100; ++i) bench_step(&b);
        CHECK(!b.ctrl.fault_latched && b.ctrl.d.first_fault != LNS_RSN_TEMP_STOP);
        CHECK(b.ctrl.temp_warn[0] && b.ctrl.temp_warn[1]);
        for (unsigned i = 0; i < 2; ++i) { b.mos_temp[i] = 30; b.rotor_temp[i] = 30; }
        const bool fin = run_until_final(&b, 8000, NULL, NULL, NULL, NULL, NULL);
        CHECK_MSG(fin, "temp79 recover cycle: stage=%s reason=%s",
                  lns_stage_name(b.ctrl.stage), lns_reason_name(b.ctrl.d.first_fault));
        check_final(&b, true, LNS_OK, "temp79-no-over-TEMP-recover");
    }
    /* 履带 79°C 预检（<80）：允许进入 WAIT_RUN，不报 POLL */
    {
        Bench b;
        bench_init(&b, LNS_SITE_REQUIRED, 4, 0, 0, 0);
        b.track_mos_temp[0] = 79; b.track_rotor_temp[1] = 79;
        arm_to_wait(&b);
        CHECK(b.ctrl.d.first_fault == LNS_OK);
    }
    /* 80°C MOS 左关节运动中 -> TEMP_STOP，仅左轴故障位 */
    {
        Bench b;
        bench_init(&b, LNS_SITE_REQUIRED, 4, 0, 0, 0);
        b.load[0] = b.load[1] = 5.8f;
        arm_to_wait(&b);
        set_space(&b, true);
        CHECK(wait_stage(&b, LNS_STAGE_EXTEND, 1500));
        for (unsigned i = 0; i < 40; ++i) bench_step(&b);
        b.mos_temp[0] = 80;
        const bool fin = run_until_final(&b, 3000, NULL, NULL, NULL, NULL, NULL);
        CHECK_MSG(fin, "temp80 mos-left: stage=%s reason=%s",
                  lns_stage_name(b.ctrl.stage), lns_reason_name(b.ctrl.d.first_fault));
        check_final(&b, false, LNS_RSN_TEMP_STOP, "temp80-mos-left");
        CHECK(b.ctrl.d.fault_side == 1u && b.ctrl.fault_latched);
    }
    /* 80°C 转子右关节运动中 -> TEMP_STOP，右轴故障位 */
    {
        Bench b;
        bench_init(&b, LNS_SITE_REQUIRED, 4, 0, 0, 0);
        b.load[0] = b.load[1] = 5.8f;
        arm_to_wait(&b);
        set_space(&b, true);
        CHECK(wait_stage(&b, LNS_STAGE_EXTEND, 1500));
        for (unsigned i = 0; i < 40; ++i) bench_step(&b);
        b.rotor_temp[1] = 80;
        const bool fin = run_until_final(&b, 3000, NULL, NULL, NULL, NULL, NULL);
        CHECK_MSG(fin, "temp80 rotor-right: stage=%s reason=%s",
                  lns_stage_name(b.ctrl.stage), lns_reason_name(b.ctrl.d.first_fault));
        check_final(&b, false, LNS_RSN_TEMP_STOP, "temp80-rotor-right");
        CHECK(b.ctrl.d.fault_side == 2u && b.ctrl.fault_latched);
    }
    /* 80°C 关节预检：不发使能、故障锁存 */
    {
        Bench b;
        bench_init(&b, LNS_SITE_REQUIRED, 4, 0, 0, 0);
        b.rotor_temp[0] = 80;
        for (unsigned i = 0; i < 4; ++i) bench_step(&b);
        set_t(&b, true);
        for (unsigned i = 0; i < 120; ++i) bench_step(&b);
        CHECK(b.enable_sent[0] == 0 && b.enable_sent[1] == 0);
        CHECK_MSG(b.ctrl.d.first_fault == LNS_RSN_POLL,
                  "preflight leg temp80: reason=%s stage=%s",
                  lns_reason_name(b.ctrl.d.first_fault), lns_stage_name(b.ctrl.stage));
        printf("ok temp80 preflight leg poll reject (reason=%s)\n", lns_reason_name(b.ctrl.d.first_fault));
    }
    /* 80°C 履带预检：不发使能、故障锁存 */
    {
        Bench b;
        bench_init(&b, LNS_SITE_REQUIRED, 4, 0, 0, 0);
        b.track_mos_temp[1] = 80;
        for (unsigned i = 0; i < 4; ++i) bench_step(&b);
        set_t(&b, true);
        for (unsigned i = 0; i < 120; ++i) bench_step(&b);
        CHECK(b.enable_sent[0] == 0 && b.enable_sent[1] == 0);
        CHECK_MSG(b.ctrl.d.first_fault == LNS_RSN_POLL,
                  "preflight track temp80: reason=%s stage=%s",
                  lns_reason_name(b.ctrl.d.first_fault), lns_stage_name(b.ctrl.stage));
        printf("ok temp80 preflight track poll reject (reason=%s)\n", lns_reason_name(b.ctrl.d.first_fault));
    }
    /* 四轮 C620 温度 79/80：79 正常、80 轮组故障、0 无效仍故障 */
    {
        LnsFeedback fb; LnsFrame f;
        memset(&fb, 0, sizeof fb); memset(&f, 0, sizeof f);
        f.bus = LNS_BUS; f.id = LNS_WHEEL_FEEDBACK_BASE; f.dlc = 8;
        f.data[6] = 79;
        lns_decode_wheel(&fb, &f, 100u);
        CHECK(fb.wheel[0].valid && !fb.wheel[0].fault && fb.wheel_trip == 0u);
        memset(&fb, 0, sizeof fb); f.data[6] = 80;
        lns_decode_wheel(&fb, &f, 200u);
        CHECK(fb.wheel[0].fault && (fb.wheel_trip & 1u));
        memset(&fb, 0, sizeof fb); f.data[6] = 0;
        lns_decode_wheel(&fb, &f, 300u);
        CHECK(fb.wheel[0].fault && (fb.wheel_trip & 1u));
    }
    printf("ok temp80 boundary: 79 normal / 80 fault (joint MOS+rotor both sides, track, wheel)\n");
}

int main(void)
{
    scenario_normal_dual();
    scenario_single_unloaded();
    scenario_power_budget();
    scenario_pause_and_loader();
    scenario_faults();
    scenario_plan_and_keyboard();
    scenario_stall_sync_and_stop_pose();
    scenario_dual_retract();
    scenario_task006();
    scenario_smooth_and_power_loss();
    scenario_log_long();
    scenario_power_domains();
    scenario_task020_speed_can3();
    scenario_temp80_boundary();
    printf("all LNS host tests passed\n");
    return 0;
}
