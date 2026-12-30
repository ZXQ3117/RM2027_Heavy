#include "lp_core.h"
#include "mh_core.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static int fails = 0;
#define CHECK(c) do { if (!(c)) { fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); fails++; } } while (0)

static uint32_t now_us;
static uint16_t wang[4];
static uint8_t wtemp[4];

static void wheel_feed(MhCore *m, uint32_t t)
{
    for (unsigned i = 0; i < 4; ++i)
        mh_feedback(m, (uint8_t)i, wang[i], 0, 0, wtemp[i], t, t);
}
static void wheel_init(MhCore *m)
{
    mh_init(m);
    m->wheel_mask = 0x03u; /* 前两轮主动，后两轮零推进被动随动 */
    m->ktheta = 15.0f; m->omega_max = 1.0f;
    for (unsigned i = 0; i < 4; ++i) { m->kpv[i] = 2.5f; m->ki[i] = 4.0f; m->kd[i] = 0.015f; }
    m->ff_raw = 300.0f; m->current_limit = 980.0f; m->int_limit = 700.0f;
    m->deadband_in = 2.0f; m->deadband_out = 3.0f;
    for (unsigned i = 0; i < 4; ++i) { wang[i] = (uint16_t)(1000 + i * 100); wtemp[i] = 25; }
    now_us = 100000u;
    wheel_feed(m, now_us);
}

/* 理想关节单元：实际位置跟随 x_ref；可注入卡滞/不同步/温度 */
static void feed_legs(LpCore *c, float scale0, float scale1, uint8_t st0, uint8_t st1,
                      uint8_t tm0, uint8_t tm1, uint8_t tr0, uint8_t tr1, uint32_t now)
{
    const float xs[2] = {c->x_ref * scale0, c->x_ref * scale1};
    for (unsigned i = 0; i < LP_AXES; ++i) {
        const float x = xs[i];
        const float vel = (i == 0 ? scale0 : scale1) * c->v_ref;
        lp_feedback(c, (uint8_t)i, lp_x_to_raw((uint8_t)i, x), vel,
                    c->torque_cmd[i], i == 0 ? st0 : st1, i == 0 ? tm0 : tm1,
                    i == 0 ? tr0 : tr1, now, now);
    }
}

static void enter_run(LpCore *c, uint8_t gear, float limit, uint32_t *now)
{
    for (unsigned i = 0; i < LP_AXES; ++i)
        lp_feedback(c, (uint8_t)i, lp_x_to_raw((uint8_t)i, -0.06f), 0.0f, 0.0f, 0, 30, 31, *now, *now);
    CHECK(lp_start(c, gear, limit, *now));
    *now += 1000;
    lp_feedback(c, 0, lp_x_to_raw(0, -0.06f), 0, 0, 0, 30, 31, *now, *now);
    lp_feedback(c, 1, lp_x_to_raw(1, -0.06f), 0, 0, 0, 30, 31, *now, *now);
    lp_tick(c, *now);
    CHECK(c->state == LP_ST_ENABLE);
    *now += 20000;
    lp_on_enabled(c, *now);
    CHECK(c->state == LP_ST_PRELOAD);
    lp_tick(c, *now);
}

/* 从当前状态推进到 DONE/FAULT；简单理想跟随 */
static void run_ideal(LpCore *c, uint8_t *phases_seen, uint32_t *now, unsigned max_ms)
{
    for (unsigned k = 0; k < max_ms && c->state != LP_ST_DONE && c->state != LP_ST_FAULT; ++k) {
        *now += 1000u;
        if (c->state == LP_ST_DISABLING && c->disable_sent_mask != 3u)
            lp_set_disable_sent(c, 3u, *now);
        const uint8_t st = (c->state == LP_ST_DISABLING) ? 0u : 1u;
        feed_legs(c, 1.0f, 1.0f, st, st, 30, 30, 31, 31, *now);
        lp_tick(c, *now);
        phases_seen[c->state] = 1;
        if (c->state == LP_ST_DISABLING) {
            /* 失能帧发送后需新鲜状态0应答确认 */
            *now += 1000u;
            feed_legs(c, 1.0f, 1.0f, 0, 0, 30, 30, 31, 31, *now);
            lp_tick(c, *now);
        }
    }
}

static void test_conversion(void)
{
    CHECK(fabsf(lp_gear_deg(0) - 1.0f) < 1e-6f);
    CHECK(fabsf(lp_gear_deg(4) - 15.0f) < 1e-6f);
    CHECK(fabsf(lp_gear_deg(5) - 20.0f) < 1e-6f);
    CHECK(fabsf(lp_gear_deg(6) - 30.0f) < 1e-6f);
    CHECK(fabsf(lp_gear_deg(7) - 40.0f) < 1e-6f);
    CHECK(lp_gear_deg(8) == 0.0f);
    CHECK(fabsf(lp_raw_to_x(0, 34196)) < 1e-4f);
    CHECK(fabsf(lp_raw_to_x(1, 29946)) < 1e-4f);
    CHECK(fabsf(lp_raw_to_x(0, 34242) - LP_DEG2RAD) < 5e-4f);
    CHECK(fabsf(lp_raw_to_x(1, 29900) - LP_DEG2RAD) < 5e-4f);
    CHECK(fabsf(lp_raw_to_x(0, 34333) - 3.0f * LP_DEG2RAD) < 8e-4f);
    CHECK(lp_x_to_raw(0, 0.0f) == 34196u);
    CHECK(lp_x_to_raw(1, 0.0f) == 29946u);
    CHECK(lp_x_to_raw(0, lp_raw_to_x(0, 34100)) == 34100u);
    CHECK(lp_x_to_raw(1, lp_raw_to_x(1, 30000)) == 30000u);
    /* 拟合前馈：0°/10°/20°/30°/40° 代表值与截断 */
    CHECK(fabsf(lp_feedforward_nm(0, false, 0.0f) - 15.7974f) < 0.01f);
    CHECK(fabsf(lp_feedforward_nm(1, false, 0.0f) - 5.8463f) < 0.01f);
    CHECK(fabsf(lp_feedforward_nm(0, false, 20.0f * LP_DEG2RAD) - 12.41f) < 0.03f);
    CHECK(fabsf(lp_feedforward_nm(1, false, 20.0f * LP_DEG2RAD) - 1.20f) < 0.03f);
    CHECK(fabsf(lp_feedforward_nm(0, true, 20.0f * LP_DEG2RAD) - 6.98f) < 0.03f);
    CHECK(fabsf(lp_feedforward_nm(1, true, 20.0f * LP_DEG2RAD) - (-0.87f)) < 0.03f);
    CHECK(fabsf(lp_feedforward_nm(0, false, -0.1f) - lp_feedforward_nm(0, false, 0.0f)) < 1e-6f);
    CHECK(fabsf(lp_feedforward_nm(0, false, 1.0f) - lp_feedforward_nm(0, false, 40.0f * LP_DEG2RAD)) < 1e-6f);
    /* 外部力矩量化：12位t_ff，量化后不超设定限幅 */
    CHECK(fabsf(lp_quantize_torque_nm(0.0f)) < 0.01f);
    CHECK(fabsf(lp_quantize_torque_nm(8.5f) - 8.5f) < 0.02f);
    CHECK(lp_quantize_torque_nm(28.0f) <= 28.0f);
}

static void test_normal_cycle(void)
{
    LpCore c; lp_init(&c);
    CHECK(c.state == LP_ST_IDLE);
    CHECK(c.torque_cmd[0] == 0.0f && c.torque_cmd[1] == 0.0f); /* 启动默认无运动 */
    uint32_t now = 1000000u;
    enter_run(&c, 0, 8.5f, &now);
    uint8_t seen[16] = {0};
    run_ideal(&c, seen, &now, 12000);
    CHECK(c.state == LP_ST_DONE);
    CHECK(c.end_reason == LP_END_COMPLETED);
    CHECK(c.fault == LP_FAULT_NONE);
    CHECK(seen[LP_ST_PRELOAD] && seen[LP_ST_HOME] && seen[LP_ST_EXTEND] && seen[LP_ST_HOLD] &&
          seen[LP_ST_LOWER] && seen[LP_ST_UNLOAD] && seen[LP_ST_DISABLING]);
    CHECK(fabsf(c.x_peak[0] - c.x_target_rad) < 0.02f);
    for (unsigned i = 0; i < LP_AXES; ++i) {
        CHECK(fabsf(c.end_error_rad[i]) <= LP_SETTLE_POS_RAD + 1e-4f);
        CHECK(fabsf(c.torque_cmd[i]) < 0.01f);
    }
    /* 结束后重复/非法档拒绝或允许规则 */
    CHECK(!lp_start(&c, 9, 8.5f, now));
    CHECK(!lp_start(&c, 0, 0.2f, now));
    CHECK(!lp_start(&c, 0, 30.0f, now));
    CHECK(c.torque_cmd[0] == 0.0f && c.torque_cmd[1] == 0.0f);
}

static void test_gear_targets(void)
{
    const float expect_deg[8] = {1, 3, 5, 10, 15, 20, 30, 40};
    for (unsigned g = 0; g < 8; ++g) {
        LpCore c; lp_init(&c);
        uint32_t now = 2000000u;
        enter_run(&c, (uint8_t)g, 8.5f, &now);
        uint8_t seen[16] = {0};
        run_ideal(&c, seen, &now, 16000);
        CHECK(c.state == LP_ST_DONE && c.end_reason == LP_END_COMPLETED);
        CHECK(fabsf(c.x_target_rad - expect_deg[g] * LP_DEG2RAD) < 1e-6f);
        CHECK(c.x_peak[0] <= expect_deg[g] * LP_DEG2RAD + 1e-3f);
        CHECK(fabsf(c.end_error_rad[0]) <= LP_SETTLE_POS_RAD + 1e-4f);
    }
}

static void test_sync_and_limits(void)
{
    /* 2° 不同步 -> 停止推进并受控回落，end_reason=SYNC，不锁存故障 */
    {
        LpCore c; lp_init(&c);
        uint32_t now = 3000000u;
        enter_run(&c, 0, 8.5f, &now);
        /* 先到 EXTEND */
        for (int k = 0; k < 4000 && c.state != LP_ST_EXTEND; ++k) {
            now += 1000; feed_legs(&c, 1, 1, 1, 1, 30, 30, 31, 31, now); lp_tick(&c, now);
        }
        CHECK(c.state == LP_ST_EXTEND);
        /* 右腿落后 2.2° */
        now += 1000;
        lp_feedback(&c, 0, lp_x_to_raw(0, c.x_ref + 2.2f * LP_DEG2RAD), c.v_ref, 0, 1, 30, 31, now, now);
        lp_feedback(&c, 1, lp_x_to_raw(1, c.x_ref), 0, 0, 1, 30, 31, now, now);
        lp_tick(&c, now);
        CHECK(c.state == LP_ST_LOWER && c.end_reason == LP_END_SYNC);
        CHECK(c.fault == LP_FAULT_NONE);
    }
    /* 3° 不同步 -> SKEW 故障锁存 */
    {
        LpCore c; lp_init(&c);
        uint32_t now = 4000000u;
        enter_run(&c, 0, 8.5f, &now);
        for (int k = 0; k < 4000 && c.state != LP_ST_EXTEND; ++k) {
            now += 1000; feed_legs(&c, 1, 1, 1, 1, 30, 30, 31, 31, now); lp_tick(&c, now);
        }
        CHECK(c.state == LP_ST_EXTEND);
        now += 1000;
        lp_feedback(&c, 0, lp_x_to_raw(0, c.x_ref + 3.1f * LP_DEG2RAD), c.v_ref, 0, 1, 30, 31, now, now);
        lp_feedback(&c, 1, lp_x_to_raw(1, c.x_ref), 0, 0, 1, 30, 31, now, now);
        lp_tick(&c, now);
        CHECK(c.state == LP_ST_FAULT && c.fault == LP_FAULT_SKEW);
        CHECK(c.torque_cmd[0] == 0 && c.torque_cmd[1] == 0);
        CHECK(lp_reset_fault(&c, now + 1000) && c.state == LP_ST_IDLE);
    }
    /* 实际位置越软窗 -> LIMIT */
    {
        LpCore c; lp_init(&c);
        uint32_t now = 5000000u;
        enter_run(&c, 0, 8.5f, &now);
        now += 1000;
        lp_feedback(&c, 0, lp_x_to_raw(0, LP_X_MAX_RAD + 0.01f), 0, 0, 1, 30, 31, now, now);
        lp_feedback(&c, 1, lp_x_to_raw(1, c.x_ref), 0, 0, 1, 30, 31, now, now);
        lp_tick(&c, now);
        CHECK(c.state == LP_ST_FAULT && c.fault == LP_FAULT_LIMIT);
    }
}

static void test_temperature_boundary(void)
{
    /* 79°C MOS/转子(双侧)不故障，80°C 故障并零力矩 */
    const uint8_t temp_hi[2][2] = {{79, 79}, {80, 79}};
    for (unsigned tc = 0; tc < 2; ++tc) {
        LpCore c; lp_init(&c);
        uint32_t now = 6000000u + tc * 100000u;
        enter_run(&c, 0, 8.5f, &now);
        for (int k = 0; k < 4000 && c.state != LP_ST_EXTEND; ++k) {
            now += 1000; feed_legs(&c, 1, 1, 1, 1, 30, 30, 31, 31, now); lp_tick(&c, now);
        }
        CHECK(c.state == LP_ST_EXTEND);
        now += 1000;
        feed_legs(&c, 1, 1, 1, 1, temp_hi[tc][0], 30, temp_hi[tc][1], 31, now);
        lp_tick(&c, now);
        if (tc == 0) CHECK(c.state == LP_ST_EXTEND && c.fault == LP_FAULT_NONE);
        else { CHECK(c.state == LP_ST_FAULT && c.fault == LP_FAULT_TEMP); CHECK(c.torque_cmd[0] == 0 && c.torque_cmd[1] == 0); }
    }
    /* 转子 80（另一侧） */
    {
        LpCore c; lp_init(&c);
        uint32_t now = 7000000u;
        enter_run(&c, 0, 8.5f, &now);
        for (int k = 0; k < 4000 && c.state != LP_ST_EXTEND; ++k) {
            now += 1000; feed_legs(&c, 1, 1, 1, 1, 30, 30, 31, 31, now); lp_tick(&c, now);
        }
        now += 1000;
        feed_legs(&c, 1, 1, 1, 1, 30, 30, 31, 80, now);
        lp_tick(&c, now);
        CHECK(c.state == LP_ST_FAULT && c.fault == LP_FAULT_TEMP);
    }
}

static void test_feedback_and_disable(void)
{
    /* 反馈超时 -> FEEDBACK */
    {
        LpCore c; lp_init(&c);
        uint32_t now = 8000000u;
        enter_run(&c, 0, 8.5f, &now);
        for (int k = 0; k < 4000 && c.state != LP_ST_EXTEND; ++k) {
            now += 1000; feed_legs(&c, 1, 1, 1, 1, 30, 30, 31, 31, now); lp_tick(&c, now);
        }
        CHECK(c.state == LP_ST_EXTEND);
        now += LP_FB_TIMEOUT_US + 1000u;
        lp_tick(&c, now); /* no fresh feedback */
        CHECK(c.state == LP_ST_FAULT && c.fault == LP_FAULT_FEEDBACK);
    }
    /* DISABLING 未收到双侧状态0确认 -> 超时 DISABLE 故障 */
    {
        LpCore c; lp_init(&c);
        uint32_t now = 8500000u;
        enter_run(&c, 0, 8.5f, &now);
        for (unsigned k = 0; k < 12000 && c.state != LP_ST_DISABLING && c.state != LP_ST_FAULT; ++k) {
            now += 1000; feed_legs(&c, 1, 1, 1, 1, 30, 30, 31, 31, now); lp_tick(&c, now);
        }
        CHECK(c.state == LP_ST_DISABLING);
        lp_set_disable_sent(&c, 3, now);
        for (unsigned k = 0; k < 1100 && c.state == LP_ST_DISABLING; ++k) {
            now += 1000; feed_legs(&c, 1, 1, 1, 1, 30, 30, 31, 31, now); /* 一直 status1 未确认 */
            lp_tick(&c, now);
        }
        CHECK(c.state == LP_ST_FAULT && c.fault == LP_FAULT_DISABLE);
    }
}

static void test_noprogress_and_stop(void)
{
    /* 负载上限附近 0.8s 无有效位移 -> 停止推进并开始受控回落 NOPROGRESS */
    {
        LpCore c; lp_init(&c);
        uint32_t now = 9000000u;
        enter_run(&c, 0, 8.5f, &now);
        /* 腿固定不动，使目标前进并饱和 */
        bool ok = false;
        for (unsigned k = 0; k < 4000 && c.state != LP_ST_FAULT && c.state != LP_ST_DONE; ++k) {
            now += 1000;
            lp_feedback(&c, 0, lp_x_to_raw(0, -0.06f), 0, c.torque_cmd[0], 1, 30, 31, now, now);
            lp_feedback(&c, 1, lp_x_to_raw(1, -0.06f), 0, c.torque_cmd[1], 1, 30, 31, now, now);
            lp_tick(&c, now);
            if (c.state == LP_ST_LOWER && c.end_reason == LP_END_NOPROGRESS) { ok = true; break; }
        }
        CHECK(ok);
        (void)ok;
    }
    /* 中途 stop -> LOWER STOPPED；estop -> ESTOP 锁存 */
    {
        LpCore c; lp_init(&c);
        uint32_t now = 9500000u;
        enter_run(&c, 0, 8.5f, &now);
        for (int k = 0; k < 4000 && c.state != LP_ST_EXTEND; ++k) {
            now += 1000; feed_legs(&c, 1, 1, 1, 1, 30, 30, 31, 31, now); lp_tick(&c, now);
        }
        CHECK(c.state == LP_ST_EXTEND);
        now += 1000; feed_legs(&c, 1, 1, 1, 1, 30, 30, 31, 31, now); lp_tick(&c, now);
        lp_request_stop(&c, now);
        CHECK(c.state == LP_ST_LOWER && c.end_reason == LP_END_STOPPED);
        lp_request_estop(&c, now);
        CHECK(c.state == LP_ST_FAULT && c.fault == LP_FAULT_ESTOP);
        CHECK(c.torque_cmd[0] == 0 && c.torque_cmd[1] == 0);
        CHECK(lp_reset_fault(&c, now + 1000) && c.state == LP_ST_IDLE && c.fault == LP_FAULT_NONE);
    }
}

static void test_front_wheel_hold_and_rear_roll(void)
{
    MhCore m; wheel_init(&m);
    CHECK(mh_command(&m, MH_CMD_ARM, 0, 0, 0, 0, now_us) == 0);
    CHECK(mh_command(&m, MH_CMD_HOLD, 0, 0, 0, 0, now_us) == 0 && m.state == MH_ST_HOLD);
    /* 前轮静止，后轮被腿带动滚动：后轮输出必须恒0，前轮保持/输出合理 */
    for (int k = 0; k < 100; ++k) {
        now_us += 4000;
        wang[2] = (uint16_t)((wang[2] + 12) & 8191); /* 左后 */
        wang[3] = (uint16_t)((wang[3] - 12) & 8191); /* 右后 */
        wheel_feed(&m, now_us);
        /* 前轮输出零（无位置误差），后轮仍为0 */
        for (unsigned i = 0; i < 4; ++i) mh_tick(&m, now_us, 0, 0, 0, 0, 0, 0);
    }
    CHECK(m.state == MH_ST_HOLD && m.fault == MH_FAULT_NONE);
    CHECK(m.out_current[2] == 0 && m.out_current[3] == 0);
    CHECK(fabsf(m.w[2].theta_rad) > 0.01f && fabsf(m.w[3].theta_rad) > 0.01f);
    /* 前轮未停稳拒绝捕获 HOLD */
    MhCore m2; wheel_init(&m2);
    CHECK(mh_command(&m2, MH_CMD_ARM, 0, 0, 0, 0, now_us) == 0);
    m2.w[1].omega_radps = 0.2f;
    CHECK(mh_command(&m2, MH_CMD_HOLD, 0, 0, 0, 0, now_us) != 0 && m2.state != MH_ST_HOLD);
}

static void drive_to_lower(LpCore *c, uint32_t *now)
{
    for (unsigned k = 0; k < 12000 && c->state != LP_ST_LOWER && c->state != LP_ST_FAULT; ++k) {
        *now += 1000u;
        const uint8_t st = (c->state == LP_ST_DISABLING) ? 0u : 1u;
        feed_legs(c, 1.0f, 1.0f, st, st, 30, 30, 31, 31, *now);
        lp_tick(c, *now);
    }
}
static void feed_frozen(LpCore *c, float x0, float x1, uint32_t now)
{
    lp_feedback(c, 0, lp_x_to_raw(0, x0), 0.0f, c->torque_cmd[0], 1, 30, 31, now, now);
    lp_feedback(c, 1, lp_x_to_raw(1, x1), 0.0f, c->torque_cmd[1], 1, 30, 31, now, now);
}
static void test_lower_clamp_and_noprog(void)
{
    const float limits[5] = {1.0f, 5.5f, 6.0f, 8.5f, 20.0f};
    for (unsigned li = 0; li < 5u; ++li) {
        LpCore c; lp_init(&c); uint32_t now = 20000000u + li * 10000000u;
        enter_run(&c, 7, limits[li], &now);
        drive_to_lower(&c, &now);
        CHECK(c.state == LP_ST_LOWER);
        const float f0 = c.leg[0].x_rad, f1 = c.leg[1].x_rad;
        for (unsigned k = 0; k < 10u; ++k) { now += 1000u; feed_frozen(&c, f0, f1, now); lp_tick(&c, now); }
        const float min_allowed = -fminf(limits[li], LP_LOWER_REVERSE_MAX_NM);
        CHECK(c.torque_cmd[0] >= min_allowed - 0.06f);
        CHECK(c.torque_cmd[1] >= min_allowed - 0.06f);
    }
    /* 回落无进展：双腿冻结800ms→STALL */
    { LpCore c; lp_init(&c); uint32_t now = 90000000u; enter_run(&c, 6, 20.0f, &now); drive_to_lower(&c, &now); CHECK(c.state == LP_ST_LOWER);
      const float f0 = c.leg[0].x_rad, f1 = c.leg[1].x_rad; bool faulted = false;
      for (unsigned k = 0; k < 1600u && !faulted; ++k) { now += 1000u; feed_frozen(&c, f0, f1, now); lp_tick(&c, now); if (c.state == LP_ST_FAULT) faulted = true; }
      CHECK(faulted && c.fault == LP_FAULT_STALL); }
    /* 单腿卡滞（右腿跟随）→STALL */
    { LpCore c; lp_init(&c); uint32_t now = 100000000u; enter_run(&c, 6, 20.0f, &now); drive_to_lower(&c, &now); CHECK(c.state == LP_ST_LOWER);
      const float f0 = c.leg[0].x_rad; bool faulted = false;
      for (unsigned k = 0; k < 1600u && !faulted; ++k) { now += 1000u;
        lp_feedback(&c, 0, lp_x_to_raw(0, f0), 0.0f, c.torque_cmd[0], 1, 30, 31, now, now);
        lp_feedback(&c, 1, lp_x_to_raw(1, c.x_ref), c.v_ref, c.torque_cmd[1], 1, 30, 31, now, now);
        lp_tick(&c, now); if (c.state == LP_ST_FAULT) faulted = true; }
      CHECK(faulted && (c.fault == LP_FAULT_STALL || c.fault == LP_FAULT_SKEW)); /* 单腿卡滞可能先触发SKEW */ }
    /* 参考已归零但双腿残留0.025rad → 800ms STALL（不再等15s） */
    { LpCore c; lp_init(&c); uint32_t now = 110000000u; enter_run(&c, 6, 20.0f, &now); drive_to_lower(&c, &now); CHECK(c.state == LP_ST_LOWER);
      bool faulted = false;
      for (unsigned k = 0; k < 9000u && !faulted; ++k) { now += 1000u;
        const float sx0 = c.x_ref + 0.025f, sx1 = c.x_ref + 0.025f;
        lp_feedback(&c, 0, lp_x_to_raw(0, sx0), c.v_ref, c.torque_cmd[0], 1, 30, 31, now, now);
        lp_feedback(&c, 1, lp_x_to_raw(1, sx1), c.v_ref, c.torque_cmd[1], 1, 30, 31, now, now);
        lp_tick(&c, now); if (c.state == LP_ST_FAULT) faulted = true; }
      CHECK(faulted && c.fault == LP_FAULT_STALL); }
}

static void test_enable_stop_disabling(void)
{
    LpCore c; lp_init(&c); uint32_t now = 130000000u;
    lp_feedback(&c, 0, lp_x_to_raw(0, -0.06f), 0, 0, 0, 30, 31, now, now);
    lp_feedback(&c, 1, lp_x_to_raw(1, -0.06f), 0, 0, 0, 30, 31, now, now);
    CHECK(lp_start(&c, 0, 8.5f, now));
    now += 1000u;
    lp_feedback(&c, 0, lp_x_to_raw(0, -0.06f), 0, 0, 0, 30, 31, now, now);
    lp_feedback(&c, 1, lp_x_to_raw(1, -0.06f), 0, 0, 0, 30, 31, now, now);
    lp_tick(&c, now);
    CHECK(c.state == LP_ST_ENABLE);
    lp_request_stop(&c, now);
    CHECK(c.state == LP_ST_DISABLING); /* ENABLE停止必须先走失能确认，不能直接IDLE */
    now += 20000u;
    lp_set_disable_sent(&c, 3u, now - 1000u);
    lp_feedback(&c, 0, lp_x_to_raw(0, -0.06f), 0, 0, 0, 30, 31, now, now);
    lp_feedback(&c, 1, lp_x_to_raw(1, -0.06f), 0, 0, 0, 30, 31, now, now);
    lp_tick(&c, now);
    CHECK(c.state == LP_ST_DONE);
}

int main(void)
{
    test_conversion();
    test_normal_cycle();
    test_gear_targets();
    test_sync_and_limits();
    test_temperature_boundary();
    test_feedback_and_disable();
    test_noprogress_and_stop();
    test_front_wheel_hold_and_rear_roll();
    test_lower_clamp_and_noprog();
    test_enable_stop_disabling();
    /* 预检：右关节复位后 D(13) 可被 0xFB 清除而不直接 FAULT；已使能状态1 拒绝 */
    {
        LpCore c; lp_init(&c);
        uint32_t now = 9800000u;
        lp_feedback(&c, 0, lp_x_to_raw(0, -0.06f), 0, 0, 0, 30, 31, now, now);
        lp_feedback(&c, 1, lp_x_to_raw(1, -0.06f), 0, 0, 13, 30, 31, now, now);
        CHECK(lp_start(&c, 0, 8.5f, now));
        now += 1000;
        lp_feedback(&c, 0, lp_x_to_raw(0, -0.06f), 0, 0, 0, 30, 31, now, now);
        lp_feedback(&c, 1, lp_x_to_raw(1, -0.06f), 0, 0, 13, 30, 31, now, now);
        lp_tick(&c, now);
        CHECK(c.state == LP_ST_ENABLE);
        lp_on_enabled(&c, now + 1000);
        CHECK(c.state == LP_ST_PRELOAD);
        /* 已使能(1) 的腿在预检拒绝 */
        LpCore c2; lp_init(&c2);
        lp_feedback(&c2, 0, lp_x_to_raw(0, -0.06f), 0, 0, 1, 30, 31, now, now);
        lp_feedback(&c2, 1, lp_x_to_raw(1, -0.06f), 0, 0, 0, 30, 31, now, now);
        CHECK(lp_start(&c2, 0, 8.5f, now));
        now += 1000;
        lp_feedback(&c2, 0, lp_x_to_raw(0, -0.06f), 0, 0, 1, 30, 31, now, now);
        lp_feedback(&c2, 1, lp_x_to_raw(1, -0.06f), 0, 0, 0, 30, 31, now, now);
        lp_tick(&c2, now);
        CHECK(c2.state == LP_ST_FAULT && c2.fault == LP_FAULT_STATUS);
    }
    if (fails == 0) printf("ok leg_push host tests\n");
    return fails ? 1 : 0;
}
