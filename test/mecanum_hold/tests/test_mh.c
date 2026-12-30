#include "mh_core.h"
#include "mh_legs.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#define CHECK(c) do { if (!(c)) { fprintf(stderr, "FAIL %d: %s\n", __LINE__, #c); exit(1); } } while (0)

static uint32_t now_us = 100000;
static uint16_t ang[4];
static int16_t rpm[4], cur[4];
static uint8_t temp[4];

static void feed_all(MhCore *c, uint32_t t)
{
    for (unsigned i = 0; i < 4; ++i)
        mh_feedback(c, (uint8_t)i, ang[i], rpm[i], cur[i], temp[i], t, t);
}
static void init_core(MhCore *c)
{
    mh_init(c);
    for (unsigned i = 0; i < 4; ++i) { ang[i] = 1000 + i * 100; rpm[i] = 0; cur[i] = 0; temp[i] = 25; }
    now_us = 100000;
    feed_all(c, now_us);
}
static int32_t fbits(float v) { int32_t i; memcpy(&i, &v, 4); return i; }
static uint32_t cmd(MhCore *c, uint32_t k, int32_t a0, int32_t a1)
{
    return mh_command(c, k, a0, a1, 0, 0, now_us);
}
int main(void)
{
    /* 1. 方向符号：四轮向前滚动时 raw angle 变化方向为 -,+ ,+,- 对应 theta 均增加 */
    {
        MhCore c; init_core(&c);
        const int dirs[4] = {-1, +1, +1, -1};
        float th0[4];
        for (unsigned i = 0; i < 4; ++i) th0[i] = c.w[i].theta_rad;
        for (int step = 0; step < 10; ++step) {
            for (unsigned i = 0; i < 4; ++i) ang[i] = (uint16_t)((ang[i] + dirs[i] * 5) & 8191);
            now_us += 4000; feed_all(&c, now_us);
        }
        for (unsigned i = 0; i < 4; ++i) CHECK(c.w[i].theta_rad > th0[i] + 0.001f);
    }
    /* 2. 回绕与反转 */
    {
        MhCore c; mh_init(&c); ang[0] = 8190; rpm[0] = 0; cur[0] = 0; temp[0] = 25; now_us = 1000;
        mh_feedback(&c, 0, ang[0], 0, 0, 25, now_us, now_us);
        ang[0] = 5; now_us += 1000; mh_feedback(&c, 0, ang[0], 0, 0, 25, now_us, now_us);
        CHECK(c.w[0].cum_counts == 7);
        ang[0] = 8190; now_us += 1000; mh_feedback(&c, 0, ang[0], 0, 0, 25, now_us, now_us);
        CHECK(c.w[0].cum_counts == 0);
    }
    /* 3. 断档/跳变使连续失效并故障 */
    {
        MhCore c; init_core(&c);
        CHECK(cmd(&c, MH_CMD_ARM, 0, 0) == 0);
        CHECK(cmd(&c, MH_CMD_HOLD, 0, 0) == 0 && c.state == MH_ST_HOLD);
        /* 单轮长时间无反馈 */
        for (int k = 0; k < 10; ++k) {
            now_us += 4000;
            for (unsigned i = 1; i < 4; ++i) mh_feedback(&c, (uint8_t)i, ang[i], 0, 0, 25, now_us, now_us);
            mh_tick(&c, now_us, 0, 0, 0, 0, 0, 0);
        }
        CHECK(c.state == MH_ST_FAULT && c.fault == MH_FAULT_FEEDBACK);
        CHECK(c.out_current[0] == 0 && c.out_current[1] == 0);
    }
    /* 4. SPEED 内环：正向给定输出与物理方向一致；积分抗饱和；心跳超时回 ARMED */
    {
        MhCore c; init_core(&c);
        CHECK(cmd(&c, MH_CMD_ARM, 0, 0) == 0);
        CHECK(mh_command(&c, MH_CMD_SPEED, 30, 30, 30, 30, now_us) == 0 && c.state == MH_ST_SPEED);
        uint32_t hb = 1;
        for (int k = 0; k < 50; ++k) {
            now_us += 4000;
            /* 模拟电机跟随：raw rpm 朝物理目标 30rpm 方向 */
            for (unsigned i = 0; i < 4; ++i) rpm[i] = (int16_t)(c.sign[i] * 25);
            feed_all(&c, now_us);
            mh_tick(&c, now_us, hb, 1, 30, 30, 30, 30);
        }
        CHECK(c.state == MH_ST_SPEED);
        for (unsigned i = 0; i < 4; ++i) {
            CHECK((float)(int16_t)c.out_current[i] * (float)c.sign[i] > 0.0f);
            CHECK(fabsf((float)(int16_t)c.out_current[i]) <= c.current_limit + 1);
        }
        /* 心跳停止 -> ARMED 零输出 */
        for (int k = 0; k < 80 && c.state == MH_ST_SPEED; ++k) {
            now_us += 4000; feed_all(&c, now_us);
            mh_tick(&c, now_us, hb, 1, 30, 30, 30, 30);
        }
        CHECK(c.state == MH_ST_ARMED);
        for (unsigned i = 0; i < 4; ++i) CHECK(c.out_current[i] == 0);
    }
    /* 5. HOLD 捕获目标、外力扰动后产生反向恢复力矩、释放后不保持 */
    {
        MhCore c; init_core(&c);
        CHECK(cmd(&c, MH_CMD_ARM, 0, 0) == 0);
        CHECK(cmd(&c, MH_CMD_HOLD, 0, 0) == 0);
        const float th[4] = {c.w[0].theta_rad, c.w[1].theta_rad, c.w[2].theta_rad, c.w[3].theta_rad};
        for (int k = 0; k < 20; ++k) {
            now_us += 4000; feed_all(&c, now_us);
            mh_tick(&c, now_us, 0, 0, 0, 0, 0, 0);
        }
        CHECK(c.state == MH_ST_HOLD);
        /* 物理向前扰动所有轮 +20 counts */
        const int dirs[4] = {-1, +1, +1, -1};
        for (unsigned i = 0; i < 4; ++i) ang[i] = (uint16_t)((ang[i] + dirs[i] * 700) & 8191);
        now_us += 4000; feed_all(&c, now_us);
        for (int k = 0; k < 5; ++k) {
            mh_tick(&c, now_us, 0, 0, 0, 0, 0, 0);
            CHECK(c.w[0].e_theta < 0.0f); /* 被推向前 -> 误差负 -> 反向力矩 */
            now_us += 4000; feed_all(&c, now_us);
        }
        for (unsigned i = 0; i < 4; ++i) CHECK((float)(int16_t)c.out_current[i] * (float)c.sign[i] < 0.0f);
        /* 重新 HOLD 重新捕获目标 */
        for (unsigned i = 0; i < 4; ++i) ang[i] = (uint16_t)((ang[i] + dirs[i] * 10) & 8191);
        now_us += 4000; feed_all(&c, now_us);
        now_us += 4000; feed_all(&c, now_us); /* 停稳后再次捕获 HOLD（CODEX-023） */
        CHECK(cmd(&c, MH_CMD_HOLD, 0, 0) == 0);
        CHECK(fabsf(c.w[0].hold_theta_ref - c.w[0].theta_rad) < 1e-6f);
        CHECK(cmd(&c, MH_CMD_RELEASE, 0, 0) == 0 && c.state == MH_ST_ARMED);
        for (unsigned i = 0; i < 4; ++i) CHECK(c.out_current[i] == 0);
        (void)th;
    }
    /* 6. HOLD 位置偏移目标与死区 */
    {
        MhCore c; init_core(&c);
        CHECK(cmd(&c, MH_CMD_SET_PARAM, MH_PARAM_HOLD_OFFSET, 0) == 0);
        CHECK(cmd(&c, MH_CMD_ARM, 0, 0) == 0);
        CHECK(cmd(&c, MH_CMD_HOLD, 0, 0) == 0);
        for (int k = 0; k < 10; ++k) { now_us += 4000; feed_all(&c, now_us); mh_tick(&c, now_us, 0, 0, 0, 0, 0, 0); }
        /* 位置误差为0时输出应死区内为0 */
        for (unsigned i = 0; i < 4; ++i) CHECK(c.out_current[i] == 0);
        /* 给定偏移0.02rad 后应产生正向力矩 */
        CHECK(cmd(&c, MH_CMD_SET_PARAM, MH_PARAM_HOLD_OFFSET, fbits(0.02f)) == 0);
        CHECK(cmd(&c, MH_CMD_HOLD, 0, 0) == 0);
        for (int k = 0; k < 10; ++k) { now_us += 4000; feed_all(&c, now_us); mh_tick(&c, now_us, 0, 0, 0, 0, 0, 0); }
        for (unsigned i = 0; i < 4; ++i) CHECK((float)(int16_t)c.out_current[i] * (float)c.sign[i] > 0.0f);
    }
    /* 7. 温度/急停/过流保护 */
    {
        MhCore c; init_core(&c);
        CHECK(cmd(&c, MH_CMD_ARM, 0, 0) == 0);
        CHECK(cmd(&c, MH_CMD_HOLD, 0, 0) == 0);
        /* TASK-025: 79°C no HOLD temp fault, 80°C fault */
        temp[2] = 79;
        now_us += 4000; feed_all(&c, now_us);
        mh_tick(&c, now_us, 0, 0, 0, 0, 0, 0);
        CHECK(c.state == MH_ST_HOLD && c.fault == MH_FAULT_NONE);
        temp[2] = 80;
        now_us += 4000; feed_all(&c, now_us);
        mh_tick(&c, now_us, 0, 0, 0, 0, 0, 0);
        CHECK(c.state == MH_ST_FAULT && c.fault == MH_FAULT_TEMP);
        CHECK(cmd(&c, MH_CMD_RESET_FAULT, 0, 0) == 0 && c.state == MH_ST_DISABLED);
        CHECK(cmd(&c, MH_CMD_ESTOP, 0, 0) == 0 && c.state == MH_ST_FAULT && c.fault == MH_FAULT_ESTOP);
        CHECK(cmd(&c, MH_CMD_RESET_FAULT, 0, 0) == 0);
    }
    /* 8. HOLD 堵转保护：满限流且误差明显、速度为零持续 -> STALL */
    {
        MhCore c; init_core(&c);
        CHECK(cmd(&c, MH_CMD_ARM, 0, 0) == 0);
        CHECK(cmd(&c, MH_CMD_SET_PARAM, MH_PARAM_CURRENT_LIMIT, fbits(800.0f)) == 0);
        CHECK(cmd(&c, MH_CMD_SET_PARAM, MH_PARAM_HOLD_OFFSET, fbits(0.10f)) == 0);
        CHECK(cmd(&c, MH_CMD_HOLD, 0, 0) == 0);
        for (int k = 0; k < 3000 && c.state == MH_ST_HOLD; ++k) {
            now_us += 4000; feed_all(&c, now_us); /* 轮子不动 */
            mh_tick(&c, now_us, 0, 0, 0, 0, 0, 0);
        }
        CHECK(c.state == MH_ST_FAULT && (c.fault == MH_FAULT_STALL || c.fault == MH_FAULT_OVERCURRENT));
        CHECK(c.out_current[0] == 0);
    }
    /* 9. 方向错误保护（SPEED） */
    {
        MhCore c; init_core(&c);
        CHECK(cmd(&c, MH_CMD_ARM, 0, 0) == 0);
        CHECK(mh_command(&c, MH_CMD_SPEED, 100, 100, 100, 100, now_us) == 0);
        uint32_t hb = 1;
        for (int k = 0; k < 800 && c.state == MH_ST_SPEED; ++k) {
            for (unsigned i = 0; i < 4; ++i) rpm[i] = (int16_t)(-c.sign[i] * 100);
            now_us += 4000; feed_all(&c, now_us);
            mh_tick(&c, now_us, ++hb, 1, 100, 100, 100, 100);
        }
        CHECK(c.state == MH_ST_FAULT && c.fault == MH_FAULT_DIRECTION);
    }
    /* 7b. SPEED 模式 79/80°C 温度边界（TASK-025） */
    {
        MhCore c; init_core(&c);
        CHECK(cmd(&c, MH_CMD_ARM, 0, 0) == 0);
        CHECK(mh_command(&c, MH_CMD_SPEED, 30, 30, 30, 30, now_us) == 0);
        uint32_t hb = 1;
        temp[0] = 79;
        for (int k = 0; k < 3; ++k) {
            now_us += 4000; feed_all(&c, now_us);
            mh_tick(&c, now_us, ++hb, 1, 30, 30, 30, 30);
        }
        CHECK(c.state == MH_ST_SPEED && c.fault == MH_FAULT_NONE);
        temp[0] = 80;
        now_us += 4000; feed_all(&c, now_us);
        mh_tick(&c, now_us, ++hb, 1, 30, 30, 30, 30);
        CHECK(c.state == MH_ST_FAULT && c.fault == MH_FAULT_TEMP);
        CHECK(c.out_current[0] == 0);
    }
/* 7c. 后腿 MOS/转子 79/80°C 双字段双温度边界（TASK-025） */
    {
        MhLegs l; int32_t raw[2] = {34000, 30000};
        mh_legs_init(&l);
        CHECK(mh_legs_enable_hold(&l, raw, 1000u));
        l.phase = 3; l.phase_us = 1000u;
        uint32_t t = 200000u;
        mh_legs_feedback(&l, 4, 1, 34000, 2048, 2048, 79, 79, t - 1000u, t);
        mh_legs_feedback(&l, 3, 1, 30000, 2048, 2048, 79, 79, t - 1000u, t);
        mh_legs_tick(&l, t);
        CHECK(l.active && l.fault == 0);
        /* MOS 80 left -> fault 2 */
        mh_legs_feedback(&l, 4, 1, 34000, 2048, 2048, 80, 79, t, t);
        mh_legs_feedback(&l, 3, 1, 30000, 2048, 2048, 79, 79, t, t);
        mh_legs_tick(&l, t);
        CHECK(!l.active && l.fault == 2);
        /* rotor 80 right -> fault 2 */
        mh_legs_init(&l);
        CHECK(mh_legs_enable_hold(&l, raw, 1000u));
        l.phase = 3; l.phase_us = 1000u;
        mh_legs_feedback(&l, 4, 1, 34000, 2048, 2048, 79, 79, t - 1000u, t);
        mh_legs_feedback(&l, 3, 1, 30000, 2048, 2048, 79, 80, t - 1000u, t);
        mh_legs_tick(&l, t);
        CHECK(!l.active && l.fault == 2);
    }
    /* 7d. CODEX-023/TASK-025: 未停稳拒绝捕获HOLD；反馈间隔>25ms基准失效 */
    {
        MhCore c; init_core(&c);
        CHECK(cmd(&c, MH_CMD_ARM, 0, 0) == 0);
        c.w[0].omega_radps = 0.2f;
        CHECK(cmd(&c, MH_CMD_HOLD, 0, 0) != 0 && c.state == MH_ST_ARMED);
        c.w[0].omega_radps = 0.0f;
        CHECK(cmd(&c, MH_CMD_HOLD, 0, 0) == 0 && c.state == MH_ST_HOLD);
        now_us += 30000; feed_all(&c, now_us);
        mh_tick(&c, now_us, 0, 0, 0, 0, 0, 0);
        CHECK(c.state == MH_ST_FAULT && c.fault == MH_FAULT_CONTINUITY);
    }
    printf("ok mecanum_hold core host tests\n");
    return 0;
}
