#include "cm_core.h"
#include "cm_keyboard.h"
#include "walk_core.h"
#include "mh_core.h"
#include "lp_core.h"
#include "lns_power.h"
#include "walk_power_io.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static int fails = 0;
#define CHECK(c) do { if (!(c)) { printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #c); fails++; } } while (0)

/* ---------- 通用模拟环境 ---------- */
static uint32_t g_seq, g_auto_cnt;
static uint8_t g_gear = 1; static uint16_t g_keys; static bool g_arm;
static uint32_t g_cfg;
static float g_leg_x[2], g_trk_status[2], g_leg_status[2];
static float g_wheel_omega[4];
static bool g_wheel_valid[4];
static bool g_power_valid = true; static float g_power_scale = 1.0f;
static bool g_imu_valid = false; static float g_imu_yaw, g_imu_roll, g_imu_pitch;
static bool g_auto_enabled = true;
static uint32_t g_now;

static uint32_t build_word(uint8_t gear, uint16_t keys, bool arm, bool confirm)
{
    uint32_t w = (uint32_t)(keys & 0x0fffu);
    if (arm) w |= CM_K_ARM;
    if (confirm) w |= CM_K_CONFIRM;
    w |= ((uint32_t)gear & 7u) << 12;
    w |= (g_seq & 0xffu) << 24;
    return w;
}
static void publish(CmCore *c, uint32_t us, uint8_t gear, uint16_t keys, bool arm, bool confirm)
{
    g_gear = gear; g_keys = keys; g_arm = arm;
    g_seq = (g_seq + 1u) & 0xffu;
    cm_keyboard_input(c, build_word(gear, keys, arm, confirm), g_cfg, us / 1000u, us);
    g_auto_cnt = 0;
}
static void pulse_confirm(CmCore *c, uint32_t us, uint8_t gear, uint16_t keys, bool arm)
{
    publish(c, us, gear, keys, arm, false);
    publish(c, us, gear, keys, arm, true);
}
static void auto_key(CmCore *c, uint32_t us)
{
    if (!g_auto_enabled) return;
    if (++g_auto_cnt >= 20u) {
        g_auto_cnt = 0;
        g_seq = (g_seq + 1u) & 0xffu;
        cm_keyboard_input(c, build_word(g_gear, g_keys, g_arm, false), g_cfg, us / 1000u, us);
    }
}
static void env_reset(uint8_t speed_idx)
{
    g_leg_x[0] = CM_PARK_REF_L; g_leg_x[1] = CM_PARK_REF_R;
    g_leg_status[0] = g_leg_status[1] = 0.0f;
    g_trk_status[0] = g_trk_status[1] = 0.0f;
    for (unsigned i = 0; i < 4; ++i) { g_wheel_omega[i] = 0.0f; g_wheel_valid[i] = true; }
    g_power_valid = true; g_power_scale = 1.0f;
    g_imu_valid = false; g_imu_yaw = g_imu_roll = g_imu_pitch = 0.0f;
    g_auto_enabled = true;
    g_seq = 0; g_auto_cnt = 0; g_gear = 1; g_keys = 0; g_arm = false;
    g_cfg = cm_config_word(speed_idx, 3);
    g_now = 0;
}
static void env_feed(CmCore *c, uint32_t us)
{
    for (unsigned i = 0; i < 2; ++i) {
        const float raw_phys = (i == 0) ? -1.0f : 1.0f;
        const uint16_t vr = (uint16_t)(((raw_phys * 0.0f / 30.0f) + 1.0f) * 0.5f * 4095.0f);
        cm_track_feedback(c, (uint8_t)i, 32768, vr, 2048, (uint8_t)g_trk_status[i], 25, 25, us, us);
        const int32_t raw = (i == 0) ? (int32_t)lroundf(CM_LEG_HOME_LEFT + g_leg_x[0] * (65535.0f / 25.0f))
                                     : (int32_t)lroundf(CM_LEG_HOME_RIGHT - g_leg_x[1] * (65535.0f / 25.0f));
        cm_leg_feedback(c, (uint8_t)i, (uint16_t)raw, 2048, 2048, (uint8_t)g_leg_status[i], 25, 25, us, us);
    }
    cm_wheel_feedback_state(c, g_wheel_omega, g_wheel_valid, (const uint32_t[4]){us,us,us,us});
    cm_walk_power_update(c, g_power_valid, g_power_scale);
    cm_imu_update(c, g_imu_valid, g_imu_pitch, g_imu_roll, 0.0f, 0.0f, g_imu_yaw, 0.0f, us);
    bool still = true;
    for (unsigned i = 0; i < 4; ++i) if (fabsf(g_wheel_omega[i]) > WC_STOP_OMEGA_RADPS) still = false;
    cm_wheel_hold_ready_update(c, c->wheel_mode == CM_WHEEL_HOLD && still);
}
static void sim_wheels_step(CmCore *c, float dt_s)
{
    const float k = 2.0f * 3.14159265f / (60.0f * CM_MECANUM_GEAR);
    const float alpha = fminf(1.0f, dt_s / 0.05f);
    for (unsigned i = 0; i < 4; ++i) {
        float tgt = 0.0f;
        if (c->mode != CM_MODE_OFF && (c->mode == CM_MODE_WHEEL || c->mode == CM_MODE_WALK) &&
            c->wheel_mode == CM_WHEEL_SPEED && (c->wheel_mask_cmd & (1u << i)))
            tgt = c->wheel_rpm_cmd[i] * k;
        g_wheel_omega[i] += alpha * (tgt - g_wheel_omega[i]);
    }
}
static void step_ms(CmCore *c, unsigned n)
{
    for (unsigned k = 0; k < n; ++k) {
        g_now += 1000u;
        sim_wheels_step(c, 0.001f);
        env_feed(c, g_now);
        auto_key(c, g_now);
        cm_tick(c, g_now);
    }
}
static void arm_mode(CmCore *c, uint8_t gear)
{
    env_reset(3);
    cm_init(c, 0);
    publish(c, g_now, gear, 0, false, false);
    step_ms(c, 5);
    publish(c, g_now, gear, 0, true, false);
    step_ms(c, 10);
    CHECK(c->mode == gear && c->kb.armed);
}

/* ---------- 1. WalkCore 车体斜坡/等比限幅/停稳 ---------- */
static void test_walk_core(void)
{
    WalkCore w; wc_init(&w);
    const float om0[4] = {0,0,0,0};
    wc_step(&w, 10000u, 0.5f, 0.0f, 0.0f, 0, om0);
    CHECK(fabsf(w.vx - WC_LIN_ACCEL_MPS2 * 0.010f) < 1e-5f);
    CHECK(fabsf(w.vy) < 1e-6f && fabsf(w.wz) < 1e-6f);
    for (int i = 0; i < 700; ++i) wc_step(&w, 10000u, 0.5f, 0.0f, 0.0f, 0, om0);
    CHECK(fabsf(w.vx - 0.5f) < 1e-4f && w.ramp_done);
    /* 松键减速度1.0m/s2：10ms减0.01，不是瞬时归零 */
    wc_step(&w, 10000u, 0.0f, 0.0f, 0.0f, 0, om0);
    CHECK(fabsf(w.vx - 0.49f) < 1e-3f && !w.ramp_done);
    for (int i = 0; i < 60; ++i) wc_step(&w, 10000u, 0.0f, 0.0f, 0.0f, 0, om0);
    CHECK(fabsf(w.vx) < 1e-5f && w.ramp_done);

    /* 四轮按最大轮速等比缩放，保持平移/旋转比例 */
    wc_init(&w);
    for (int i = 0; i < 200; ++i) wc_step(&w, 10000u, 1.0f, 1.0f, 2.0f, 100.0f, om0);
    CHECK(w.saturated && w.scale < 1.0f && w.sat_us > 0);
    float max_rpm = 0.0f;
    for (unsigned i = 0; i < 4; ++i) {
        if (fabsf(w.wheel_rpm[i]) > max_rpm) max_rpm = fabsf(w.wheel_rpm[i]);
        const float raw = wc_mps_to_rotor_rpm((i == 0) ? w.vx + w.vy + WC_HALF_LW * w.wz :
            (i == 1) ? w.vx - w.vy - WC_HALF_LW * w.wz :
            (i == 2) ? w.vx + w.vy - WC_HALF_LW * w.wz :
                       w.vx - w.vy + WC_HALF_LW * w.wz);
        CHECK(fabsf(w.wheel_rpm[i] - raw * w.scale) < 1e-2f);
    }
    CHECK(max_rpm <= 100.01f && max_rpm > 99.0f);

    /* 停稳判定：连续150ms |omega|<0.05（dt单拍上限20ms） */
    wc_init(&w);
    for (int i = 0; i < 7; ++i) wc_step(&w, 20000u, 0, 0, 0, 0, om0);
    CHECK(!w.stopped);
    wc_step(&w, 20000u, 0, 0, 0, 0, om0);
    CHECK(w.stopped);
    const float om1[4] = {0.2f, 0, 0, 0};
    wc_step(&w, 1000u, 0, 0, 0, 0, om1);
    CHECK(!w.stopped && w.still_us == 0u);

    /* 停稳判定量换算：约9.17转子rpm对应0.05rad/s输出轴门限 */
    CHECK(fabsf(wc_rotor_rpm_to_omega(0.0f)) < 1e-6f);
    CHECK(wc_rotor_rpm_to_omega(8.0f) < WC_STOP_OMEGA_RADPS);
    CHECK(wc_rotor_rpm_to_omega(10.0f) > WC_STOP_OMEGA_RADPS);
    /* CODEX-038：零电流帧实际完成确认（至少2帧且无在途） */
    CHECK(!wc_zero_frames_confirmed(10u, 11u, false, 2u));
    CHECK(!wc_zero_frames_confirmed(10u, 12u, true, 2u));
    CHECK(wc_zero_frames_confirmed(10u, 12u, false, 2u));
    CHECK(wc_zero_frames_confirmed(0xFFFFFFFEu, 0u, false, 2u)); /* 计数回绕 */
    /* CODEX-038：失权时只允许反向制动电流，禁止同向推进与静止加力 */
    CHECK(wc_brake_only_current(200.0f, 0.5f, 750.0f) == 0.0f);
    CHECK(fabsf(wc_brake_only_current(-200.0f, 0.5f, 750.0f) + 200.0f) < 1e-4f);
    CHECK(fabsf(wc_brake_only_current(-900.0f, 0.5f, 750.0f) + 750.0f) < 1e-4f);
    CHECK(fabsf(wc_brake_only_current(900.0f, -0.5f, 750.0f) - 750.0f) < 1e-4f);
    CHECK(wc_brake_only_current(-200.0f, 0.02f, 750.0f) == 0.0f);
    CHECK(wc_brake_only_current(-200.0f, 0.5f, 0.0f) == 0.0f);
}

/* ---------- 2. mh_core 低速前馈渐入/积分回退/HOLD退出清理 ---------- */
static uint16_t mh_ang[4]; static uint8_t mh_temp[4];
static uint32_t mh_now;
static void mh_feed_all(MhCore *c, int16_t rpm_phys, int16_t cur_phys)
{
    for (unsigned i = 0; i < 4; ++i)
        mh_feedback(c, (uint8_t)i, mh_ang[i], (int16_t)(c->sign[i] * rpm_phys),
                    (int16_t)(c->sign[i] * cur_phys), mh_temp[i], mh_now, mh_now);
}
static void mh_env_init(MhCore *c)
{
    mh_init(c);
    for (unsigned i = 0; i < 4; ++i) { mh_ang[i] = (uint16_t)(1000 + i * 100); mh_temp[i] = 25; }
    mh_now = 100000u;
    mh_feed_all(c, 0, 0);
}
static void mh_start_speed(MhCore *c, int32_t rpm)
{
    mh_env_init(c);
    CHECK(mh_command(c, MH_CMD_ARM, 0, 0, 0, 0, mh_now) == 0);
    mh_now += 1000u;
    mh_feed_all(c, (int16_t)rpm, 0);
    for (unsigned i = 0; i < 4; ++i) c->w[i].rpm_filt = (float)rpm; /* 隔离速度滤波看前馈 */
    CHECK(mh_command(c, MH_CMD_SPEED, rpm, rpm, rpm, rpm, mh_now) == 0);
    mh_tick(c, mh_now, 1, 1, rpm, rpm, rpm, rpm);
}
static void test_mh_improvements(void)
{
    MhCore c;
    mh_start_speed(&c, 10); CHECK(fabsf(c.w[0].u_phys - 75.0f) < 1.0f);    /* 5..25线性渐入 */
    mh_start_speed(&c, 15); CHECK(fabsf(c.w[0].u_phys - 150.0f) < 1.0f);
    mh_start_speed(&c, 25); CHECK(fabsf(c.w[0].u_phys - 300.0f) < 1.0f);
    mh_start_speed(&c, 4);  CHECK(fabsf(c.w[0].u_phys) < 1.0f);

    /* 超调误差时前馈平滑撤除：目标100, 反馈150(err=-50)不得再加+300前馈 */
    {
        MhCore c; mh_env_init(&c);
        CHECK(mh_command(&c, MH_CMD_ARM, 0,0,0,0, mh_now) == 0);
        mh_now += 1000u; mh_feed_all(&c, 150, 0);
        for (unsigned i = 0; i < 4; ++i) c.w[i].rpm_filt = 150.0f;
        CHECK(mh_command(&c, MH_CMD_SPEED, 100,100,100,100, mh_now) == 0);
        mh_tick(&c, mh_now, 1, 1, 100,100,100,100);
        CHECK(c.w[0].u_phys < -100.0f); /* err=-50: P=-150, FF撤除 */
        CHECK(fabsf(c.w[0].u_phys + 150.6f) < 1.0f);
    }
    /* 误差与积分反向时积分快速回退（20/s） */
    {
        MhCore c; mh_env_init(&c);
        CHECK(mh_command(&c, MH_CMD_ARM, 0,0,0,0, mh_now) == 0);
        mh_now += 1000u; mh_feed_all(&c, 30, 0);
        CHECK(mh_command(&c, MH_CMD_SPEED, 30,30,30,30, mh_now) == 0);
        for (unsigned i = 0; i < 4; ++i) c.w[i].integral = 500.0f;
        mh_now += 1000u; mh_feed_all(&c, 70, 0);
        for (unsigned i = 0; i < 4; ++i) c.w[i].rpm_filt = 70.0f; /* err=-40 */
        mh_tick(&c, mh_now, 2, 1, 30,30,30,30);
        CHECK(c.w[0].integral > 485.0f && c.w[0].integral < 495.0f);
    }
    /* 正常误差0/正误差仍保留满前馈 */
    mh_start_speed(&c, 30); CHECK(fabsf(c.w[0].u_phys - 300.0f) < 1.0f);
    /* 起步助力：目标100rpm、实测0/误差100时额外+200raw；实测>30rpm后撤除 */
    {
        MhCore c; mh_env_init(&c);
        CHECK(mh_command(&c, MH_CMD_ARM, 0,0,0,0, mh_now) == 0);
        mh_now += 1000u; mh_feed_all(&c, 0, 0);
        for (unsigned i = 0; i < 4; ++i) c.w[i].rpm_filt = 0.0f;
        CHECK(mh_command(&c, MH_CMD_SPEED, 100,100,100,100, mh_now) == 0);
        mh_tick(&c, mh_now, 1, 1, 100,100,100,100);
        CHECK(c.w[0].u_phys > 780.0f && c.w[0].u_phys < 820.0f); /* 3*100+300+200+积分 */
        mh_start_speed(&c, 100);
        for (unsigned i = 0; i < 4; ++i) c.w[i].rpm_filt = 50.0f; /* 实测>30rpm */
        mh_now += 1000u; mh_feed_all(&c, 50, 0);
        mh_tick(&c, mh_now, 2, 1, 100,100,100,100);
        CHECK(c.w[0].u_phys < 550.0f); /* 助力撤除 */
    }

    /* 反向参考：旧积分/微分立即回退 */
    mh_start_speed(&c, 30);
    for (unsigned i = 0; i < 4; ++i) c.w[i].rpm_filt = 0.0f; /* 反馈0，产生正误差 */
    for (int k = 0; k < 40; ++k) {
        mh_now += 1000u; mh_feed_all(&c, 0, 0);
        mh_tick(&c, mh_now, 1, 1, 30, 30, 30, 30);
    }
    CHECK(c.w[0].integral > 0.2f);
    mh_now += 1000u; mh_feed_all(&c, 0, 0);
    mh_tick(&c, mh_now, 2, 1, -30, -30, -30, -30);
    CHECK(fabsf(c.w[0].integral) < 0.5f && c.w[0].d_filt == 0.0f); /* 仅当拍新积分 */
    CHECK(c.w[0].u_phys < -300.0f); /* 反向满前馈 */

    /* HOLD -> SPEED 清理旧位置/积分/微分，但保留 out_current 供斜率过渡 */
    mh_env_init(&c);
    CHECK(mh_command(&c, MH_CMD_ARM, 0,0,0,0, mh_now) == 0);
    CHECK(mh_command(&c, MH_CMD_HOLD, 0,0,0,0, mh_now) == 0);
    for (unsigned i = 0; i < 4; ++i) mh_ang[i] = (uint16_t)((mh_ang[i] + (i==0?-1:+1) * 700) & 8191);
    for (int k = 0; k < 60; ++k) {
        mh_now += 1000u; mh_feed_all(&c, 0, 0);
        mh_tick(&c, mh_now, 0, 0, 0,0,0,0);
    }
    CHECK(c.w[0].integral != 0.0f && !c.w[0].hold_dead);
    mh_now += 1000u; mh_feed_all(&c, 0, 0);
    CHECK(mh_command(&c, MH_CMD_SPEED, 20, 20, 20, 20, mh_now) == 0);
    for (unsigned i = 0; i < 4; ++i) {
        CHECK(c.w[i].integral == 0.0f && c.w[i].d_filt == 0.0f);
        CHECK(!c.w[i].have_prev_err && !c.w[i].hold_dead && !c.w[i].in_deadband);
        CHECK(c.w[i].hold_theta_ref == 0.0f && c.w[i].rpm_ref == 0.0f);
    }

    /* SPEED -> HOLD：停稳直接捕获，不清零 out_current（由斜率平滑），再清积分/死区 */
    mh_start_speed(&c, 30);
    CHECK(c.state == MH_ST_SPEED);
    const int16_t cur_before[4] = {(int16_t)c.out_current[0], (int16_t)c.out_current[1],
                                   (int16_t)c.out_current[2], (int16_t)c.out_current[3]};
    for (unsigned i = 0; i < 4; ++i) c.w[i].omega_radps = 0.0f;
    CHECK(mh_command(&c, MH_CMD_HOLD, 0,0,0,0, mh_now + 1000u) == 0);
    CHECK(c.state == MH_ST_HOLD);
    for (unsigned i = 0; i < 4; ++i) {
        CHECK((int16_t)c.out_current[i] == cur_before[i]); /* 捕获瞬间不产生电流阶跃 */
        CHECK(c.w[i].integral == 0.0f && !c.w[i].have_prev_err);
    }
}

/* ---------- 3. 常态行走门禁/斜坡/等比限幅/停稳回零/HOLD/航向/功率 ---------- */
static void test_normal_walk(void)
{
    CmCore c;
    arm_mode(&c, 1);

    /* 入口门禁逐项 */
    g_power_valid = false; step_ms(&c, 20);
    CHECK(c.walk_gate == WC_GATE_POWER);
    g_power_valid = true; step_ms(&c, 2);
    CHECK(c.walk_gate == WC_GATE_OK);

    g_leg_status[0] = 1.0f; step_ms(&c, 2); CHECK(c.walk_gate == WC_GATE_LEG_NOT_DISABLED);
    g_leg_status[0] = 0.0f; step_ms(&c, 2);
    g_leg_x[0] = 0.10f; step_ms(&c, 2); CHECK(c.walk_gate == WC_GATE_LEG_POSE);
    g_leg_x[0] = CM_PARK_REF_L; step_ms(&c, 2);
    g_trk_status[0] = 1.0f; step_ms(&c, 2); CHECK(c.walk_gate == WC_GATE_TRACK_STATE);
    g_trk_status[0] = 0.0f; step_ms(&c, 2);
    g_wheel_valid[2] = false; step_ms(&c, 2); CHECK(c.walk_gate == WC_GATE_WHEEL_FB);
    g_wheel_valid[2] = true; step_ms(&c, 2); CHECK(c.walk_gate == WC_GATE_OK);
    CHECK(!c.leg_enable && !c.track_enable && c.leg_torque_cmd[0] == 0.0f && c.leg_torque_cmd[1] == 0.0f);

    /* 空格+W：车体斜坡起步（不是瞬时满速） */
    publish(&c, g_now, 1, CM_K_SPACE | CM_K_W, true, false);
    step_ms(&c, 20);
    const float cmd20 = c.walk.wheel_rpm[0];
    CHECK(c.wheel_mode == CM_WHEEL_SPEED && cmd20 > 0.5f);
    step_ms(&c, 580);
    const float cmd600 = c.walk.wheel_rpm[0];
    CHECK(cmd600 > cmd20 * 5.0f);
    CHECK(!c.leg_enable && !c.track_enable);

    /* 松空格：受控减速，仍为SPEED若干拍，停稳后ZERO零输出 */
    publish(&c, g_now, 1, 0, true, false);
    step_ms(&c, 10);
    CHECK(c.wheel_mode == CM_WHEEL_SPEED && fabsf(c.walk.wheel_rpm[0]) > 0.5f * fabsf(cmd600));
    for (int k = 0; k < 3000 && c.wheel_mode != CM_WHEEL_ZERO; ++k) step_ms(&c, 1);
    CHECK(c.wheel_mode == CM_WHEEL_ZERO && fabsf(c.walk.vx) < 1e-5f);

    /* 停稳中立G选择HOLD，任何运动输入退出HOLD并从0斜坡起步 */
    step_ms(&c, 5);
    pulse_confirm(&c, g_now, 1, CM_K_SPACE, true);
    step_ms(&c, 5);
    CHECK(c.walk_hold_req);
    for (int k = 0; k < 1000 && c.wheel_mode != CM_WHEEL_HOLD; ++k) step_ms(&c, 1);
    CHECK(c.wheel_mode == CM_WHEEL_HOLD);
    publish(&c, g_now, 1, CM_K_SPACE | CM_K_W, true, false);
    step_ms(&c, 20);
    CHECK(!c.walk_hold_req && c.wheel_mode == CM_WHEEL_SPEED);
    CHECK(c.walk.wheel_rpm[0] > 1.0f && c.walk.wheel_rpm[0] < cmd600); /* 从0重新斜坡 */
    publish(&c, g_now, 1, 0, true, false);
    for (int k = 0; k < 3000 && c.wheel_mode != CM_WHEEL_ZERO; ++k) step_ms(&c, 1);

    /* 过零反向：W->S 经目标斜坡连续过零，不产生阶跃反打 */
    arm_mode(&c, 1);
    publish(&c, g_now, 1, CM_K_SPACE | CM_K_W, true, false);
    step_ms(&c, 2000);
    CHECK(c.walk.vx > 0.15f && c.walk.wheel_rpm[0] > 100.0f);
    publish(&c, g_now, 1, CM_K_SPACE | CM_K_S, true, false);
    float prev_vx = c.walk.vx, max_dv = 0.0f, prev_cmd = c.walk.wheel_rpm[0];
    bool saw_neg = false;
    for (int k = 0; k < 1200; ++k) {
        step_ms(&c, 1);
        const float dv = fabsf(c.walk.vx - prev_vx);
        if (dv > max_dv) max_dv = dv;
        if (c.walk.vx < -0.01f) saw_neg = true;
        /* 单拍轮速命令变化不应出现反号跳变 */
        if (prev_cmd * c.walk.wheel_rpm[0] < 0.0f)
            CHECK(fabsf(c.walk.wheel_rpm[0]) < 40.0f);
        prev_cmd = c.walk.wheel_rpm[0]; prev_vx = c.walk.vx;
        if (saw_neg && k > 50) break;
    }
    CHECK(saw_neg && max_dv < 0.0011f); /* 1ms * 0.5/1.0 m/s2 斜坡上限 */
    publish(&c, g_now, 1, CM_K_SPACE, true, false);
    for (int k = 0; k < 3000 && c.wheel_mode != CM_WHEEL_ZERO; ++k) step_ms(&c, 1);

    /* 输入失联：100ms无新帧 -> 撤销推进进入安全保持/HOLD，不自动恢复 */
    arm_mode(&c, 1);
    publish(&c, g_now, 1, CM_K_SPACE | CM_K_W, true, false);
    step_ms(&c, 300);
    CHECK(c.wheel_mode == CM_WHEEL_SPEED);
    g_auto_enabled = false;
    step_ms(&c, 120);
    CHECK(c.safe_hold && c.wheel_mode == CM_WHEEL_HOLD && c.fault == CM_FAULT_NONE);

    /* ARM(T)释放：支撑保持，不自动重启/不自动重新解锁 */
    arm_mode(&c, 1);
    publish(&c, g_now, 1, CM_K_SPACE | CM_K_W, true, false);
    step_ms(&c, 300);
    publish(&c, g_now, 1, 0, false, false);
    step_ms(&c, 5);
    CHECK(c.safe_hold && !c.kb.armed && c.wheel_mode == CM_WHEEL_HOLD);
    step_ms(&c, 100);
    CHECK(c.mode == CM_MODE_WHEEL && c.safe_hold && c.wheel_mode == CM_WHEEL_HOLD);

    /* 运行中功率失效：受控减速而非瞬时归零，停稳ZERO */
    arm_mode(&c, 1);
    publish(&c, g_now, 1, CM_K_SPACE | CM_K_W, true, false);
    step_ms(&c, 700);
    const float before = c.walk.wheel_rpm[0];
    CHECK(before > 100.0f);
    g_power_valid = false;
    step_ms(&c, 50);
    CHECK(c.walk_gate == WC_GATE_POWER && c.walk.wheel_rpm[0] > 1.0f &&
          c.walk.wheel_rpm[0] < before); /* 斜坡衰减中 */
    for (int k = 0; k < 4000 && c.wheel_mode != CM_WHEEL_ZERO; ++k) step_ms(&c, 1);
    CHECK(c.wheel_mode == CM_WHEEL_ZERO);

    /* CODEX-038：无功率门禁时中立G不得锁存驻车请求 */
    publish(&c, g_now, 1, CM_K_SPACE, true, false);
    step_ms(&c, 2);
    pulse_confirm(&c, g_now, 1, CM_K_SPACE, true);
    step_ms(&c, 2);
    CHECK(!c.walk_hold_req && c.confirm_reject_code == CM_CFM_WALK_GATE);

    /* 恢复功率时W仍按住：旧按键锁存不得自动恢复驱动；释放到中立后新按键才可驱动 */
    publish(&c, g_now, 1, CM_K_SPACE | CM_K_W, true, false);
    step_ms(&c, 5);
    CHECK(c.walk_gate == WC_GATE_POWER);
    g_power_valid = true;
    step_ms(&c, 100);
    CHECK(c.walk_gate == WC_GATE_OK && c.walk_input_latched &&
          fabsf(c.walk.wheel_rpm[0]) < 1e-3f);
    publish(&c, g_now, 1, CM_K_SPACE, true, false);
    step_ms(&c, 2);
    CHECK(!c.walk_input_latched);
    publish(&c, g_now, 1, CM_K_SPACE | CM_K_W, true, false);
    step_ms(&c, 100);
    CHECK(c.walk.wheel_rpm[0] > 10.0f);

    /* 组合指令极大时四轮等比缩放：不改变平移/旋转比例 */
    env_reset(6);
    cm_init(&c, 0);
    publish(&c, g_now, 1, 0, false, false); step_ms(&c, 5);
    publish(&c, g_now, 1, 0, true, false); step_ms(&c, 10);
    publish(&c, g_now, 1, CM_K_SPACE | CM_K_W | CM_K_D | CM_K_E | CM_K_SHIFT, true, false);
    step_ms(&c, 1500);
    CHECK(c.walk.saturated && c.walk.scale < 1.0f && c.walk.sat_us > 0);
    float maxrpm = 0.0f;
    for (unsigned i = 0; i < 4; ++i) if (fabsf(c.walk.wheel_rpm[i]) > maxrpm) maxrpm = fabsf(c.walk.wheel_rpm[i]);
    CHECK(maxrpm <= wc_mps_to_rotor_rpm(WC_WHEEL_MAX_MPS) + 0.1f);
    for (unsigned i = 0; i < 4; ++i) {
        const float raw = wc_mps_to_rotor_rpm((i == 0) ? c.walk.vx + c.walk.vy + WC_HALF_LW * c.walk.wz :
            (i == 1) ? c.walk.vx - c.walk.vy - WC_HALF_LW * c.walk.wz :
            (i == 2) ? c.walk.vx + c.walk.vy - WC_HALF_LW * c.walk.wz :
                       c.walk.vx - c.walk.vy + WC_HALF_LW * c.walk.wz);
        CHECK(fabsf(c.walk.wheel_rpm[i] - raw * c.walk.scale) < 0.05f);
    }

    /* 航向保持：静止不修正；平移+IMU启用限幅；主动转向清理参考 */
    arm_mode(&c, 1);
    c.outer_enable |= CM_OUTER_WHEEL_YAW;
    g_imu_valid = true; g_imu_yaw = 0.0f; g_imu_roll = 0.0f;
    step_ms(&c, 20);
    CHECK(!c.yaw_ref_valid && fabsf(c.outer_yaw_corr_left) < 1e-6f);
    publish(&c, g_now, 1, CM_K_SPACE | CM_K_W, true, false);
    step_ms(&c, 1200);
    CHECK(c.yaw_ref_valid);
    g_imu_yaw = 0.20f;
    step_ms(&c, 5);
    const float lim = 0.35f * (1.0f * 0.6f * CM_WHEEL_TURBO_OUTPUT_PER_RADPS) / WC_HALF_LW;
    CHECK(fabsf(c.outer_yaw_corr_left) > 0.05f && fabsf(c.outer_yaw_corr_left) <= lim + 1e-3f);
    publish(&c, g_now, 1, CM_K_SPACE | CM_K_W | CM_K_Q, true, false);
    step_ms(&c, 5);
    CHECK(!c.yaw_ref_valid && fabsf(c.outer_yaw_corr_left) < 1e-6f);
    publish(&c, g_now, 1, 0, true, false);
    step_ms(&c, 5);
    CHECK(!c.yaw_ref_valid && fabsf(c.outer_yaw_corr_left) < 1e-6f);
}

/* ---------- 4. 伸腿保持后行走入口 ---------- */
static void test_extended_walk(void)
{
    CmCore c;
    env_reset(3);
    g_imu_valid = true;
    cm_init(&c, 0);
    publish(&c, g_now, 4, 0, false, false); step_ms(&c, 5);
    publish(&c, g_now, 4, 0, true, false); step_ms(&c, 300);
    CHECK(c.mode == CM_MODE_WALK && c.stage == CM_WALK_ST_PREP);
    CHECK(c.wheel_mode == CM_WHEEL_HOLD && c.wheel_mask_cmd == 0x0Fu);
    CHECK(c.wheel_hold_ready);

    /* 带动作键G被拒：不能旧键触发 */
    publish(&c, g_now, 4, CM_K_SPACE | CM_K_W, true, false);
    pulse_confirm(&c, g_now, 4, CM_K_SPACE | CM_K_W, true);
    step_ms(&c, 2);
    CHECK(c.stage == CM_WALK_ST_PREP && !c.walk_leg_start_req && c.confirm_reject_code == CM_CFM_NOT_NEUTRAL);

    /* 中立G启动5°伸腿（仅请求，cm不直接控制腿） */
    publish(&c, g_now, 4, CM_K_SPACE, true, false);
    step_ms(&c, 2);
    pulse_confirm(&c, g_now, 4, CM_K_SPACE, true);
    step_ms(&c, 2);
    CHECK(c.stage == CM_WALK_ST_EXTEND && c.walk_leg_start_req);
    CHECK(!c.leg_enable && c.wheel_mode == CM_WHEEL_HOLD && c.wheel_mask_cmd == 0x03u);
    c.walk_leg_start_req = false;
    step_ms(&c, 20);
    /* 伸腿过程中的G边沿被消费，不得跨阶段陈旧触发 */
    pulse_confirm(&c, g_now, 4, CM_K_SPACE, true);
    step_ms(&c, 2);
    CHECK(c.stage == CM_WALK_ST_EXTEND);

    /* LpCore到位HOLD：前轮保持/后轮自由，不自动回落 */
    cm_walk_leg_status(&c, LP_ST_HOLD, false, true, 5.0f, 4.0f);
    g_leg_status[0] = g_leg_status[1] = 1.0f;
    g_leg_x[0] = g_leg_x[1] = 0.0873f;
    step_ms(&c, 5);
    CHECK(c.stage == CM_WALK_ST_HOLD && c.wheel_mode == CM_WHEEL_HOLD && c.wheel_mask_cmd == 0x03u);

    /* 保持超时：不自动释放，只拒绝起步并提示，仍允许回落 */
    c.walk_hold_start_us = g_now - CM_WALK_HOLD_LIMIT_US - 1u;
    step_ms(&c, 3);
    CHECK(c.walk_hold_expired);
    pulse_confirm(&c, g_now, 4, CM_K_SPACE, true);
    step_ms(&c, 2);
    CHECK(c.stage == CM_WALK_ST_HOLD && c.walk_gate == WC_GATE_HOLD_TIMEOUT &&
          c.confirm_reject_code == CM_CFM_WALK_GATE);
    c.walk_hold_start_us = g_now;
    c.walk_hold_expired = false;
    step_ms(&c, 2);

    /* G确认进入低速直行，需新的空格+W才起步 */
    pulse_confirm(&c, g_now, 4, CM_K_SPACE, true);
    step_ms(&c, 3);
    CHECK(c.stage == CM_WALK_ST_STRAIGHT && c.wheel_mode == CM_WHEEL_HOLD && !c.walk_drive_seen);
    publish(&c, g_now, 4, CM_K_SPACE | CM_K_W, true, false);
    step_ms(&c, 500);
    CHECK(c.wheel_mode == CM_WHEEL_SPEED && c.walk_drive_seen && c.walk.wheel_rpm[0] > 10.0f);
    float mx = 0.0f;
    for (unsigned i = 0; i < 4; ++i) if (fabsf(c.walk.wheel_rpm[i]) > mx) mx = fabsf(c.walk.wheel_rpm[i]);
    CHECK(mx <= WC_WALK_MAX_ROTOR_RPM + 0.2f);
    CHECK(c.wheel_mask_cmd == 0x0Fu);
    /* 模式4 STRAIGHT接入航向保持：W平移+IMU+外环bit0生效；松键/停止清参考 */
    c.outer_enable |= CM_OUTER_WHEEL_YAW;
    g_imu_valid = true; g_imu_yaw = 0.0f; step_ms(&c, 5);
    CHECK(c.yaw_ref_valid);
    g_imu_yaw = 0.15f; step_ms(&c, 5);
    CHECK(c.yaw_ref_valid && fabsf(c.outer_yaw_corr_left) > 0.02f);
    g_imu_yaw = 0.0f;
    publish(&c, g_now, 4, 0, true, false);
    step_ms(&c, 5);
    CHECK(!c.yaw_ref_valid && fabsf(c.outer_yaw_corr_left) < 1e-6f);
    c.outer_enable &= (uint8_t)~CM_OUTER_WHEEL_YAW;
    publish(&c, g_now, 4, CM_K_SPACE | CM_K_W, true, false);
    step_ms(&c, 500);
    /* STRAIGHT仅正向直行，S被忽略 */
    publish(&c, g_now, 4, CM_K_SPACE | CM_K_S, true, false);
    step_ms(&c, 500);
    CHECK(c.walk.vx >= -1e-4f && fabsf(c.walk.wheel_rpm[0]) < 1.0f);
    /* 停稳后全轮HOLD重新捕获 */
    for (int k = 0; k < 4000 && c.wheel_mode != CM_WHEEL_HOLD; ++k) step_ms(&c, 1);
    CHECK(c.wheel_mode == CM_WHEEL_HOLD && c.wheel_mask_cmd == 0x0Fu && c.walk.stopped);
    step_ms(&c, 3);

    /* 停稳中立G进入FULL全向（仍≤100转子rpm） */
    pulse_confirm(&c, g_now, 4, CM_K_SPACE, true);
    step_ms(&c, 3);
    CHECK(c.stage == CM_WALK_ST_FULL);
    /* FULL主动转向时航向保持禁用/清参考 */
    c.outer_enable |= CM_OUTER_WHEEL_YAW;
    g_imu_yaw = 0.0f; publish(&c, g_now, 4, CM_K_SPACE | CM_K_W, true, false); step_ms(&c, 5);
    CHECK(c.yaw_ref_valid);
    publish(&c, g_now, 4, CM_K_SPACE | CM_K_W | CM_K_E, true, false); step_ms(&c, 5);
    CHECK(!c.yaw_ref_valid && fabsf(c.outer_yaw_corr_left) < 1e-6f);
    c.outer_enable &= (uint8_t)~CM_OUTER_WHEEL_YAW;
    publish(&c, g_now, 4, CM_K_SPACE | CM_K_S | CM_K_A | CM_K_E, true, false);
    step_ms(&c, 800);
    CHECK(c.wheel_mode == CM_WHEEL_SPEED);
    mx = 0.0f;
    for (unsigned i = 0; i < 4; ++i) if (fabsf(c.walk.wheel_rpm[i]) > mx) mx = fabsf(c.walk.wheel_rpm[i]);
    CHECK(mx <= WC_WALK_MAX_ROTOR_RPM + 0.2f && mx > 10.0f);
    CHECK(fabsf(c.walk.wheel_rpm[0] - c.walk.wheel_rpm[1]) > 0.1f); /* 含横移/转向分量 */

    /* 松键停稳并重新HOLD */
    publish(&c, g_now, 4, CM_K_SPACE, true, false);
    for (int k = 0; k < 4000 && c.wheel_mode != CM_WHEEL_HOLD; ++k) step_ms(&c, 1);
    CHECK(c.wheel_mode == CM_WHEEL_HOLD && c.walk.stopped);
    step_ms(&c, 3);

    /* 中性+F保持500ms为明确受控回落指令 */
    publish(&c, g_now, 4, CM_K_F, true, false);
    step_ms(&c, 300);
    CHECK(c.stage == CM_WALK_ST_FULL && !c.walk_leg_lower_req);
    step_ms(&c, 250);
    CHECK(c.stage == CM_WALK_ST_LOWER && c.walk_leg_lower_req && c.wheel_mode == CM_WHEEL_HOLD);
    c.walk_leg_lower_req = false;
    step_ms(&c, 20);

    /* LpCore回落+失能ACK完成 -> RECOVER -> DONE，轮组零输出，可退出回OFF */
    cm_walk_leg_status(&c, LP_ST_DONE, false, false, 0.0f, 0.0f);
    g_leg_status[0] = g_leg_status[1] = 0.0f;
    g_leg_x[0] = g_leg_x[1] = 0.0f;
    step_ms(&c, 5);
    CHECK(c.stage == CM_WALK_ST_RECOVER || c.stage == CM_WALK_ST_DONE);
    step_ms(&c, 300);
    CHECK(c.stage == CM_WALK_ST_DONE && c.wheel_mode == CM_WHEEL_ZERO);
    publish(&c, g_now, 4, 0, false, false);
    step_ms(&c, 3);
    CHECK(c.mode == CM_MODE_OFF && !c.safe_hold && c.fault == CM_FAULT_NONE);

    /* 关节故障：撤销推进进入安全保持，禁止自动重启 */
    env_reset(3);
    g_imu_valid = true;
    cm_init(&c, 0);
    publish(&c, g_now, 4, 0, false, false); step_ms(&c, 5);
    publish(&c, g_now, 4, 0, true, false); step_ms(&c, 300);
    publish(&c, g_now, 4, CM_K_SPACE, true, false); step_ms(&c, 2);
    pulse_confirm(&c, g_now, 4, CM_K_SPACE, true); step_ms(&c, 2);
    CHECK(c.stage == CM_WALK_ST_EXTEND);
    cm_walk_leg_status(&c, LP_ST_FAULT, true, false, 0.0f, 0.0f);
    step_ms(&c, 2);
    CHECK(c.fault == CM_FAULT_STATUS && c.safe_hold && c.wheel_mode == CM_WHEEL_HOLD);

    /* IMU失效：门禁阻止伸腿入口 */
    env_reset(3);
    g_imu_valid = false;
    cm_init(&c, 0);
    publish(&c, g_now, 4, 0, false, false); step_ms(&c, 5);
    publish(&c, g_now, 4, 0, true, false); step_ms(&c, 300);
    CHECK(c.walk_gate == WC_GATE_IMU);
    publish(&c, g_now, 4, CM_K_SPACE, true, false); step_ms(&c, 2);
    pulse_confirm(&c, g_now, 4, CM_K_SPACE, true); step_ms(&c, 2);
    CHECK(c.stage == CM_WALK_ST_PREP && !c.walk_leg_start_req && c.confirm_reject_code == CM_CFM_WALK_GATE);

    /* 伸腿未完成回落/失能ACK前禁止切回常态模式 */
    env_reset(3);
    g_imu_valid = true;
    cm_init(&c, 0);
    publish(&c, g_now, 4, 0, false, false); step_ms(&c, 5);
    publish(&c, g_now, 4, 0, true, false); step_ms(&c, 300);
    publish(&c, g_now, 4, CM_K_SPACE, true, false); step_ms(&c, 2);
    pulse_confirm(&c, g_now, 4, CM_K_SPACE, true); step_ms(&c, 2);
    c.walk_leg_start_req = false;
    cm_walk_leg_status(&c, LP_ST_HOLD, false, true, 5.0f, 4.0f);
    g_leg_status[0] = g_leg_status[1] = 1.0f;
    g_leg_x[0] = g_leg_x[1] = 0.0873f;
    step_ms(&c, 5);
    CHECK(c.stage == CM_WALK_ST_HOLD);
    /* T释放 -> SAFE_HOLD，改选模式1并尝试解锁：必须被拒，仍停WALK/HOLD */
    publish(&c, g_now, 4, 0, false, false); step_ms(&c, 3);
    CHECK(c.safe_hold && c.mode == CM_MODE_WALK);
    publish(&c, g_now, 1, 0, false, false); step_ms(&c, 3);
    publish(&c, g_now, 1, 0, true, false); step_ms(&c, 3);
    CHECK(!c.kb.armed && c.mode == CM_MODE_WALK && c.stage == CM_WALK_ST_HOLD &&
          c.safe_hold && c.walk_gate == WC_GATE_SUPPORT);

    /* CODEX-038：模式4 PREP无有效功率 -> 不得建立驻车HOLD，G伸腿被拒(ZERO) */
    env_reset(3);
    g_imu_valid = true;
    cm_init(&c, 0);
    publish(&c, g_now, 4, 0, false, false); step_ms(&c, 5);
    publish(&c, g_now, 4, 0, true, false);
    g_power_valid = false; g_power_scale = 0.0f;
    step_ms(&c, 300);
    CHECK(c.stage == CM_WALK_ST_PREP && c.walk_gate == WC_GATE_POWER && c.wheel_mode == CM_WHEEL_ZERO);
    publish(&c, g_now, 4, CM_K_SPACE, true, false); step_ms(&c, 2);
    pulse_confirm(&c, g_now, 4, CM_K_SPACE, true); step_ms(&c, 2);
    CHECK(c.stage == CM_WALK_ST_PREP && !c.walk_leg_start_req && c.confirm_reject_code == CM_CFM_WALK_GATE);

    /* CODEX-038：HOLD中腿部跟踪/支撑失效 -> 请求受控回落(不是仅拒G) */
    env_reset(3);
    g_imu_valid = true;
    cm_init(&c, 0);
    publish(&c, g_now, 4, 0, false, false); step_ms(&c, 5);
    publish(&c, g_now, 4, 0, true, false); step_ms(&c, 300);
    publish(&c, g_now, 4, CM_K_SPACE, true, false); step_ms(&c, 2);
    pulse_confirm(&c, g_now, 4, CM_K_SPACE, true); step_ms(&c, 2);
    c.walk_leg_start_req = false;
    cm_walk_leg_status(&c, LP_ST_HOLD, false, true, 5.0f, 4.0f);
    g_leg_status[0] = g_leg_status[1] = 1.0f;
    g_leg_x[0] = g_leg_x[1] = 0.0873f;
    step_ms(&c, 5);
    CHECK(c.stage == CM_WALK_ST_HOLD);
    cm_walk_leg_status(&c, LP_ST_HOLD, false, false, 5.0f, 4.0f);
    step_ms(&c, 2);
    CHECK(c.stage == CM_WALK_ST_LOWER && c.walk_leg_lower_req && c.walk_gate == WC_GATE_LEG_TRACK);
    c.walk_leg_lower_req = false;
}

static void setup_ext_hold(CmCore *c)
{
    env_reset(3);
    g_imu_valid = true;
    cm_init(c, 0);
    publish(c, g_now, 4, 0, false, false); step_ms(c, 5);
    publish(c, g_now, 4, 0, true, false); step_ms(c, 300);
    publish(c, g_now, 4, CM_K_SPACE, true, false); step_ms(c, 2);
    pulse_confirm(c, g_now, 4, CM_K_SPACE, true); step_ms(c, 2);
    CHECK(c->stage == CM_WALK_ST_EXTEND);
    c->walk_leg_start_req = false;
    cm_walk_leg_status(c, LP_ST_HOLD, false, true, 5.0f, 4.0f);
    g_leg_status[0] = g_leg_status[1] = 1.0f;
    g_leg_x[0] = g_leg_x[1] = 0.0873f;
    step_ms(c, 5);
    CHECK(c->stage == CM_WALK_ST_HOLD && c->wheel_mode == CM_WHEEL_HOLD);
}

static void test_extended_walk_permissions(void)
{
    CmCore c;
    /* EXTEND中失权：禁止继续伸腿，请求停止/回落并进入LOWER，保留支撑 */
    env_reset(3);
    g_imu_valid = true;
    cm_init(&c, 0);
    publish(&c, g_now, 4, 0, false, false); step_ms(&c, 5);
    publish(&c, g_now, 4, 0, true, false); step_ms(&c, 300);
    publish(&c, g_now, 4, CM_K_SPACE, true, false); step_ms(&c, 2);
    pulse_confirm(&c, g_now, 4, CM_K_SPACE, true); step_ms(&c, 2);
    CHECK(c.stage == CM_WALK_ST_EXTEND);
    c.walk_leg_start_req = false;
    cm_walk_leg_status(&c, LP_ST_PRELOAD, false, false, 0.0f, 0.0f);
    step_ms(&c, 5);
    g_power_valid = false; g_power_scale = 0.0f;
    step_ms(&c, 2);
    CHECK(c.stage == CM_WALK_ST_LOWER && c.walk_leg_lower_req && c.walk_gate == WC_GATE_POWER &&
          c.wheel_mode == CM_WHEEL_HOLD && c.walk_input_latched);
    c.walk_leg_lower_req = false;

    /* 直达STRAIGHT：60s保持时限全程计时；超时停走回HOLD，不自动释放支撑，G拒绝 */
    setup_ext_hold(&c);
    pulse_confirm(&c, g_now, 4, CM_K_SPACE, true);
    step_ms(&c, 3);
    CHECK(c.stage == CM_WALK_ST_STRAIGHT);
    c.walk_hold_start_us = g_now - CM_WALK_HOLD_LIMIT_US - 1u;
    step_ms(&c, 3);
    CHECK(c.walk_hold_expired && c.stage == CM_WALK_ST_HOLD &&
          c.walk_gate == WC_GATE_HOLD_TIMEOUT && !c.walk_leg_lower_req);
    pulse_confirm(&c, g_now, 4, CM_K_SPACE, true);
    step_ms(&c, 2);
    CHECK(c.stage == CM_WALK_ST_HOLD && c.confirm_reject_code == CM_CFM_WALK_GATE);

    /* STRAIGHT失权：停走回HOLD；恢复功率且W仍按住也不得自动驱动；需中立+G重新确认+新W */
    setup_ext_hold(&c);
    pulse_confirm(&c, g_now, 4, CM_K_SPACE, true);
    step_ms(&c, 3);
    publish(&c, g_now, 4, CM_K_SPACE | CM_K_W, true, false);
    step_ms(&c, 300);
    CHECK(c.wheel_mode == CM_WHEEL_SPEED && c.walk.wheel_rpm[0] > 10.0f);
    g_power_valid = false; g_power_scale = 0.0f;
    for (int k = 0; k < 4000 && c.stage != CM_WALK_ST_HOLD; ++k) step_ms(&c, 1);
    CHECK(c.stage == CM_WALK_ST_HOLD && c.walk_hold_all4 && c.walk_input_latched);
    g_power_valid = true; g_power_scale = 1.0f;
    step_ms(&c, 100);
    CHECK(c.walk_gate == WC_GATE_OK && c.stage == CM_WALK_ST_HOLD &&
          fabsf(c.walk.wheel_rpm[0]) < 1e-3f && c.walk_input_latched);
    publish(&c, g_now, 4, CM_K_SPACE, true, false); /* 释放W */
    step_ms(&c, 2);
    CHECK(!c.walk_input_latched);
    pulse_confirm(&c, g_now, 4, CM_K_SPACE, true); /* G重新确认 */
    step_ms(&c, 3);
    CHECK(c.stage == CM_WALK_ST_STRAIGHT);
    publish(&c, g_now, 4, CM_K_SPACE | CM_K_W, true, false);
    step_ms(&c, 300);
    CHECK(c.wheel_mode == CM_WHEEL_SPEED && c.walk.wheel_rpm[0] > 10.0f);

    /* EXTEND中暂停(ARM释放/失联路径)：不得继续伸腿；恢复只走已开始的停止/回落流程 */
    env_reset(3);
    g_imu_valid = true;
    cm_init(&c, 0);
    publish(&c, g_now, 4, 0, false, false); step_ms(&c, 5);
    publish(&c, g_now, 4, 0, true, false); step_ms(&c, 300);
    publish(&c, g_now, 4, CM_K_SPACE, true, false); step_ms(&c, 2);
    pulse_confirm(&c, g_now, 4, CM_K_SPACE, true); step_ms(&c, 2);
    CHECK(c.stage == CM_WALK_ST_EXTEND);
    c.walk_leg_start_req = false;
    cm_walk_leg_status(&c, LP_ST_EXTEND, false, false, 0.0f, 0.0f);
    step_ms(&c, 5);
    publish(&c, g_now, 4, 0, false, false); step_ms(&c, 3);
    CHECK(c.safe_hold && c.walk_input_latched && c.wheel_mode == CM_WHEEL_HOLD);
    /* 主循环请求停止后 LpCore 进入LOWER/DONE；安全保持中状态同步显示并最终RECOVER/DONE */
    cm_walk_leg_status(&c, LP_ST_LOWER, false, false, 0.0f, 0.0f);
    step_ms(&c, 2);
    CHECK(c.stage == CM_WALK_ST_LOWER);
    cm_walk_leg_status(&c, LP_ST_DONE, false, false, 0.0f, 0.0f);
    g_leg_status[0] = g_leg_status[1] = 0.0f;
    step_ms(&c, 2);
    CHECK(c.stage == CM_WALK_ST_RECOVER);
    /* 中立T恢复：RECOVER继续到DONE，不自动恢复伸腿/行走 */
    publish(&c, g_now, 4, 0, false, false); step_ms(&c, 3);
    publish(&c, g_now, 4, 0, true, false); step_ms(&c, 500);
    CHECK(c.stage == CM_WALK_ST_DONE && c.wheel_mode == CM_WHEEL_ZERO && c.fault == CM_FAULT_NONE);
}

/* ---------- 5. LpCore 持久保持与显式回落 ---------- */
static const float g_lp_park[2] = {CM_PARK_REF_L, CM_PARK_REF_R};
static void lp_feed_ideal(LpCore *c, uint8_t st, uint32_t now)
{
    for (unsigned i = 0; i < LP_AXES; ++i) {
        const float x = (c->state >= LP_ST_ENABLE) ? (c->start_x[i] + c->x_ref) : g_lp_park[i];
        const float vel = (c->state >= LP_ST_ENABLE) ? c->v_ref : 0.0f;
        lp_feedback(c, (uint8_t)i, lp_x_to_raw((uint8_t)i, x), vel, c->torque_cmd[i],
                    st, 30, 31, now, now);
    }
}
static void test_lp_persistent_hold(void)
{
    LpCore lp; lp_init(&lp);
    uint32_t now = 1000000u;
    CHECK(lp_start(&lp, 2, 20.0f, now)); /* 5°档 / 20N·m短时 */
    lp_set_hold_persistent(&lp, true);
    CHECK(fabsf(lp.gear_deg - 5.0f) < 1e-5f);
    for (unsigned i = 0; i < LP_AXES; ++i)
        lp_feedback(&lp, (uint8_t)i, lp_x_to_raw((uint8_t)i, g_lp_park[i]), 0, 0, 0, 30, 31, now, now);
    now += 1000u; lp_tick(&lp, now);
    CHECK(lp.state == LP_ST_ENABLE);
    /* 左右停车姿态不对称(差约2.84°)也必须按各自start_x保持/伸腿/回落，不触发同步误判 */
    CHECK(fabsf(lp.leg[0].x_rad - CM_PARK_REF_L) < 0.01f);
    CHECK(fabsf(lp.leg[1].x_rad - CM_PARK_REF_R) < 0.01f);
    CHECK(fabsf(lp.leg[0].x_rad - lp.leg[1].x_rad) > 0.04f);
    now += 20000u; lp_on_enabled(&lp, now); lp_tick(&lp, now);
    CHECK(lp.state == LP_ST_PRELOAD);
    for (unsigned k = 0; k < 6000 && lp.state != LP_ST_HOLD && lp.state != LP_ST_FAULT; ++k) {
        now += 1000u;
        const uint8_t st = (lp.state == LP_ST_DISABLING) ? 0u : 1u;
        lp_feed_ideal(&lp, st, now);
        lp_tick(&lp, now);
    }
    CHECK(lp.state == LP_ST_HOLD && lp.fault == LP_FAULT_NONE);
    CHECK(fabsf(lp.leg[0].x_rad - (CM_PARK_REF_L + 5.0f * LP_DEG2RAD)) < 0.02f);
    CHECK(fabsf(lp.leg[1].x_rad - (CM_PARK_REF_R + 5.0f * LP_DEG2RAD)) < 0.02f);
    CHECK(fabsf(lp_leg_target_rad(&lp, 0) - (CM_PARK_REF_L + 5.0f * LP_DEG2RAD)) < 0.01f);
    CHECK(fabsf(lp_leg_target_rad(&lp, 1) - (CM_PARK_REF_R + 5.0f * LP_DEG2RAD)) < 0.01f);
    /* 持久保持：超过原300ms自动回落窗口仍保持 */
    for (unsigned k = 0; k < 3000; ++k) {
        now += 1000u; lp_feed_ideal(&lp, 1, now); lp_tick(&lp, now);
    }
    CHECK(lp.state == LP_ST_HOLD && lp_in_hold(&lp));
    /* 显式回落 -> 回到各自start_x停车姿态 -> 卸载 -> 失能ACK -> DONE */
    CHECK(lp_request_lower(&lp, now));
    CHECK(lp.state == LP_ST_LOWER);
    for (unsigned k = 0; k < 15000 && lp.state != LP_ST_DONE && lp.state != LP_ST_FAULT; ++k) {
        now += 1000u;
        if (lp.state == LP_ST_DISABLING && lp.disable_sent_mask != 3u)
            lp_set_disable_sent(&lp, 3u, now);
        const uint8_t st = (lp.state == LP_ST_DISABLING) ? 0u : 1u;
        lp_feed_ideal(&lp, st, now);
        lp_tick(&lp, now);
        if (lp.state == LP_ST_DISABLING) {
            now += 1000u; lp_feed_ideal(&lp, 0u, now); lp_tick(&lp, now);
        }
    }
    CHECK(lp.state == LP_ST_DONE && lp.fault == LP_FAULT_NONE && lp.end_reason == LP_END_COMPLETED);
    /* 结束时已回落到各自start_x附近（不是旧x=0） */
    CHECK(fabsf(lp.leg[0].x_rad - CM_PARK_REF_L) < 0.02f);
    CHECK(fabsf(lp.leg[1].x_rad - CM_PARK_REF_R) < 0.02f);
}

/* ---------- 6. 串口功率解析 -> lns_power -> CM行走门禁 回归 ---------- */
static uint8_t power_feed_line(WalkPowerIo *io, LnsPowerModel *m, LnsPowerSample2 *s, const char *line)
{
    uint8_t ev = WPIO_IGNORED;
    for (const char *p = line; *p; ++p) {
        const uint8_t e = wpio_feed_char(io, *p, m, s, g_now);
        if (e != WPIO_CONSUMED) ev = e;
    }
    return ev;
}
static void power_eval_update(const LnsPowerModel *m, const LnsPowerSample2 *s)
{
    LnsWheelPowerInput wp[4];
    memset(wp, 0, sizeof wp);
    for (unsigned i = 0; i < 4; ++i) { wp[i].status_known = false; }
    LnsDmPowerInput tr[2], jt[2];
    memset(tr, 0, sizeof tr); memset(jt, 0, sizeof jt);
    LnsPowerDomainResult rc, rj;
    memset(&rc, 0, sizeof rc); memset(&rj, 0, sizeof rj);
    lns_power_eval_chassis(m, wp, tr, jt, s, NULL, g_now, &rc, &rj);
    const bool valid = rc.model_valid || rc.measured_valid;
    g_power_valid = valid;
    g_power_scale = valid ? rc.scale : 0.0f;
}
static void step_power_ms(CmCore *c, unsigned n, WalkPowerIo *io, LnsPowerModel *m,
                          LnsPowerSample2 *s, bool refresh_meas)
{
    for (unsigned k = 0; k < n; ++k) {
        g_now += 1000u;
        if (refresh_meas && (k % 10u) == 0u) power_feed_line(io, m, s, "$M,24,1,24\r");
        wpio_sample_freshness(s, g_now);
        power_eval_update(m, s);
        sim_wheels_step(c, 0.001f);
        env_feed(c, g_now);
        auto_key(c, g_now);
        cm_tick(c, g_now);
    }
}
static void test_power_io_gate_regression(void)
{
    CmCore c; arm_mode(&c, 1);
    LnsPowerModel m; memset(&m, 0, sizeof m);
    m.work_w = 40.0f; m.limit_w = 50.0f; m.calibrated_chassis = false;
    LnsPowerSample2 s; memset(&s, 0, sizeof s);
    WalkPowerIo io; wpio_init(&io);

    /* 无有效实测/模型：门禁 POWER，按键不驱动 */
    g_power_valid = false; g_power_scale = 0.0f;
    step_ms(&c, 5);
    CHECK(c.walk_gate == WC_GATE_POWER);
    publish(&c, g_now, 1, CM_K_SPACE | CM_K_W, true, false);
    step_power_ms(&c, 50, &io, &m, &s, false);
    CHECK(c.walk_gate == WC_GATE_POWER && fabsf(c.walk.wheel_rpm[0]) < 1e-3f);

    /* $M 50Hz刷新：门禁恢复OK，但W仍按住属于旧按键，必须先中立再新输入 */
    power_feed_line(&io, &m, &s, "$M,24,1,24\r");
    step_power_ms(&c, 100, &io, &m, &s, true);
    CHECK(c.walk_gate == WC_GATE_OK && c.walk_input_latched &&
          fabsf(c.walk.wheel_rpm[0]) < 1e-3f);
    publish(&c, g_now, 1, CM_K_SPACE, true, false); /* 释放W见中立 */
    step_power_ms(&c, 2, &io, &m, &s, true);
    CHECK(!c.walk_input_latched);
    publish(&c, g_now, 1, CM_K_SPACE | CM_K_W, true, false); /* 新W输入 */
    step_power_ms(&c, 300, &io, &m, &s, true);
    CHECK(c.walk_gate == WC_GATE_OK && c.wheel_mode == CM_WHEEL_SPEED && c.walk.wheel_rpm[0] > 50.0f);

    /* 停止刷新样本：>20ms过期 -> POWER门禁 -> 受控减速 -> 停稳ZERO */
    const float before = c.walk.wheel_rpm[0];
    step_power_ms(&c, 30, &io, &m, &s, false);
    CHECK(c.walk_gate == WC_GATE_POWER && c.walk.wheel_rpm[0] > 1.0f &&
          c.walk.wheel_rpm[0] < before);
    for (int k = 0; k < 4000 && c.wheel_mode != CM_WHEEL_ZERO; ++k)
        step_power_ms(&c, 1, &io, &m, &s, false);
    CHECK(c.wheel_mode == CM_WHEEL_ZERO && fabsf(c.walk.vx) < 1e-5f);

    /* $Z 主动清除实测：门禁立即失效（模型仍无效） */
    power_feed_line(&io, &m, &s, "$M,24,1,24\r");
    step_power_ms(&c, 3, &io, &m, &s, false);
    CHECK(c.walk_gate == WC_GATE_OK);
    power_feed_line(&io, &m, &s, "$Z\r");
    step_power_ms(&c, 2, &io, &m, &s, false);
    CHECK(c.walk_gate == WC_GATE_POWER && !s.measured_valid);

    /* $K 非停机状态被拒（busy），不得中途装载模型 */
    wpio_set_model_load_allowed(&io, false);
    CHECK(power_feed_line(&io, &m, &s, "$K,5,5,0,0,1,0,0\r") == WPIO_REJECT_BUSY);
    CHECK(!m.calibrated_chassis);

    /* $K 停机(OFF)装载有效模型；装载后模式1无需实测样本也通过POWER门禁 */
    env_reset(3);
    cm_init(&c, 0);
    memset(&s, 0, sizeof s);
    memset(&m, 0, sizeof m); m.work_w = 40.0f; m.limit_w = 50.0f;
    wpio_init(&io);
    wpio_set_model_load_allowed(&io, true);
    CHECK(power_feed_line(&io, &m, &s, "$K,5,5,0,0,1,0,0\r") == WPIO_MODEL_OK);
    CHECK(m.calibrated_chassis);
    wpio_set_model_load_allowed(&io, false);
    g_power_valid = false; g_power_scale = 0.0f;
    publish(&c, g_now, 1, 0, false, false); step_power_ms(&c, 5, &io, &m, &s, false);
    publish(&c, g_now, 1, 0, true, false); step_power_ms(&c, 10, &io, &m, &s, false);
    CHECK(c.mode == 1 && c.kb.armed && c.walk_gate == WC_GATE_OK);
    publish(&c, g_now, 1, CM_K_SPACE | CM_K_W, true, false);
    step_power_ms(&c, 200, &io, &m, &s, false);
    CHECK(c.wheel_mode == CM_WHEEL_SPEED && c.walk.wheel_rpm[0] > 10.0f);
}

int main(void)
{
    test_walk_core();
    test_mh_improvements();
    test_normal_walk();
    test_extended_walk();
    test_extended_walk_permissions();
    test_lp_persistent_hold();
    test_power_io_gate_regression();
    if (fails) { printf("FAILED %d\n", fails); return 1; }
    printf("ok walk_can2 host tests\n");
    return 0;
}
