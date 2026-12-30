#include "cm_core.h"
#include "cm_keyboard.h"
#include <math.h>
#include <stdio.h>
#include <string.h>
static int fails = 0;
#define CHECK(c) do { if (!(c)) { printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #c); fails++; } } while (0)
static uint32_t mkword(uint8_t gear, uint16_t keys, uint8_t seq, bool arm, bool confirm)
{
    uint32_t w = (uint32_t)(keys & 0x0fffu);
    if (arm) w |= CM_K_ARM;
    if (confirm) w |= CM_K_CONFIRM;
    w |= ((uint32_t)gear & 7u) << 12;
    w |= ((uint32_t)seq) << 24;
    return w;
}
static float g_leg_x[2] = {0.0f, 0.0f};
static float g_trk_om[2] = {0.0f, 0.0f};
static void feed(CmCore *c, uint8_t st, uint32_t us, uint8_t temp, bool status0)
{
    const uint8_t s = status0 ? 0u : st;
    for (unsigned i = 0; i < 2; ++i) {
        /* 物理omega: 左(0)sign=-1, 右(1)sign=+1 */
        const float raw_phys = (i == 0) ? -g_trk_om[0] : g_trk_om[1];
        const uint16_t vr = (uint16_t)(((raw_phys / 30.0f) + 1.0f) * 0.5f * 4095.0f);
        cm_track_feedback(c, (uint8_t)i, 32768, vr, 2048, s, temp, temp, us, us);
        const int32_t raw = (i == 0) ? (int32_t)(CM_LEG_HOME_LEFT + g_leg_x[0] * (65535.0f / 25.0f))
                                     : (int32_t)(CM_LEG_HOME_RIGHT - g_leg_x[1] * (65535.0f / 25.0f));
        cm_leg_feedback(c, (uint8_t)i, (uint16_t)raw, 2048, 2048, s, temp, temp, us, us);
    }
}
static CmCore *auto_c; static uint32_t auto_w, auto_cfg; static uint8_t *auto_seq; static int auto_cnt;
static void kin(CmCore *c, uint32_t w, uint32_t cfg, uint8_t *seq, uint32_t us)
{
    auto_c = c; auto_cfg = cfg; auto_seq = seq; auto_cnt = 0;
    (*seq)++;
    const uint32_t ww = (w & ~0xff000000u) | ((uint32_t)(*seq) << 24);
    auto_w = ww;
    cm_keyboard_input(c, ww, cfg, us / 1000u, us);
}
static void step(CmCore *c, uint32_t *us, uint8_t st, uint8_t temp)
{
    *us += 1000u; feed(c, st, *us, temp, false);
    if (auto_c == c && auto_seq && ++auto_cnt >= 20) {
        auto_cnt = 0; (*auto_seq)++;
        const uint32_t w = (auto_w & ~0xff000000u) | ((uint32_t)(*auto_seq) << 24);
        cm_keyboard_input(c, w, auto_cfg, *us / 1000u, *us);
    }
    cm_tick(c, *us);
}
static void steps(CmCore *c, uint32_t *us, int n, uint8_t st, uint8_t temp)
{
    for (int i = 0; i < n; ++i) step(c, us, st, temp);
}
static void press_confirm(CmCore *c, uint32_t *us, uint8_t *seq, uint32_t cfg, uint16_t keys, bool press)
{
    /* place non-confirm frame then confirm rising edge in one step sequence */
    kin(c, mkword(5, keys, *seq, true, false), cfg, seq, *us);
    if (press) { kin(c, mkword(5, keys, *seq, true, true), cfg, seq, *us); }
    step(c, us, 1, 25);
}
static void init_climb(CmCore *c, uint32_t *us, uint8_t *seq, uint32_t cfg)
{
    cm_init(c, 0); auto_c = NULL; auto_seq = NULL; *us = 0; *seq = 0;
    g_leg_x[0] = g_leg_x[1] = 0.0f; g_trk_om[0] = g_trk_om[1] = 0.0f;
    for (int i = 0; i < 5; ++i) step(c, us, 0, 25);
    kin(c, mkword(5, 0, *seq, false, false), cfg, seq, *us);
    kin(c, mkword(5, 0, *seq, true, false), cfg, seq, *us);
    steps(c, us, 20, 1, 25);
}
int main(void)
{
    const uint32_t cfg = cm_config_word(3, 3);
    CmCore c; uint32_t us; uint8_t seq;

    /* 1) A阶段：T解锁仅捕获，不按授权不自动回水平；第一次G授权，到位后第二次G进B */
    init_climb(&c, &us, &seq, cfg);
    g_leg_x[0] = -0.05f; g_leg_x[1] = -0.05f;
    c.leg_ref[0] = c.leg_ref[1] = -0.05f;
    steps(&c, &us, 30, 1, 25);
    CHECK(c.mode == CM_MODE_CLIMB && c.stage == CM_STAGE_A && c.leg_enable);
    CHECK(fabsf(c.leg_ref[0] + 0.05f) < 0.01f && !c.a_level_authorized); /* 未授权不动 */
    press_confirm(&c, &us, &seq, cfg, CM_K_SPACE, true);
    CHECK(c.stage == CM_STAGE_A && c.a_level_authorized);
    steps(&c, &us, 120, 1, 25);
    CHECK(c.leg_ref[0] > -0.048f); /* 授权后才开始回水平 */
    g_leg_x[0] = g_leg_x[1] = 0.0f;
    steps(&c, &us, 900, 1, 25);
    CHECK(c.a_level_done);
    press_confirm(&c, &us, &seq, cfg, CM_K_SPACE, true);
    CHECK(c.stage == CM_STAGE_B && !c.a_level_authorized);

    /* 2) B：无W时只有空格不能自动前后动；外环输出为0；腿外环为0 */
    cm_imu_update(&c, true, 0.20f, 0.02f, 0.1f, 0.0f, 0.1f, 0.0f, us);
    steps(&c, &us, 200, 1, 25);
    CHECK(fabsf(c.trk_ref[0]) < 1e-4f && fabsf(c.trk_ref[1]) < 1e-4f);
    CHECK(c.outer_trk_pitch_corr == 0.0f && c.outer_trk_yaw_diff == 0.0f);
    CHECK(c.outer_leg_att_pitch == 0.0f && c.outer_leg_att_roll == 0.0f);
    /* W：履带前进，pitch降速非负不反向，yaw差速受限且两履带同向 */
    g_trk_om[0] = g_trk_om[1] = 1.0f;
    kin(&c, mkword(5, CM_K_SPACE | CM_K_W, seq, true, false), cfg, &seq, us);
    steps(&c, &us, 100, 1, 25);
    CHECK(c.trk_ref[0] > 0.0f && c.trk_ref[1] > 0.0f);
    CHECK(c.outer_trk_pitch_corr <= 0.0f);
    CHECK(fabsf(c.outer_trk_yaw_diff) <= 0.25f * fmaxf(fabsf(c.trk_ref[0]), 1e-4f) + 0.05f);
    CHECK(c.outer_leg_att_pitch == 0.0f); /* B不自动改腿 */
    /* 松开W保持空格：履带参考减到0，不再有自动推进；后腿仍保持 */
    kin(&c, mkword(5, CM_K_SPACE, seq, true, false), cfg, &seq, us);
    g_trk_om[0] = g_trk_om[1] = 0.0f;
    steps(&c, &us, 600, 1, 25);
    CHECK(fabsf(c.trk_ref[0]) < 0.03f && fabsf(c.trk_ref[1]) < 0.03f);

    /* 3) B->C：中立停稳G；C无W不自动，W才自动腿pitch，手动F优先 */
    press_confirm(&c, &us, &seq, cfg, CM_K_SPACE, true);
    CHECK(c.stage == CM_STAGE_C);
    kin(&c, mkword(5, CM_K_SPACE, seq, true, false), cfg, &seq, us);
    steps(&c, &us, 60, 1, 25);
    CHECK(c.outer_leg_att_pitch == 0.0f); /* 无W不自动改腿 */
    const float ref_before = c.leg_ref[0];
    kin(&c, mkword(5, CM_K_SPACE | CM_K_W, seq, true, false), cfg, &seq, us);
    steps(&c, &us, 100, 1, 25);
    CHECK(c.outer_leg_att_pitch > 0.0f); /* pitch正抬头->共同蹬伸 */
    CHECK(c.leg_ref[0] > ref_before);
    const float ref_auto = c.leg_ref[0];
    kin(&c, mkword(5, CM_K_SPACE | CM_K_W | CM_K_F, seq, true, false), cfg, &seq, us);
    steps(&c, &us, 80, 1, 25);
    CHECK(c.outer_leg_att_pitch == 0.0f); /* 手动优先，不叠加自动 */
    CHECK(c.leg_ref[0] < ref_auto);

    /* 4) C->D 停稳G；D仅W前移、腿锁参考；D->E G；E仅F收腿、R忽略；收腿到位G->F；F前两轮 */
    kin(&c, mkword(5, CM_K_SPACE, seq, true, false), cfg, &seq, us);
    steps(&c, &us, 50, 1, 25);
    press_confirm(&c, &us, &seq, cfg, CM_K_SPACE, true);
    CHECK(c.stage == CM_STAGE_D);
    const float d_leg = c.leg_ref[0];
    kin(&c, mkword(5, CM_K_SPACE | CM_K_W | CM_K_R, seq, true, false), cfg, &seq, us);
    steps(&c, &us, 300, 1, 25);
    CHECK(c.wheel_mode == CM_WHEEL_SPEED && c.wheel_rpm_cmd[0] > 10.0f && fabsf(c.trk_ref[0]) < 0.03f);
    CHECK(fabsf(c.leg_ref[0] - d_leg) < 1e-4f); /* D腿不手动/不自动 */
    kin(&c, mkword(5, CM_K_SPACE, seq, true, false), cfg, &seq, us);
    steps(&c, &us, 50, 1, 25);
    press_confirm(&c, &us, &seq, cfg, CM_K_SPACE, true);
    CHECK(c.stage == CM_STAGE_E && c.wheel_mode == CM_WHEEL_HOLD);
    const float e_leg = c.leg_ref[0];
    kin(&c, mkword(5, CM_K_SPACE | CM_K_R, seq, true, false), cfg, &seq, us);
    steps(&c, &us, 60, 1, 25);
    CHECK(fabsf(c.leg_ref[0] - e_leg) < 1e-4f);
    /* 直接置于收腿完成状态（避免反馈跟踪测试复杂度）后G */
    c.leg_ref[0] = c.leg_ref[1] = -0.03f; g_leg_x[0] = g_leg_x[1] = -0.03f;
    steps(&c, &us, 5, 1, 25);
    press_confirm(&c, &us, &seq, cfg, CM_K_SPACE, true);
    CHECK(c.stage == CM_STAGE_F);
    kin(&c, mkword(5, CM_K_SPACE | CM_K_W, seq, true, false), cfg, &seq, us);
    steps(&c, &us, 20, 1, 25);
    CHECK(c.wheel_mode == CM_WHEEL_SPEED && c.wheel_rpm_cmd[0] > 5.0f && fabsf(c.wheel_rpm_cmd[2]) < 0.01f);

    /* 5) 80°C故障：SAFE_HOLD但超温轴零输出；reset需逐设备请求+新鲜ACK */
    step(&c, &us, 80, 80);
    CHECK(c.fault == CM_FAULT_TEMP && c.safe_hold);
    step(&c, &us, 1, 80);
    CHECK(c.leg_enable && fabsf(c.leg_torque_cmd[0]) < 1e-6f && fabsf(c.leg_torque_cmd[1]) < 1e-6f);
    CHECK(c.wheel_mode == CM_WHEEL_HOLD);
    CHECK(!cm_reset(&c, us)); /* 开始reset事务但未ACK */
    CHECK(c.reset_pending);
    for (uint8_t id = 1; id <= 4; ++id) cm_set_disable_sent(&c, id, us);
    CHECK(!cm_reset(&c, us + 1000)); /* 仍无ACK */
    feed(&c, 1, us + 2000, 25, true); /* 四轴status0新鲜ACK */
    CHECK(cm_reset(&c, us + 3000));
    CHECK(c.mode == CM_MODE_OFF && !c.safe_hold && !c.leg_enable && c.fault == CM_FAULT_NONE && !c.reset_pending);

    /* 6) 模式1四轮与后腿关闭、模式2手动 */
    cm_init(&c, 0); auto_c = NULL; auto_seq = NULL; us = 0; seq = 0; g_leg_x[0]=g_leg_x[1]=0; g_trk_om[0]=g_trk_om[1]=0;
    for (int i = 0; i < 5; ++i) step(&c, &us, 0, 25);
    kin(&c, mkword(1, 0, seq, false, false), cfg, &seq, us);
    kin(&c, mkword(1, 0, seq, true, false), cfg, &seq, us);
    steps(&c, &us, 20, 1, 25);
    kin(&c, mkword(1, CM_K_SPACE | CM_K_W, seq, true, false), cfg, &seq, us);
    steps(&c, &us, 20, 1, 25);
    CHECK(c.wheel_mode == CM_WHEEL_SPEED && c.wheel_rpm_cmd[0] > 50.0f && c.wheel_rpm_cmd[1] > 50.0f);
    CHECK(!c.track_enable && !c.leg_enable && c.leg_torque_cmd[0] == 0.0f);
    cm_init(&c, 0); auto_c = NULL; auto_seq = NULL; us = 0; seq = 0;
    for (int i = 0; i < 5; ++i) step(&c, &us, 0, 25);
    kin(&c, mkword(2, 0, seq, false, false), cm_config_word(0, 3), &seq, us);
    kin(&c, mkword(2, 0, seq, true, false), cm_config_word(0, 3), &seq, us);
    steps(&c, &us, 10, 1, 25);
    kin(&c, mkword(2, CM_K_SPACE | CM_K_W, seq, true, false), cm_config_word(0, 3), &seq, us);
    steps(&c, &us, 200, 1, 25);
    CHECK(c.track_enable && c.leg_enable && c.trk_ref[0] > 0.05f);

    /* 7) 横滚保护：>2°降速不故障，>3°持续300ms->SAFE_HOLD/SYNC */
    init_climb(&c, &us, &seq, cfg);
    cm_imu_update(&c, true, 0.0f, 0.04f, 0.0f, 0.0f, 0.0f, 0.0f, us);
    steps(&c, &us, 10, 1, 25);
    CHECK(c.fault == CM_FAULT_NONE && c.imu_valid);
    cm_imu_update(&c, true, 0.0f, 0.07f, 0.0f, 0.0f, 0.0f, 0.0f, us);
    steps(&c, &us, 350, 1, 25);
    CHECK(c.fault == CM_FAULT_SYNC && c.safe_hold && c.wheel_mode == CM_WHEEL_HOLD);
    if (fails) { printf("FAILED %d\n", fails); return 1; }
    printf("ok climb core host tests\n"); return 0;
}
