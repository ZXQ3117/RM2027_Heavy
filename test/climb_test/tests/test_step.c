/* TASK-027 第9-11节 step_can2_no_50w 核心回归 */
#include "cm_core.h"
#include "cm_keyboard.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

static int fails = 0;
#define CHECK(c) do { if (!(c)) { printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #c); fails++; } } while (0)
#define PI 3.14159265358979323846f

static float g_leg_x[2] = {-0.02174f, 0.02785f};
static float g_trk_om[2] = {0.0f, 0.0f};
static float g_wheel_omega[4] = {0,0,0,0};
static bool g_wheel_valid[4] = {true,true,true,true};
static bool g_hold_ready = false;
static uint16_t g_trk_tq_raw[2] = {2048u, 2048u};
static uint32_t g_us = 0;
static uint8_t g_gear = 5, g_stage_code = 0, g_reqseq = 0, g_word_seq = 0;
static bool g_arm = false;
static CmCore *g_c = NULL;
static void publish(void);

static void feed(uint32_t us, uint8_t status)
{
    CmCore *c = g_c;
    for (unsigned i = 0; i < 2; ++i) {
        const float raw_phys = (i == 0) ? -g_trk_om[0] : g_trk_om[1];
        const uint16_t vr = (uint16_t)(((raw_phys / 30.0f) + 1.0f) * 0.5f * 4095.0f);
        cm_track_feedback(c, (uint8_t)i, 32768, vr, g_trk_tq_raw[i], status, 25, 25, us, us);
        const int32_t raw = (i == 0) ? (int32_t)(CM_LEG_HOME_LEFT + g_leg_x[0] * (65535.0f / 25.0f))
                                     : (int32_t)(CM_LEG_HOME_RIGHT - g_leg_x[1] * (65535.0f / 25.0f));
        cm_leg_feedback(c, (uint8_t)i, (uint16_t)raw, 2048, 2048, status, 25, 25, us, us);
    }
    bool ok[4];
    for (unsigned i = 0; i < 4; ++i) ok[i] = g_wheel_valid[i];
    cm_wheel_feedback_state(c, g_wheel_omega, ok, (const uint32_t[4]){us, us, us, us});
    cm_wheel_hold_ready_update(c, g_hold_ready);
    cm_imu_update(c, true, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, us);
    (void)PI;
}
static void step_n(int n, uint8_t status)
{
    CmCore *c = g_c;
    for (int i = 0; i < n; ++i) {
        g_us += 1000u;
        if ((g_us % 20000u) < 1000u) publish();
        feed(g_us, status);
        cm_tick(c, g_us);
    }
}
static uint16_t g_keys_full = 0;
static void publish_impl(bool confirm)
{
    g_word_seq++;
    uint32_t w = (uint32_t)(g_keys_full & 0xfffu) | (((uint32_t)g_gear & 7u) << 12) |
                 (((uint32_t)g_word_seq) << 24);
    if (g_arm) w |= CM_K_ARM;
    if (confirm) w |= CM_K_CONFIRM;
    cm_keyboard_input(g_c, w, cm_config_word_step(3, 3, g_stage_code, g_reqseq), g_us / 1000u, g_us);
}
static void publish(void) { publish_impl(false); }
static void stage_req(uint8_t code)
{
    g_stage_code = code;
    g_reqseq = (uint8_t)((g_reqseq + 1u) & 0x7fu);
    if (g_reqseq == 0u) g_reqseq = 1u;
    publish();
    g_stage_code = 0;
}
static void keys(uint16_t k) { g_keys_full = k; publish(); }
static void stage_req_with_keys(uint8_t code, uint16_t k)
{
    g_keys_full = k;
    g_stage_code = code;
    g_reqseq = (uint8_t)((g_reqseq + 1u) & 0x7fu);
    if (g_reqseq == 0u) g_reqseq = 1u;
    publish_impl(false);
    g_stage_code = 0;
}
static void step(int n) { step_n(n, 1); }
static void pulse_confirm(bool held_space)
{
    keys(held_space ? CM_K_SPACE : 0);
    publish_impl(true);
    step(1);
    publish_impl(false);
    step(2);
}
static void init_core(CmCore *c)
{
    g_c = c; g_us = 0; g_gear = 5; g_keys_full = 0; g_stage_code = 0;
    g_reqseq = 0; g_word_seq = 0; g_arm = false; g_hold_ready = false;
    g_leg_x[0] = CM_PARK_REF_L; g_leg_x[1] = CM_PARK_REF_R;
    g_trk_om[0] = g_trk_om[1] = 0.0f;
    g_trk_tq_raw[0] = g_trk_tq_raw[1] = 2048u;
    for (int i = 0; i < 4; ++i) { g_wheel_omega[i] = 0.0f; g_wheel_valid[i] = true; }
    cm_init(c, 0);
    feed(0, 1);
    step(5);
}
static void unlock_mode5(CmCore *c)
{
    init_core(c);
    g_gear = 5; g_arm = false; keys(0);
    step(3);
    g_arm = true; keys(0);
    step(5);
    CHECK(c->kb.armed && c->mode == CM_MODE_CLIMB && c->stage == CM_STAGE_A);
    CHECK(fabsf(c->torque_tier_limit - 4.0f) < 1e-4f);
}

int main(void)
{
    CmCore c;

    /* 1) 版本匹配/模式5限矩档：旧0xB7拒绝解锁；新0xB8接受；gear5=>4.0，gear2=>2.0 */
    init_core(&c);
    g_arm = true; g_gear = 5;
    g_word_seq++;
    cm_keyboard_input(&c, (uint32_t)CM_K_ARM | (5u << 12) | ((uint32_t)g_word_seq << 24),
                      cm_config_word(3, 3), g_us / 1000u, g_us);
    CHECK(!c.kb.armed && c.mode == CM_MODE_OFF);
    init_core(&c);
    g_gear = 5; g_keys_full = 0; publish();
    CHECK(fabsf(c.torque_tier_limit - 4.0f) < 1e-4f);
    g_gear = 2; publish();
    CHECK(fabsf(c.torque_tier_limit - 2.0f) < 1e-4f);
    g_gear = 4; publish();
    CHECK(fabsf(c.torque_tier_limit - 2.0f) < 1e-4f);
    init_core(&c);
    g_gear = 2; g_arm = false; publish(); step(2);
    g_arm = true; publish(); step(5);
    CHECK(c.mode == CM_MODE_MANUAL && c.kb.armed && fabsf(c.torque_tier_limit - 2.0f) < 1e-4f);

    /* 2) A阶段选阶段：未解锁拒绝；A幂等；B接受；C/jump/back/conflict拒绝 */
    init_core(&c);
    g_gear = 5; g_keys_full = 0; publish(); step(2);
    stage_req(CM_STAGE_KEY_B); step(2);
    CHECK(c.stage == CM_STAGE_A && c.stage_result == CM_STAGE_RES_REJECTED &&
          c.stage_reject == CM_STAGE_REJ_NOT_ARMED);
    unlock_mode5(&c);
    stage_req(CM_STAGE_KEY_A); step(2);
    CHECK(c.stage == CM_STAGE_A && c.stage_result == CM_STAGE_RES_IDEMPOTENT);
    stage_req(3); step(2); /* C */
    CHECK(c.stage == CM_STAGE_A && c.stage_result == CM_STAGE_RES_REJECTED &&
          c.stage_reject == CM_STAGE_REJ_C_UNAVAILABLE && c.stage_motion_inhibit);
    /* 重新选A清除inhibit */
    stage_req(CM_STAGE_KEY_A); step(2);
    CHECK(c.stage == CM_STAGE_A && !c.stage_motion_inhibit);
    stage_req(CM_STAGE_KEY_D); step(2); /* A->D jump */
    CHECK(c.stage == CM_STAGE_A && c.stage_reject == CM_STAGE_REJ_JUMP && c.stage_motion_inhibit);
    stage_req(CM_STAGE_KEY_A); step(2);
    stage_req(CM_STAGE_KEY_CONFLICT); step(2);
    CHECK(c.stage_reject == CM_STAGE_REJ_CONFLICT && c.stage_motion_inhibit);
    stage_req(CM_STAGE_KEY_A); step(2);

    /* 旧W按住跨段：拒绝KEYS_HELD并冻结推进；松开后重新选B接受 */
    keys(CM_K_SPACE | CM_K_W); step(20);
    CHECK(c.wheel_mode == CM_WHEEL_SPEED && c.wheel_rpm_cmd[0] > 10.0f);
    stage_req(CM_STAGE_KEY_B); step(3);
    CHECK(c.stage == CM_STAGE_A && c.stage_reject == CM_STAGE_REJ_KEYS_HELD && c.stage_motion_inhibit);
    CHECK(c.wheel_mode == CM_WHEEL_HOLD && fabsf(c.wheel_rpm_cmd[0]) < 1e-6f);
    keys(CM_K_SPACE); step(3);
    CHECK(c.wheel_mode == CM_WHEEL_HOLD && c.stage == CM_STAGE_A && c.stage_motion_inhibit);
    stage_req(CM_STAGE_KEY_B); step(3);
    CHECK(c.stage == CM_STAGE_B && c.stage_result == CM_STAGE_RES_ACCEPTED && !c.stage_motion_inhibit);
    /* B阶段幂等：不重置阶段进入时间/积分/参考 */
    const uint32_t entry_b = c.stage_entry_us;
    c.trk_integral[0] = 0.123f; c.trk_ref[0] = 0.456f;
    stage_req(CM_STAGE_KEY_B); step(2);
    CHECK(c.stage_result == CM_STAGE_RES_IDEMPOTENT && c.stage_entry_us == entry_b);
    CHECK(fabsf(c.trk_ref[0] - 0.456f) < 0.2f); /* 幂等请求不主动清参考/积分 */

    /* B：W履带牵引，麦轮自由；W+R同时伸腿，Down收腿；自然停车左右零偏不冻结同步 */
    keys(CM_K_SPACE | CM_K_W); step(100);
    CHECK(c.trk_ref[0] > 0.05f && c.trk_ref[1] > 0.05f && c.wheel_mode == CM_WHEEL_OFF);
    const float leg0_start = c.leg_ref[0];
    keys(CM_K_SPACE | CM_K_R); step(100);
    CHECK(c.leg_ref[0] > leg0_start + 0.005f && c.fault == CM_FAULT_NONE);
    CHECK(fabsf(c.leg_ref[0] - c.leg_ref[1]) > 0.03f); /* 自然零偏保留 */
    const float leg0_up = c.leg_ref[0];
    keys(CM_K_SPACE | CM_K_F); step(100); /* Down arrow -> K_F收腿 */
    CHECK(c.leg_ref[0] < leg0_up - 0.005f && c.fault == CM_FAULT_NONE);
    /* 同步保护保留：仅单侧相对行程超3°->SYNC故障；此处验证正常双腿无故障 */
    CHECK(c.fault == CM_FAULT_NONE);

    /* G在非F阶段拒绝，不跨段 */
    keys(CM_K_SPACE); step(5);
    /* 先释放旧运动键（上面keys已Space） */
    pulse_confirm(true);
    CHECK(c.stage == CM_STAGE_B && c.stage_result == CM_STAGE_RES_CONFIRM_REJ &&
          c.stage_reject == CM_CFM_WRONG_STAGE);

    /* B->A倒退拒绝；B->D允许（直接到D） */
    keys(CM_K_SPACE); step(2);
    stage_req(CM_STAGE_KEY_A); step(2);
    CHECK(c.stage == CM_STAGE_B && c.stage_reject == CM_STAGE_REJ_BACK);
    stage_req(CM_STAGE_KEY_B); step(2); /* 清除inhibit */
    CHECK(c.stage == CM_STAGE_B && !c.stage_motion_inhibit);
    keys(CM_K_SPACE); stage_req(CM_STAGE_KEY_D); step(3);
    CHECK(c.stage == CM_STAGE_D);
    keys(CM_K_SPACE | CM_K_W); step(100);
    CHECK(c.wheel_mode == CM_WHEEL_SPEED && c.wheel_rpm_cmd[0] > 10.0f);
    CHECK(c.track_enable && fabsf(c.trk_ref[0]) < 0.50f);
    step(700);
    CHECK(fabsf(c.trk_ref[0]) < 0.03f); /* 履带牵引平滑退出至0 */

    /* D->E：轮组HOLD；未建立驻车/未停稳不开始收腿；建立后Down收腿并受停车参考下限保护 */
    keys(CM_K_SPACE); step(10);
    stage_req(CM_STAGE_KEY_E); step(3);
    CHECK(c.stage == CM_STAGE_E && c.wheel_mode == CM_WHEEL_HOLD);
    /* 让腿处于伸展位置以便收腿 */
    c.leg_ref[0] = 0.15f; c.leg_ref[1] = 0.15f; g_leg_x[0] = 0.15f; g_leg_x[1] = 0.15f;
    c.leg_sync_base_x[0] = c.leg_sync_base_x[1] = 0.15f;
    step(3);
    g_hold_ready = false;
    keys(CM_K_SPACE | CM_K_F); step(50);
    CHECK(c.leg_ref[0] > 0.14f && c.leg_ref[1] > 0.14f); /* 驻车未建立不收腿 */
    g_hold_ready = true;
    g_wheel_omega[0] = 0.2f; step(20);
    CHECK(c.leg_ref[0] > 0.14f); /* 未停稳不收腿 */
    g_wheel_omega[0] = 0.0f; step(5);
    keys(CM_K_SPACE | CM_K_F); step(1500); /* 持续按住下箭头收腿到停车参考 */
    CHECK(c.leg_ref[0] < 0.14f && c.leg_ref[1] < 0.14f);
    CHECK(c.leg_ref[0] >= CM_PARK_REF_L - 1e-4f && c.leg_ref[1] >= CM_PARK_REF_R - 1e-4f);
    CHECK(fabsf(c.leg_ref[0] - CM_PARK_REF_L) < 0.011f &&
          fabsf(c.leg_ref[1] - CM_PARK_REF_R) < 0.011f);
    keys(CM_K_SPACE); step(5);

    /* E->F：条件不满足拒绝；腿回停车参考/停稳/跟踪、轮HOLD与停稳满足后接受 */
    /* 先制造非停车姿态拒绝 */
    c.leg_ref[0] = c.leg_ref[1] = 0.10f; g_leg_x[0] = g_leg_x[1] = 0.10f; step(5);
    stage_req(CM_STAGE_KEY_F); step(3);
    CHECK(c.stage == CM_STAGE_E && c.stage_result == CM_STAGE_RES_REJECTED);
    stage_req(CM_STAGE_KEY_E); step(2); /* 清除inhibit且幂等 */
    CHECK(c.stage == CM_STAGE_E && !c.stage_motion_inhibit);
    c.leg_ref[0] = g_leg_x[0] = CM_PARK_REF_L;
    c.leg_ref[1] = g_leg_x[1] = CM_PARK_REF_R;
    g_leg_x[0] = c.leg_ref[0]; g_leg_x[1] = c.leg_ref[1];
    g_hold_ready = true;
    for (int i=0;i<4;++i) g_wheel_omega[i]=0.0f;
    g_trk_om[0]=g_trk_om[1]=0.0f;
    step(20);
    keys(CM_K_SPACE); stage_req(CM_STAGE_KEY_F); step(3);
    CHECK(c.stage == CM_STAGE_F && c.stage_result == CM_STAGE_RES_ACCEPTED);

    /* F：前两轮驱动，后轮mask0x03自由；实测后轮滚动150ms后平滑接入，先跟随实测再过渡 */
    keys(CM_K_SPACE | CM_K_W); step(50);
    CHECK(c.wheel_mode == CM_WHEEL_SPEED && c.wheel_mask_cmd == 0x03u);
    CHECK(c.wheel_rpm_cmd[0] > 5.0f && fabsf(c.wheel_rpm_cmd[2]) < 1e-6f);
    g_wheel_omega[2] = 0.5f; g_wheel_omega[3] = 0.5f;
    step(200);
    CHECK(c.f_rear_engaged && c.wheel_mask_cmd == 0x0Fu);
    const float rear_initial = c.wheel_rpm_cmd[2];
    CHECK(rear_initial > 0.0f); /* 从实测轮速接入，非零速闭环制动 */
    step(500);
    CHECK(c.wheel_rpm_cmd[2] > rear_initial); /* 平滑过渡到完整目标 */

    /* F阶段G：运动中拒绝；停稳中立G->DONE */
    keys(CM_K_SPACE | CM_K_W);
    pulse_confirm(true);
    CHECK(c.stage == CM_STAGE_F && c.stage_result == CM_STAGE_RES_CONFIRM_REJ);
    keys(CM_K_SPACE);
    if (c.stage_motion_inhibit) { stage_req(CM_STAGE_KEY_F); step(2); }
    for (int i=0;i<4;++i) g_wheel_omega[i]=0.0f;
    g_trk_om[0]=g_trk_om[1]=0.0f;
    c.leg_ref[0]=CM_PARK_REF_L; c.leg_ref[1]=CM_PARK_REF_R;
    g_leg_x[0]=CM_PARK_REF_L; g_leg_x[1]=CM_PARK_REF_R;
    step(20);
    keys(CM_K_SPACE); pulse_confirm(true);
    CHECK(c.stage == CM_STAGE_DONE && c.end_reason == CM_END_DONE &&
          c.stage_result == CM_STAGE_RES_CONFIRM_OK);

    /* 快速操作：按B后紧接W(同一帧新按下W，上一帧仅空格)应同帧接受并出力 */
    init_core(&c);
    unlock_mode5(&c);
    keys(CM_K_SPACE); step(3);
    stage_req_with_keys(CM_STAGE_KEY_B, CM_K_SPACE | CM_K_W); step(100);
    CHECK(c.stage == CM_STAGE_B && c.stage_result == CM_STAGE_RES_ACCEPTED &&
          c.stage_motion_inhibit == false && c.trk_ref[0] > 0.05f);

    /* 第10节：模式5默认4.0N·m；MIT命令不越限；反馈>4.3N·m持续200ms触发越限故障 */
    CHECK(fabsf(c.trk_limit_nm - 4.0f) < 1e-4f);
    for (unsigned i = 0; i < 2; ++i)
        CHECK(fabsf(c.trk_torque_cmd[i]) <= 4.0f + 0.02f);
    g_trk_tq_raw[1] = 3000u; /* torque_fb>4.3N·m (右履带sign+) */
    step(250);
    CHECK(c.fault == CM_FAULT_TORQUE && c.safe_hold);

    /* 模式2保持原键位/2.0N·m限矩，不受模式5新协议影响 */
    init_core(&c);
    g_gear = 2; g_arm = false; keys(0); step(2);
    g_arm = true; keys(0); step(5);
    CHECK(c.mode == CM_MODE_MANUAL && fabsf(c.torque_tier_limit - 2.0f) < 1e-4f);
    keys(CM_K_SPACE | CM_K_W | CM_K_R); step(100);
    CHECK(c.trk_ref[0] > 0.05f && fabsf(c.trk_torque_cmd[0]) <= 2.0f + 0.02f);
    const float m2_leg0 = c.leg_ref[0];
    step(100);
    CHECK(c.leg_ref[0] > m2_leg0);

    /* 3) 急停/故障优先：阶段请求不改变阶段并记录SAFE/不可用 */
    init_core(&c);
    unlock_mode5(&c);
    cm_estop(&c, g_us);
    step(2);
    keys(CM_K_SPACE); stage_req(CM_STAGE_KEY_B); step(2);
    CHECK(c.fault == CM_FAULT_ESTOP && c.stage == CM_STAGE_A && c.stage_motion_inhibit == false);
    CHECK(c.stage_result == CM_STAGE_RES_REJECTED);

    if (fails) { printf("FAILED %d\n", fails); return 1; }
    printf("ok step_can2_no_50w core host tests\n");
    return 0;
}
