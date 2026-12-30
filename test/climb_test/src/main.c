/* TASK-027 MC02 履带后腿联合爬坡固件
 * CAN3 ID1右履带/ID2左履带 DM4310 + ID4左关节/ID3右关节 DM4340，外部合成力矩 kp=kd=0；
 * CAN1 四麦轮 M3508/C620；电脑键鼠/SWD 邮箱输入（GUI）,串口诊断/状态/50Hz HR。
 * 默认上电全部失能、四轮零输出；保护/失联/松开空格进入支撑保持(safe_hold)而非直接失能，
 * 需操作手外部可靠承托后显式复位 z / GUI reset。 */
#include "main.h"
#include "fdcan.h"
#include "gpio.h"
#include "Board/Mc02CanBus.h"
#include "cm_core.h"
#include "cm_remote.h"
#include "lns_power.h"
#include "walk_power_io.h"
#include "cm_rc.h"
#include "cm_sbus_hw.h"
#include "cm_imu.h"
#include "lp_core.h"
#include "walk_sched.h"
#include "single_dap_app.h"
#ifndef CLIMB_DAMIAO_BUS
#define CLIMB_DAMIAO_BUS MC02_CAN_BUS3 /* 历史单板CAN3；新单板映射构建传 MC02_CAN_BUS2 */
#endif

/* 遥控(SBUS/ET06)逻辑保留在 cm_rc/cm_sbus_hw/cm_core REMOTE 分支中；
 * 当前关闭硬件接收与遥控仲裁，恢复电脑键鼠/GUI SWD 邮箱操控。
 * 需要重新启用遥控时改 1 并重新编译。 */
#ifndef CM_RC_HW_ENABLE
#define CM_RC_HW_ENABLE 0
#endif
#include "mh_core.h"
#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#define UART_BRR_115200 1042u
#define UART_TX_RING 4096u
#define C3_GAP_US 1000u
#define C3_TX_DONE 100u
#define C3_TX_FAIL 101u

volatile CmDapMailbox g_cm_mailbox; /* SWD 符号，GUI 读写；不放在 static */
#if defined(CM_STEP_POLICY)
volatile uint32_t g_cm_step_policy_build = 0x53544550u; /* GUI识别step_can2_no_50w构建 */
#endif
static CmCore cm; static MhCore mh; static CmRcState rc; static CmImuState imu;
#if defined(CM_WALK_POLICY)
static LpCore lp;
static bool lp_owned;
static WalkSched g_walk_sched;
static WcsCmd g_c3_cmd;
static uint8_t lp_stage_seen;
static bool g_walk_reset_zero_wait;
static uint32_t g_walk_reset_zero_base, g_walk_reset_zero_deadline;
#define WALK_LEG_GEAR_IDX 2u /* 5°档首轮候选；串口6/7/8/9可切20/30/40/5° */
#define WALK_LEG_TORQUE_LIMIT_NM 20.0f /* 20N·m短时试验档，持续能力另测 */
static uint8_t g_walk_leg_gear_idx = WALK_LEG_GEAR_IDX;
#endif
static uint32_t rx_ignore_until_us;
static Mc02CanTxRequest c1_req, c3_req;
static bool c1_pending, c3_pending;
static uint8_t c3_kind, c3_dev;
static uint32_t c3_last_tx_us, last_tick_us, last_status_us, last_hr_us;
static uint32_t c1_tx_done, c1_tx_fail, c3_tx_ok, c3_tx_fail;
static bool hires_on;
static uint32_t hb_seq = 1u;
static uint32_t last_mb_cmd_seq;
static uint32_t reset_retry_until_us;
static uint32_t confirm_reject_seen;
static LnsPowerModel g_power_model = {
    .calibrated_chassis = false, /* P0: 系数未标定，模型无效必须明示；测量源待接入 */
    .calibrated_joint = false,
    .work_w = 40.0f, .limit_w = 50.0f,
};
static LnsPowerDomainResult g_power_chassis, g_power_joint;
static float g_power_scale = 1.0f;
static float g_power_advised_scale = 1.0f;
static bool g_mode5_power_bypass;
static bool g_walk_power_ok;
static float g_walk_power_scale;
/* walk模式(虚拟功率调试)轮组电流上限：横移/转向静摩擦大，1500raw饱和仍带不动；
 * 提高到3000raw(约3.7A/轮，M3508可承受)；旧climb模式保持1500raw不变。 */
#define WALK_CURRENT_LIMIT_BASE 3000.0f
#define CLIMB_CURRENT_LIMIT_BASE 1500.0f
#define WALK_BRAKE_CURRENT_LIMIT 750.0f /* 数据失效/硬限时必要制动电流上限；仅为电流上限，不作50W证明 */
static float g_walk_current_limit = WALK_CURRENT_LIMIT_BASE;
static float g_walk_drive_current_limit = WALK_CURRENT_LIMIT_BASE;
static float g_walk_brake_current_limit;
static bool g_walk_brake_only;
static uint32_t g_walk_gate_seen;
static uint32_t g_last_wd_us;
#if defined(CM_WALK_POLICY)
/* TASK-033 功率实测/标定输入（串口 $M / $K / $Z）与峰值记录；测量须≥50Hz刷新，
 * 超过 LNS_POWER_STALE_US(20ms) 视为过期失效并受控停止。 */
static LnsPowerSample2 g_power_meas;
static float g_power_peak_demand_w, g_power_peak_limited_w;
static float g_power_min_scale = 1.0f;
static WalkPowerIo g_power_io;
#endif
static void power_update(uint32_t now)
{
    LnsWheelPowerInput wp[4];
    for (unsigned i = 0; i < 4; ++i) {
        wp[i].current_raw = (float)mh.w[i].raw_current;
        wp[i].rpm = mh.w[i].rpm_filt;
        wp[i].status_known = mh.w[i].have_raw; wp[i].valid = mh.w[i].have_raw;
        wp[i].fault = false; wp[i].enabled = (mh.wheel_mask >> i) & 1u; wp[i].stamp_us = mh.w[i].last_fb_us;
    }
    LnsDmPowerInput tr[2], jt[2];
    for (unsigned i = 0; i < 2; ++i) {
        tr[i].torque_nm = cm.trk[i].torque_fb; tr[i].speed_radps = cm.trk[i].omega;
        tr[i].status_known = cm.trk[i].valid; tr[i].valid = cm.trk[i].valid;
        tr[i].fault = false; tr[i].enabled = cm.track_enable; tr[i].stamp_us = cm.trk[i].last_fb_us;
        jt[i].torque_nm = cm.leg[i].torque; jt[i].speed_radps = cm.leg[i].vel;
        jt[i].status_known = cm.leg[i].valid; jt[i].valid = cm.leg[i].valid;
        jt[i].fault = false; jt[i].enabled = cm.leg_enable; jt[i].stamp_us = cm.leg[i].last_fb_us;
    }
    LnsPowerSample2 cmeas = {0}, jmeas = {0};
#if defined(CM_WALK_POLICY)
    if (!wpio_virtual_sample(&g_power_io, &g_power_meas, now))
        wpio_sample_freshness(&g_power_meas, now);
    cmeas = g_power_meas;
#endif
    lns_power_eval_chassis(&g_power_model, wp, tr, jt, &cmeas, &jmeas, now, &g_power_chassis, &g_power_joint);
#if defined(CM_WALK_POLICY)
    if (cm.mode == CM_MODE_OFF) {
        g_power_peak_demand_w = g_power_peak_limited_w = 0.0f;
        g_power_min_scale = 1.0f;
    }
    if (g_power_chassis.demand_w > g_power_peak_demand_w) g_power_peak_demand_w = g_power_chassis.demand_w;
    if (g_power_chassis.limited_w > g_power_peak_limited_w) g_power_peak_limited_w = g_power_chassis.limited_w;
    if ((g_power_chassis.model_valid || g_power_chassis.measured_valid) &&
        g_power_chassis.scale < g_power_min_scale) g_power_min_scale = g_power_chassis.scale;
#endif
    /* 行走域(四轮+两履带)统一缩放；模型/实测均无效时保持现有低速限幅并明示未验证，不冒充50W有效 */
    g_power_advised_scale = g_power_chassis.scale; /* 建议缩放：lns_power模型/实测计算值，始终保留 */
#if defined(CM_NO_POWER_LIMIT)
    /* 用户要求：当前测试取消全部50W功率限制；功率计算/记录继续保留，但不用于缩放或门禁 */
    g_mode5_power_bypass = true;
    g_power_scale = 1.0f;
    g_walk_power_ok = true;
    g_walk_power_scale = 1.0f;
#else
#if defined(CM_STEP_POLICY)
    /* 第9节：仅step_can2_no_50w构建且模式5实际输出系数固定1.0；功率计算/状态/超限/过期/冲突记录保留 */
    g_mode5_power_bypass = (cm.mode == CM_MODE_CLIMB);
#else
    g_mode5_power_bypass = false;
#endif
    {
        const bool pwr_valid = g_power_chassis.model_valid || g_power_chassis.measured_valid;
        g_power_scale = cm_power_output_scale(cm.mode, cm.stage, pwr_valid, g_power_chassis.scale);
    }
    g_walk_power_ok = g_power_chassis.model_valid || g_power_chassis.measured_valid;
    g_walk_power_scale = g_walk_power_ok ? g_power_chassis.scale : 0.0f;
#endif
}
static uint8_t dev_status[4] = {0,0,0,0};
static uint32_t dev_en_us[4] = {0,0,0,0};
static uint8_t mit_rr;
static uint8_t tx_ring[UART_TX_RING]; static uint16_t tx_head, tx_tail; static uint32_t tx_drops;

static void uart1_init(void)
{
    RCC->AHB4ENR |= RCC_AHB4ENR_GPIOAEN; (void)RCC->AHB4ENR;
    GPIOA->MODER = (GPIOA->MODER & ~((3u << 18) | (3u << 20))) | (2u << 18) | (2u << 20);
    GPIOA->AFR[1] = (GPIOA->AFR[1] & ~((0xfu << 4) | (0xfu << 8))) | (7u << 4) | (7u << 8);
    RCC->APB2ENR |= RCC_APB2ENR_USART1EN; (void)RCC->APB2ENR;
    USART1->CR1 = 0; USART1->CR2 = 0; USART1->CR3 = 0; USART1->BRR = UART_BRR_115200;
    USART1->CR1 = USART_CR1_UE | USART_CR1_TE | USART_CR1_RE;
}
static void uart_tx_poll(void)
{
    while (tx_tail != tx_head && (USART1->ISR & USART_ISR_TXE_TXFNF)) {
        USART1->TDR = (uint8_t)tx_ring[tx_tail];
        tx_tail = (uint16_t)((tx_tail + 1u) % UART_TX_RING);
    }
}
static void uart_push(const char *s, size_t n)
{
    const unsigned used = (unsigned)((tx_head + UART_TX_RING - tx_tail) % UART_TX_RING);
    if (n > (size_t)(UART_TX_RING - 1u - used)) { tx_drops++; return; }
    for (size_t i = 0; i < n; ++i) { tx_ring[tx_head] = (uint8_t)s[i]; tx_head = (uint16_t)((tx_head + 1u) % UART_TX_RING); }
}
static void uart_printf(const char *fmt, ...)
{
    char buf[1024]; va_list ap; va_start(ap, fmt); /* HR完整行约450字符，原360会截断且丢CRLF */
    int n = vsnprintf(buf, sizeof buf, fmt, ap); va_end(ap);
    if (n <= 0) return;
    if (n >= (int)sizeof buf) n = (int)sizeof buf - 1;
    uart_push(buf, (size_t)n);
}

static uint8_t dev_damiao_id(uint8_t dev_idx) { return (uint8_t)(dev_idx + 1u); } /* 0->ID1 ... 3->ID4 */
static float dev_wire_torque(const CmCore *c, uint8_t dev_idx)
{
    switch (dev_idx) {
    case 0: return +c->trk_torque_cmd[1]; /* ID1 右履带 sign +1 */
    case 1: return -c->trk_torque_cmd[0]; /* ID2 左履带 sign -1 */
    case 2: return -c->leg_torque_cmd[1]; /* ID3 右关节 伸腿+ => wire - */
    default: return +c->leg_torque_cmd[0]; /* ID4 左关节 伸腿+ => wire + */
    }
}

static bool submit_c3(uint8_t kind, uint8_t dev_idx, uint16_t can_id, const uint8_t data[8], uint32_t now)
{
    if (c3_pending || (uint32_t)(now - c3_last_tx_us) < C3_GAP_US) return false;
    if (Mc02Can_SendRequest(CLIMB_DAMIAO_BUS, can_id, 8u, data, &c3_req) != HAL_OK) {
        c3_tx_fail++; c3_last_tx_us = now; return false;
    }
    c3_pending = true; c3_kind = kind; c3_dev = dev_idx; c3_last_tx_us = now; return true;
}
static bool send_special(uint8_t dev_idx, uint8_t last, uint32_t now)
{
    uint8_t d[8] = {0xff,0xff,0xff,0xff,0xff,0xff,0xff,last};
    return submit_c3(last == 0xfdu ? 4u : (last == 0xfbu ? 1u : 2u), dev_idx, dev_damiao_id(dev_idx), d, now);
}
static bool send_mit_dev(uint8_t dev_idx, uint32_t now)
{
    const bool is_track = dev_idx < 2u;
    float wire = dev_wire_torque(&cm, dev_idx);
    if (is_track) wire *= g_power_scale; /* 行走域50W共享缩放；关节独立不缩放 */
    uint8_t d[8];
    if (Mc02Can_EncodeDamiaoMIT(0.0f, 0.0f, 0.0f, 0.0f, wire, 12.5f,
                                is_track ? 30.0f : 10.0f, is_track ? 10.0f : 28.0f, d))
        return submit_c3(3u, dev_idx, dev_damiao_id(dev_idx), d, now);
    return false;
}
static bool send_query_dev(uint8_t dev_idx, uint32_t now)
{
    uint8_t q[8] = {0,0,0,0,0,0,0,0};
    q[0] = dev_damiao_id(dev_idx); q[2] = 0xCCu;
    return submit_c3(5u, dev_idx, MC02_CAN3_REGISTER_ID, q, now);
}

#if defined(CM_WALK_POLICY)
/* TASK-033：模式4伸腿行走时，ID3/ID4后腿由 LpCore 唯一控制，复用已验证的
 * 清错/使能/失能确认/0xCC查询与MIT力矩发送；ID1/ID2履带保持失能并只读查询。 */
static uint8_t lp_dev_idx(uint8_t side) { return side == 0u ? 3u : 2u; } /* side0=左ID4, side1=右ID3 */
static uint8_t lp_dev_id(uint8_t side) { return side == 0u ? LP_LEFT_ID : LP_RIGHT_ID; }
static bool lp_send_query(uint8_t side, uint32_t now)
{
    uint8_t q[8] = {0,0,0,0,0,0,0,0};
    q[0] = lp_dev_id(side); q[2] = 0xCCu;
    return submit_c3(5u, lp_dev_idx(side), MC02_CAN3_REGISTER_ID, q, now);
}
static bool lp_send_special(uint8_t side, uint8_t last, uint32_t now)
{
    uint8_t d[8] = {0xff,0xff,0xff,0xff,0xff,0xff,0xff,last};
    return submit_c3(last == 0xfdu ? 4u : (last == 0xfbu ? 1u : 2u),
                     lp_dev_idx(side), lp_dev_id(side), d, now);
}
static bool lp_send_mit(uint8_t side, uint32_t now)
{
    /* 伸腿正向力矩 -> 电机原始符号：左+，右-；kp=kd=0 仅 t_ff */
    const float tq_raw = (side == 0u) ? lp.torque_cmd[0] : -lp.torque_cmd[1];
    uint8_t d[8];
    if (Mc02Can_EncodeDamiaoMIT(0.0f, 0.0f, 0.0f, 0.0f, tq_raw, LP_PMAX_RAD, 10.0f, 28.0f, d))
        return submit_c3(3u, lp_dev_idx(side), lp_dev_id(side), d, now);
    return false;
}
/* 履带 side0=左ID2(dev_idx1), side1=右ID1(dev_idx0) */
static uint8_t track_dev_idx(uint8_t side) { return side == 0u ? 1u : 0u; }
static void walk_can2_schedule(uint32_t now)
{
    if (c3_pending || (uint32_t)(now - c3_last_tx_us) < C3_GAP_US) return;
    WcsInput in;
    memset(&in, 0, sizeof in);
    in.lp_state = lp.state;
    in.lp_fault = (lp.fault != 0u || lp.state == LP_ST_FAULT);
    for (unsigned s = 0; s < 2; ++s) {
        in.lp_leg_status[s] = lp.leg[s].status;
        in.lp_leg_valid[s] = lp.leg[s].valid;
        in.lp_leg_fb_us[s] = lp.leg[s].last_fb_us;
        in.lp_disabled_ack[s] = lp.disabled_ack[s];
        in.track_status[s] = cm.trk[s].valid ? cm.trk[s].status : 0u;
        in.track_valid[s] = cm.trk[s].valid;
        in.track_fb_us[s] = cm.trk[s].last_fb_us;
    }
    in.reset_pending = cm.reset_pending;
    in.reset_need_mask = cm.reset_need_mask;
    in.cm_disable_sent_mask = cm.disable_sent_mask;
    in.cm_disabled_ack_mask = cm.disabled_ack_mask;

    const WcsCmd cmd = wcs_next(&g_walk_sched, &in, now);
    if (cmd.action == WS_ACT_NONE) return;
    if (cmd.action == WS_ACT_LEG_ENABLED_DONE) {
        lp_on_enabled(&lp, now);
        wcs_submit_result(&g_walk_sched, cmd, now, true);
        return;
    }
    bool ok = false;
    switch (cmd.action) {
    case WS_ACT_TRACK_QUERY:
        ok = send_query_dev(track_dev_idx(cmd.side), now); break;
    case WS_ACT_TRACK_DISABLE:
        ok = send_special(track_dev_idx(cmd.side), 0xfdu, now); break;
    case WS_ACT_LEG_DISABLE:
        ok = lp_send_special(cmd.side, 0xfdu, now); break;
    case WS_ACT_LEG_CLEAR:
    case WS_ACT_LEG_REENABLE_CLEAR:
        ok = lp_send_special(cmd.side, 0xfbu, now); break;
    case WS_ACT_LEG_ENABLE:
    case WS_ACT_LEG_REENABLE_SET:
        ok = lp_send_special(cmd.side, 0xfcu, now); break;
    case WS_ACT_LEG_MIT:
        ok = lp_send_mit(cmd.side, now); break;
    case WS_ACT_LEG_QUERY:
        ok = lp_send_query(cmd.side, now); break;
    default: break;
    }
    wcs_submit_result(&g_walk_sched, cmd, now, ok);
    if (ok) {
        g_c3_cmd = cmd;
        if (cmd.action == WS_ACT_LEG_DISABLE)
            uart_printf("# WALK LEG DISABLE ENQ side=%u\r\n", (unsigned)cmd.side);
    }
}
#endif

static void wheel_params_init(void)
{
    mh.wheel_mask = 0x0Fu; /* 四麦轮都可用：HOLD 时四轮驻车，SPEED 时四轮驱动 */
    mh.ktheta = 15.0f; mh.omega_max = 1.0f; mh.ff_raw = 300.0f;
    mh.current_limit = 1500.0f; /* 用户要求轮组限流980→1500 raw；50W未实测，注意功率/温升 */
    mh.int_limit = 700.0f; mh.deadband_in = 2.0f; mh.deadband_out = 3.0f;
    for (unsigned i = 0; i < MH_WHEELS; ++i) { mh.kpv[i] = 2.5f; mh.ki[i] = 4.0f; mh.kd[i] = 0.015f; }
}

static void wheel_manage(uint32_t now)
{
    static uint32_t last_cmd_us;
    const bool want_speed = cm.wheel_mode == CM_WHEEL_SPEED;
    const bool want_hold = cm.wheel_mode == CM_WHEEL_HOLD;
#if defined(CM_WALK_POLICY)
    const bool want_zero = cm.wheel_mode == CM_WHEEL_ZERO;
    int32_t sp[4] = {0,0,0,0};
    const bool walk_mode = (cm.mode == CM_MODE_WHEEL || cm.mode == CM_MODE_WALK);
    for (unsigned i = 0; i < 4; ++i)
        sp[i] = (int32_t)lroundf(cm.wheel_rpm_cmd[i] * (walk_mode ? 1.0f : g_power_scale));
    mh.wheel_mask = cm.wheel_mask_cmd ? cm.wheel_mask_cmd : 0x0Fu;
    /* CODEX-038：区分主动驱动与必要制动电流上限。
     * 有效功率且scale>0：主动驱动电流上限=walk base*scale（无0.05保底）；
     * 功率无效或scale=0（硬限）：主动驱动限幅=0，SPEED输出仅允许与实测转向相反的制动力，
     * 制动电流上限750raw仅作电流上限记录，不当作50W电功率证据；HOLD保持受同一电流上限约束。 */
    if (cm.mode == CM_MODE_WHEEL || cm.mode == CM_MODE_WALK) {
        if (g_walk_power_ok && g_walk_power_scale > 0.0f) {
            g_walk_drive_current_limit = WALK_CURRENT_LIMIT_BASE * fminf(1.0f, g_walk_power_scale);
            g_walk_brake_current_limit = 0.0f;
            g_walk_brake_only = false;
            g_walk_current_limit = g_walk_drive_current_limit;
        } else {
            g_walk_drive_current_limit = 0.0f;
            g_walk_brake_current_limit = WALK_BRAKE_CURRENT_LIMIT;
            g_walk_brake_only = true;
            g_walk_current_limit = g_walk_brake_current_limit;
        }
    } else {
        g_walk_drive_current_limit = CLIMB_CURRENT_LIMIT_BASE;
        g_walk_brake_current_limit = 0.0f;
        g_walk_brake_only = false;
        g_walk_current_limit = CLIMB_CURRENT_LIMIT_BASE;
    }
    mh.current_limit = g_walk_current_limit;
#else
    int32_t sp[4] = {0,0,0,0};
    for (unsigned i = 0; i < 4; ++i) sp[i] = (int32_t)lroundf(cm.wheel_rpm_cmd[i] * g_power_scale);
#endif
    if (mh.state == MH_ST_FAULT) { cm_wheel_fault(&cm, mh.fault ? mh.fault : 1u, now); }
    if (cm.wheel_mode == CM_WHEEL_OFF) {
        if (mh.state == MH_ST_ARMED || mh.state == MH_ST_SPEED || mh.state == MH_ST_HOLD) {
            if ((uint32_t)(now - last_cmd_us) >= 20000u) {
                mh_command(&mh, MH_CMD_DISARM, 0, 0, 0, 0, now); last_cmd_us = now;
            }
        }
        mh_tick(&mh, now, hb_seq, 0, 0, 0, 0, 0);
        return;
    }
#if defined(CM_WALK_POLICY)
    if (want_zero) {
        /* TASK-033：自然停稳后普通模式回零输出（ARMED 零电流，不自动HOLD） */
        if (mh.state == MH_ST_SPEED || mh.state == MH_ST_HOLD)
            (void)mh_command(&mh, MH_CMD_RELEASE, 0,0,0,0, now);
        mh_tick(&mh, now, hb_seq, 0, 0,0,0,0);
        return;
    }
#endif
    if (mh.state == MH_ST_FAULT) { cm_wheel_fault(&cm, mh.fault ? mh.fault : 1u, now); }
    if (want_speed) {
        if (mh.state == MH_ST_DISABLED) {
            if ((uint32_t)(now - last_cmd_us) >= 50000u) { mh_command(&mh, MH_CMD_ARM, 0,0,0,0, now); last_cmd_us = now; }
        } else if (mh.state == MH_ST_ARMED || mh.state == MH_ST_HOLD) {
            hb_seq++;
            if (mh_command(&mh, MH_CMD_SPEED, sp[0], sp[1], sp[2], sp[3], now) == 0u) last_cmd_us = now;
        }
        hb_seq++;
        mh_tick(&mh, now, hb_seq, 1, sp[0], sp[1], sp[2], sp[3]);
        return;
    }
    if (want_hold) {
        if (mh.state == MH_ST_DISABLED) {
            if ((uint32_t)(now - last_cmd_us) >= 50000u) { mh_command(&mh, MH_CMD_ARM, 0,0,0,0, now); last_cmd_us = now; }
            mh_tick(&mh, now, hb_seq, 0, 0,0,0,0);
        } else if (mh.state == MH_ST_ARMED) {
            /* HOLD 需四轮停稳；若运动中先把 SPEED 目标0制动，再捕获 HOLD */
            if (mh_command(&mh, MH_CMD_HOLD, 0,0,0,0, now) != 0u) {
                hb_seq++;
                if ((uint32_t)(now - last_cmd_us) >= 20000u) {
                    mh_command(&mh, MH_CMD_SPEED, 0,0,0,0, now); last_cmd_us = now;
                }
            }
            mh_tick(&mh, now, hb_seq, (mh.state == MH_ST_SPEED) ? 1 : 0, 0,0,0,0);
        } else if (mh.state == MH_ST_SPEED) {
#if defined(CM_WALK_POLICY)
            /* TASK-033：停稳后直接 SPEED->HOLD，不先RELEASE清零 out_current；
             * mh_command HOLD保留当前输出由apply_slew平滑过渡，减少驻车切换电流突变。 */
            if (mh_command(&mh, MH_CMD_HOLD, 0,0,0,0, now) == 0u) {
                last_cmd_us = now;
            } else {
                hb_seq++;
                mh_tick(&mh, now, hb_seq, 1, 0, 0, 0, 0);
            }
#else
            hb_seq++;
            mh_tick(&mh, now, hb_seq, 1, 0, 0, 0, 0);
            if ((uint32_t)(now - last_cmd_us) >= 50000u) {
                (void)mh_command(&mh, MH_CMD_RELEASE, 0,0,0,0, now);
                if (mh_command(&mh, MH_CMD_HOLD, 0,0,0,0, now) == 0u) last_cmd_us = now;
                else last_cmd_us = now;
            }
#endif
        } else {
            mh_tick(&mh, now, hb_seq, 0, 0,0,0,0);
        }
        return;
    }
    mh_tick(&mh, now, hb_seq, 0, 0,0,0,0);
}

static void can3_schedule(uint32_t now)
{
    if (c3_pending || (uint32_t)(now - c3_last_tx_us) < C3_GAP_US) return;
    bool desired[4] = { cm.track_enable, cm.track_enable, cm.leg_enable, cm.leg_enable };
    /* P0: 超温失效轴明确下发失能；安全保持/故障期间不自动清错重新使能 */
    const bool trk_hot = (cm.trk[1].tmos >= CM_TEMP_FAULT_C || cm.trk[1].trotor >= CM_TEMP_FAULT_C) ||
                         (cm.trk[0].tmos >= CM_TEMP_FAULT_C || cm.trk[0].trotor >= CM_TEMP_FAULT_C);
    const bool leg_hot = (cm.leg[1].tmos >= CM_TEMP_FAULT_C || cm.leg[1].trotor >= CM_TEMP_FAULT_C) ||
                         (cm.leg[0].tmos >= CM_TEMP_FAULT_C || cm.leg[0].trotor >= CM_TEMP_FAULT_C);
    if (trk_hot) { desired[0] = desired[1] = false; }
    if (leg_hot) { desired[2] = desired[3] = false; }
    /* 1) 失能请求（非活动设备非0状态；reset事务即使status=0也需逐个请求一次） */
    for (unsigned d = 0; d < 4; ++d) {
#if defined(CM_WALK_POLICY)
        if (lp_owned && d >= 2u) continue; /* 模式4/伸腿行走后腿由LpCore调度 */
#endif
        const uint8_t bit = (uint8_t)(1u << d);
        const bool reset_need = cm.reset_pending && (cm.reset_need_mask & bit) && !(cm.disable_sent_mask & bit);
        if ((!desired[d] && dev_status[d] != 0u && (uint32_t)(now - dev_en_us[d]) >= 50000u) ||
            (reset_need && (uint32_t)(now - dev_en_us[d]) >= 20000u)) {
            if (send_special((uint8_t)d, 0xfdu, now)) { dev_en_us[d] = now; return; }
        }
    }
    /* 2) 使能/清错（仅正常armed/非故障时；安全保持或故障中禁止自动清错重使能） */
    if (cm.fault == CM_FAULT_NONE && !cm.safe_hold && !cm.reset_pending) {
        for (unsigned d = 0; d < 4; ++d) {
#if defined(CM_WALK_POLICY)
            if (lp_owned && d >= 2u) continue;
#endif
            if (desired[d] && dev_status[d] != 1u && (uint32_t)(now - dev_en_us[d]) >= 50000u) {
                const uint8_t last = (dev_status[d] == 13u) ? 0xfbu : 0xfcu;
                if (send_special((uint8_t)d, last, now)) { dev_en_us[d] = now; return; }
            }
        }
    }
    /* 3) 统一4槽轮转：活动且使能设备发MIT，其余发0xCC只读查询保持反馈新鲜 */
    for (unsigned k = 0; k < 4; ++k) {
        const uint8_t d = (uint8_t)((mit_rr + k) & 3u);
#if defined(CM_WALK_POLICY)
        if (lp_owned && d >= 2u) continue;
#endif
        if (desired[d] && dev_status[d] == 1u) {
            if (send_mit_dev(d, now)) { mit_rr = (uint8_t)((d + 1u) & 3u); return; }
        } else {
            if (send_query_dev(d, now)) { mit_rr = (uint8_t)((d + 1u) & 3u); return; }
        }
    }
}

static const char *mh_state_str(uint32_t st)
{
    switch (st) { case MH_ST_DISABLED: return "DISABLED"; case MH_ST_ARMED: return "ARMED";
    case MH_ST_SPEED: return "SPEED"; case MH_ST_HOLD: return "HOLD"; default: return "FAULT"; }
}
static const char *mh_fault_str(uint32_t f)
{
    return f ? "WHEEL_FAULT" : "NONE";
}

static void pack_status(void)
{
    uint32_t s = ((uint32_t)cm.mode & 7u) | (((uint32_t)cm.stage & 7u) << 3) |
                 (((uint32_t)cm.fault & 15u) << 6) | (((uint32_t)cm.end_reason & 7u) << 10) |
                 ((cm.safe_hold ? 1u : 0u) << 13) | ((cm.paused ? 1u : 0u) << 14) |
                 ((cm.kb.armed ? 1u : 0u) << 15) | ((cm.kb.held ? 1u : 0u) << 16) |
                 ((cm.track_enable ? 1u : 0u) << 17) | ((cm.leg_enable ? 1u : 0u) << 18) |
                 (((uint32_t)cm.wheel_mode & 3u) << 19) |
                 (((mh.state == MH_ST_FAULT) ? 1u : 0u) << 21) | ((hires_on ? 1u : 0u) << 23);
    g_cm_mailbox.status = s;
#if defined(CM_WALK_POLICY)
    /* TASK-033 行走诊断字（SWD mailbox seq 字段，GUI 只读）:
     * bit0..3 walk_gate, bit4 power_valid, bit5..8 lp_state, bit9..15 power_scale%,
     * bit16 lp_fault, bit17 hold_expired, bit18 hold_req, bit19 wheel_hold_ready,
     * bit20 虚拟功率源启用(非实测)。 */
    const uint32_t ps = (uint32_t)lroundf(fmaxf(0.0f, fminf(1.0f, g_walk_power_scale)) * 100.0f);
    g_cm_mailbox.seq = 0x33000000u | /* 行走诊断协议版本0x33；旧固件seq=0按旧协议显示 */
                       ((uint32_t)cm.walk_gate & 0x0Fu) |
                       ((cm.walk_power_valid ? 1u : 0u) << 4) |
                       (((uint32_t)cm.walk_lp_state & 0x0Fu) << 5) |
                       ((ps & 0x7Fu) << 9) |
                       ((cm.walk_lp_fault ? 1u : 0u) << 16) |
                       ((cm.walk_hold_expired ? 1u : 0u) << 17) |
                       ((cm.walk_hold_req ? 1u : 0u) << 18) |
                       ((cm.wheel_hold_ready ? 1u : 0u) << 19) |
                       ((g_power_io.virtual_enabled ? 1u : 0u) << 20);
#endif
#if defined(CM_STEP_POLICY)
    {
        const uint32_t lat_ms = (cm.stage_event_latency_us + 500u) / 1000u;
        g_cm_mailbox.stage_info = ((uint32_t)cm.stage_result & 7u) |
            (((uint32_t)cm.stage_reject & 0xFu) << 3) |
            (((uint32_t)cm.stage_event_seq & 0xFFu) << 7) |
            ((lat_ms > 255u ? 255u : lat_ms) << 15) |
            (((uint32_t)cm.stage_event_req_code & 0xFu) << 23);
        const bool pv = g_power_chassis.model_valid || g_power_chassis.measured_valid;
        float act_scale = g_power_scale;
        if (cm.mode == CM_MODE_WHEEL || cm.mode == CM_MODE_WALK) act_scale = g_walk_power_scale;
        const float adv_pct = fmaxf(0.0f, fminf(2.55f, g_power_chassis.scale * 100.0f));
        const float act_pct = fmaxf(0.0f, fminf(2.55f, act_scale * 100.0f));
        g_cm_mailbox.power_info = (pv ? 1u : 0u) |
            ((g_mode5_power_bypass ? 1u : 0u) << 1) |
            ((g_power_io.virtual_enabled ? 1u : 0u) << 2) |
            ((g_power_chassis.over_limit ? 1u : 0u) << 3) |
            ((g_power_chassis.over_work ? 1u : 0u) << 4) |
            ((g_power_chassis.measurement_present ? 1u : 0u) << 5) |
            ((g_power_chassis.measurement_conflict ? 1u : 0u) << 6) |
            ((g_power_chassis.model_valid ? 1u : 0u) << 7) |
            ((g_power_chassis.measured_valid ? 1u : 0u) << 8) |
            ((g_power_chassis.fresh ? 1u : 0u) << 9) |
            (((uint32_t)lroundf(adv_pct) & 0xFFu) << 16) |
            (((uint32_t)lroundf(act_pct) & 0xFFu) << 24);
    }
#endif
}

#if defined(CM_STEP_POLICY)
static const char *step_result_reject_name(void)
{
    if (cm.stage_result == CM_STAGE_RES_CONFIRM_REJ)
        return cm_confirm_reject_name(cm.stage_reject);
    return cm_stage_reject_name(cm.stage_reject);
}
#endif

static void print_status(uint32_t now)
{
    uart_printf("CM,%s,%s,%s,%s,%s,%u,%u,%u,%u,%u,%s,%s,"
                "%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,"
                "%.4f,%.4f,%.4f,%.4f,%.3f,%.3f,%.3f,%.3f,"
                "%u,%u,%u,%u,%d,%d,%d,%d,%u,%u,%u,%u,"
                "%lu,%lu,%lu,%lu,%lu\r\n",
                cm_mode_name(cm.mode), cm_stage_name(cm.stage), cm_fault_name(cm.fault), cm_end_name(cm.end_reason),
                cm.safe_hold ? "SAFE" : (cm.paused ? "PAUSED" : "RUN"),
                (unsigned)cm.kb.armed, (unsigned)cm.kb.held, (unsigned)cm.wheel_mode,
                (unsigned)cm.track_enable, (unsigned)cm.leg_enable,
                mh_state_str(mh.state), mh_fault_str(mh.fault),
                (double)cm.trk_ref[0], (double)cm.trk_ref[1],
                (double)cm.trk[0].omega, (double)cm.trk[1].omega,
                (double)cm.trk_torque_cmd[0], (double)cm.trk_torque_cmd[1],
                (double)cm.trk[0].torque_fb, (double)cm.trk[1].torque_fb,
                (double)cm.leg_ref[0], (double)cm.leg_ref[1],
                (double)cm.leg[0].x, (double)cm.leg[1].x,
                (double)cm.leg_torque_cmd[0], (double)cm.leg_torque_cmd[1],
                (double)cm.leg[0].torque, (double)cm.leg[1].torque,
                (unsigned)cm.leg[0].tmos, (unsigned)cm.leg[0].trotor,
                (unsigned)cm.leg[1].tmos, (unsigned)cm.leg[1].trotor,
                (int)(int16_t)mh.out_current[0], (int)(int16_t)mh.out_current[1],
                (int)(int16_t)mh.out_current[2], (int)(int16_t)mh.out_current[3],
                (unsigned)cm.trk[0].status, (unsigned)cm.trk[1].status,
                (unsigned)cm.leg[0].status, (unsigned)cm.leg[1].status,
                (unsigned long)c3_tx_ok, (unsigned long)c3_tx_fail,
                (unsigned long)c1_tx_done, (unsigned long)c1_tx_fail,
                (unsigned long)now);
    uart_printf("RC,%u,%u,%u,%u,%.3f,%.3f,%.3f,%.3f,%.3f,%lu,%lu,%lu,%lu,%lu,%lu,%u,%u,%u,%u,%u,%u,%u\r\n",
                (unsigned)rc.online, (unsigned)rc.selected, (unsigned)rc.ready, (unsigned)rc.mode,
                (double)rc.forward, (double)rc.left, (double)rc.turn, (double)rc.leg, (double)rc.speed_scale,
                (unsigned long)rc.good, (unsigned long)rc.bad, (unsigned long)rc.lost, (unsigned long)rc.timeouts,
                (unsigned long)cm_sbus_hw_rx_bytes(), (unsigned long)cm_sbus_hw_rx_drops(),
                (unsigned)rc.sa, (unsigned)rc.sb, (unsigned)rc.sc, (unsigned)rc.sd,
                (unsigned)rc.leg_enabled, (unsigned)cm.rc_friction_req, (unsigned)cm.rc_bup_reserved);
    uart_printf("RCR,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u\r\n",
                (unsigned)rc.sbus_flags, (unsigned)rc.raw[0], (unsigned)rc.raw[1], (unsigned)rc.raw[2],
                (unsigned)rc.raw[3], (unsigned)rc.raw[4], (unsigned)rc.raw[5], (unsigned)rc.raw[6],
                (unsigned)rc.raw[7], (unsigned)rc.raw[8], (unsigned)rc.raw[9], (unsigned)rc.raw[10],
                (unsigned)rc.raw[11], (unsigned)rc.raw[12], (unsigned)rc.raw[13], (unsigned)rc.raw[14],
                (unsigned)rc.raw[15]);
    uart_printf("IMU,%u,%u,%u,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.3f,%lu,%lu,%d,%d,%d\r\n",
                (unsigned)imu.ready, (unsigned)imu.valid, (unsigned)imu.zero_valid,
                (double)imu.pitch, (double)imu.roll,
                (double)imu.pitch_rel, (double)imu.roll_rel, (double)imu.yaw_rel,
                (double)imu.pitch_rate, (double)imu.roll_rate, (double)imu.yaw_rate,
                (double)imu.accel[2], (unsigned long)imu.samples, (unsigned long)imu.calib_restarts,
                (int)imu.gyro_raw[1], (int)imu.accel_raw[0], (int)imu.accel_raw[1]);
    uart_printf("PWR,%u,%u,%.3f,%.3f,%.3f,%.3f,%u,%u\r\n",
                (unsigned)(g_power_chassis.model_valid || g_power_chassis.measured_valid),
                (unsigned)(g_power_chassis.over_limit ? 1u : 0u), (double)g_power_scale,
                (double)g_power_chassis.estimated_w, (double)g_power_chassis.demand_w,
                (double)g_power_chassis.limited_w, (unsigned)(g_power_chassis.over_work ? 1u : 0u),
                (unsigned)(g_power_chassis.model_valid ? 1u : 0u));
#if defined(CM_STEP_POLICY)
    {
        const bool pv = g_power_chassis.model_valid || g_power_chassis.measured_valid;
        uart_printf("PX,%u,%u,%u,%u,%u,%u,%u,%u,%.3f,%.3f,%.3f,%.3f,%u,%.3f,%.3f\r\n",
                    (unsigned)pv,
                    (unsigned)(g_power_chassis.model_valid ? 1u : 0u),
                    (unsigned)(g_power_chassis.measured_valid ? 1u : 0u),
                    (unsigned)(g_power_chassis.over_limit ? 1u : 0u),
                    (unsigned)(g_power_chassis.measurement_present ? 1u : 0u),
                    (unsigned)(g_power_chassis.measurement_conflict ? 1u : 0u),
                    (unsigned)(g_power_chassis.fresh ? 1u : 0u),
                    (unsigned)(g_mode5_power_bypass ? 1u : 0u),
                    (double)g_power_advised_scale, (double)g_power_scale,
                    (double)g_power_chassis.demand_w, (double)g_power_chassis.limited_w,
                    (unsigned)(g_power_io.virtual_enabled ? 1u : 0u),
                    (double)g_power_chassis.estimated_w, (double)g_power_chassis.measured_w);
        const float wireL = -cm.trk_torque_cmd[0] * g_power_scale; /* ID2左 sign -1 */
        const float wireR = +cm.trk_torque_cmd[1] * g_power_scale; /* ID1右 sign +1 */
        uart_printf("SM,%s,%s,%s,%u,%lu,%lu,%.2f,%lu,%lu,%.2f,%.2f,%u,%u,"
                    "%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%u,%u,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%u,%u\r\n",
                    cm_stage_name(cm.stage), cm_stage_result_name(cm.stage_result),
                    step_result_reject_name(), (unsigned)cm.stage_event_req_code,
                    (unsigned long)cm.stage_event_latency_us, (unsigned long)cm.stage_entry_us,
                    (double)cm.trk_limit_nm,
                    (unsigned long)cm.stage_leg_load_us[0], (unsigned long)cm.stage_leg_load_us[1],
                    (double)cm.stage_leg_tq_peak[0], (double)cm.stage_leg_tq_peak[1],
                    (unsigned)cm.stage_leg_temp_peak[0], (unsigned)cm.stage_leg_temp_peak[1],
                    (double)cm.trk_ref[0], (double)cm.trk[0].omega, (double)cm.trk_torque_raw[0],
                    (double)cm.trk_torque_cmd[0], (double)wireL, (double)cm.trk[0].torque_fb,
                    (unsigned)cm.trk[0].tmos, (unsigned)cm.trk[0].trotor,
                    (double)cm.trk_ref[1], (double)cm.trk[1].omega, (double)cm.trk_torque_raw[1],
                    (double)cm.trk_torque_cmd[1], (double)wireR, (double)cm.trk[1].torque_fb,
                    (unsigned)cm.trk[1].tmos, (unsigned)cm.trk[1].trotor);
    }
#endif
#if defined(CM_WALK_POLICY)
    uart_printf("PW,%u,%u,%u,%u,%u,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%lu,%.3f,%.3f,%u,%u\r\n",
                (unsigned)(g_power_chassis.model_valid ? 1u : 0u),
                (unsigned)(g_power_chassis.measured_valid ? 1u : 0u),
                (unsigned)(g_power_chassis.fresh ? 1u : 0u),
                (unsigned)(g_power_chassis.measurement_present ? 1u : 0u),
                (unsigned)(g_power_chassis.measurement_conflict ? 1u : 0u),
                (double)g_power_chassis.scale, (double)g_walk_power_scale,
                (double)g_power_chassis.demand_w, (double)g_power_chassis.limited_w,
                (double)g_power_peak_demand_w, (double)g_power_peak_limited_w,
                (double)g_power_min_scale, (double)g_power_chassis.estimated_w,
                (double)g_power_chassis.measured_w, (double)g_walk_current_limit,
                (double)g_power_chassis.work_w_eff, (double)g_power_chassis.limit_w_eff,
                (unsigned long)(g_power_meas.measured_valid ? (uint32_t)now - g_power_meas.stamp_us : 0u),
                (double)g_walk_drive_current_limit, (double)g_walk_brake_current_limit,
                (unsigned)(g_walk_brake_only ? 1u : 0u),
                (unsigned)(g_power_io.virtual_enabled ? 1u : 0u));
    uart_printf("WK,%s,%s,%s,%u,%lu,%.4f,%.4f,%.4f,%.2f,%.4f,%.4f,%.4f,%.4f,%.3f,%.3f,%u,%lu\r\n",
                cm.mode == CM_MODE_WALK ? "EXT" : "NRM",
                cm.mode == CM_MODE_WALK ? cm_walk_stage_name(cm.stage) : "-",
                wc_gate_name(cm.walk_gate), (unsigned)cm.walk_power_valid,
                (unsigned long)(g_walk_power_ok ? 1u : 0u),
                (double)cm.walk.vx, (double)cm.walk.vy, (double)cm.walk.wz,
                (double)cm.walk.wheel_rpm[0], (double)cm.walk.wheel_rpm[1],
                (double)cm.walk.wheel_rpm[2], (double)cm.walk.wheel_rpm[3],
                (double)cm.walk.scale, (double)g_walk_power_scale,
                (double)g_walk_current_limit, (unsigned)(cm.walk_hold_req ? 1u : 0u),
                (unsigned long)cm.walk.sat_us);
#endif
}
#if defined(CM_WALK_POLICY)
static void print_walk_diag(uint32_t now)
{
    uart_printf("WD,%s,%s,%s,%u,%u,%u,%u,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%d,%d,%d,%d,%u,%u,%u,%u,%.3f,%.3f,%.1f,%lu\r\n",
                cm_mode_name(cm.mode),
                cm.mode == CM_MODE_WALK ? cm_walk_stage_name(cm.stage) : cm_stage_name(cm.stage),
                wc_gate_name(cm.walk_gate), (unsigned)cm.walk_lp_state,
                (unsigned)(cm.walk_hold_req ? 1u : 0u), (unsigned)(cm.walk_hold_expired ? 1u : 0u),
                (unsigned)(cm.wheel_hold_ready ? 1u : 0u),
                (double)cm.walk.wheel_rpm[0], (double)cm.walk.wheel_rpm[1],
                (double)cm.walk.wheel_rpm[2], (double)cm.walk.wheel_rpm[3],
                (double)mh.w[0].rpm_filt, (double)mh.w[1].rpm_filt,
                (double)mh.w[2].rpm_filt, (double)mh.w[3].rpm_filt,
                (int)mh.w[0].raw_current, (int)mh.w[1].raw_current,
                (int)mh.w[2].raw_current, (int)mh.w[3].raw_current,
                (unsigned)mh.w[0].temp_c, (unsigned)mh.w[1].temp_c,
                (unsigned)mh.w[2].temp_c, (unsigned)mh.w[3].temp_c,
                (double)cm.walk.scale, (double)g_walk_power_scale, (double)g_walk_current_limit,
                (unsigned long)cm.walk.sat_us);
    uart_printf("WL,%u,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.3f,%.3f,%.3f,%.4f,%.4f,%.4f,%.4f,%u,%.3f,%.3f,%.3f,%.3f,%u,%u,%.3f,%.3f,%.3f,%lu\r\n",
                (unsigned)lp.state, (double)lp.x_ref, (double)lp.leg[0].x_rad, (double)lp.leg[1].x_rad,
                (double)lp.torque_cmd[0], (double)lp.torque_cmd[1],
                (double)lp.leg[0].torque_nm, (double)lp.leg[1].torque_nm,
                (double)cm.leg[0].x, (double)cm.leg[1].x,
                (double)cm.leg[0].torque, (double)cm.leg[1].torque,
                (double)imu.pitch_rel, (double)imu.roll_rel, (double)imu.yaw_rel,
                (double)g_power_chassis.estimated_w, (double)g_power_chassis.demand_w,
                (double)g_power_chassis.limited_w,
                (unsigned)(imu.valid && imu.zero_valid ? 1u : 0u),
                (double)imu.pitch_rate, (double)imu.roll_rate,
                (double)cm.leg[0].vel, (double)cm.leg[1].vel,
                (unsigned)cm.leg[0].tmos, (unsigned)cm.leg[1].tmos,
                (double)lp.leg[0].vel_radps, (double)lp.leg[1].vel_radps,
                (double)lp_leg_target_rad(&lp, 0), (unsigned long)(now - cm.walk_hold_start_us));
}
#endif

static void print_hr(uint32_t now)
{
    uart_printf("HR,%lu,%s,%s,%s,%s,%u,%u,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.4f,%.4f,%.4f,%.4f,"
                "%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%d,%d,%d,%d,%d,%d,%d,%d,"
                "%.1f,%.1f,%.1f,%.1f,%.4f,%.4f,%.4f,%.4f,"
                "%.3f,%.3f,%.3f,%.3f,%.3f,%u,%u,%u,%u,%lu,%lu,%lu,%lu,"
                "%.4f,%.4f,%.4f,%.4f,%.4f,%.3f,%u,%u,"
                "%.4f,%.4f,%.4f,%u,%u,%.4f,%.4f,%.4f,%.4f,%.4f\r\n",
                (unsigned long)now, cm_mode_name(cm.mode), cm_stage_name(cm.stage), cm_fault_name(cm.fault),
                cm.safe_hold ? "SAFE" : (cm.paused ? "PAUSE" : "RUN"),
                (unsigned)cm.kb.armed, (unsigned)cm.wheel_mode,
                (double)cm.trk_ref[0], (double)cm.trk_ref[1],
                (double)cm.trk[0].omega, (double)cm.trk[1].omega,
                (double)cm.trk[0].omega_filt, (double)cm.trk[1].omega_filt,
                (double)cm.trk_torque_cmd[0], (double)cm.trk_torque_cmd[1],
                (double)cm.leg_ref[0], (double)cm.leg_ref[1], (double)cm.leg[0].x, (double)cm.leg[1].x,
                (double)cm.leg_torque_cmd[0], (double)cm.leg_torque_cmd[1],
                (double)cm.leg[0].torque, (double)cm.leg[1].torque,
                (double)cm.leg[0].vel, (double)cm.leg[1].vel,
                (double)cm.wheel_rpm_cmd[0], (double)cm.wheel_rpm_cmd[1],
                (int)(int16_t)mh.out_current[0], (int)(int16_t)mh.out_current[1],
                (int)(int16_t)mh.out_current[2], (int)(int16_t)mh.out_current[3],
                (int)(int16_t)mh.speed_rpm[0], (int)(int16_t)mh.speed_rpm[1],
                (int)(int16_t)mh.speed_rpm[2], (int)(int16_t)mh.speed_rpm[3],
                (double)mh.w[0].rpm_filt, (double)mh.w[1].rpm_filt,
                (double)mh.w[2].rpm_filt, (double)mh.w[3].rpm_filt,
                (double)mh.w[0].theta_rad, (double)mh.w[1].theta_rad,
                (double)mh.w[2].theta_rad, (double)mh.w[3].theta_rad,
                (double)rc.forward, (double)rc.left, (double)rc.turn, (double)rc.leg, (double)rc.speed_scale,
                (unsigned)rc.online, (unsigned)rc.selected, (unsigned)rc.ready, (unsigned)rc.mode,
                (unsigned long)rc.good, (unsigned long)rc.bad, (unsigned long)rc.lost, (unsigned long)rc.timeouts,
                (double)imu.pitch, (double)imu.roll, (double)imu.pitch_rate, (double)imu.roll_rate,
                (double)imu.yaw_rate, (double)imu.accel[2], (unsigned)imu.valid, (unsigned)imu.ready,
                (double)imu.pitch_rel, (double)imu.roll_rel, (double)imu.yaw_rel, (unsigned)imu.zero_valid,
                (unsigned)cm.outer_enable,
                (double)cm.outer_yaw_corr_left, (double)cm.outer_leg_att_pitch, (double)cm.outer_leg_att_roll,
                (double)cm.outer_trk_yaw_diff, (double)cm.outer_trk_pitch_corr);
}

static bool do_reset_now(uint32_t now)
{
#if defined(CM_WALK_POLICY)
    if (g_walk_reset_zero_wait) return false;
    const uint8_t prev_mode = cm.mode;
    const uint8_t prev_mh_state = mh.state;
#endif
    if (!cm_reset(&cm, now)) return false;
    if (mh.state == MH_ST_FAULT) mh_command(&mh, MH_CMD_RESET_FAULT, 0,0,0,0, now);
    mh_command(&mh, MH_CMD_RELEASE, 0,0,0,0, now);
    mh_command(&mh, MH_CMD_DISARM, 0,0,0,0, now);
#if defined(CM_WALK_POLICY)
    if (lp.state == LP_ST_FAULT) { (void)lp_reset_fault(&lp, now); wcs_lp_started(&g_walk_sched); }
    if (prev_mode == CM_MODE_WALK) {
        /* CODEX-038：模式4复位先完成双腿失能ACK(cm_reset)且轮组保持HOLD至此；
         * 释放轮组后中止在途帧，必须确认至少2帧CAN1零电流0x200实际发送完成才报RESET OK。 */
        if (c1_pending) { Mc02Can_Abort(&c1_req); c1_pending = false; }
        g_walk_reset_zero_base = c1_tx_done;
        g_walk_reset_zero_wait = true;
        g_walk_reset_zero_deadline = now + 200000u;
        uart_printf("\r\n# WALK RESET legs_ack=1 prev_mh=%u wheels_hold=%u wait_zero_tx=2\r\n",
                    (unsigned)prev_mh_state, (unsigned)(prev_mh_state == MH_ST_HOLD ? 1u : 0u));
        return false;
    }
#endif
    return true;
}

static void handle_console_single(uint8_t ch, uint32_t now)
{
    if (ch == '?') { last_status_us = 0; }
    else if (ch == 'h' || ch == 'H') { hires_on = !hires_on; if (hires_on) last_hr_us = 0; uart_printf("\r\n# HIRES %s\r\n", hires_on ? "ON" : "OFF"); }
    else if (ch == 'z' || ch == 'Z') {
        /* 显式复位：操作手确认外部承托后执行；先请求失能并等ACK（核心放行后主循环停输出） */
        if (do_reset_now(now)) {
            uart_printf("\r\n# RESET OK -> OFF/disabled\r\n");
        } else if (cm.reset_pending) {
            uart_printf("\r\n# RESET pending: disable requests/ACK in progress need=0x%02X sent=0x%02X ack=0x%02X\r\n",
                        (unsigned)cm.reset_need_mask, (unsigned)cm.disable_sent_mask, (unsigned)cm.disabled_ack_mask);
#if defined(CM_WALK_POLICY)
        } else if (g_walk_reset_zero_wait) {
            uart_printf("\r\n# RESET pending: waiting 2 zero-current CAN1 frames (base=%lu done=%lu)\r\n",
                        (unsigned long)g_walk_reset_zero_base, (unsigned long)c1_tx_done);
#endif
        } else {
            uart_printf("\r\n# RESET rejected (already idle?)\r\n");
        }
    } else if (ch == 'e' || ch == 'E') {
        cm_estop(&cm, now);
        uart_printf("\r\n# ESTOP -> safe_hold (legs hold, wheels HOLD, tracks stop)\r\n");
    } else if (ch == 'c' || ch == 'C') {
        if (cm_imu_capture_zero(&imu)) uart_printf("\r\n# IMU ZERO OK\r\n");
        else uart_printf("\r\n# IMU ZERO rejected (not valid/calibrated)\r\n");
    } else if (ch >= '1' && ch <= '5') {
        /* 外环逐项开关: 1=四轮yaw 2=履带yaw 3=履带pitch 4=后腿pitch 5=后腿roll */
        cm.outer_enable ^= (uint8_t)(1u << (unsigned)(ch - '1'));
        uart_printf("\r\n# OUTER mask=0x%02X\r\n", (unsigned)cm.outer_enable);
#if defined(CM_WALK_POLICY)
    } else if (ch >= '6' && ch <= '9') {
        /* 模式4伸腿档位选择(仅OFF未解锁): 6=20° 7=30° 8=40° 9=5° */
        if (cm.mode != CM_MODE_OFF || cm.kb.armed) {
            uart_printf("\r\n# WALK LEG GEAR rejected (need mode OFF/unarmed)\r\n");
        } else {
            g_walk_leg_gear_idx = (ch == '6') ? 5u : (ch == '7') ? 6u : (ch == '8') ? 7u : 2u;
            uart_printf("\r\n# WALK LEG GEAR %.0fdeg idx=%u limit=%.1fNm\r\n",
                        (double)lp_gear_deg(g_walk_leg_gear_idx), (unsigned)g_walk_leg_gear_idx,
                        (double)WALK_LEG_TORQUE_LIMIT_NM);
        }
#endif
    } else if (ch == 'o' || ch == 'O') {
        uart_printf("\r\n# OUTER mask=0x%02X wheelYaw=%u trkYaw=%u trkPitch=%u legPitch=%u legRoll=%u\r\n",
                    (unsigned)cm.outer_enable,
                    (unsigned)((cm.outer_enable & CM_OUTER_WHEEL_YAW) != 0u),
                    (unsigned)((cm.outer_enable & CM_OUTER_TRK_YAW) != 0u),
                    (unsigned)((cm.outer_enable & CM_OUTER_TRK_PITCH) != 0u),
                    (unsigned)((cm.outer_enable & CM_OUTER_LEG_PITCH) != 0u),
                    (unsigned)((cm.outer_enable & CM_OUTER_LEG_ROLL) != 0u));
    }
}

#if defined(CM_WALK_POLICY)
/* 功率输入行协议由 walk_power_io 纯逻辑解析（主机回归覆盖），此处仅转发串口字符并打印事件。 */
static void handle_console(uint8_t ch, uint32_t now)
{
    /* 模型参数仅在停机(OFF且非复位/保持)时允许装载；$M/$Z不受限 */
    wpio_set_model_load_allowed(&g_power_io, cm.mode == CM_MODE_OFF && !cm.reset_pending && !cm.safe_hold);
    const uint8_t ev = wpio_feed_char(&g_power_io, (char)ch, &g_power_model, &g_power_meas, now);
    if (ev != WPIO_IGNORED) {
        if (ev == WPIO_CONSUMED) return;
        if (ev == WPIO_MEAS_OK) {
            uart_printf("\r\n# PWR MEAS V=%.2f I=%.2f P=%.2f\r\n",
                        (double)g_power_meas.voltage_v, (double)g_power_meas.current_a,
                        (double)g_power_meas.power_w);
        } else if (ev == WPIO_MODEL_OK) {
            uart_printf("\r\n# PWR MODEL K idle=%.2f b_w=%.3f a_w=%.4f c_w=%.4f b_d=%.3f a_d=%.4f c_d=%.4f\r\n",
                        (double)g_power_model.idle_chassis_w, (double)g_power_model.b_w,
                        (double)g_power_model.a_w, (double)g_power_model.c_w,
                        (double)g_power_model.b_d, (double)g_power_model.a_d,
                        (double)g_power_model.c_d);
        } else if (ev == WPIO_MEAS_CLEARED) {
            uart_printf("\r\n# PWR MEAS CLEARED\r\n");
        } else if (ev == WPIO_VIRTUAL_ON) {
            uart_printf("\r\n# PWR VIRTUAL ON W=%.2f V=24.00 (simulated placeholder; NOT real 50W proof)\r\n",
                        (double)g_power_io.virtual_w);
        } else if (ev == WPIO_VIRTUAL_OFF) {
            g_power_meas.measured_valid = false; g_power_meas.fresh = false;
            uart_printf("\r\n# PWR VIRTUAL OFF -> real gate requires $M(>=50Hz) or $K calibrated model\r\n");
        } else if (ev == WPIO_REJECT_VALUES) {
            uart_printf("\r\n# PWR CMD REJECT K values\r\n");
        } else if (ev == WPIO_REJECT_OVERFLOW) {
            uart_printf("\r\n# PWR CMD REJECT overflow\r\n");
        } else if (ev == WPIO_REJECT_UNKNOWN) {
            uart_printf("\r\n# PWR CMD REJECT unknown\r\n");
        } else if (ev == WPIO_REJECT_BUSY) {
            uart_printf("\r\n# PWR CMD REJECT busy (mode != OFF)\r\n");
        } else {
            uart_printf("\r\n# PWR CMD REJECT format\r\n");
        }
        return;
    }
    handle_console_single(ch, now);
}
#else
#define handle_console handle_console_single
#endif

void SystemClock_Config(void); void MPU_Config(void);
int main(void)
{
    MPU_Config(); HAL_Init(); SystemClock_Config(); MX_GPIO_Init();
    MX_FDCAN1_Init(); MX_FDCAN2_Init(); MX_FDCAN3_Init();
    if (Mc02Can_Init(&hfdcan1, &hfdcan2, &hfdcan3) != HAL_OK) Error_Handler();
    uart1_init();
    SingleDapApp_Confirm();
    cm_init(&cm, 0); mh_init(&mh); wheel_params_init(); cm_rc_init(&rc, 0);
#if defined(CM_WALK_POLICY)
    lp_init(&lp); lp_set_hold_persistent(&lp, true);
    wpio_init(&g_power_io);
    /* 用户指示：功率先按之前占位方式上虚拟源；明确标为虚拟、非实测50W证据。
     * 可用串口 $V,<watts> 调整（如48W/72W验证限功率/硬限），$V,off 回到真实门禁。
     * 第9节 step_can2_no_50w：默认关闭虚拟功率，缺测显示未知，模式5功率仅记录/旁路。 */
#if !defined(CM_STEP_POLICY)
    wpio_set_virtual(&g_power_io, true, 24.0f);
#endif
#endif
#if CM_RC_HW_ENABLE
    cm_sbus_hw_init();
#endif
    cm_imu_init(&imu, (uint32_t)Mc02Can_TimeUs64());
    g_cm_mailbox.magic = 0; g_cm_mailbox.input = 0; g_cm_mailbox.config = 0; g_cm_mailbox.status = 0;
    const uint32_t t0 = (uint32_t)Mc02Can_TimeUs64();
#if defined(CM_WALK_POLICY)
    wcs_init(&g_walk_sched, t0);
    g_c3_cmd.action = WS_ACT_NONE; g_c3_cmd.side = 0u;
#endif
    rx_ignore_until_us = t0 + 200000u;
    last_status_us = last_tick_us = t0; c3_last_tx_us = 0;
    uart_printf("\r\nCLIMB READY (TASK-027): SWD mailbox remote; serial ?=status h=50HzHR z=reset e=estop\r\n");
#if defined(CM_WALK_POLICY)
    uart_printf("# WALK BUILD TASK-033: mode1 normal mecanum, mode4 extended-leg walk; REAL power gate requires valid model/measurement\r\n");
#if defined(CM_STEP_POLICY)
    uart_printf("# STEP/MODE1/4 POWER: virtual default OFF; missing measurement/model shown as unknown; mode5 bypass only\r\n");
#else
    uart_printf("# WALK POWER VIRTUAL DEFAULT ON W=24.00 (simulated placeholder, NOT real 50W proof; $V,<W> adjust / $V,off disable)\r\n");
#endif
    uart_printf("# WALK LEG GEAR default 5deg; serial 6=20 7=30 8=40 9=5 (mode OFF only)\r\n");
#endif
#if defined(CM_STEP_POLICY)
    uart_printf("\r\n# STEP BUILD step_can2_no_50w tag=0x%08lX: 模式5临时取消50 W限功率 (power calc/record active; virtual default OFF; NOT 50W proof)\r\n",
                (unsigned long)g_cm_step_policy_build);
    uart_printf("# STEP MODE5: A/B/D/E/F select stage (T unlock, Space permit, R extend, Down retract, Q/V turn); torque max 4.0Nm\r\n");
    g_cm_mailbox.stage_info = 0u; g_cm_mailbox.power_info = 0u;
#endif
    for (;;) {
        const uint32_t now = (uint32_t)Mc02Can_TimeUs64();
        Mc02Can_Poll(); Mc02Can_TxPoll();
#if defined(CM_WALK_POLICY)
        if (cm.mode == CM_MODE_WALK) lp_owned = true;
        else if (lp_owned && (lp.state == LP_ST_IDLE || lp.state == LP_ST_DONE)) lp_owned = false;
#endif
        if (c3_pending && !c3_req.Pending) {
            c3_pending = false;
            const bool ok = (c3_req.Flags & FDCAN_TX_EVENT) != 0;
            if (ok) {
                c3_tx_ok++;
                if (c3_kind == 4u) {
                    const uint8_t did = dev_damiao_id(c3_dev);
                    cm_set_disable_sent(&cm, did, now);
#if defined(CM_WALK_POLICY)
                    if (lp_owned && (did == LP_LEFT_ID || did == LP_RIGHT_ID)) {
                        const uint8_t side = (did == LP_LEFT_ID) ? 0u : 1u;
                        const uint32_t submit = (uint32_t)c3_req.SubmitUs;
                        lp_set_disable_sent(&lp, (uint8_t)(1u << side), submit ? submit : now);
                        if (!lp.disabled_ack[side] && lp.leg[side].valid && lp.leg[side].status == 0u &&
                            submit != 0u && (int32_t)(lp.leg[side].last_fb_us - submit) >= 0)
                            lp.disabled_ack[side] = true;
                        uart_printf("# WALK LEG DISABLE TX side=%u ok=1\r\n", (unsigned)side);
                    }
#endif
                }
            } else c3_tx_fail++;
#if defined(CM_WALK_POLICY)
            if (lp_owned) wcs_tx_event(&g_walk_sched, g_c3_cmd, now, ok);
#endif
        }
        if (c1_pending && !c1_req.Pending) {
            c1_pending = false;
            if (c1_req.Flags & FDCAN_TX_EVENT) c1_tx_done++; else c1_tx_fail++;
        }
#if defined(CM_WALK_POLICY)
        if (g_walk_reset_zero_wait) {
            if (wc_zero_frames_confirmed(g_walk_reset_zero_base, c1_tx_done, c1_pending, 2u)) {
                g_walk_reset_zero_wait = false;
                uart_printf("\r\n# RESET OK wheel_zero_tx=2 c1_done=%lu legs_ack=1\r\n",
                            (unsigned long)c1_tx_done);
            } else if ((int32_t)(now - g_walk_reset_zero_deadline) >= 0) {
                g_walk_reset_zero_wait = false;
                uart_printf("\r\n# RESET ZERO TX FAIL c1_done=%lu pending=%u legs_ack=1\r\n",
                            (unsigned long)c1_tx_done, (unsigned)(c1_pending ? 1u : 0u));
            }
        }
#endif
        Mc02CanFrame f;
        while (Mc02Can_TakeRx(&f)) {
#if defined(MC02_SINGLE_DAP_APP)
            if (f.bus == MC02_CAN_BUS3) { SingleDapApp_HandleCanFrame(f.id, f.data); continue; }
#endif
            uint32_t rx_us = (uint32_t)f.rx_us;
            if ((int32_t)(rx_us - now) > 0) rx_us = now;
            if (f.bus == MC02_CAN_BUS1 && f.id >= 0x201u && f.id <= 0x204u && f.dlc == 8u) {
                Mc02C620Feedback fb;
                if (Mc02Can_DecodeC620(f.id, f.data, &fb))
                    mh_feedback(&mh, (uint8_t)(f.id - 0x201u), fb.angle_raw, fb.rpm,
                                fb.current_raw, fb.temp_c, rx_us, now);
            } else if (f.bus == CLIMB_DAMIAO_BUS && f.id == MC02_CAN3_MASTER_ID && f.dlc == 8u) {
                Mc02DamiaoFeedback dfb;
                if (!Mc02Can_DecodeDamiaoFeedback(f.data, &dfb)) continue;
                if (dfb.device >= 1u && dfb.device <= 4u) dev_status[dfb.device - 1u] = dfb.status;
                if (dfb.device == CM_TRACK_LEFT_ID)
                    cm_track_feedback(&cm, 0, dfb.pos_raw, dfb.vel_raw, dfb.torque_raw,
                                      dfb.status, dfb.mos_temp, dfb.rotor_temp, rx_us, now);
                else if (dfb.device == CM_TRACK_RIGHT_ID)
                    cm_track_feedback(&cm, 1, dfb.pos_raw, dfb.vel_raw, dfb.torque_raw,
                                      dfb.status, dfb.mos_temp, dfb.rotor_temp, rx_us, now);
                else if (dfb.device == CM_LEG_LEFT_ID) {
                    cm_leg_feedback(&cm, 0, dfb.pos_raw, dfb.vel_raw, dfb.torque_raw,
                                    dfb.status, dfb.mos_temp, dfb.rotor_temp, rx_us, now);
#if defined(CM_WALK_POLICY)
                    if (lp_owned)
                        lp_feedback(&lp, 0, dfb.pos_raw, dfb.velocity_radps, dfb.torque_nm,
                                    dfb.status, dfb.mos_temp, dfb.rotor_temp, rx_us, now);
#endif
                } else if (dfb.device == CM_LEG_RIGHT_ID) {
                    cm_leg_feedback(&cm, 1, dfb.pos_raw, dfb.vel_raw, dfb.torque_raw,
                                    dfb.status, dfb.mos_temp, dfb.rotor_temp, rx_us, now);
#if defined(CM_WALK_POLICY)
                    if (lp_owned)
                        lp_feedback(&lp, 1, dfb.pos_raw, -dfb.velocity_radps, -dfb.torque_nm,
                                    dfb.status, dfb.mos_temp, dfb.rotor_temp, rx_us, now);
#endif
                }
            }
        }
        while (USART1->ISR & USART_ISR_RXNE_RXFNE) {
            const uint32_t isr = USART1->ISR;
            const uint8_t ch = (uint8_t)(USART1->RDR & 0xffu);
            if (isr & (USART_ISR_ORE | USART_ISR_FE | USART_ISR_NE | USART_ISR_PE)) { USART1->ICR = 0xffffffffu; continue; }
            if ((int32_t)(now - rx_ignore_until_us) < 0) continue;
            handle_console(ch, now);
        }
        if ((uint32_t)(now - last_tick_us) >= 1000u) {
            last_tick_us = now;
            /* SWD 邮箱读取：input 前后一致校验，magic 不匹配则保持无输入→超时停机 */
            const uint32_t magic = g_cm_mailbox.magic;
#if CM_RC_HW_ENABLE
            cm_sbus_hw_poll(&rc, now);
            cm_rc_tick(&rc, now);
            cm_rc_input(&cm, &rc, now);
            const bool rc_takes = rc.online && rc.switch_valid; /* 遥控在线时独占：A上遥控，A下失能（键盘不接管） */
#else
            const bool rc_takes = false;
#endif
            cm_imu_poll(&imu, now);
            cm_imu_update(&cm, imu.valid && imu.zero_valid, imu.pitch_rel, imu.roll_rel,
                          imu.pitch_rate, imu.roll_rate, imu.yaw_rel, imu.yaw_rate, now);
            if (magic == CM_DAP_MAGIC) {
                const uint32_t i1 = g_cm_mailbox.input;
                const uint32_t cf = g_cm_mailbox.config;
                const uint32_t i2 = g_cm_mailbox.input;
                if (!rc_takes && i1 == i2) cm_keyboard_input(&cm, i1, cf, now / 1000u, now);
                const uint32_t cv = g_cm_mailbox.cmd;
                if ((cv & 0xFFFF0000u) == CM_CMD_MAGIC_HI) {
                    /* 处理一次后清空 cmd；不依赖 GUI 重启后的序号，避免新会话第一条 Z/E 被忽略 */
                    g_cm_mailbox.cmd = 0u;
                    last_mb_cmd_seq = (cv >> 8) & 0xffu;
                    const uint32_t cc = cv & 0xffu;
                    if (cc == CM_CMD_RESET) {
                        if (!do_reset_now(now)) reset_retry_until_us = now + 500000u;
                        else reset_retry_until_us = 0u;
                    } else if (cc == CM_CMD_ESTOP) {
                        cm_estop(&cm, now);
                    } else if (cc == CM_CMD_IMU_ZERO) {
                        if (cm_imu_capture_zero(&imu)) uart_printf("# IMU ZERO OK\r\n");
                    }
                }
                if (reset_retry_until_us && (int32_t)(now - reset_retry_until_us) < 0) {
                    if (do_reset_now(now)) reset_retry_until_us = 0u;
                } else if (reset_retry_until_us) reset_retry_until_us = 0u;
            }
#if defined(CM_WALK_POLICY)
            {
                float omega[4]; bool fbv[4]; uint32_t fbt[4];
                for (unsigned i = 0; i < 4; ++i) {
                    /* 停稳判定用滤波后转速换算输出轴角速度，避免单拍编码器差分噪声导致低速无法回ZERO */
                    omega[i] = wc_rotor_rpm_to_omega(mh.w[i].rpm_filt);
                    fbv[i] = mh.w[i].have_raw && mh.w[i].cont_valid;
                    fbt[i] = mh.w[i].last_fb_us;
                }
                cm_wheel_feedback_state(&cm, omega, fbv, fbt);
            }
            lp_set_attitude(&lp, imu.valid && imu.zero_valid, imu.roll_rel, imu.pitch_rel);
            /* CODEX-038：暂停/保护期间禁止LpCore继续伸腿；保留已建立支撑，EXTEND等未完成姿态受控停止/回落 */
            if (lp_owned && cm.mode == CM_MODE_WALK && (cm.safe_hold || cm.fault != CM_FAULT_NONE) &&
                (lp.state == LP_ST_PRECHECK || lp.state == LP_ST_ENABLE ||
                 lp.state == LP_ST_PRELOAD || lp.state == LP_ST_HOME || lp.state == LP_ST_EXTEND)) {
                lp_request_stop(&lp, now);
            }
            if (lp_owned) lp_tick(&lp, now);
            if (cm.reset_pending && lp_owned && lp.state != LP_ST_IDLE &&
                lp.state != LP_ST_DONE && lp.state != LP_ST_FAULT)
                lp_request_estop(&lp, now);
            {
                const bool track_ok = lp.state == LP_ST_HOLD &&
                    fabsf(lp.leg[0].x_rad - lp_leg_target_rad(&lp, 0)) <= CM_WALK_LEG_TRACK_RAD &&
                    fabsf(lp.leg[1].x_rad - lp_leg_target_rad(&lp, 1)) <= CM_WALK_LEG_TRACK_RAD;
                cm_walk_leg_status(&cm, lp.state, lp.fault != 0u || lp.state == LP_ST_FAULT,
                                   track_ok, lp.leg[0].torque_nm, lp.leg[1].torque_nm);
            }
            cm_wheel_hold_ready_update(&cm, mh.state == MH_ST_HOLD);
#endif
            cm_tick(&cm, now);
            power_update(now);
#if defined(CM_STEP_POLICY)
            {
                static uint8_t prev_mode_msg = 0xFFu;
                static uint32_t last_step_evt_seq = 0u;
                if (cm.mode == CM_MODE_CLIMB && prev_mode_msg != CM_MODE_CLIMB) {
                    uart_printf("\r\n# 模式5临时取消50 W限功率 (仅step_can2_no_50w；功率记录/未知状态保留，非50W合规)\r\n");
                }
                prev_mode_msg = cm.mode;
                if (cm.stage_event_seq != last_step_evt_seq) {
                    last_step_evt_seq = cm.stage_event_seq;
                    uart_printf("\r\n# STAGE EVENT result=%s reject=%s req=%u stage=%s latency_us=%lu entry_us=%lu seq=%lu\r\n",
                                cm_stage_result_name(cm.stage_result), step_result_reject_name(),
                                (unsigned)cm.stage_event_req_code, cm_stage_name(cm.stage),
                                (unsigned long)cm.stage_event_latency_us, (unsigned long)cm.stage_entry_us,
                                (unsigned long)cm.stage_event_seq);
                    uart_printf("# STAGE STATS prev=%s L_load_us=%lu R_load_us=%lu L_tq_peak=%.2f R_tq_peak=%.2f L_temp=%u R_temp=%u\r\n",
                                cm_stage_name(cm.prev_stage_id),
                                (unsigned long)cm.prev_stage_leg_load_us[0], (unsigned long)cm.prev_stage_leg_load_us[1],
                                (double)cm.prev_stage_leg_tq_peak[0], (double)cm.prev_stage_leg_tq_peak[1],
                                (unsigned)cm.prev_stage_leg_temp_peak[0], (unsigned)cm.prev_stage_leg_temp_peak[1]);
                }
            }
#endif
#if defined(CM_WALK_POLICY)
#if defined(CM_NO_POWER_LIMIT)
            cm_walk_power_update(&cm, true, 1.0f);
#else
            cm_walk_power_update(&cm, g_walk_power_ok, g_walk_power_scale);
#endif
            if (cm.walk_gate_seq != g_walk_gate_seen) {
                g_walk_gate_seen = cm.walk_gate_seq;
                uart_printf("\r\n# WALK GATE %s (code=%u)\r\n", wc_gate_name(cm.walk_gate), (unsigned)cm.walk_gate);
            }
            if (cm.walk_leg_start_req) {
                cm.walk_leg_start_req = false;
                lp_init(&lp);
                lp_set_hold_persistent(&lp, true);
                const bool ok = lp_start(&lp, g_walk_leg_gear_idx, WALK_LEG_TORQUE_LIMIT_NM, now);
                lp_set_hold_persistent(&lp, true);
                wcs_lp_started(&g_walk_sched);
                g_c3_cmd.action = WS_ACT_NONE; g_c3_cmd.side = 0u;
                uart_printf("\r\n# WALK LEG START ok=%u gear=%.0fdeg(%.4frad) idx=%u limit=%.1fNm\r\n",
                            (unsigned)ok, (double)lp_gear_deg(g_walk_leg_gear_idx),
                            (double)(lp_gear_deg(g_walk_leg_gear_idx) * LP_DEG2RAD),
                            (unsigned)g_walk_leg_gear_idx, (double)WALK_LEG_TORQUE_LIMIT_NM);
            }
            if (cm.walk_leg_lower_req) {
                cm.walk_leg_lower_req = false;
                bool ok = false;
                const uint8_t prev_state = lp.state;
                if (lp.state == LP_ST_HOLD) {
                    ok = lp_request_lower(&lp, now);
                } else if (lp.state == LP_ST_PRECHECK || lp.state == LP_ST_ENABLE ||
                           lp.state == LP_ST_PRELOAD || lp.state == LP_ST_HOME ||
                           lp.state == LP_ST_EXTEND) {
                    lp_request_stop(&lp, now);
                    ok = (lp.state != prev_state);
                }
                uart_printf("\r\n# WALK LOWER/STOP REQ ok=%u prev=%s lp_state=%s end=%u\r\n",
                            (unsigned)ok, lp_state_name(prev_state), lp_state_name(lp.state),
                            (unsigned)lp.end_reason);
            }
            if (cm.mode == CM_MODE_WALK) {
                if (cm.stage != lp_stage_seen) {
                    lp_stage_seen = cm.stage;
                    uart_printf("\r\n# WALK STAGE %s lp=%s holdExpired=%u\r\n",
                                cm_walk_stage_name(cm.stage), lp_state_name(lp.state),
                                (unsigned)(cm.walk_hold_expired ? 1u : 0u));
                }
            } else lp_stage_seen = 0xFFu;
#endif
            if (cm.confirm_reject_seq != confirm_reject_seen) {
                confirm_reject_seen = cm.confirm_reject_seq;
                uart_printf("\r\n# CONFIRM REJECT %s\r\n", cm_confirm_reject_name(cm.confirm_reject_code));
            }
            if (cm.reset_pending) {
                if (do_reset_now(now)) { reset_retry_until_us = 0u; uart_printf("\r\n# RESET OK -> OFF/disabled\r\n"); }
            }
            wheel_manage(now);
            if (!c1_pending) {
                int16_t wheels[4] = {0, 0, 0, 0};
                if (mh.state == MH_ST_HOLD || mh.state == MH_ST_SPEED)
                    for (unsigned i = 0; i < 4; ++i) wheels[i] = (int16_t)mh.out_current[i];
#if defined(CM_WALK_POLICY)
                if (g_walk_brake_only && (cm.mode == CM_MODE_WHEEL || cm.mode == CM_MODE_WALK) &&
                    mh.state == MH_ST_SPEED) {
                    for (unsigned i = 0; i < 4; ++i) {
                        const float phys = (float)wheels[i] * (float)mh.sign[i];
                        const float p = wc_brake_only_current(phys, mh.w[i].omega_radps,
                                                              g_walk_brake_current_limit);
                        wheels[i] = (int16_t)(p * (float)mh.sign[i]);
                    }
                }
#endif
                uint8_t grp200[8], grp1ff[8];
                Mc02Can_BuildCan1Frames(wheels, NULL, grp200, grp1ff);
                if (Mc02Can_SendRequest(MC02_CAN_BUS1, 0x200u, 8u, grp200, &c1_req) == HAL_OK) c1_pending = true;
            }
            if (hires_on && (uint32_t)(now - last_hr_us) >= 66667u) { last_hr_us = now; print_hr(now); } /* 15Hz，75字段完整HR+CM/PWR状态行在115200下不丢行 */
#if defined(CM_WALK_POLICY)
            if (hires_on && (uint32_t)(now - g_last_wd_us) >= 200000u) { g_last_wd_us = now; print_walk_diag(now); } /* 5Hz 行走/腿部/功率诊断 */
#endif
            pack_status();
        }
#if defined(CM_WALK_POLICY)
        if (lp_owned) walk_can2_schedule(now);
        else can3_schedule(now);
#else
        can3_schedule(now);
#endif
        if ((uint32_t)(now - last_status_us) >= 500000u) { last_status_us = now; print_status(now); pack_status(); }
        uart_tx_poll();
    }
}
void Error_Handler(void) { __disable_irq(); for (;;) {} }
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef o = {0}; RCC_ClkInitTypeDef c = {0};
  HAL_PWREx_ConfigSupply(PWR_LDO_SUPPLY);
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE0);
  while(!__HAL_PWR_GET_FLAG(PWR_FLAG_VOSRDY)) {}
  o.OscillatorType = RCC_OSCILLATORTYPE_HSE; o.HSEState = RCC_HSE_ON;
  o.PLL.PLLState = RCC_PLL_ON; o.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  o.PLL.PLLM = 2; o.PLL.PLLN = 40; o.PLL.PLLP = 1; o.PLL.PLLQ = 6; o.PLL.PLLR = 2;
  o.PLL.PLLRGE = RCC_PLL1VCIRANGE_3; o.PLL.PLLVCOSEL = RCC_PLL1VCOWIDE; o.PLL.PLLFRACN = 0;
  if (HAL_RCC_OscConfig(&o) != HAL_OK) Error_Handler();
  c.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK|RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2
              |RCC_CLOCKTYPE_D3PCLK1|RCC_CLOCKTYPE_D1PCLK1;
  c.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK; c.SYSCLKDivider = RCC_SYSCLK_DIV1;
  c.AHBCLKDivider = RCC_HCLK_DIV2; c.APB3CLKDivider = RCC_APB3_DIV2; c.APB1CLKDivider = RCC_APB1_DIV2;
  c.APB2CLKDivider = RCC_APB2_DIV2; c.APB4CLKDivider = RCC_APB4_DIV2;
  if (HAL_RCC_ClockConfig(&c, FLASH_LATENCY_3) != HAL_OK) Error_Handler();
}
void MPU_Config(void)
{
  MPU_Region_InitTypeDef m = {0}; HAL_MPU_Disable();
  m.Enable = MPU_REGION_ENABLE; m.Number = MPU_REGION_NUMBER0; m.BaseAddress = 0x0;
  m.Size = MPU_REGION_SIZE_4GB; m.SubRegionDisable = 0x87; m.TypeExtField = MPU_TEX_LEVEL0;
  m.AccessPermission = MPU_REGION_NO_ACCESS; m.DisableExec = MPU_INSTRUCTION_ACCESS_DISABLE;
  m.IsShareable = MPU_ACCESS_SHAREABLE; m.IsCacheable = MPU_ACCESS_NOT_CACHEABLE;
  m.IsBufferable = MPU_ACCESS_NOT_BUFFERABLE;
  HAL_MPU_ConfigRegion(&m); HAL_MPU_Enable(MPU_PRIVILEGED_DEFAULT);
}
