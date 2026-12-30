/* TASK-025 MC02 无簧蹬腿联合测试固件
 * 四麦轮 CAN1：仅前两轮(右前ID1/左前ID2)串级位置驻车；后两轮(ID3/ID4)零推进仅记录随动角。
 * 双后腿 CAN3 ID4左/ID3右：DM4340 MIT1 Master0，kp=kd=0，仅外部力矩 t_ff（量化校验，独立限幅）。
 * 启动默认 IDLE 无运动；串口 VOFA/USART1 115200：1..5选档(1/3/5/10/15°), +/-限矩0.5Nm,
 * s=开始单次试验, x=停止并受控回落, e=急停, r=清故障, ?=状态。周期输出 LP,... CSV 行。 */
#include "main.h"
#include "fdcan.h"
#include "gpio.h"
#include "Board/Mc02CanBus.h"
#include "lp_core.h"
#include "mh_core.h"
#include "cm_imu.h"
#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#define UART_BRR_115200 1042u
#define UART_TX_RING 4096u
#ifndef LP_LEG_BUS
#define LP_LEG_BUS MC02_CAN_BUS3 /* 旧单板历史；新单板映射构建传 -DLP_LEG_BUS=MC02_CAN_BUS2 */
#endif
#define LP_TARGET_MASK 0x0Fu /* 四麦轮全部参与位置驻车（用户 2026-12-22 修正：不再是仅前两轮） */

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
    char buf[1024]; va_list ap; va_start(ap, fmt);
    int n = vsnprintf(buf, sizeof buf, fmt, ap); va_end(ap);
    if (n <= 0) return;
    if (n >= (int)sizeof buf) n = (int)sizeof buf - 1;
    uart_push(buf, (size_t)n);
}

static LpCore lp;
static MhCore mh;
static CmImuState imu;
static uint8_t gear_sel = 0;
static float torque_limit = LP_TORQUE_LIMIT_DEFAULT_NM;
static uint32_t rx_ignore_until_us;

static Mc02CanTxRequest c1_req; static bool c1_pending;
static Mc02CanTxRequest l_req; static bool l_pending; static uint8_t l_kind, l_side;
static uint8_t prev_lp_state = LP_ST_IDLE;
static uint32_t last_status_us, last_tx_us, en_us, en_us2, last_tick_us;
static uint8_t en_step;
static uint8_t query_side, mit_side;
static uint8_t disable_issued_mask;
static uint8_t re_kind[4], re_side_q[4], re_len, re_idx;
static uint32_t last_reen_us;
static bool wheels_released;
static uint32_t lp_tx_done, lp_tx_fail, c1_tx_done, c1_tx_fail;
static uint8_t last_wheel_state;
#define LP_FAULT_WHEEL_HOLD_US 1500000u /* 腿故障后轮组有界驻车上限，超时释放，禁止无限期满限流 */
static uint32_t lp_fault_us, lp_fault_log_us;
static bool fault_wheel_done;
static uint32_t disable_first_us[2], disable_retry_us[2], disable_tx_done_us[2];
static uint32_t disable_retry_cnt[2]; static uint8_t disable_rr; static bool disable_warned[2];
static uint32_t wheel_release_us, c1_done_at_release; static bool wheel_zero_confirmed;
static bool safe_exit_ok, safe_exit_logged;
static uint8_t last_ack_seen[2];
/* TASK-031 故障前后环形记录：100ms采样，故障时按20ms节拍转储最近3.2s */
#define LP_RING_N 32u
typedef struct {
    uint32_t t; uint8_t lp_st, lp_fault, lp_end, mh_st, mh_fault;
    float ref, vref, x[2], v[2], tcmd[2], tfb[2], integ[2], ff[2], lim, eff;
    int16_t out[4], cur[4]; float theta[4], hold[4], err[4], omega[4], oref[4];
    uint32_t stall_ms[4]; uint16_t ageL[2], ageW[4]; uint16_t raw[2]; uint8_t st[2], tmos[2], trotor[2];
} LpRingEntry;
static LpRingEntry ring_buf[LP_RING_N];
static uint32_t ring_head, last_ring_us, last_dump_us;
static bool ring_dump_active, ring_dump_queued, dump_append_done;
static uint32_t dump_cursor, dump_total;
#define LP_DUMP_MAX 64u
static LpRingEntry ring_dump_buf[LP_DUMP_MAX];
static void dump_start_from_ring(void) {
    dump_total = 0; dump_cursor = 0; dump_append_done = false; ring_dump_active = true;
    for (uint32_t i = 0; i < LP_RING_N; ++i) ring_dump_buf[dump_total++] = ring_buf[(ring_head + i) % LP_RING_N];
    uart_printf("# LPRING_BEGIN n=%lu drops=%lu\r\n", (unsigned long)dump_total, (unsigned long)tx_drops);
}
static void ring_push(uint32_t now) {
    LpRingEntry *e = &ring_buf[ring_head];
    memset(e, 0, sizeof *e);
    e->t = now; e->lp_st = lp.state; e->lp_fault = lp.fault; e->lp_end = lp.end_reason;
    e->mh_st = mh.state; e->mh_fault = mh.fault;
    e->ref = lp.x_ref; e->vref = lp.v_ref; e->lim = lp.torque_limit_nm; e->eff = lp.eff_limit_nm;
    for (unsigned i = 0; i < 2; ++i) {
        e->x[i] = lp.leg[i].x_rad; e->v[i] = lp.leg[i].vel_radps;
        e->tcmd[i] = lp.torque_cmd[i]; e->tfb[i] = lp.leg[i].torque_nm;
        e->integ[i] = lp.integral[i]; e->ff[i] = lp.ff_applied[i]; /* 实际控制器使用的前馈 */
        e->raw[i] = lp.leg[i].raw; e->st[i] = lp.leg[i].status; e->tmos[i] = lp.leg[i].tmos; e->trotor[i] = lp.leg[i].trotor;
        const uint32_t ag = lp.leg[i].valid ? (uint32_t)(now - lp.leg[i].last_fb_us) : 0xffffffffu;
        e->ageL[i] = (uint16_t)(ag > 65535u ? 65535u : ag);
    }
    for (unsigned i = 0; i < 4; ++i) {
        const MhWheel *w = &mh.w[i];
        e->out[i] = (int16_t)mh.out_current[i]; e->cur[i] = w->raw_current;
        e->theta[i] = w->theta_rad; e->hold[i] = w->hold_theta_ref; e->err[i] = w->e_theta;
        e->omega[i] = w->omega_radps; e->oref[i] = w->omega_ref; e->stall_ms[i] = w->stall_us / 1000u;
        const uint32_t ag = w->have_raw ? (uint32_t)(now - w->last_fb_us) : 0xffffffffu;
        e->ageW[i] = (uint16_t)(ag > 65535u ? 65535u : ag);
    }
    ring_head = (ring_head + 1u) % LP_RING_N;
}
static void ring_dump_tick(uint32_t now) {
    if (!ring_dump_active) return;
    if ((uint32_t)(now - last_dump_us) < 60000u) return;
    last_dump_us = now;
    if (dump_cursor < dump_total) {
        const LpRingEntry *e = &ring_dump_buf[dump_cursor];
        uart_printf("# LPRING,%lu,t=%lu,lp=%u/%u/%u,mh=%u/%u,ref=%.4f,vref=%.4f,x=%.4f/%.4f,v=%.4f/%.4f,tc=%.3f/%.3f,tf=%.3f/%.3f,lim=%.2f/%.2f,ff=%.2f/%.2f,int=%.2f/%.2f,oleg=%d/%d/%d/%d,cleg=%d/%d/%d/%d\r\n",
                    (unsigned long)dump_cursor, (unsigned long)e->t, e->lp_st, e->lp_fault, e->lp_end, e->mh_st, e->mh_fault,
                    (double)e->ref, (double)e->vref, (double)e->x[0], (double)e->x[1], (double)e->v[0], (double)e->v[1],
                    (double)e->tcmd[0], (double)e->tcmd[1], (double)e->tfb[0], (double)e->tfb[1],
                    (double)e->lim, (double)e->eff, (double)e->ff[0], (double)e->ff[1], (double)e->integ[0], (double)e->integ[1],
                    e->out[0], e->out[1], e->out[2], e->out[3], e->cur[0], e->cur[1], e->cur[2], e->cur[3]);
        uart_printf("# LPRING2,%lu,w=%.4f/%.4f/%.4f/%.4f,h=%.4f/%.4f/%.4f/%.4f,e=%.4f/%.4f/%.4f/%.4f,om=%.4f/%.4f/%.4f/%.4f,stl=%lu/%lu/%lu/%lu,oref=%.3f/%.3f/%.3f/%.3f,raw=%u/%u,legst=%u/%u,ageL=%u/%u,ageW=%u/%u/%u/%u,tmp=%u/%u/%u/%u\r\n",
                    (unsigned long)dump_cursor, (double)e->theta[0], (double)e->theta[1], (double)e->theta[2], (double)e->theta[3],
                    (double)e->hold[0], (double)e->hold[1], (double)e->hold[2], (double)e->hold[3],
                    (double)e->err[0], (double)e->err[1], (double)e->err[2], (double)e->err[3],
                    (double)e->omega[0], (double)e->omega[1], (double)e->omega[2], (double)e->omega[3],
                    (unsigned long)e->stall_ms[0], (unsigned long)e->stall_ms[1], (unsigned long)e->stall_ms[2], (unsigned long)e->stall_ms[3],
                    (double)e->oref[0], (double)e->oref[1], (double)e->oref[2], (double)e->oref[3],
                    (unsigned)e->raw[0], (unsigned)e->raw[1], (unsigned)e->st[0], (unsigned)e->st[1],
                    (unsigned)e->ageL[0], (unsigned)e->ageL[1], (unsigned)e->ageW[0], (unsigned)e->ageW[1], (unsigned)e->ageW[2], (unsigned)e->ageW[3],
                    (unsigned)e->tmos[0], (unsigned)e->tmos[1], (unsigned)e->trotor[0], (unsigned)e->trotor[1]);
        dump_cursor++;
        return;
    }
    if (dump_append_done) {
        ring_dump_active = false; ring_dump_queued = false;
        uart_printf("# LPRING_END emitted=%lu total=%lu drops=%lu\r\n", (unsigned long)dump_cursor, (unsigned long)dump_total, (unsigned long)tx_drops);
    }
}

/* l_kind: 1=0xCC查询 2=0xFB清错 3=0xFC使能 4=MIT力矩 5=0xFD失能 */
static bool submit_leg(uint8_t kind, uint8_t side, uint16_t id, const uint8_t *data, uint32_t now)
{
    if (l_pending || (uint32_t)(now - last_tx_us) < LP_TX_PERIOD_US) return false;
    if (Mc02Can_SendRequest(LP_LEG_BUS, id, 8u, data, &l_req) != HAL_OK) { lp_tx_fail++; last_tx_us = now; return false; }
    l_pending = true; l_kind = kind; l_side = side; last_tx_us = now;
    return true;
}
static void send_query(uint8_t side, uint32_t now)
{
    const uint8_t dev = side == 0 ? LP_LEFT_ID : LP_RIGHT_ID;
    uint8_t q[8] = {dev, 0, 0xCCu, 0, 0, 0, 0, 0};
    if (submit_leg(1, side, MC02_CAN3_REGISTER_ID, q, now)) query_side ^= 1u;
}
static bool send_mit(uint8_t side, uint32_t now)
{
    const uint8_t dev = side == 0 ? LP_LEFT_ID : LP_RIGHT_ID;
    /* 伸腿正向力矩 -> 电机原始符号：左+，右-；kp=kd=0 仅 t_ff */
    const float tq_raw = (side == 0) ? lp.torque_cmd[0] : -lp.torque_cmd[1];
    uint8_t d[8];
    if (Mc02Can_EncodeDamiaoMIT(0.0f, 0.0f, 0.0f, 0.0f, tq_raw, LP_PMAX_RAD, 10.0f, 28.0f, d)) {
        return submit_leg(4, side, dev, d, now);
    }
    return false;
}
static void handle_console(uint8_t ch, uint32_t now)
{
    if (ch >= '1' && ch <= '8') {
        if (!lp_active(&lp) && lp.state != LP_ST_PRECHECK && lp.state != LP_ST_ENABLE) {
            gear_sel = (uint8_t)(ch - '1');
            lp.gear_idx = gear_sel; /* 仅作显示/预定，start 重新设置 */
        }
        uart_printf("\r\n# GEAR %u = %.0f deg\r\n", (unsigned)(gear_sel + 1), (double)lp_gear_deg(gear_sel));
    } else if (ch == '+' || ch == '-') {
        if (!lp_active(&lp)) {
            torque_limit += (ch == '+') ? 0.5f : -0.5f;
            if (torque_limit < LP_TORQUE_LIMIT_MIN_NM) torque_limit = LP_TORQUE_LIMIT_MIN_NM;
            if (torque_limit > LP_TORQUE_LIMIT_MAX_NM) torque_limit = LP_TORQUE_LIMIT_MAX_NM;
        }
        uart_printf("\r\n# LIMIT %.1f N.m/side\r\n", (double)torque_limit);
    } else if (ch == 's' || ch == 'S') {
        if (!(lp.state == LP_ST_IDLE || lp.state == LP_ST_DONE)) { uart_printf("\r\n# START rejected: state=%s\r\n", lp_state_name(lp.state)); return; }
        mh.wheel_mask = LP_TARGET_MASK;
        mh.ktheta = 15.0f; mh.omega_max = 1.0f; mh.ff_raw = 300.0f;
        mh.current_limit = 980.0f; /* 四轮参与驻车限流 980 raw/轮（50W 预算未实测，待验） */ mh.int_limit = 700.0f; mh.deadband_in = 2.0f; mh.deadband_out = 3.0f;
        for (unsigned i = 0; i < MH_WHEELS; ++i) { mh.kpv[i] = 2.5f; mh.ki[i] = 4.0f; mh.kd[i] = 0.015f; }
        if (mh.state == MH_ST_FAULT) mh_command(&mh, MH_CMD_RESET_FAULT, 0, 0, 0, 0, now);
        bool ok = (mh_command(&mh, MH_CMD_ARM, 0, 0, 0, 0, now) == 0u);
        if (ok) ok = (mh_command(&mh, MH_CMD_HOLD, 0, 0, 0, 0, now) == 0u);
        if (!ok) {
            const unsigned ws = (unsigned)mh.state;
            mh_command(&mh, MH_CMD_RELEASE, 0, 0, 0, 0, now);
            uart_printf("\r\n# START rejected: front wheel hold not ready (wstate=%u)", ws);
            for (unsigned wi = 0; wi < MH_WHEELS; ++wi) {
                const MhWheel *w = &mh.w[wi];
                const uint32_t age = w->have_raw ? (uint32_t)(now - w->last_fb_us) : 0u;
                uart_printf(" [w%u %s%s%s%s age=%lu rpm=%d omega=%.3f temp=%u stall=%lu]", wi + 1u,
                            !w->have_raw ? "NO_RAW " : "", !w->cont_valid ? "CONT " : "",
                            (w->have_raw && age > MH_FB_TIMEOUT_US) ? "STALE " : "",
                            (fabsf(w->omega_radps) > 0.05f) ? "MOVING" : "OK",
                            (unsigned long)age, (int)w->raw_rpm, (double)w->omega_radps,
                            (unsigned)w->temp_c, (unsigned long)(w->stall_us / 1000u));
            }
            uart_printf("\r\n");
            return;
        }
        if (!lp_start(&lp, gear_sel, torque_limit, now)) {
            mh_command(&mh, MH_CMD_RELEASE, 0, 0, 0, 0, now);
            uart_printf("\r\n# START rejected: invalid gear/limit\r\n"); return;
        }
        wheels_released = false; disable_issued_mask = 0; en_step = 0;
        uart_printf("\r\n# START gear=%.0fdeg limit=%.1fNm\r\n", (double)lp.gear_deg, (double)torque_limit);
    } else if (ch == 'x' || ch == 'X') {
        lp_request_stop(&lp, now);
        uart_printf("\r\n# STOP -> %s\r\n", lp_state_name(lp.state));
    } else if (ch == 'e' || ch == 'E') {
        lp_request_estop(&lp, now);
        mh_command(&mh, MH_CMD_ESTOP, 0, 0, 0, 0, now);
        uart_printf("\r\n# ESTOP\r\n");
    } else if (ch == 'r' || ch == 'R') {
        if (lp.state == LP_ST_FAULT && !safe_exit_ok) {
            uart_printf("\r\n# RESET rejected: safe exit incomplete (wheel_released=%u wheel_zero_tx=%u disable_sent=0x%X ack=%u/%u)\r\n",
                        (unsigned)fault_wheel_done, (unsigned)wheel_zero_confirmed, (unsigned)lp.disable_sent_mask, (unsigned)lp.disabled_ack[0], (unsigned)lp.disabled_ack[1]);
            return;
        }
        if (lp_reset_fault(&lp, now)) { disable_issued_mask = 0; wheels_released = false; safe_exit_ok = false; safe_exit_logged = false; last_ack_seen[0]=last_ack_seen[1]=0; disable_first_us[0]=disable_first_us[1]=disable_retry_us[0]=disable_retry_us[1]=0; disable_retry_cnt[0]=disable_retry_cnt[1]=0; disable_warned[0]=disable_warned[1]=0; wheel_zero_confirmed=false; ring_dump_active=false; ring_dump_queued=false; }
        if (mh.state == MH_ST_FAULT) mh_command(&mh, MH_CMD_RESET_FAULT, 0, 0, 0, 0, now);
        mh_command(&mh, MH_CMD_RELEASE, 0, 0, 0, 0, now);
        uart_printf("\r\n# RESET state=%s\r\n", lp_state_name(lp.state));
    } else if (ch == '?') {
        last_status_us = 0; /* trigger immediate status */
    }
}

static void print_status(uint32_t now)
{
    uart_printf("LP,%s,%s,%u,%u,%.1f,%.5f,%.5f,%.5f,%.4f,%.5f,%.5f,%.3f,%.3f,%.3f,%.3f,%u,%u,%u,%u,%u,%u,"
                "%u,%u,%.5f,%.5f,%.5f,%.5f,%d,%d,%u,%u,%u,%u,%lu,%lu,%lu,%lu,%lu\r\n",
                lp_state_name(lp.state), lp_fault_name(lp.fault), (unsigned)lp.end_reason,
                (unsigned)(lp.gear_idx + 1), (double)lp.torque_limit_nm,
                (double)lp.leg[0].x_rad, (double)lp.leg[1].x_rad, (double)lp.x_ref,
                (double)lp.v_ref, (double)lp.leg[0].vel_radps, (double)lp.leg[1].vel_radps,
                (double)lp.torque_cmd[0], (double)lp.torque_cmd[1],
                (double)lp.leg[0].torque_nm, (double)lp.leg[1].torque_nm,
                (unsigned)lp.leg[0].raw, (unsigned)lp.leg[1].raw,
                (unsigned)lp.leg[0].tmos, (unsigned)lp.leg[0].trotor,
                (unsigned)lp.leg[1].tmos, (unsigned)lp.leg[1].trotor,
                (unsigned)mh.state, (unsigned)mh.fault,
                (double)mh.w[0].theta_rad, (double)mh.w[1].theta_rad,
                (double)mh.w[2].theta_rad, (double)mh.w[3].theta_rad,
                (int)(int16_t)mh.out_current[0], (int)(int16_t)mh.out_current[1],
                (unsigned)lp.disable_sent_mask,
                (unsigned)((lp.disabled_ack[0] ? 1u : 0u) | (lp.disabled_ack[1] ? 2u : 0u)),
                (unsigned)lp.leg[0].status, (unsigned)lp.leg[1].status,
                (unsigned long)lp_tx_done, (unsigned long)lp_tx_fail,
                (unsigned long)c1_tx_done, (unsigned long)c1_tx_fail, (unsigned long)now);
    uart_printf("IMU,%u,%u,%u,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f\r\n",
                (unsigned)imu.ready, (unsigned)imu.valid, (unsigned)imu.zero_valid,
                (double)imu.pitch, (double)imu.roll, (double)imu.pitch_rel, (double)imu.roll_rel,
                (double)imu.yaw_rel, (double)imu.pitch_rate, (double)imu.roll_rate);
}

void SystemClock_Config(void); void MPU_Config(void);
int main(void)
{
    MPU_Config(); HAL_Init(); SystemClock_Config(); MX_GPIO_Init();
    MX_FDCAN1_Init(); MX_FDCAN2_Init(); MX_FDCAN3_Init();
    if (Mc02Can_Init(&hfdcan1, &hfdcan2, &hfdcan3) != HAL_OK) Error_Handler();
    uart1_init();
    cm_imu_init(&imu, (uint32_t)Mc02Can_TimeUs64());
    lp_init(&lp); mh_init(&mh);
    mh.wheel_mask = LP_TARGET_MASK;
    mh.ktheta = 15.0f; mh.omega_max = 1.0f; mh.ff_raw = 300.0f;
    mh.current_limit = 980.0f; /* 四轮参与驻车限流 980 raw/轮（50W 预算未实测，待验） */ mh.int_limit = 700.0f; mh.deadband_in = 2.0f; mh.deadband_out = 3.0f;
    for (unsigned i = 0; i < MH_WHEELS; ++i) { mh.kpv[i] = 2.5f; mh.ki[i] = 4.0f; mh.kd[i] = 0.015f; }
    const uint32_t t0 = (uint32_t)Mc02Can_TimeUs64();
    rx_ignore_until_us = t0 + 200000u;
    last_status_us = t0; last_tx_us = 0; en_us = en_us2 = t0; last_tick_us = t0; prev_lp_state = lp.state;
    uart_printf("\r\nLP READY: 1-8=gear(1/3/5/10/15/20/30/40deg) +/-=torque limit(0.5Nm) s=start x=stop e=estop r=reset ?=status\r\n");
    for (;;) {
        const uint32_t now = (uint32_t)Mc02Can_TimeUs64();
        const uint32_t now_loop = (uint32_t)Mc02Can_TimeUs64();
        Mc02Can_Poll();
        Mc02Can_TxPoll();
        cm_imu_poll(&imu, now_loop);
        lp_set_attitude(&lp, imu.valid && imu.zero_valid, imu.roll_rel, imu.pitch_rel);
        if (l_pending && !l_req.Pending) {
            l_pending = false;
            const bool ok = (l_req.Flags & FDCAN_TX_EVENT) != 0;
            if (ok) lp_tx_done++; else lp_tx_fail++;
            if (ok && l_kind == 5u) {
                const uint32_t submit = (uint32_t)l_req.SubmitUs;
                lp_set_disable_sent(&lp, (uint8_t)(1u << l_side), submit ? submit : now);
                disable_tx_done_us[l_side] = now;
                /* 若失能回复在TX Event被处理前已收到（status=0且新鲜时标晚于提交），补记ACK */
                if (!lp.disabled_ack[l_side] && lp.leg[l_side].valid && lp.leg[l_side].status == 0u &&
                    submit != 0u && (int32_t)(lp.leg[l_side].last_fb_us - submit) >= 0)
                    lp.disabled_ack[l_side] = true;
                uart_printf("# LEG_DISABLE_TX side=%u ok=1 submit_us=%lu\r\n", (unsigned)l_side, (unsigned long)submit);
            }
            if (!ok && l_kind == 5u) { disable_issued_mask &= (uint8_t)~(1u << l_side); uart_printf("# LEG_DISABLE_TX side=%u ok=0\r\n", (unsigned)l_side); }
        }
        if (c1_pending && !c1_req.Pending) {
            c1_pending = false;
            if (c1_req.Flags & FDCAN_TX_EVENT) c1_tx_done++; else c1_tx_fail++;
        }
        Mc02CanFrame f;
        while (Mc02Can_TakeRx(&f)) {
            uint32_t rx_us = (uint32_t)f.rx_us;
            if ((int32_t)(rx_us - now) > 0) rx_us = now;
            if (f.bus == MC02_CAN_BUS1 && f.id >= 0x201u && f.id <= 0x204u && f.dlc == 8u) {
                Mc02C620Feedback fb;
                if (Mc02Can_DecodeC620(f.id, f.data, &fb))
                    mh_feedback(&mh, (uint8_t)(f.id - 0x201u), fb.angle_raw, fb.rpm,
                                fb.current_raw, fb.temp_c, rx_us, now);
            } else if (f.bus == LP_LEG_BUS && f.id == MC02_CAN3_MASTER_ID && f.dlc == 8u) {
                Mc02DamiaoFeedback dfb;
                if (!Mc02Can_DecodeDamiaoFeedback(f.data, &dfb)) continue;
                int side = -1;
                if (dfb.device == LP_LEFT_ID) side = 0; else if (dfb.device == LP_RIGHT_ID) side = 1;
                if (side < 0) continue;
                /* 扩展正向坐标：左=原始符号；右取反（raw减小=伸腿） */
                const float sgn = (side == 0) ? 1.0f : -1.0f;
                lp_feedback(&lp, (uint8_t)side, dfb.pos_raw, sgn * dfb.velocity_radps,
                            sgn * dfb.torque_nm, dfb.status, dfb.mos_temp, dfb.rotor_temp,
                            rx_us, now);
            }
        }
        if ((uint32_t)(now_loop - last_ring_us) >= 100000u) {
            last_ring_us = now_loop; ring_push(now_loop);
            if (ring_dump_active && !dump_append_done) {
                if (dump_total < LP_DUMP_MAX) ring_dump_buf[dump_total++] = ring_buf[(ring_head + LP_RING_N - 1u) % LP_RING_N];
                else dump_append_done = true;
                if (lp_fault_us != 0u && (uint32_t)(now_loop - lp_fault_us) >= 3000000u) dump_append_done = true;
            }
        }
        ring_dump_tick(now_loop);
        while (USART1->ISR & USART_ISR_RXNE_RXFNE) {
            const uint32_t isr = USART1->ISR;
            const uint8_t ch = (uint8_t)(USART1->RDR & 0xffu);
            if (isr & (USART_ISR_ORE | USART_ISR_FE | USART_ISR_NE | USART_ISR_PE)) { USART1->ICR = 0xffffffffu; continue; }
            if ((int32_t)(now - rx_ignore_until_us) < 0) continue;
            handle_console(ch, now);
        }
        /* 前后状态转换处理 */
        if (lp.state != prev_lp_state) {
            if (lp.state == LP_ST_ENABLE) { en_step = 0; en_us = now; }
            if (lp.state == LP_ST_PRELOAD) { re_len = re_idx = 0; last_reen_us = now; }
            if (lp.state == LP_ST_DONE && !wheels_released) { mh_command(&mh, MH_CMD_RELEASE, 0, 0, 0, 0, now); wheels_released = true; }
            if (lp.state == LP_ST_FAULT) {
                disable_issued_mask = 0;
                lp_fault_us = now; lp_fault_log_us = now; fault_wheel_done = false; safe_exit_ok = false; safe_exit_logged = false; disable_first_us[0]=disable_first_us[1]=0; disable_retry_us[0]=disable_retry_us[1]=0; disable_tx_done_us[0]=disable_tx_done_us[1]=0; disable_retry_cnt[0]=disable_retry_cnt[1]=0; disable_warned[0]=disable_warned[1]=0; wheel_zero_confirmed=false; wheel_release_us=0;
                if (!ring_dump_queued) { ring_push(now); ring_dump_queued = true; dump_start_from_ring(); last_dump_us = now; }
                if (lp.fault == LP_FAULT_ESTOP) {
                    const uint16_t o0 = mh.out_current[0], o1 = mh.out_current[1]; (void)o0; (void)o1;
                    uart_printf("\r\n# LPFAULT WHEEL_ESTOP immediate release state=%u out=%d,%d,%d,%d cur=%d,%d,%d,%d\r\n",
                                (unsigned)mh.state, (int)(int16_t)mh.out_current[0], (int)(int16_t)mh.out_current[1],
                                (int)(int16_t)mh.out_current[2], (int)(int16_t)mh.out_current[3],
                                (int)mh.w[0].raw_current, (int)mh.w[1].raw_current, (int)mh.w[2].raw_current, (int)mh.w[3].raw_current);
                    mh_command(&mh, MH_CMD_RELEASE, 0, 0, 0, 0, now);
                    mh_command(&mh, MH_CMD_DISARM, 0, 0, 0, 0, now);
                    if (c1_pending) { Mc02Can_Abort(&c1_req); c1_pending = false; } /* 丢弃释放前在途非零帧 */
                    fault_wheel_done = true; wheel_zero_confirmed = false;
                    wheel_release_us = now ? now : 1u; c1_done_at_release = c1_tx_done;
                } else {
                    uart_printf("\r\n# LPFAULT WHEEL_HOLD_BOUNDED max_ms=%lu state=%u out=%d,%d,%d,%d cur=%d,%d,%d,%d\r\n",
                                (unsigned long)(LP_FAULT_WHEEL_HOLD_US / 1000u), (unsigned)mh.state,
                                (int)(int16_t)mh.out_current[0], (int)(int16_t)mh.out_current[1],
                                (int)(int16_t)mh.out_current[2], (int)(int16_t)mh.out_current[3],
                                (int)mh.w[0].raw_current, (int)mh.w[1].raw_current, (int)mh.w[2].raw_current, (int)mh.w[3].raw_current);
                }
                uart_printf("\r\n# LPFAULT state=%s fault=%s lp=(ref=%.4f x=%.4f/%.4f vel=%.4f/%.4f tcmd=%.3f/%.3f tfb=%.3f/%.3f)\r\n",
                            lp_state_name(lp.state), lp_fault_name(lp.fault),
                            (double)lp.x_ref, (double)lp.leg[0].x_rad, (double)lp.leg[1].x_rad,
                            (double)lp.leg[0].vel_radps, (double)lp.leg[1].vel_radps,
                            (double)lp.torque_cmd[0], (double)lp.torque_cmd[1], (double)lp.leg[0].torque_nm, (double)lp.leg[1].torque_nm);
                for (unsigned wi = 0; wi < 4; ++wi) {
                    const MhWheel *w = &mh.w[wi];
                    uart_printf("# LPFAULT w%u state=%u fault=%u detail=%d hold=%.4f theta=%.4f err=%.4f omega=%.4f oref=%.4f out=%d cur=%d stall_ms=%lu high_ms=%lu age_us=%lu\r\n",
                                wi + 1u, (unsigned)mh.state, (unsigned)mh.fault, (int)mh.fault_detail,
                                (double)w->hold_theta_ref, (double)w->theta_rad, (double)w->e_theta,
                                (double)w->omega_radps, (double)w->omega_ref, (int)(int16_t)mh.out_current[wi],
                                (int)w->raw_current, (unsigned long)(w->stall_us / 1000u), (unsigned long)(w->high_us / 1000u),
                                (unsigned long)((uint32_t)Mc02Can_TimeUs64() - w->last_fb_us));
                }
            }
            prev_lp_state = lp.state;
        }
        /* 腿故障后轮组有界驻车/释放：故障后记录输出，超时释放并失能，禁止无限期满流；不自动重启 */
        if (lp.state == LP_ST_FAULT) {
            for (unsigned s = 0; s < 2; ++s) {
                const uint8_t ac = lp.disabled_ack[s] ? 1u : 0u;
                if (ac && !last_ack_seen[s]) uart_printf("# LEG_DISABLE_ACK side=%u first_ms=%lu txdone_ms=%lu retries=%lu\r\n", s,
                                                          (unsigned long)((now - disable_first_us[s])/1000u),
                                                          disable_tx_done_us[s] ? (unsigned long)((now - disable_tx_done_us[s])/1000u) : 0u,
                                                          (unsigned long)disable_retry_cnt[s]);
                last_ack_seen[s] = ac;
                if (!ac && disable_first_us[s] != 0u && !disable_warned[s] && (uint32_t)(now - disable_first_us[s]) >= 1000000u) {
                    disable_warned[s] = true;
                    uart_printf("# LEG_DISABLE_UNCONFIRMED side=%u first_ms=%lu retries=%lu\r\n", s,
                                (unsigned long)((now - disable_first_us[s]) / 1000u), (unsigned long)disable_retry_cnt[s]);
                }
            }
            const uint32_t elapsed = (uint32_t)(now - lp_fault_us);
            const bool legs_acked = lp.disabled_ack[0] && lp.disabled_ack[1];
            const bool may_release = (lp.fault == LP_FAULT_ESTOP) || (legs_acked && elapsed >= 300000u) || elapsed >= LP_FAULT_WHEEL_HOLD_US;
            if (!fault_wheel_done && lp.fault != LP_FAULT_ESTOP) {
                if ((uint32_t)(now - lp_fault_log_us) >= 500000u) {
                    lp_fault_log_us = now;
                    uart_printf("# WHEEL_FAULT_HOLD ms=%lu state=%u out=%d,%d,%d,%d cur=%d,%d,%d,%d\r\n",
                                (unsigned long)(elapsed / 1000u), (unsigned)mh.state,
                                (int)(int16_t)mh.out_current[0], (int)(int16_t)mh.out_current[1],
                                (int)(int16_t)mh.out_current[2], (int)(int16_t)mh.out_current[3],
                                (int)mh.w[0].raw_current, (int)mh.w[1].raw_current, (int)mh.w[2].raw_current, (int)mh.w[3].raw_current);
                }
                if (may_release) {
                    uart_printf("# WHEEL_SAFE_RELEASE ms=%lu legs_acked=%u state=%u out=%d,%d,%d,%d cur=%d,%d,%d,%d\r\n",
                                (unsigned long)(elapsed / 1000u), (unsigned)legs_acked, (unsigned)mh.state,
                                (int)(int16_t)mh.out_current[0], (int)(int16_t)mh.out_current[1],
                                (int)(int16_t)mh.out_current[2], (int)(int16_t)mh.out_current[3],
                                (int)mh.w[0].raw_current, (int)mh.w[1].raw_current, (int)mh.w[2].raw_current, (int)mh.w[3].raw_current);
                    mh_command(&mh, MH_CMD_RELEASE, 0, 0, 0, 0, now);
                    mh_command(&mh, MH_CMD_DISARM, 0, 0, 0, 0, now);
                    if (c1_pending) { Mc02Can_Abort(&c1_req); c1_pending = false; }
                    fault_wheel_done = true; wheel_zero_confirmed = false;
                    wheel_release_us = now ? now : 1u; c1_done_at_release = c1_tx_done;
                }
            }
            if (fault_wheel_done && !wheel_zero_confirmed && c1_tx_done >= c1_done_at_release + 2u && !c1_pending) {
                wheel_zero_confirmed = true;
                uart_printf("# WHEEL_ZERO_TX_OK ms=%lu c1_tx_done=%lu\r\n", (unsigned long)((now-wheel_release_us)/1000u), (unsigned long)c1_tx_done);
            }
            if (!safe_exit_ok && fault_wheel_done && wheel_zero_confirmed && legs_acked) {
                safe_exit_ok = true;
                if (!safe_exit_logged) { safe_exit_logged = true; uart_printf("# SAFE_EXIT_OK wheel_released=1 wheel_zero_tx=1 leg_ack=3 sent=0x%X ms=%lu\r\n", (unsigned)lp.disable_sent_mask, (unsigned long)((now-lp_fault_us)/1000u)); }
            }
        }
        /* 轮控/腿部核心 1ms tick；CAN1 0x200 同节拍只发前两轮 */
        if ((uint32_t)(now - last_tick_us) >= 1000u) {
            last_tick_us = now;
            mh_tick(&mh, now, 0, 0, 0, 0, 0, 0);
            if (mh.state == MH_ST_FAULT && mh.state != last_wheel_state && lp_active(&lp))
                lp_request_estop(&lp, now);
            last_wheel_state = mh.state;
            if (mh.state != MH_ST_HOLD && !wheels_released && (mh.state == MH_ST_DISABLED || mh.state == MH_ST_FAULT)) {
                if (lp_active(&lp)) lp_request_stop(&lp, now);
            }
            lp_tick(&lp, now);
            if (!c1_pending) {
                int16_t wheels[4] = {0, 0, 0, 0};
                if (mh.state == MH_ST_HOLD) for (unsigned i = 0; i < 4; ++i) wheels[i] = (int16_t)mh.out_current[i];
                uint8_t grp200[8], grp1ff[8]; Mc02Can_BuildCan1Frames(wheels, NULL, grp200, grp1ff);
                if (Mc02Can_SendRequest(MC02_CAN_BUS1, 0x200u, 8u, grp200, &c1_req) == HAL_OK) c1_pending = true;
            }
        }
        /* CAN3 调度：失能 > 使能序列 > 轮询/主动力矩 */
        if (!l_pending) {
            if (lp.state == LP_ST_DISABLING || lp.state == LP_ST_FAULT) {
                for (unsigned k = 0; k < 2; ++k) {
                    const unsigned s = (disable_rr + k) & 1u;
                    if (lp.disabled_ack[s]) continue;
                    if (!(disable_issued_mask & (1u << s)) || (uint32_t)(now - disable_retry_us[s]) >= 200000u) {
                        const bool enq_ok = submit_leg(5, (uint8_t)s, s == 0 ? LP_LEFT_ID : LP_RIGHT_ID,
                                       (const uint8_t[8]){0xff,0xff,0xff,0xff,0xff,0xff,0xff,0xfd}, now);
                        disable_rr = (uint8_t)((s + 1u) & 1u); /* 尝试后即轮转，避免失败侧饿死另一侧 */
                        if (enq_ok) {
                            disable_issued_mask |= (uint8_t)(1u << s);
                            if (disable_first_us[s] == 0u) disable_first_us[s] = now ? now : 1u;
                            disable_retry_us[s] = now;
                            disable_retry_cnt[s]++;
                            uart_printf("# LEG_DISABLE_ENQ side=%u first=%u retry_cnt=%lu first_ms=%lu\r\n", s,
                                        (unsigned)(disable_retry_cnt[s] == 1u), (unsigned long)disable_retry_cnt[s],
                                        (unsigned long)((now - disable_first_us[s])/1000u));
                        } else {
                            disable_retry_us[s] = now;
                            uart_printf("# LEG_DISABLE_ENQ_FAIL side=%u\r\n", s);
                        }
                        break;
                    }
                }
            } else if (lp.state == LP_ST_PRECHECK) {
                send_query(query_side, now);
            } else if (lp.state == LP_ST_ENABLE) {
                if (en_step == 0) { if (submit_leg(2, 0, LP_LEFT_ID, (const uint8_t[8]){0xff,0xff,0xff,0xff,0xff,0xff,0xff,0xfb}, now)) { en_step = 1; en_us = now; } }
                else if (en_step == 1 && (uint32_t)(now - en_us) >= LP_TX_PERIOD_US) { if (submit_leg(2, 1, LP_RIGHT_ID, (const uint8_t[8]){0xff,0xff,0xff,0xff,0xff,0xff,0xff,0xfb}, now)) { en_step = 2; en_us = now; } }
                else if (en_step == 2 && (uint32_t)(now - en_us) >= 20000u) { if (submit_leg(3, 0, LP_LEFT_ID, (const uint8_t[8]){0xff,0xff,0xff,0xff,0xff,0xff,0xff,0xfc}, now)) { en_step = 3; en_us = now; } }
                else if (en_step == 3 && (uint32_t)(now - en_us) >= LP_TX_PERIOD_US) { if (submit_leg(3, 1, LP_RIGHT_ID, (const uint8_t[8]){0xff,0xff,0xff,0xff,0xff,0xff,0xff,0xfc}, now)) { en_step = 4; en_us2 = now; } }
                else if (en_step == 4 && (uint32_t)(now - en_us2) >= LP_TX_PERIOD_US) { lp_on_enabled(&lp, now); en_step = 5; }
            } else if (lp.state == LP_ST_PRELOAD) {
                /* 未获得双 status=1 时每150ms按需重发：仅错误码(>=8)侧清错0xFB，非使能侧补使能0xFC */
                if (re_len == 0 && re_idx == 0 && (lp.leg[0].status != 1u || lp.leg[1].status != 1u) &&
                    (uint32_t)(now - last_reen_us) >= 150000u) {
                    re_len = 0; re_idx = 0; last_reen_us = now;
                    for (unsigned s = 0; s < 2; ++s) {
                        if (lp.leg[s].status >= 8u) { re_kind[re_len] = 2; re_side_q[re_len++] = (uint8_t)s; }
                        if (lp.leg[s].status != 1u) { re_kind[re_len] = 3; re_side_q[re_len++] = (uint8_t)s; }
                    }
                }
                if (re_len > 0 && re_idx < re_len) {
                    const uint8_t k = re_kind[re_idx], sd = re_side_q[re_idx];
                    const uint8_t tail = (k == 2u) ? 0xfbu : 0xfcu;
                    if (submit_leg(k, sd, sd == 0 ? LP_LEFT_ID : LP_RIGHT_ID,
                                   (const uint8_t[8]){0xff,0xff,0xff,0xff,0xff,0xff,0xff,tail}, now)) {
                        re_idx++;
                        if (re_idx >= re_len) { re_len = 0; re_idx = 0; last_reen_us = now; }
                    }
                } else if (send_mit(mit_side, now)) { mit_side ^= 1u; }
            } else if (lp_active(&lp)) {
                if (send_mit(mit_side, now)) mit_side ^= 1u;
            } else if (lp.state == LP_ST_IDLE || lp.state == LP_ST_DONE) {
                /* 只读状态轮询：达妙失能时仅被动不主动上报，需要主动0xCC查询才能读到反馈 */
                send_query(query_side, now);
            }
        }
        if ((uint32_t)(now - last_status_us) >= 500000u) { last_status_us = now; print_status(now); }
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
