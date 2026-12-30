/* TASK-026 MC02 双履带测试与速度同步优化固件
 * CAN3 ID1右履带 / ID2左履带 DM4310：MIT kp=kd=0，外部力矩；CAN3 履带运动时 CAN1 后两轮
 * (ID3左后/ID4右后) 位置 HOLD 钉死，前两轮不输出；启动默认 IDLE 无输出。
 * 串口 USART1 115200：L/R/B选侧, F/V正反, 1..7速度档(0.2/0.45/0.75/1/1.5/2/3 rad/s),
 * +/-限矩0.1Nm, s开始, x停止, e急停, z复位并释放后轮, k释放后轮, ?状态。 */
#include "main.h"
#include "fdcan.h"
#include "gpio.h"
#include "Board/Mc02CanBus.h"
#include "td_core.h"
#include "mh_core.h"
#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#define UART_BRR_115200 1042u
#define UART_TX_RING 4096u
#define TD_REAR_MASK 0x0Cu /* CAN1 ID3左后 w2 / ID4右后 w3 */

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
    char buf[320]; va_list ap; va_start(ap, fmt);
    int n = vsnprintf(buf, sizeof buf, fmt, ap); va_end(ap);
    if (n <= 0) return;
    if (n >= (int)sizeof buf) n = (int)sizeof buf - 1;
    uart_push(buf, (size_t)n);
}

static TdCore td; static MhCore mh;
static uint32_t rx_ignore_until_us;
static Mc02CanTxRequest c1_req, leg_req;
static bool c1_pending, leg_pending;
static uint8_t leg_kind, leg_side;
static uint32_t last_tx_us, last_c1_us, last_status_us, last_tick_us, last_reen_us, last_unsel_poll_us, last_hr_us;
static bool hires_on;
static uint32_t lp_tx_done, lp_tx_fail, c1_tx_done, c1_tx_fail;
static uint8_t prev_td_state, disable_issued_mask;
static uint8_t re_kind[4], re_side_q[4], re_len, re_idx;
static uint8_t query_side, mit_side;

/* leg_kind: 1=0xCC查询 2=0xFB清错 3=0xFC使能 4=MIT 5=0xFD失能 */
static bool submit_leg(uint8_t kind, uint8_t side, uint16_t id, const uint8_t *data, uint32_t now, uint32_t gap_us)
{
    if (leg_pending || (uint32_t)(now - last_tx_us) < gap_us) return false;
    if (Mc02Can_SendRequest(MC02_CAN_BUS3, id, 8u, data, &leg_req) != HAL_OK) {
        lp_tx_fail++; last_tx_us = now; return false;
    }
    leg_pending = true; leg_kind = kind; leg_side = side; last_tx_us = now; return true;
}
static uint8_t track_dev(uint8_t side) { return side == 0 ? TD_LEFT_ID : TD_RIGHT_ID; } /* 0=L=ID2, 1=R=ID1 */
static const uint8_t k_blank8[8] = {0,0,0,0,0,0,0,0};
static bool send_query(uint8_t side, uint32_t now)
{
    uint8_t q[8]; memcpy(q, k_blank8, 8); q[0] = track_dev(side); q[2] = 0xCCu;
    return submit_leg(1, side, MC02_CAN3_REGISTER_ID, q, now, TD_TX_PERIOD_US);
}
static bool send_mit(uint8_t side, uint32_t now)
{
    const float wire_tq = (side == 0 ? TD_SIGN_L : TD_SIGN_R) * td.torque_cmd[side];
    uint8_t d[8];
    if (Mc02Can_EncodeDamiaoMIT(0.0f, 0.0f, 0.0f, 0.0f, wire_tq, TD_PMAX_RAD, TD_VMAX_RADPS, TD_TMAX_NM, d)) {
        return submit_leg(4, side, track_dev(side), d, now,
                          (td.side_mask == TD_SIDE_BOTH) ? TD_TX_PERIOD_US : (2u * TD_TX_PERIOD_US));
    }
    return false;
}

static void set_wheel_params(void)
{
    mh.wheel_mask = TD_REAR_MASK;
    mh.ktheta = 15.0f; mh.omega_max = 1.0f; mh.ff_raw = 300.0f;
    mh.current_limit = 980.0f; /* 后两轮 HOLD 钉死限流（50W 未实测，待功率计验证） */
    mh.int_limit = 700.0f; mh.deadband_in = 2.0f; mh.deadband_out = 3.0f;
    for (unsigned i = 0; i < MH_WHEELS; ++i) { mh.kpv[i] = 2.5f; mh.ki[i] = 4.0f; mh.kd[i] = 0.015f; }
}
static void print_status(uint32_t now)
{
    uart_printf("TD,%s,%s,%s,%u,%d,%u,%.2f,%.2f,%.4f,%.4f,%.4f,%.4f,%.3f,%.3f,%.3f,%.3f,"
                "%u,%u,%u,%u,%u,%u,%u,%u,%.4f,%.4f,%u,%u,%u,%u,%u,%u,"
                "%u,%u,%.4f,%.4f,%d,%d,%lu,%lu,%lu,%lu,%lu\r\n",
                td_state_name(td.state), td_fault_name(td.fault), td_end_name(td.end_reason),
                (unsigned)td.side_mask, (int)td.dir, (unsigned)td.speed_idx, (double)td.speed_tier,
                (double)td.torque_limit_nm, (double)td.omega_ref[0], (double)td.omega_ref[1],
                (double)td.track[0].omega, (double)td.track[1].omega,
                (double)td.torque_cmd[0], (double)td.torque_cmd[1],
                (double)td.track[0].torque_fb, (double)td.track[1].torque_fb,
                (unsigned)td.track[0].status, (unsigned)td.track[1].status,
                (unsigned)td.track[0].tmos, (unsigned)td.track[0].trotor,
                (unsigned)td.track[1].tmos, (unsigned)td.track[1].trotor,
                (unsigned)td.track[0].pos_raw, (unsigned)td.track[1].pos_raw,
                (double)td.track[0].theta_motor, (double)td.track[1].theta_motor,
                (unsigned)td.track[0].odom_valid, (unsigned)td.track[1].odom_valid,
                (unsigned)td.sync_active, (unsigned)td.overspeed_derate,
                (unsigned)td.disable_mask, (unsigned)td.disabled_ack_mask,
                (unsigned)mh.state, (unsigned)mh.fault,
                (double)mh.w[2].theta_rad, (double)mh.w[3].theta_rad,
                (int)(int16_t)mh.out_current[2], (int)(int16_t)mh.out_current[3],
                (unsigned long)lp_tx_done, (unsigned long)lp_tx_fail,
                (unsigned long)c1_tx_done, (unsigned long)c1_tx_fail, (unsigned long)now);
}

static void print_hr(uint32_t now)
{
    uart_printf("HR,%lu,%s,%s,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.3f,%.3f,%.3f,%.3f,%u,%u,%.4f,%.4f,%u,%u,%u,%u,%d,%d,%u,%u\r\n",
                (unsigned long)now, td_state_name(td.state), td_fault_name(td.fault),
                (double)td.omega_ref[0], (double)td.omega_ref[1],
                (double)td.track[0].omega, (double)td.track[1].omega,
                (double)td.track[0].omega_filt, (double)td.track[1].omega_filt,
                (double)td.torque_cmd[0], (double)td.torque_cmd[1],
                (double)td.track[0].torque_fb, (double)td.track[1].torque_fb,
                (unsigned)td.track[0].pos_raw, (unsigned)td.track[1].pos_raw,
                (double)td.track[0].theta_motor, (double)td.track[1].theta_motor,
                (unsigned)td.sync_active, (unsigned)td.overspeed_derate,
                (unsigned)mh.state, (unsigned)mh.fault,
                (int)(int16_t)mh.out_current[2], (int)(int16_t)mh.out_current[3],
                (unsigned)td.disable_mask, (unsigned)td.disabled_ack_mask);
}

static void handle_console(uint8_t ch, uint32_t now)
{
    if (ch == 'L' || ch == 'l') { td_set_side_mask(&td, TD_SIDE_LEFT); }
    else if (ch == 'R' || ch == 'r') { td_set_side_mask(&td, TD_SIDE_RIGHT); }
    else if (ch == 'B' || ch == 'b') { td_set_side_mask(&td, TD_SIDE_BOTH); }
    else if (ch == 'F' || ch == 'f') { td_set_dir(&td, +1); }
    else if (ch == 'V' || ch == 'v') { td_set_dir(&td, -1); }
    else if (ch >= '1' && ch <= '0' + TD_SPEED_COUNT) { td_set_speed_idx(&td, (uint8_t)(ch - '1')); }
    else if (ch == '+') { td_torque_step(&td, +1); }
    else if (ch == '-') { td_torque_step(&td, -1); }
    else if (ch == 's' || ch == 'S') {
        if (!(td.state == TD_ST_IDLE || td.state == TD_ST_DONE)) {
            uart_printf("\r\n# START rejected: state=%s\r\n", td_state_name(td.state)); return;
        }
        set_wheel_params();
        if (mh.state == MH_ST_FAULT) mh_command(&mh, MH_CMD_RESET_FAULT, 0, 0, 0, 0, now);
        bool ok = (mh_command(&mh, MH_CMD_ARM, 0, 0, 0, 0, now) == 0u);
        if (ok) ok = (mh_command(&mh, MH_CMD_HOLD, 0, 0, 0, 0, now) == 0u);
        if (!ok) {
            const unsigned ws = (unsigned)mh.state;
            mh_command(&mh, MH_CMD_RELEASE, 0, 0, 0, 0, now);
            mh_command(&mh, MH_CMD_DISARM, 0, 0, 0, 0, now);
            uart_printf("\r\n# START rejected: rear wheel HOLD not ready (wstate=%u)\r\n", ws); return;
        }
        if (!td_start(&td, now)) {
            mh_command(&mh, MH_CMD_RELEASE, 0, 0, 0, 0, now);
            mh_command(&mh, MH_CMD_DISARM, 0, 0, 0, 0, now);
            uart_printf("\r\n# START rejected: config invalid\r\n"); return;
        }
        disable_issued_mask = 0; re_len = re_idx = 0;
        uart_printf("\r\n# START side=%u dir=%d speed=%.2f limit=%.1f rear-hold\r\n",
                    (unsigned)td.side_mask, (int)td.dir, (double)td.speed_tier, (double)td.torque_limit_nm);
    } else if (ch == 'x' || ch == 'X') {
        td_request_stop(&td, now);
        uart_printf("\r\n# STOP -> %s\r\n", td_state_name(td.state));
    } else if (ch == 'e' || ch == 'E') {
        td_request_estop(&td, now);
        mh_command(&mh, MH_CMD_ESTOP, 0, 0, 0, 0, now);
        disable_issued_mask = 0;
        uart_printf("\r\n# ESTOP\r\n");
    } else if (ch == 'z' || ch == 'Z') {
        td_reset(&td, now);
        if (mh.state == MH_ST_FAULT) mh_command(&mh, MH_CMD_RESET_FAULT, 0, 0, 0, 0, now);
        mh_command(&mh, MH_CMD_RELEASE, 0, 0, 0, 0, now);
        mh_command(&mh, MH_CMD_DISARM, 0, 0, 0, 0, now);
        disable_issued_mask = 0; re_len = re_idx = 0;
        uart_printf("\r\n# RESET/release -> state=%s wheel=%u\r\n", td_state_name(td.state), (unsigned)mh.state);
    } else if (ch == 'k' || ch == 'K') {
        if (!td_active(&td)) {
            mh_command(&mh, MH_CMD_RELEASE, 0, 0, 0, 0, now);
            mh_command(&mh, MH_CMD_DISARM, 0, 0, 0, 0, now);
        }
        uart_printf("\r\n# WHEEL RELEASE wheel=%u\r\n", (unsigned)mh.state);
    } else if (ch == 'h' || ch == 'H') {
        hires_on = !hires_on;
        if (hires_on) last_hr_us = 0;
        uart_printf("\r\n# HIRES %s (50Hz HR,<us>,...)\r\n", hires_on ? "ON" : "OFF");
    } else if (ch == '?') {
        last_status_us = 0;
    }
}

void SystemClock_Config(void); void MPU_Config(void);
int main(void)
{
    MPU_Config(); HAL_Init(); SystemClock_Config(); MX_GPIO_Init();
    MX_FDCAN1_Init(); MX_FDCAN2_Init(); MX_FDCAN3_Init();
    if (Mc02Can_Init(&hfdcan1, &hfdcan2, &hfdcan3) != HAL_OK) Error_Handler();
    uart1_init();
    td_init(&td); mh_init(&mh); set_wheel_params();
    const uint32_t t0 = (uint32_t)Mc02Can_TimeUs64();
    rx_ignore_until_us = t0 + 200000u;
    last_status_us = last_tick_us = t0; last_tx_us = last_c1_us = last_reen_us = last_unsel_poll_us = 0;
    prev_td_state = td.state;
    uart_printf("\r\nTD READY: L/R/B side, F/V dir, 1-7 speed tier, +/- limit, s=start, x=stop, e=estop, z=reset+release, h=50Hz hires log, ?=status\r\n");
    for (;;) {
        const uint32_t now = (uint32_t)Mc02Can_TimeUs64();
        Mc02Can_Poll(); Mc02Can_TxPoll();
        if (leg_pending && !leg_req.Pending) {
            leg_pending = false;
            const bool ok = (leg_req.Flags & FDCAN_TX_EVENT) != 0;
            if (ok) lp_tx_done++; else lp_tx_fail++;
            if (ok && leg_kind == 5u) td_set_disable_sent(&td, (uint8_t)(1u << leg_side), now);
            if (!ok && leg_kind == 5u) disable_issued_mask &= (uint8_t)~(1u << leg_side);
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
            } else if (f.bus == MC02_CAN_BUS3 && f.id == MC02_CAN3_MASTER_ID && f.dlc == 8u) {
                Mc02DamiaoFeedback dfb;
                if (!Mc02Can_DecodeDamiaoFeedback(f.data, &dfb)) continue;
                int side = -1;
                if (dfb.device == TD_LEFT_ID) side = 0;
                else if (dfb.device == TD_RIGHT_ID) side = 1;
                if (side < 0) continue;
                td_feedback(&td, (uint8_t)side, dfb.pos_raw, dfb.vel_raw, dfb.torque_raw,
                            dfb.status, dfb.mos_temp, dfb.rotor_temp, rx_us, now);
            }
        }
        while (USART1->ISR & USART_ISR_RXNE_RXFNE) {
            const uint32_t isr = USART1->ISR;
            const uint8_t ch = (uint8_t)(USART1->RDR & 0xffu);
            if (isr & (USART_ISR_ORE | USART_ISR_FE | USART_ISR_NE | USART_ISR_PE)) { USART1->ICR = 0xffffffffu; continue; }
            if ((int32_t)(now - rx_ignore_until_us) < 0) continue;
            handle_console(ch, now);
        }
        if (td.state != prev_td_state) {
            if (td.state == TD_ST_DISABLING || td.state == TD_ST_FAULT) disable_issued_mask = 0;
            if (td.state == TD_ST_RUN) { last_reen_us = now; last_unsel_poll_us = now; mit_side = 0; }
            if (td.state == TD_ST_PRECHECK) query_side = 0;
            prev_td_state = td.state;
        }
        /* 1ms 节拍：轮组/履带核心 + CAN1 0x200 */
        if ((uint32_t)(now - last_tick_us) >= 1000u) {
            last_tick_us = now;
            mh_tick(&mh, now, 0, 0, 0, 0, 0, 0);
            td_tick(&td, now);
            if (hires_on && (uint32_t)(now - last_hr_us) >= 20000u) { last_hr_us = now; print_hr(now); }
            if (!c1_pending) {
                int16_t wheels[4] = {0, 0, 0, 0};
                if (mh.state == MH_ST_HOLD) for (unsigned i = 0; i < 4; ++i) wheels[i] = (int16_t)mh.out_current[i];
                uint8_t grp200[8], grp1ff[8]; Mc02Can_BuildCan1Frames(wheels, NULL, grp200, grp1ff);
                if (Mc02Can_SendRequest(MC02_CAN_BUS1, 0x200u, 8u, grp200, &c1_req) == HAL_OK) c1_pending = true;
            }
        }
        /* CAN3 调度 */
        if (!leg_pending) {
            if (td.state == TD_ST_DISABLING || td.state == TD_ST_FAULT) {
                for (unsigned s = 0; s < 2; ++s) {
                    if ((td.disable_mask & (1u << s)) && !(disable_issued_mask & (1u << s))) {
                        uint8_t d[8]; memset(d, 0xff, 7); d[7] = 0xfdu;
                        if (submit_leg(5, (uint8_t)s, track_dev((uint8_t)s), d, now, TD_TX_PERIOD_US / 2u))
                            disable_issued_mask |= (uint8_t)(1u << s);
                        break;
                    }
                }
            } else if (td.state == TD_ST_PRECHECK) {
                send_query(query_side, now); query_side ^= 1u;
            } else if (td.state == TD_ST_ENABLE) {
                if (re_len == 0 && re_idx == 0) {
                    re_len = 0; re_idx = 0;
                    for (unsigned s = 0; s < 2; ++s) {
                        if (!(td.side_mask & (1u << s))) continue;
                        if (td.track[s].status == 13u) { re_kind[re_len] = 2; re_side_q[re_len++] = (uint8_t)s; }
                        re_kind[re_len] = 3; re_side_q[re_len++] = (uint8_t)s;
                    }
                }
                if (re_idx < re_len) {
                    const uint8_t k = re_kind[re_idx], sd = re_side_q[re_idx];
                    if (submit_leg(k, sd, track_dev(sd), (const uint8_t[8]){0xff,0xff,0xff,0xff,0xff,0xff,0xff,(uint8_t)(k==2?0xfb:0xfc)}, now, TD_TX_PERIOD_US)) {
                        re_idx++;
                        if (re_idx >= re_len) { re_len = re_idx = 0; td_on_enabled(&td, now); }
                    }
                }
            } else if (td.state == TD_ST_RUN || td.state == TD_ST_STOPPING) {
                /* RUN 使能宽限内按需清错/补使能（仅允许 D/0，不自动清其它故障） */
                if (td.state == TD_ST_RUN && re_len == 0 && re_idx == 0 &&
                    (uint32_t)(now - td.state_us) < TD_ENABLE_GRACE_US &&
                    (uint32_t)(now - last_reen_us) >= 150000u && last_reen_us != 0u) {
                    re_len = re_idx = 0;
                    for (unsigned s = 0; s < 2; ++s) {
                        if (!(td.side_mask & (1u << s))) continue;
                        const uint8_t st = td.track[s].status;
                        if (st == 13u) { re_kind[re_len] = 2; re_side_q[re_len++] = (uint8_t)s; }
                        if (st != 1u) { re_kind[re_len] = 3; re_side_q[re_len++] = (uint8_t)s; }
                    }
                    last_reen_us = now;
                }
                if (re_len > 0 && re_idx < re_len) {
                    const uint8_t k = re_kind[re_idx], sd = re_side_q[re_idx];
                    if (submit_leg(k, sd, track_dev(sd), (const uint8_t[8]){0xff,0xff,0xff,0xff,0xff,0xff,0xff,(uint8_t)(k==2?0xfb:0xfc)}, now, TD_TX_PERIOD_US)) re_idx++;
                    if (re_idx >= re_len) { re_len = re_idx = 0; last_reen_us = now; }
                } else if (td.side_mask == TD_SIDE_BOTH) {
                    if (send_mit(mit_side, now)) mit_side ^= 1u;
                } else {
                    const uint8_t s = (td.side_mask == TD_SIDE_LEFT) ? 0u : 1u;
                    const uint8_t us = (uint8_t)(s ^ 1u);
                    if ((uint32_t)(now - last_unsel_poll_us) >= 100000u) {
                        if (send_query(us, now)) last_unsel_poll_us = now;
                    } else {
                        send_mit(s, now);
                    }
                }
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
