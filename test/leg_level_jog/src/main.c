/* TASK-024 后腿关节 1° 步进点动固件（VOFA 串口发送命令）
 * 左关节 CAN3 ID4 / 右关节 ID3（DM4340, MIT1, Master0）；CAN1/CAN2 不发送。
 * 串口 USART1 PA9/PA10 115200 8N1：
 *   '1' = 伸腿方向 +1°（左 raw↑，右 raw↓），'2' = 收回方向 -1°
 *   'k' = 失能 / 释放，'r' = 清故障（回 OFF），'?' = 打印状态
 * 首次按 1/2：先 0x7FF/0xCC 只读轮询当前位置 → 0xFB 清错 → 0xFC 使能 →
 * 立即以当前位置为基准 MIT 位置保持并斜坡移动至目标；之后每次 1/2 增量 1°。 */
#include "main.h"
#include "fdcan.h"
#include "gpio.h"
#include "Board/Mc02CanBus.h"
#include "jog_core.h"
#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#define UART_BRR_115200 1042u
#define UART_TX_RING 4096u

#define JOG_KP 200.0f
#define JOG_KD 4.5f
#define JOG_KI 500.0f
#define JOG_TFF_MAX_NM 20.0f
#define JOG_INT_VEL_GATE 0.05f
#define JOG_INT_ERR_DEAD 0.004f
#define JOG_RAMP_RATE_RADPS 0.12f
#define JOG_TX_GAP_US 2000u
#define JOG_FB_TIMEOUT_US 300000u
#define JOG_FB_GRACE_US 150000u
#define JOG_CLEAR_DELAY_US 20000u
#define JOG_POLL_TIMEOUT_US 400000u
#define JOG_TORQUE_LIMIT_NM 26.0f
#define JOG_TORQUE_OVER_US 300000u
#define JOG_MAX_ERR_RAD 0.5f
#define JOG_HOME_LEFT_RAW  34196u
#define JOG_HOME_RIGHT_RAW 29946u

typedef enum { JS_OFF = 0, JS_POLL, JS_CLEAR, JS_CLEAR_WAIT, JS_ENABLE, JS_RUN, JS_FAULT } JogState;
static const char *const st_names[] = {"OFF", "POLL", "CLEAR", "CLEAR_WAIT", "ENABLE", "RUN", "FAULT"};

/* ---------------- UART ---------------- */
static uint8_t tx_ring[UART_TX_RING];
static uint16_t tx_head, tx_tail;
static uint32_t tx_drops;
static void uart1_init(void)
{
    RCC->AHB4ENR |= RCC_AHB4ENR_GPIOAEN;
    (void)RCC->AHB4ENR;
    GPIOA->MODER = (GPIOA->MODER & ~((3u << 18) | (3u << 20))) | (2u << 18) | (2u << 20);
    GPIOA->AFR[1] = (GPIOA->AFR[1] & ~((0xfu << 4) | (0xfu << 8))) | (7u << 4) | (7u << 8);
    RCC->APB2ENR |= RCC_APB2ENR_USART1EN;
    (void)RCC->APB2ENR;
    USART1->CR1 = 0;
    USART1->CR2 = 0;
    USART1->CR3 = 0;
    USART1->BRR = UART_BRR_115200;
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
    for (size_t i = 0; i < n; ++i) {
        tx_ring[tx_head] = (uint8_t)s[i];
        tx_head = (uint16_t)((tx_head + 1u) % UART_TX_RING);
    }
}
static void uart_printf(const char *fmt, ...)
{
    char buf[256];
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(buf, sizeof buf, fmt, ap);
    va_end(ap);
    if (n <= 0) return;
    if (n >= (int)sizeof buf) n = (int)sizeof buf - 1;
    uart_push(buf, (size_t)n);
}

/* ---------------- CAN/jog state ---------------- */
static const uint8_t leg_dev[2] = {JOG_ID_LEFT, JOG_ID_RIGHT}; /* [0]=左ID4 [1]=右ID3 */
static JogState js = JS_OFF;
static uint32_t js_us;
static int32_t step_count;
static bool pending_home;
volatile uint8_t g_jog_cmd; /* SWD 远程命令入口（写 ASCII 字符） */
static float base_rad[2], target_rad[2], ramp_rad[2], tff_nm[2];
static bool have_base[2];
static float cur_rad[2], cur_torque[2], cur_vel[2];
static uint16_t cur_raw[2];
static uint8_t cur_status[2], tmos[2], trotor[2];
static bool fb_valid[2];
static uint32_t fb_us[2];
static uint32_t fault_code, fault_detail;
static bool torque_over[2];
static uint32_t torque_over_since[2];

static Mc02CanTxRequest tx_req;
static bool tx_pending;
static bool disable_pending[2];
static uint32_t disable_last_us;
static uint8_t poll_wait;
static uint8_t clear_done, enable_done;
static uint8_t next_leg;
static uint32_t last_tx_us;
static uint32_t last_status_us;
static uint32_t last_ramp_us;
static uint32_t rx_ignore_until_us;
static uint32_t tx_frames, tx_done, tx_fail;

static bool submit(uint16_t id, const uint8_t data[8], uint32_t now)
{
    if (tx_pending) return false;
    if (Mc02Can_SendRequest(MC02_CAN_BUS3, id, 8u, data, &tx_req) == HAL_OK) {
        tx_pending = true; tx_frames++; last_tx_us = now; return true;
    }
    tx_fail++; last_tx_us = now; return false;
}

static void send_disable_all(void)
{
    disable_pending[0] = disable_pending[1] = true;
    disable_last_us = 0;
}

static void request_fault(uint32_t code, uint32_t detail, uint32_t now)
{
    fault_code = code; fault_detail = detail;
    js = JS_FAULT; js_us = now;
    send_disable_all();
    uart_printf("\r\nJOG FAULT code=%lu detail=%lu\r\n", (unsigned long)code, (unsigned long)detail);
}

static int idx_from_dev(uint8_t dev)
{
    if (dev == JOG_ID_LEFT) return 0;
    if (dev == JOG_ID_RIGHT) return 1;
    return -1;
}

static void print_status(uint32_t now)
{
    const char *st = (js <= JS_FAULT) ? st_names[js] : "?";
    uint32_t age0 = fb_valid[0] ? (now - fb_us[0]) / 1000u : 99999u;
    uint32_t age1 = fb_valid[1] ? (now - fb_us[1]) / 1000u : 99999u;
    uart_printf("JOG %s steps=%+ld | L raw=%u cur=%+.4f tgt=%+.4f tq=%+.2f T=%u/%u st=%u age=%lums | "
                "R raw=%u cur=%+.4f tgt=%+.4f tq=%+.2f T=%u/%u st=%u age=%lums | fault=%lu\r\n",
                st, (long)step_count,
                (unsigned)cur_raw[0], cur_rad[0], target_rad[0], cur_torque[0],
                (unsigned)tmos[0], (unsigned)trotor[0], (unsigned)cur_status[0], (unsigned long)age0,
                (unsigned)cur_raw[1], cur_rad[1], target_rad[1], cur_torque[1],
                (unsigned)tmos[1], (unsigned)trotor[1], (unsigned)cur_status[1], (unsigned long)age1,
                (unsigned long)fault_code);
}

static void handle_rx(const Mc02CanFrame *f, uint32_t now)
{
    if (f->bus != MC02_CAN_BUS3 || f->id != 0x000u || f->dlc != 8u) return;
    Mc02DamiaoFeedback dfb;
    if (!Mc02Can_DecodeDamiaoFeedback(f->data, &dfb)) return;
    const int idx = idx_from_dev(dfb.device);
    if (idx < 0) return;
    uint32_t rx_us = (uint32_t)f->rx_us;
    if ((int32_t)(rx_us - now) > 0) rx_us = now;
    cur_raw[idx] = dfb.pos_raw;
    cur_rad[idx] = dfb.position_rad;
    cur_vel[idx] = dfb.velocity_radps;
    cur_torque[idx] = dfb.torque_nm;
    cur_status[idx] = dfb.status;
    tmos[idx] = dfb.mos_temp;
    trotor[idx] = dfb.rotor_temp;
    fb_us[idx] = rx_us;
    fb_valid[idx] = true;
    if (js == JS_POLL && poll_wait == dfb.device) {
        base_rad[idx] = dfb.position_rad;
        have_base[idx] = true;
        poll_wait = 0;
    }
}

static void handle_key(uint8_t ch, uint32_t now)
{
    if (ch == '1' || ch == '2') {
        const int delta = (ch == '1') ? 1 : -1;
        if (js == JS_FAULT) {
            uart_printf("\r\nJOG fault latched; send 'r' first\r\n");
            return;
        }
        if (js == JS_OFF) {
            step_count = delta;
            pending_home = false;
            have_base[0] = have_base[1] = false;
            fb_valid[0] = fb_valid[1] = false;
            poll_wait = 0;
            disable_pending[0] = disable_pending[1] = false;
            js = JS_POLL; js_us = now; last_tx_us = 0;
            uart_printf("\r\nJOG enable+step %+d deg (poll current position)\r\n", (int)(delta * JOG_STEP_DEG));
        } else {
            step_count += delta;
            pending_home = false;
            if (js == JS_RUN) {
                target_rad[0] += (float)delta * JOG_STEP_RAD;
                target_rad[1] -= (float)delta * JOG_STEP_RAD;
            }
            uart_printf("\r\nJOG step %+d deg -> steps=%+ld\r\n", (int)(delta * JOG_STEP_DEG), (long)step_count);
            print_status(now);
        }
    } else if (ch == 'h' || ch == 'H') {
        if (js == JS_FAULT) {
            uart_printf("\r\nJOG fault latched; send 'r' first\r\n");
            return;
        }
        if (js == JS_OFF) {
            step_count = 0;
            pending_home = true;
            have_base[0] = have_base[1] = false;
            fb_valid[0] = fb_valid[1] = false;
            poll_wait = 0;
            disable_pending[0] = disable_pending[1] = false;
            js = JS_POLL; js_us = now; last_tx_us = 0;
            uart_printf("\r\nJOG enable -> home raw L=%u R=%u (poll current position)\r\n",
                        (unsigned)JOG_HOME_LEFT_RAW, (unsigned)JOG_HOME_RIGHT_RAW);
        } else if (js == JS_RUN) {
            pending_home = false;
            step_count = 0;
            target_rad[0] = jog_raw_to_rad(JOG_HOME_LEFT_RAW);
            target_rad[1] = jog_raw_to_rad(JOG_HOME_RIGHT_RAW);
            uart_printf("\r\nJOG retarget home raw L=%u R=%u\r\n",
                        (unsigned)JOG_HOME_LEFT_RAW, (unsigned)JOG_HOME_RIGHT_RAW);
            print_status(now);
        } else {
            pending_home = true;
            step_count = 0;
            uart_printf("\r\nJOG home pending -> L=%u R=%u\r\n",
                        (unsigned)JOG_HOME_LEFT_RAW, (unsigned)JOG_HOME_RIGHT_RAW);
        }
    } else if (ch == 'k' || ch == 'K') {
        pending_home = false;
        if (js != JS_OFF && js != JS_FAULT) {
            js = JS_OFF;
            send_disable_all();
        }
        step_count = 0;
        tff_nm[0] = tff_nm[1] = 0.0f;
        uart_printf("\r\nJOG disable (legs released/passive)\r\n");
        print_status(now);
    } else if (ch == 'r' || ch == 'R') {
        if (js == JS_FAULT) {
            js = JS_OFF;
            tff_nm[0] = tff_nm[1] = 0.0f;
            fault_code = fault_detail = 0;
            torque_over[0] = torque_over[1] = false;
            torque_over_since[0] = torque_over_since[1] = 0;
            step_count = 0;
            uart_printf("\r\nJOG fault cleared\r\n");
        } else {
            uart_printf("\r\nJOG no fault\r\n");
        }
        print_status(now);
    } else if (ch == '?') {
        print_status(now);
    }
}

void SystemClock_Config(void);
void MPU_Config(void);

int main(void)
{
    MPU_Config();
    HAL_Init();
    SystemClock_Config();
    MX_GPIO_Init();
    MX_FDCAN1_Init();
    MX_FDCAN2_Init();
    MX_FDCAN3_Init();
    if (Mc02Can_Init(&hfdcan1, &hfdcan2, &hfdcan3) != HAL_OK) Error_Handler();
    uart1_init();

    const uint32_t t0 = (uint32_t)Mc02Can_TimeUs64();
    rx_ignore_until_us = t0 + 200000u;
    last_ramp_us = t0;

    uart_printf("\r\nJOG READY: '1'=extend +1deg, '2'=retract -1deg, 'h'=home(raw L=34196 R=29946), 'k'=disable, 'r'=clear fault, '?'=status\r\n");

    for (;;) {
        const uint32_t now = (uint32_t)Mc02Can_TimeUs64();
        Mc02Can_Poll();

        /* TX 完成事件 */
        Mc02Can_TxPoll();
        if (tx_pending && !tx_req.Pending) {
            tx_pending = false;
            if (tx_req.Flags & FDCAN_TX_EVENT) tx_done++; else tx_fail++;
        }

        /* RX */
        Mc02CanFrame f;
        while (Mc02Can_TakeRx(&f)) handle_rx(&f, now);

        /* 串口接收 */
        while (USART1->ISR & USART_ISR_RXNE_RXFNE) {
            const uint32_t isr = USART1->ISR;
            const uint8_t ch = (uint8_t)(USART1->RDR & 0xffu);
            if (isr & (USART_ISR_ORE | USART_ISR_FE | USART_ISR_NE | USART_ISR_PE)) {
                USART1->ICR = 0xffffffffu;
                continue;
            }
            if ((int32_t)(now - rx_ignore_until_us) < 0) continue;
            handle_key(ch, now);
        }
        if (g_jog_cmd) {
            const uint8_t ch = g_jog_cmd;
            g_jog_cmd = 0;
            handle_key(ch, now);
        }

        /* 斜坡更新 */
        if (js == JS_RUN) {
            const uint32_t dt_us = now - last_ramp_us;
            if (dt_us > 0u && dt_us < 100000u) {
                const float dt_s = (float)dt_us * 1e-6f;
                const float max_d = JOG_RAMP_RATE_RADPS * dt_s;
                jog_ramp_toward(&ramp_rad[0], target_rad[0], max_d);
                jog_ramp_toward(&ramp_rad[1], target_rad[1], max_d);
                /* 位置误差积分前馈：仅在静止且误差超过死区时缓慢积分，运动中冻结以防超调振荡 */
                for (unsigned i = 0; i < 2; ++i) {
                    const float err = ramp_rad[i] - cur_rad[i];
                    if (fabsf(err) > JOG_INT_ERR_DEAD && fabsf(cur_vel[i]) < JOG_INT_VEL_GATE) {
                        tff_nm[i] = jog_integrate(tff_nm[i], err, JOG_KI, dt_s, JOG_TFF_MAX_NM);
                    }
                }
            }
        }
        last_ramp_us = now;

        /* 保护检查（RUN） */
        if (js == JS_RUN) {
            for (unsigned i = 0; i < 2; ++i) {
                if ((uint32_t)(now - js_us) < JOG_FB_GRACE_US) continue;
                if (!fb_valid[i] || (uint32_t)(now - fb_us[i]) > JOG_FB_TIMEOUT_US) {
                    request_fault(1u, i, now); break;
                }
                if (jog_temp_fault(tmos[i], trotor[i])) { request_fault(2u, i, now); break; }
                if (cur_status[i] > 1u) { request_fault(3u, i, now); break; }
                if (fabsf(cur_torque[i]) > JOG_TORQUE_LIMIT_NM) {
                    if (!torque_over[i]) { torque_over[i] = true; torque_over_since[i] = now; }
                    else if ((uint32_t)(now - torque_over_since[i]) >= JOG_TORQUE_OVER_US) {
                        request_fault(4u, i, now); break;
                    }
                } else {
                    torque_over[i] = false;
                }
                if (jog_pos_error_fault(cur_rad[i], ramp_rad[i], JOG_MAX_ERR_RAD)) {
                    request_fault(5u, i, now); break;
                }
            }
        }

        /* 发送调度：失能帧最高优先级 */
        if (!tx_pending && (uint32_t)(now - last_tx_us) >= JOG_TX_GAP_US) {
            bool sent = false;
            if (disable_pending[0] || disable_pending[1]) {
                if (disable_last_us == 0u || (uint32_t)(now - disable_last_us) >= JOG_TX_GAP_US) {
                    const unsigned idx = disable_pending[0] ? 0u : 1u;
                    uint8_t d[8];
                    memset(d, 0xff, 7); d[7] = 0xfdu;
                    if (submit(leg_dev[idx], d, now)) {
                        disable_pending[idx] = false;
                        disable_last_us = now;
                    }
                    sent = true;
                }
            } else {
                if (js == JS_POLL) {
                    if (have_base[0] && have_base[1]) {
                        ramp_rad[0] = base_rad[0]; ramp_rad[1] = base_rad[1];
                        if (pending_home) {
                            target_rad[0] = jog_raw_to_rad(JOG_HOME_LEFT_RAW);
                            target_rad[1] = jog_raw_to_rad(JOG_HOME_RIGHT_RAW);
                            pending_home = false;
                            step_count = 0;
                        } else {
                            jog_calc_targets(base_rad, step_count, target_rad);
                        }
                        js = JS_CLEAR; js_us = now; clear_done = 0;
                        uart_printf("\r\nJOG positions: L=%u(%.4f) R=%u(%.4f) -> clear/enable\r\n",
                                    (unsigned)cur_raw[0], base_rad[0], (unsigned)cur_raw[1], base_rad[1]);
                    } else if ((uint32_t)(now - js_us) > JOG_POLL_TIMEOUT_US) {
                        js = JS_OFF; step_count = 0;
                        uart_printf("\r\nJOG POLL timeout: no leg reply, not enabled\r\n");
                    } else if (poll_wait == 0u) {
                        unsigned idx = have_base[0] ? 1u : 0u;
                        const uint8_t dev = leg_dev[idx];
                        uint8_t q[8] = {dev, 0, 0xCCu, 0, 0, 0, 0, 0};
                        if (submit(MC02_CAN3_REGISTER_ID, q, now)) poll_wait = dev;
                        sent = true;
                    }
                }
                if (!sent && js == JS_CLEAR) {
                    const unsigned idx = (clear_done & 1u) ? 1u : 0u;
                    if (!(clear_done & (1u << idx))) {
                        uint8_t d[8];
                        memset(d, 0xff, 7); d[7] = 0xfbu;
                        if (submit(leg_dev[idx], d, now)) {
                            clear_done |= (uint8_t)(1u << idx);
                            if ((clear_done & 3u) == 3u) { js = JS_CLEAR_WAIT; js_us = now; }
                        }
                        sent = true;
                    }
                }
                if (!sent && js == JS_CLEAR_WAIT) {
                    if ((uint32_t)(now - js_us) >= JOG_CLEAR_DELAY_US) {
                        js = JS_ENABLE; js_us = now; enable_done = 0;
                    }
                }
                if (!sent && js == JS_ENABLE) {
                    const unsigned idx = (enable_done & 1u) ? 1u : 0u;
                    if (!(enable_done & (1u << idx))) {
                        uint8_t d[8];
                        memset(d, 0xff, 7); d[7] = 0xfcu;
                        if (submit(leg_dev[idx], d, now)) {
                            enable_done |= (uint8_t)(1u << idx);
                            if ((enable_done & 3u) == 3u) {
                                js = JS_RUN; js_us = now; last_ramp_us = now;
                                tff_nm[0] = tff_nm[1] = 0.0f;
                                torque_over[0] = torque_over[1] = false;
            torque_over_since[0] = torque_over_since[1] = 0;
                                uart_printf("\r\nJOG RUN (kp=%.0f kd=%.1f ramp=%.2f rad/s)\r\n",
                                            JOG_KP, JOG_KD, JOG_RAMP_RATE_RADPS);
                            }
                        }
                        sent = true;
                    }
                }
                if (!sent && js == JS_RUN) {
                    const unsigned idx = next_leg;
                    next_leg ^= 1u;
                    uint8_t d[8];
                    if (Mc02Can_EncodeDamiaoMIT(ramp_rad[idx], 0.0f, JOG_KP, JOG_KD, tff_nm[idx],
                                                JOG_PMAX_RAD, JOG_VMAX_RADPS, JOG_TMAX_NM, d)) {
                        submit(leg_dev[idx], d, now);
                    }
                }
            }
        }
        /* 状态打印 */
        if ((uint32_t)(now - last_status_us) >= 500000u) {
            last_status_us = now;
            print_status(now);
        }
        uart_tx_poll();
    }
}

void Error_Handler(void) { __disable_irq(); for (;;) {} }

void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};
  HAL_PWREx_ConfigSupply(PWR_LDO_SUPPLY);
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE0);
  while(!__HAL_PWR_GET_FLAG(PWR_FLAG_VOSRDY)) {}
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 2;
  RCC_OscInitStruct.PLL.PLLN = 40;
  RCC_OscInitStruct.PLL.PLLP = 1;
  RCC_OscInitStruct.PLL.PLLQ = 6;
  RCC_OscInitStruct.PLL.PLLR = 2;
  RCC_OscInitStruct.PLL.PLLRGE = RCC_PLL1VCIRANGE_3;
  RCC_OscInitStruct.PLL.PLLVCOSEL = RCC_PLL1VCOWIDE;
  RCC_OscInitStruct.PLL.PLLFRACN = 0;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK) Error_Handler();
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2
                              |RCC_CLOCKTYPE_D3PCLK1|RCC_CLOCKTYPE_D1PCLK1;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.SYSCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB3CLKDivider = RCC_APB3_DIV2;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_APB1_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_APB2_DIV2;
  RCC_ClkInitStruct.APB4CLKDivider = RCC_APB4_DIV2;
  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_3) != HAL_OK) Error_Handler();
}

void MPU_Config(void)
{
  MPU_Region_InitTypeDef MPU_InitStruct = {0};
  HAL_MPU_Disable();
  MPU_InitStruct.Enable = MPU_REGION_ENABLE;
  MPU_InitStruct.Number = MPU_REGION_NUMBER0;
  MPU_InitStruct.BaseAddress = 0x0;
  MPU_InitStruct.Size = MPU_REGION_SIZE_4GB;
  MPU_InitStruct.SubRegionDisable = 0x87;
  MPU_InitStruct.TypeExtField = MPU_TEX_LEVEL0;
  MPU_InitStruct.AccessPermission = MPU_REGION_NO_ACCESS;
  MPU_InitStruct.DisableExec = MPU_INSTRUCTION_ACCESS_DISABLE;
  MPU_InitStruct.IsShareable = MPU_ACCESS_SHAREABLE;
  MPU_InitStruct.IsCacheable = MPU_ACCESS_NOT_CACHEABLE;
  MPU_InitStruct.IsBufferable = MPU_ACCESS_NOT_BUFFERABLE;
  HAL_MPU_ConfigRegion(&MPU_InitStruct);
  HAL_MPU_Enable(MPU_PRIVILEGED_DEFAULT);
}
