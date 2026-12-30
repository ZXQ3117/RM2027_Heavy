/* TASK-024 MC02 无气弹簧车身水平零位标定 —— 纯只读后腿状态采集固件
 * 只初始化并轮询 CAN3；不对 CAN1/CAN2/CAN3 发送任何控制/使能/清错/置零/写寄存器帧。
 * 唯一发送帧：0x7FF DLC8 [dev,0,0xCC,0,0,0,0,0]，dev 仅 ID4(左关节)/ID3(右关节) 交替。
 * 通过 USART1 (PA9/PA10, 115200 8N1) 流式输出 LLC 样本行与 #STA 统计行。 */
#include "main.h"
#include "fdcan.h"
#include "gpio.h"
#include "Board/Mc02CanBus.h"
#include "llc_core.h"
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#define UART_BRR_115200 1042u
#define UART_TX_RING 4096u

static uint8_t tx_ring[UART_TX_RING];
static uint16_t tx_head, tx_tail;
static uint32_t tx_drops;

static void uart1_init(void)
{
    RCC->AHB4ENR |= RCC_AHB4ENR_GPIOAEN;
    (void)RCC->AHB4ENR;
    GPIOA->MODER = (GPIOA->MODER & ~((3u << 18) | (3u << 20))) |
                   (2u << 18) | (2u << 20);
    GPIOA->AFR[1] = (GPIOA->AFR[1] & ~((0xfu << 4) | (0xfu << 8))) |
                    (7u << 4) | (7u << 8);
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
    char buf[192];
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(buf, sizeof buf, fmt, ap);
    va_end(ap);
    if (n <= 0) return;
    if (n >= (int)sizeof buf) n = (int)sizeof buf - 1;
    uart_push(buf, (size_t)n);
}

static void emit_sample(const LlcSample *s, uint32_t now_us)
{
    uart_printf("LLC,%lu,%c,%lu,%u,%u,%u,%u,%u,%u,%lu\r\n",
                (unsigned long)s->seq, s->side == LLC_SIDE_LEFT ? 'L' : 'R',
                (unsigned long)now_us, (unsigned)s->raw, (unsigned)s->vel_raw,
                (unsigned)s->tq_raw, (unsigned)s->status, (unsigned)s->tmos,
                (unsigned)s->trotor, (unsigned long)s->latency_us);
}

static void emit_stats(const LlcCore *c, uint32_t now_us)
{
    const LlcStats *s = &c->stats;
    uart_printf("#STA,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu\r\n",
                (unsigned long)now_us,
                (unsigned long)s->queries_left, (unsigned long)s->queries_right,
                (unsigned long)s->other_tx, (unsigned long)s->rx_count[0],
                (unsigned long)s->rx_count[1], (unsigned long)s->timeouts[0],
                (unsigned long)s->timeouts[1], (unsigned long)s->tx_fail,
                (unsigned long)s->tx_done, (unsigned long)s->wrong_dev,
                (unsigned long)s->unsolicited, (unsigned long)tx_drops,
                (unsigned long)s->rx_frames);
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

    static LlcCore core;
    static Mc02CanTxRequest q_req;
    bool q_pending = false;
    const uint32_t t0 = (uint32_t)Mc02Can_TimeUs64();
    llc_init(&core, t0);
    uart_printf("#LLC,%08lX,READONLY,TASK-024,0x7FF/0xCC,ids=ID4L/ID3R\r\n",
                (unsigned long)LLC_MAGIC);
    uint32_t last_stats = (uint32_t)Mc02Can_TimeUs64();

    for (;;) {
        const uint32_t now = (uint32_t)Mc02Can_TimeUs64();
        Mc02Can_Poll();

        /* 1) Tx Event 完成判定先于应答收取，避免 TXOK 与应答同循环时误判 */
        Mc02Can_TxPoll();
        if (q_pending && !q_req.Pending) {
            q_pending = false;
            llc_tx_done(&core, (q_req.Flags & FDCAN_TX_EVENT) != 0, now);
        } else if (q_pending &&
                   (uint32_t)(now - (uint32_t)q_req.SubmitUs) > LLC_TX_TIMEOUT_US) {
            Mc02Can_Abort(&q_req);
            q_pending = false;
            llc_tx_done(&core, false, now);
        }

        /* 2) 收取非请求帧（只接受 Master0 0x000 DLC8 8字节） */
        Mc02CanFrame f;
        while (Mc02Can_TakeRx(&f)) {
            if (f.bus != MC02_CAN_BUS3 || f.id != 0x000u || f.dlc != 8u) continue;
            uint32_t rx_us = (uint32_t)f.rx_us;
            if ((int32_t)(rx_us - now) > 0) rx_us = now;
            LlcSample s;
            if (llc_rx(&core, f.data, rx_us, now, &s)) emit_sample(&s, now);
        }

        /* 3) 超时/间隔/下一设备查询 */
        if (core.state == LLC_ST_IDLE && !q_pending) {
            const uint8_t dev = llc_tick(&core, now);
            if (dev == LLC_LEFT_DEV || dev == LLC_RIGHT_DEV) {
                uint8_t q[8] = {dev, 0x00u, 0xCCu, 0x00u, 0x00u, 0x00u, 0x00u, 0x00u};
                const HAL_StatusTypeDef st = Mc02Can_SendRequest(
                    MC02_CAN_BUS3, MC02_CAN3_REGISTER_ID, 8u, q, &q_req);
                if (st == HAL_OK) {
                    q_pending = true;
                } else {
                    /* HAL_BUSY 或其他失败：不占用状态机，稍后按间隔重试 */
                    llc_tx_done(&core, false, now);
                }
            }
        } else {
            (void)llc_tick(&core, now); /* RX_WAIT 应答超时推进 */
        }

        if ((uint32_t)(now - last_stats) >= 1000000u) {
            last_stats = now;
            emit_stats(&core, now);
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
