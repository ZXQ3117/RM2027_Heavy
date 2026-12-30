/* TASK-029 单DAP：板2 UART1升级转发桥（编码UART包 -> CAN3标准帧IAP -> 板1引导） */
#include "main.h"
#include "fdcan.h"
#include "iap_core.h"
#include <string.h>
#include <stdio.h>

extern FDCAN_HandleTypeDef hfdcan3;

static void uart_send(const uint8_t *p, uint16_t n);
void Error_Handler(void) { __disable_irq(); for (;;) {} }
void SysTick_Handler(void) { HAL_IncTick(); }

void SystemClock_Config(void)
{
    RCC_OscInitTypeDef o = {0};
    RCC_ClkInitTypeDef c = {0};
    HAL_PWREx_ConfigSupply(PWR_LDO_SUPPLY);
    __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE0);
    while (!__HAL_PWR_GET_FLAG(PWR_FLAG_VOSRDY)) {}
    o.OscillatorType = RCC_OSCILLATORTYPE_HSE; o.HSEState = RCC_HSE_ON;
    o.PLL.PLLState = RCC_PLL_ON; o.PLL.PLLSource = RCC_PLLSOURCE_HSE;
    o.PLL.PLLM = 2; o.PLL.PLLN = 40; o.PLL.PLLP = 1; o.PLL.PLLQ = 6; o.PLL.PLLR = 2;
    o.PLL.PLLRGE = RCC_PLL1VCIRANGE_3; o.PLL.PLLVCOSEL = RCC_PLL1VCOWIDE; o.PLL.PLLFRACN = 0;
    if (HAL_RCC_OscConfig(&o) != HAL_OK) Error_Handler();
    c.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2 |
                  RCC_CLOCKTYPE_D3PCLK1 | RCC_CLOCKTYPE_D1PCLK1;
    c.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK; c.SYSCLKDivider = RCC_SYSCLK_DIV1;
    c.AHBCLKDivider = RCC_HCLK_DIV2; c.APB3CLKDivider = RCC_APB3_DIV2; c.APB1CLKDivider = RCC_APB1_DIV2;
    c.APB2CLKDivider = RCC_APB2_DIV2; c.APB4CLKDivider = RCC_APB4_DIV2;
    if (HAL_RCC_ClockConfig(&c, FLASH_LATENCY_3) != HAL_OK) Error_Handler();
}

static void uart1_init(void)
{
    RCC->AHB4ENR |= RCC_AHB4ENR_GPIOAEN; (void)RCC->AHB4ENR;
    GPIOA->MODER = (GPIOA->MODER & ~((3u << 18) | (3u << 20))) | (2u << 18) | (2u << 20);
    GPIOA->AFR[1] = (GPIOA->AFR[1] & ~((0xfu << 4) | (0xfu << 8))) | (7u << 4) | (7u << 8);
    RCC->APB2ENR |= RCC_APB2ENR_USART1EN; (void)RCC->APB2ENR;
    USART1->CR1 = 0; USART1->CR2 = 0; USART1->CR3 = 0; USART1->BRR = 1042u;
    USART1->CR1 = USART_CR1_UE | USART_CR1_TE | USART_CR1_RE;
}

static bool can3_start(void)
{
    if (HAL_FDCAN_ConfigGlobalFilter(&hfdcan3, FDCAN_ACCEPT_IN_RX_FIFO0, FDCAN_REJECT,
                                     FDCAN_REJECT_REMOTE, FDCAN_REJECT_REMOTE) != HAL_OK) return false;
    return HAL_FDCAN_Start(&hfdcan3) == HAL_OK;
}

static uint32_t can3_exchange(void *ctx, uint8_t op, uint32_t arg, uint32_t value)
{
    (void)ctx;
    uint8_t txdata[8];
    iap_can_encode(arg, value, txdata);
    FDCAN_TxHeaderTypeDef th = {0};
    th.Identifier = iap_can_req_id(op);
    th.IdType = FDCAN_STANDARD_ID;
    th.TxFrameType = FDCAN_DATA_FRAME;
    th.DataLength = FDCAN_DLC_BYTES_8;
    th.FDFormat = FDCAN_CLASSIC_CAN;
    for (int attempt = 0; attempt < 3; ++attempt) {
        uint32_t t0 = HAL_GetTick();
        while (HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan3) == 0u) {
            if ((uint32_t)(HAL_GetTick() - t0) > 5u) break;
        }
        if (HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan3, &th, txdata) != HAL_OK) {
            HAL_Delay(2); continue;
        }
        const uint32_t timeout = (op == IAP_OP_BEGIN || op == IAP_OP_FINISH) ? 8000u : 30u;
        t0 = HAL_GetTick();
        while ((uint32_t)(HAL_GetTick() - t0) < timeout) {
            FDCAN_RxHeaderTypeDef rh;
            while (HAL_FDCAN_GetRxFifoFillLevel(&hfdcan3, FDCAN_RX_FIFO0) > 0u) {
                uint8_t data[8] = {0};
                if (HAL_FDCAN_GetRxMessage(&hfdcan3, FDCAN_RX_FIFO0, &rh, data) != HAL_OK) break;
                if (rh.IdType != FDCAN_STANDARD_ID || rh.RxFrameType != FDCAN_DATA_FRAME ||
                    rh.FDFormat != FDCAN_CLASSIC_CAN || rh.DataLength != FDCAN_DLC_BYTES_8) continue;
                if (rh.Identifier != iap_can_ack_id(op)) continue;
                uint32_t ra = 0, rv = 0;
                iap_can_decode(data, &ra, &rv);
                if (ra == arg) return rv;
            }
        }
    }
    {
        char msg[160];
        const uint32_t psr = hfdcan3.Instance->PSR;
        const uint32_t ecr = hfdcan3.Instance->ECR;
        const uint32_t cccr = hfdcan3.Instance->CCCR;
        const uint32_t txfqs = hfdcan3.Instance->TXFQS;
        const int n = snprintf(msg, sizeof msg,
            "\r\nDBG,CAN3,op=%u,arg=%08lx,PSR=%08lx,ECR=%08lx,CCCR=%08lx,TXFQS=%08lx\r\n",
            (unsigned)op, (unsigned long)arg, (unsigned long)psr, (unsigned long)ecr,
            (unsigned long)cccr, (unsigned long)txfqs);
        if (n > 0) uart_send((const uint8_t *)msg, (uint16_t)n);
    }
    return IAP_TIMEOUT;
}

static bool uart_read(uint8_t *p, uint16_t n, uint32_t timeout)
{
    const uint32_t t0 = HAL_GetTick();
    while (n--) {
        while (!(USART1->ISR & USART_ISR_RXNE_RXFNE)) {
            if ((uint32_t)(HAL_GetTick() - t0) > timeout) return false;
        }
        const uint32_t isr = USART1->ISR;
        if (isr & (USART_ISR_ORE | USART_ISR_FE | USART_ISR_NE | USART_ISR_PE)) USART1->ICR = 0xffffffffu;
        *p++ = (uint8_t)(USART1->RDR & 0xffu);
    }
    return true;
}

static bool uart_read_encoded(uint8_t *p, uint16_t count)
{
    return uart_read(p, (uint16_t)(2u * count), 120u) && iap_decode_pairs(p, count);
}

static void uart_send(const uint8_t *p, uint16_t n)
{
    while (n--) {
        while (!(USART1->ISR & USART_ISR_TXE_TXFNF)) {}
        USART1->TDR = *p++;
    }
}

int main(void)
{
    HAL_Init();
    SystemClock_Config();
    uart1_init();
    const char boot0[] = "MC02-IAP-BRIDGE BOOT\r\n";
    uart_send((const uint8_t *)boot0, (uint16_t)(sizeof boot0 - 1u));
    MX_FDCAN3_Init();
    const char boot1[] = "MC02-IAP-BRIDGE FDCAN_INIT\r\n";
    uart_send((const uint8_t *)boot1, (uint16_t)(sizeof boot1 - 1u));
    if (!can3_start()) {
        const char fail[] = "MC02-IAP-BRIDGE FDCAN_FAIL\r\n";
        uart_send((const uint8_t *)fail, (uint16_t)(sizeof fail - 1u));
        Error_Handler();
    }
    const char banner[] = "MC02-IAP-BRIDGE READY\r\n";
    uart_send((const uint8_t *)banner, (uint16_t)(sizeof banner - 1u));
    for (;;) {
        uint8_t sync[2], hdrbuf[4];
        if (!uart_read(&sync[0], 1u, 20u) || sync[0] != 0xE7u) continue;
        if (!uart_read(&sync[1], 1u, 40u) || sync[1] != 0xB1u) continue;
        /* 解码器先接收2*count编码字节再原地解码，缓冲须为2*count字节 */
        if (!uart_read_encoded(hdrbuf, 2u)) continue;
        const uint8_t op = hdrbuf[0];
        const uint8_t words = hdrbuf[1];
        if (words > 64u) continue;
        const uint32_t raw_len = 14u + 4u * (uint32_t)words;
        /* 编码后最多2*(raw_len-2)字节，缓冲必须容纳编码全量再原地解码。 */
        uint8_t wire_rest[2u * (14u + 256u)];
        if (!uart_read_encoded(wire_rest, (uint16_t)(raw_len - 2u))) continue;
        IapPacket pkt;
        uint8_t full[14 + 256];
        full[0] = op; full[1] = words;
        memcpy(full + 2, wire_rest, raw_len - 2u);
        if (!iap_raw_decode(full, raw_len, &pkt)) continue;
        const uint32_t status = iap_bridge_forward(&pkt, can3_exchange, NULL);
        uint8_t resp[16];
        iap_response_build(&pkt, status, resp);
        uart_send(resp, 16u);
    }
}
