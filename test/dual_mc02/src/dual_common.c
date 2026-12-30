#include "dual_common.h"
#include "fdcan.h"
#include "gpio.h"
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#define DUAL_UART_BRR_115200 1042u
#define DUAL_TX_RING 4096u
static uint8_t tx_ring[DUAL_TX_RING]; static uint16_t tx_head, tx_tail;
static Mc02CanTxRequest link_req;
static bool link_pending;
static uint8_t link_pending_seq;
static uint32_t link_pending_us;
static uint32_t link_ctr[5];

static void uart_tx_poll(void)
{
    while (tx_tail != tx_head && (USART1->ISR & USART_ISR_TXE_TXFNF)) {
        USART1->TDR = tx_ring[tx_tail];
        tx_tail = (uint16_t)((tx_tail + 1u) % DUAL_TX_RING);
    }
}
static void uart_push(const char *s, size_t n)
{
    const unsigned used = (unsigned)((tx_head + DUAL_TX_RING - tx_tail) % DUAL_TX_RING);
    if (n > (size_t)(DUAL_TX_RING - 1u - used)) return;
    for (size_t i = 0; i < n; ++i) { tx_ring[tx_head] = (uint8_t)s[i]; tx_head = (uint16_t)((tx_head + 1u) % DUAL_TX_RING); }
}
void dual_uart_printf(const char *fmt, ...)
{
    char buf[512]; va_list ap; va_start(ap, fmt);
    int n = vsnprintf(buf, sizeof buf, fmt, ap); va_end(ap);
    if (n <= 0) return;
    if (n >= (int)sizeof buf) n = (int)sizeof buf - 1;
    uart_push(buf, (size_t)n);
}
void dual_uart_poll(void) { uart_tx_poll(); }
void dual_uart_init(void)
{
    RCC->AHB4ENR |= RCC_AHB4ENR_GPIOAEN; (void)RCC->AHB4ENR;
    GPIOA->MODER = (GPIOA->MODER & ~((3u << 18) | (3u << 20))) | (2u << 18) | (2u << 20);
    GPIOA->AFR[1] = (GPIOA->AFR[1] & ~((0xfu << 4) | (0xfu << 8))) | (7u << 4) | (7u << 8);
    RCC->APB2ENR |= RCC_APB2ENR_USART1EN; (void)RCC->APB2ENR;
    USART1->CR1 = 0; USART1->CR2 = 0; USART1->CR3 = 0; USART1->BRR = DUAL_UART_BRR_115200;
    USART1->CR1 = USART_CR1_UE | USART_CR1_TE | USART_CR1_RE;
}
void dual_hw_init(void)
{
    MX_FDCAN1_Init(); MX_FDCAN2_Init(); MX_FDCAN3_Init();
    if (Mc02Can_Init(&hfdcan1, &hfdcan2, &hfdcan3) != HAL_OK) Error_Handler();
    dual_uart_init();
}
uint32_t dual_now_us(void) { return (uint32_t)Mc02Can_TimeUs64(); }

int dual_link_service(MbLink *l, uint32_t now_us)
{
    int new_frames = 0;
    /* 1) 先推进总线；处理上一帧真实完成状态（TX Event 成功才 commit 发送历史） */
    Mc02Can_Poll(); Mc02Can_TxPoll();
    if (link_pending && !link_req.Pending) {
        link_pending = false;
        if (link_req.Flags & FDCAN_TX_EVENT) {
            link_ctr[2]++;
            mb_link_commit_tx(l, link_pending_seq, now_us);
        } else {
            link_ctr[3]++;
            mb_link_abort_tx(l);
        }
        link_pending_seq = 0;
    }
    if (link_pending && (uint32_t)(now_us - link_pending_us) > 20000u) {
        /* 发送超时：中止请求并撤销未实际完成的提交 */
        Mc02Can_Abort(&link_req);
        link_pending = false; link_ctr[3]++;
        mb_link_abort_tx(l); link_pending_seq = 0;
    }
    /* 2) 先处理已到达的串口/CAN反馈（可能含故障/新会话声明），再处理超时/新鲜度 */
    Mc02CanFrame f;
    while (Mc02Can_TakeRxBus(DUAL_LINK_BUS, &f)) {
        if (f.id == MB_LINK_ID_B1_TO_B2 || f.id == MB_LINK_ID_B2_TO_B1) {
            uint32_t rx_us = (uint32_t)f.rx_us;
            if ((int32_t)(rx_us - now_us) > 0) rx_us = now_us;
            if (mb_link_rx(l, f.id, f.data, f.dlc, rx_us, now_us) == 1) new_frames++;
        } else {
            link_ctr[4]++;
        }
    }
    mb_link_tick(l, now_us);
    /* 3) 状态更新后再生成下一帧；提交由 TX Event 成功确认 */
    uint16_t id; uint8_t d[8];
    if (!link_pending && mb_link_poll_tx(l, now_us, &id, d)) {
        if (Mc02Can_SendRequest(DUAL_LINK_BUS, id, MB_LINK_DLC, d, &link_req) == HAL_OK) {
            link_pending = true; link_pending_seq = d[2]; link_pending_us = now_us;
            link_ctr[0]++;
        } else {
            link_ctr[1]++;
            mb_link_abort_tx(l);
        }
    }
    Mc02Can_TxPoll();
    return new_frames;
}

void dual_link_counters(uint32_t out[5])
{
    if (!out) return;
    for (unsigned i = 0; i < 5u; ++i) out[i] = link_ctr[i];
}
