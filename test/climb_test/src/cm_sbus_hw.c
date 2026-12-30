#include "cm_sbus_hw.h"
#include "main.h"
#include <string.h>

#define SBUS_RING 256u
static volatile uint8_t ring[SBUS_RING];
static volatile uint16_t ring_head, ring_tail;
static volatile uint32_t rx_drops, rx_bytes;
static uint8_t pending[128];
static uint16_t pending_len;

static void ring_push(uint8_t b)
{
    const uint16_t next = (uint16_t)((ring_head + 1u) % SBUS_RING);
    if (next == ring_tail) { rx_drops++; return; }
    ring[ring_head] = b;
    ring_head = next;
    rx_bytes++;
}

void __attribute__((used)) UART5_IRQHandler(void)
{
    const uint32_t isr = UART5->ISR;
    if (isr & USART_ISR_RXNE_RXFNE) {
        ring_push((uint8_t)(UART5->RDR & 0xFFu));
    }
    if (isr & (USART_ISR_ORE | USART_ISR_FE | USART_ISR_NE | USART_ISR_PE)) {
        UART5->ICR = 0xffffffffu;
    }
}

void cm_sbus_hw_init(void)
{
    /* 时钟：GPIOD + UART5 (APB1)；PCLK1=120MHz */
    RCC->AHB4ENR |= RCC_AHB4ENR_GPIODEN;
    RCC->APB1LENR |= RCC_APB1LENR_UART5EN;
    (void)RCC->AHB4ENR; (void)RCC->APB1LENR;
    /* PD2 AF8 = UART5_RX */
    GPIOD->MODER = (GPIOD->MODER & ~(3u << 4)) | (2u << 4);
    GPIOD->AFR[0] = (GPIOD->AFR[0] & ~(0xfu << 8)) | (8u << 8);
    GPIOD->OSPEEDR = (GPIOD->OSPEEDR & ~(3u << 4)) | (2u << 4);
    /* 100000 baud：120MHz/(16*100000)=75 -> BRR=75<<4 */
    UART5->CR1 = 0u;
    UART5->CR2 = 0u;
    UART5->CR3 = 0u;
    UART5->PRESC = 0u;
    UART5->BRR = (uint16_t)(75u << 4);
    /* STOP=2 (bits13:12=10) */
    UART5->CR2 = (2u << 12);
#if CM_SBUS_RX_INVERT
    UART5->CR2 |= USART_CR2_RXINV;
#endif
    /* M=9bit(含偶校验), PCE, RE, RXNEIE, UE */
    UART5->CR1 = USART_CR1_M | USART_CR1_PCE | USART_CR1_RE | USART_CR1_RXNEIE | USART_CR1_UE;
    NVIC_SetPriority(UART5_IRQn, 6u);
    NVIC_EnableIRQ(UART5_IRQn);
    ring_head = ring_tail = 0; pending_len = 0;
}

void cm_sbus_hw_poll(CmRcState *rc, uint32_t now_us)
{
    if (rc == NULL) return;
    while (ring_tail != ring_head) {
        const uint8_t b = ring[ring_tail];
        ring_tail = (uint16_t)((ring_tail + 1u) % SBUS_RING);
        if (pending_len >= sizeof pending) {
            memmove(pending, pending + 64u, pending_len - 64u);
            pending_len = (uint16_t)(pending_len - 64u);
        }
        pending[pending_len++] = b;
    }
    while (pending_len >= CM_SBUS_FRAME_BYTES) {
        if (pending[0] != 0x0Fu || pending[24] != 0u || (pending[23] & 0xF0u) != 0u) {
            memmove(pending, pending + 1u, pending_len - 1u);
            pending_len--;
            continue;
        }
        (void)cm_rc_on_frame(rc, pending, now_us);
        memmove(pending, pending + CM_SBUS_FRAME_BYTES, pending_len - CM_SBUS_FRAME_BYTES);
        pending_len = (uint16_t)(pending_len - CM_SBUS_FRAME_BYTES);
    }
}

uint32_t cm_sbus_hw_rx_drops(void) { return rx_drops; }
uint32_t cm_sbus_hw_rx_bytes(void) { return rx_bytes; }
