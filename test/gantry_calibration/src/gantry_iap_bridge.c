/* TASK-029 单DAP：gantry_cal 板2固件内嵌非阻塞UART1->CAN3转发桥
 * UART1: E7 B1 + 编码对原始帧；CAN3: 0x321..0x324请求 / 0x331..0x334应答，argLE+valueLE。
 * 与龙门架CAN2闭环独立：桥只在主循环轮询中推进，不阻塞4ms龙门架控制。
 */
#include "main.h"
#include "gantry_iap_bridge.h"
#include "Board/Mc02CanBus.h"
#include "iap_core.h"
#include <string.h>

#define BR_UART_BRR        1042u
#define BR_RX_RING         2048u
#define BR_TX_RING         256u
#define BR_ENC_MAX         (2u * (14u + 256u))
#define BR_FAST_TIMEOUT_US 30000u
#define BR_SLOW_TIMEOUT_US 4000000u
#define BR_MAX_ATTEMPTS    3u
#define BR_TX_STUCK_US     50000u

enum { BR_ST_IDLE = 0, BR_ST_SEND, BR_ST_WAIT_TX, BR_ST_WAIT_ACK };

typedef struct {
    volatile uint16_t rx_head, rx_tail;
    uint16_t tx_head, tx_tail;
    uint8_t rx_buf[BR_RX_RING];
    uint8_t tx_buf[BR_TX_RING];

    uint8_t parse_state;
    uint8_t enc[BR_ENC_MAX];
    uint16_t have, need;
    uint8_t words_hint;

    IapPacket pkt;
    uint8_t phase, op;
    uint32_t word_idx;
    uint32_t cur_arg, cur_value;
    uint8_t attempts;
    uint32_t attempt_us;
    Mc02CanTxRequest tx_req;
    bool ack_valid;
    uint32_t ack_status;
} GantryBridge;

static GantryBridge s_br;

void USART1_IRQHandler(void)
{
    const uint32_t isr = USART1->ISR;
    if (isr & (USART_ISR_ORE | USART_ISR_FE | USART_ISR_NE | USART_ISR_PE)) {
        USART1->ICR = USART_ICR_ORECF | USART_ICR_FECF | USART_ICR_NECF | USART_ICR_PECF;
    }
    if (isr & USART_ISR_RXNE_RXFNE) {
        const uint8_t b = (uint8_t)(USART1->RDR & 0xffu);
        const uint16_t next = (uint16_t)((s_br.rx_head + 1u) & (BR_RX_RING - 1u));
        if (next != s_br.rx_tail) {
            s_br.rx_buf[s_br.rx_head] = b;
            s_br.rx_head = next;
        }
    }
}

static void uart1_bridge_init(void)
{
    RCC->AHB4ENR |= RCC_AHB4ENR_GPIOAEN; (void)RCC->AHB4ENR;
    GPIOA->MODER = (GPIOA->MODER & ~((3u << 18) | (3u << 20))) | (2u << 18) | (2u << 20);
    GPIOA->AFR[1] = (GPIOA->AFR[1] & ~((0xfu << 4) | (0xfu << 8))) | (7u << 4) | (7u << 8);
    RCC->APB2ENR |= RCC_APB2ENR_USART1EN; (void)RCC->APB2ENR;
    USART1->CR1 = 0u; USART1->CR2 = 0u; USART1->CR3 = 0u;
    USART1->BRR = BR_UART_BRR;
    USART1->CR1 = USART_CR1_UE | USART_CR1_TE | USART_CR1_RE | USART_CR1_RXNEIE_RXFNEIE;
    HAL_NVIC_SetPriority(USART1_IRQn, 6, 0);
    HAL_NVIC_EnableIRQ(USART1_IRQn);
}

static int uart_rx_read(void)
{
    const uint16_t tail = s_br.rx_tail;
    if (tail == s_br.rx_head) return -1;
    const uint8_t b = s_br.rx_buf[tail];
    s_br.rx_tail = (uint16_t)((tail + 1u) & (BR_RX_RING - 1u));
    return b;
}

static void uart_tx_write(const uint8_t *p, uint16_t n)
{
    for (uint16_t i = 0; i < n; ++i) {
        const uint16_t next = (uint16_t)((s_br.tx_head + 1u) & (BR_TX_RING - 1u));
        if (next == s_br.tx_tail) break; /* 响应16字节，缓冲足够 */
        s_br.tx_buf[s_br.tx_head] = p[i];
        s_br.tx_head = next;
    }
}

static void uart_tx_poll(void)
{
    while (s_br.tx_tail != s_br.tx_head && (USART1->ISR & USART_ISR_TXE_TXFNF)) {
        USART1->TDR = s_br.tx_buf[s_br.tx_tail];
        s_br.tx_tail = (uint16_t)((s_br.tx_tail + 1u) & (BR_TX_RING - 1u));
    }
}

static uint32_t rd32le(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) |
           ((uint32_t)p[3] << 24);
}

static void parser_reset(void)
{
    s_br.parse_state = 0u;
    s_br.have = 0u;
    s_br.need = 0u;
    s_br.words_hint = 0u;
}

static void set_cur(void)
{
    if (s_br.op == IAP_OP_DATA) {
        s_br.cur_arg = s_br.pkt.arg + s_br.word_idx;
        s_br.cur_value = rd32le(s_br.pkt.data + s_br.word_idx);
    } else {
        s_br.cur_arg = s_br.pkt.arg;
        s_br.cur_value = s_br.pkt.value;
    }
}

static void finish_request(uint32_t status)
{
    uint8_t resp[16];
    s_br.phase = BR_ST_IDLE;
    if (iap_response_build(&s_br.pkt, status, resp) == sizeof resp)
        uart_tx_write(resp, (uint16_t)sizeof resp);
    parser_reset();
}

static void begin_packet(const IapPacket *pkt)
{
    s_br.pkt = *pkt;
    s_br.op = pkt->op;
    s_br.word_idx = 0u;
    s_br.attempts = 0u;
    s_br.ack_valid = false;
    bool ok;
    if (pkt->op == IAP_OP_DATA) {
        ok = pkt->words != 0u && pkt->value == 0u && (pkt->arg & 3u) == 0u &&
             pkt->arg <= IAP_APP_MAX - 4u * (uint32_t)pkt->words;
    } else {
        ok = pkt->words == 0u &&
             (pkt->op == IAP_OP_HELLO || pkt->op == IAP_OP_BEGIN || pkt->op == IAP_OP_FINISH);
    }
    if (!ok) { finish_request(IAP_BAD_PACKET); return; }
    s_br.phase = BR_ST_SEND;
    set_cur();
}

static void step_machine(uint32_t nowUs)
{
    for (unsigned guard = 0u; guard < 4u && s_br.phase != BR_ST_IDLE; ++guard) {
        switch (s_br.phase) {
        case BR_ST_SEND: {
            uint8_t txdata[8];
            iap_can_encode(s_br.cur_arg, s_br.cur_value, txdata);
            s_br.ack_valid = false;
            const HAL_StatusTypeDef st = Mc02Can_SendRequest(
                MC02_CAN_BUS3, iap_can_req_id(s_br.op), 8u, txdata, &s_br.tx_req);
            if (st == HAL_BUSY) return;
            if (st != HAL_OK) {
                s_br.attempts++;
                if (s_br.attempts >= BR_MAX_ATTEMPTS) finish_request(IAP_TIMEOUT);
                return;
            }
            s_br.attempts++;
            s_br.attempt_us = nowUs;
            s_br.phase = BR_ST_WAIT_TX;
            return;
        }
        case BR_ST_WAIT_TX:
            if (s_br.tx_req.Pending) {
                if ((uint32_t)(nowUs - s_br.attempt_us) >= BR_TX_STUCK_US)
                    Mc02Can_Abort(&s_br.tx_req);
                return;
            }
            if ((s_br.tx_req.Flags & FDCAN_TX_EVENT) == 0u) {
                if (s_br.attempts >= BR_MAX_ATTEMPTS) finish_request(IAP_TIMEOUT);
                else s_br.phase = BR_ST_SEND;
                return;
            }
            s_br.attempt_us = nowUs;
            s_br.phase = BR_ST_WAIT_ACK;
            if (!s_br.ack_valid) return;
            /* fallthrough */
        case BR_ST_WAIT_ACK: {
            if (s_br.ack_valid) {
                const uint32_t status = s_br.ack_status;
                s_br.ack_valid = false;
                if (s_br.op == IAP_OP_DATA) {
                    if ((status & IAP_STATUS_MASK) != IAP_OK) { finish_request(status); return; }
                    s_br.word_idx += 4u;
                    if (s_br.word_idx >= 4u * (uint32_t)s_br.pkt.words) { finish_request(IAP_OK); return; }
                    s_br.attempts = 0u;
                    set_cur();
                    s_br.phase = BR_ST_SEND;
                    continue;
                }
                finish_request(status);
                return;
            }
            const uint32_t timeout = (s_br.op == IAP_OP_BEGIN || s_br.op == IAP_OP_FINISH)
                                         ? BR_SLOW_TIMEOUT_US : BR_FAST_TIMEOUT_US;
            if ((uint32_t)(nowUs - s_br.attempt_us) >= timeout) {
                if (s_br.attempts >= BR_MAX_ATTEMPTS) { finish_request(IAP_TIMEOUT); return; }
                s_br.phase = BR_ST_SEND;
                continue;
            }
            return;
        }
        default:
            s_br.phase = BR_ST_IDLE;
            return;
        }
    }
}

static bool parser_feed(uint8_t b, IapPacket *out)
{
    switch (s_br.parse_state) {
    case 0u:
        if (b == 0xE7u) s_br.parse_state = 1u;
        return false;
    case 1u:
        if (b == 0xB1u) { s_br.parse_state = 2u; s_br.have = 0u; s_br.need = 4u; }
        else if (b != 0xE7u) s_br.parse_state = 0u;
        return false;
    case 2u:
        if (s_br.have >= BR_ENC_MAX) { parser_reset(); return false; }
        s_br.enc[s_br.have++] = b;
        if (s_br.need == 4u && s_br.have == 4u) {
            uint8_t hdr[4];
            memcpy(hdr, s_br.enc, sizeof hdr);
            if (!iap_decode_pairs(hdr, 2u)) { parser_reset(); return false; }
            const uint8_t op = hdr[0], words = hdr[1];
            if (words > 64u || op < IAP_OP_HELLO || op > IAP_OP_FINISH) { parser_reset(); return false; }
            s_br.words_hint = words;
            s_br.need = (uint16_t)(2u * (14u + 4u * (uint32_t)words));
        }
        if (s_br.have == s_br.need) {
            const uint32_t raw_len = 14u + 4u * (uint32_t)s_br.words_hint;
            const bool ok = iap_decode_pairs(s_br.enc, raw_len) &&
                            iap_raw_decode(s_br.enc, raw_len, out);
            parser_reset();
            return ok;
        }
        return false;
    default:
        parser_reset();
        return false;
    }
}

static void drain_rx_discard(void)
{
    while (uart_rx_read() >= 0) { }
    parser_reset();
}

void gantry_iap_bridge_handle_can(uint16_t id, const uint8_t data[8])
{
    if (s_br.phase != BR_ST_WAIT_TX && s_br.phase != BR_ST_WAIT_ACK) return;
    if (id != iap_can_ack_id(s_br.op)) return;
    uint32_t arg = 0u, value = 0u;
    iap_can_decode(data, &arg, &value);
    if (arg != s_br.cur_arg) return;
    s_br.ack_status = value;
    s_br.ack_valid = true;
}

void gantry_iap_bridge_init(void)
{
    memset(&s_br, 0, sizeof s_br);
    uart1_bridge_init();
}

void gantry_iap_bridge_poll(uint32_t now_us)
{
    uart_tx_poll();
    if (s_br.phase != BR_ST_IDLE) {
        drain_rx_discard();
        step_machine(now_us);
        return;
    }
    for (;;) {
        const int c = uart_rx_read();
        if (c < 0) break;
        IapPacket pkt;
        if (parser_feed((uint8_t)c, &pkt)) {
            begin_packet(&pkt);
            if (s_br.phase != BR_ST_IDLE) { parser_reset(); break; }
        }
    }
    if (s_br.phase != BR_ST_IDLE) step_machine(now_us);
}
