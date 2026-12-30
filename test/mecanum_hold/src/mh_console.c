#include "main.h"
#include "mh_console.h"
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#define USART1_BRR_VALUE 1042u /* 120MHz/115200 (over16) */

static void uart1_init(void)
{
    RCC->AHB4ENR |= RCC_AHB4ENR_GPIOAEN;
    (void)RCC->AHB4ENR;
    /* PA9 TX, PA10 RX, AF7 */
    GPIOA->MODER = (GPIOA->MODER & ~((3u << 18) | (3u << 20))) |
                   (2u << 18) | (2u << 20);
    GPIOA->AFR[1] = (GPIOA->AFR[1] & ~((0xfu << 4) | (0xfu << 8))) |
                    (7u << 4) | (7u << 8);
    RCC->APB2ENR |= RCC_APB2ENR_USART1EN;
    (void)RCC->APB2ENR;
    USART1->CR1 = 0;
    USART1->CR2 = 0;
    USART1->CR3 = 0;
    USART1->BRR = USART1_BRR_VALUE;
    USART1->CR1 = USART_CR1_UE | USART_CR1_TE | USART_CR1_RE;
}

void mh_console_tx_poll(MhConsole *c)
{
    while (c->tx_tail != c->tx_head && (USART1->ISR & USART_ISR_TXE_TXFNF)) {
        USART1->TDR = (uint8_t)c->tx_ring[c->tx_tail];
        c->tx_tail = (uint16_t)((c->tx_tail + 1u) % MH_UART_TX_RING);
    }
}

static void tx_push(MhConsole *c, const char *s, size_t n)
{
    const unsigned used = (unsigned)((c->tx_head + MH_UART_TX_RING - c->tx_tail) % MH_UART_TX_RING);
    if (n > (size_t)(MH_UART_TX_RING - 1u - used)) { c->tx_drops++; return; }
    for (size_t i = 0; i < n; ++i) {
        c->tx_ring[c->tx_head] = s[i];
        c->tx_head = (uint16_t)((c->tx_head + 1u) % MH_UART_TX_RING);
    }
}

void mh_console_printf(MhConsole *c, const char *fmt, ...)
{
    char buf[256];
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(buf, sizeof buf, fmt, ap);
    va_end(ap);
    if (n <= 0) return;
    if (n >= (int)sizeof buf) n = (int)sizeof buf - 1;
    tx_push(c, buf, (size_t)n);
}

static void print_status_raw(MhConsole *c, const char *prefix)
{
    MhCore *k = c->core;
    mh_console_printf(c, "\r\n%s | state=%u fault=%u tgt=%+ld rpm |", prefix,
                      (unsigned)k->state, (unsigned)k->fault,
                      (long)(c->tune_dir * c->tune_mag));
    for (unsigned i = 0; i < MH_WHEELS; ++i) {
        const MhWheel *w = &k->w[i];
        const float act = (float)k->sign[i] * (float)w->raw_rpm;
        mh_console_printf(c, " w%u tgt=%+5ld act=%+5ld out=%+5d T=%u P=%.2f I=%.2f D=%.3f |",
                          i, (long)k->speed_rpm[i], (long)act,
                          (int)(int16_t)k->out_current[i], (unsigned)w->temp_c,
                          k->kpv[i], k->ki[i], k->kd[i]);
    }
    mh_console_printf(c, " legs=%u/%u L=%.2fNm R=%.2fNm raw=%ld/%ld T=%u/%u,%u/%u\r\n",
                      c->legs->active ? 1u : 0u, (unsigned)c->legs->fault,
                      c->legs->torque_nm[0], c->legs->torque_nm[1],
                      (long)c->legs->cur_raw[0], (long)c->legs->cur_raw[1],
                      (unsigned)c->legs->temp_mos[0], (unsigned)c->legs->temp_rotor[0],
                      (unsigned)c->legs->temp_mos[1], (unsigned)c->legs->temp_rotor[1]);
}

static void print_gains_raw(MhConsole *c, const char *prefix)
{
    MhCore *k = c->core;
    mh_console_printf(c, "\r\n%s P/I/D:", prefix);
    for (unsigned i = 0; i < MH_WHEELS; ++i)
        mh_console_printf(c, " w%u=%.2f/%.2f/%.3f", i, k->kpv[i], k->ki[i], k->kd[i]);
    mh_console_printf(c, " ilim=%.0f intlim=%.0f dead=%.1f/%.1f slew=%.0f ff=%.0f\r\n",
                      k->current_limit, k->int_limit, k->deadband_in,
                      k->deadband_out, k->slew_limit, k->ff_raw);
}

static void wave_send(MhConsole *c, uint32_t now_us)
{
    MhCore *k = c->core;
    float f[MH_WAVE_CH];
    for (unsigned i = 0; i < MH_WHEELS; ++i) {
        const float act = (float)k->sign[i] * (float)k->w[i].raw_rpm;
        float tgt;
        if (k->state == MH_ST_SPEED) tgt = (float)k->speed_rpm[i];
        else if (k->state == MH_ST_HOLD) tgt = k->w[i].rpm_ref;
        else tgt = 0.0f;
        f[i * 2u] = tgt;
        f[i * 2u + 1u] = act;
    }
    uint8_t b[MH_WAVE_CH * 4 + 4];
    memcpy(b, f, sizeof f);
    b[MH_WAVE_CH * 4 + 0] = 0x00;
    b[MH_WAVE_CH * 4 + 1] = 0x00;
    b[MH_WAVE_CH * 4 + 2] = 0x80;
    b[MH_WAVE_CH * 4 + 3] = 0x7F;
    tx_push(c, (const char *)b, sizeof b);
    (void)now_us;
}

static void tune_start(MhConsole *c, int8_t dir, uint32_t now_us)
{
    MhCore *k = c->core;
    if (k->state == MH_ST_FAULT) mh_command(k, MH_CMD_RESET_FAULT, 0, 0, 0, 0, now_us);
    c->tune_dir = dir;
    c->tune_active = 1;
    c->tune_hb++;
    const int32_t tgt = (int32_t)dir * c->tune_mag;
    if (mh_command(k, MH_CMD_ARM, 0, 0, 0, 0, now_us) != 0u ||
        mh_command(k, MH_CMD_SPEED, tgt, tgt, tgt, tgt, now_us) != 0u) {
        c->tune_active = 0;
    }
}

static void apply_gain(MhConsole *c, int8_t side, char op, float sgn)
{
    MhCore *k = c->core;
    if (op == 'f') {
        float v = c->core->ff_raw + sgn * 50.0f;
        if (v < 0.0f) v = 0.0f;
        if (v > 2000.0f) v = 2000.0f;
        c->core->ff_raw = v;
        print_gains_raw(c, "PID");
        return;
    }
    const float step = op == 'p' ? 0.1f : (op == 'i' ? 0.1f : 0.005f);
    for (unsigned i = 0; i < MH_WHEELS; ++i) {
        if (side >= 0 && (int8_t)i != side) continue;
        if (op == 'p') {
            float v = k->kpv[i] + sgn * step;
            if (v < 0.0f) v = 0.0f;
            if (v > 50.0f) v = 50.0f;
            k->kpv[i] = v;
        } else if (op == 'i') {
            float v = k->ki[i] + sgn * step;
            if (v < 0.0f) v = 0.0f;
            if (v > 200.0f) v = 200.0f;
            k->ki[i] = v;
        } else if (op == 'd') {
            float v = k->kd[i] + sgn * step;
            if (v < 0.0f) v = 0.0f;
            if (v > 1.0f) v = 1.0f;
            k->kd[i] = v;
        }
    }
    print_gains_raw(c, "PID");
}

void mh_console_handle(MhConsole *c, uint8_t ch, uint32_t now_us)
{
    if (c->pending_op) {
        if (ch == '+' || ch == '-') {
            const int8_t side = c->pending_side;
            const char op = c->pending_op;
            c->pending_side = -1; c->pending_op = 0;
            apply_gain(c, side, op, ch == '+' ? 1.0f : -1.0f);
            return;
        }
        if (ch == ' ' || ch == '\r' || ch == '\n') return;
        if (ch == 'a' || ch == 'A') { c->pending_side = 0; return; }
        if (ch == 'b' || ch == 'B') { c->pending_side = 1; return; }
        if (ch == 'c' || ch == 'C') { c->pending_side = 2; return; }
        if (ch == 'e' || ch == 'E') { c->pending_side = 3; return; }
        if (ch == 'p' || ch == 'P') { c->pending_op = 'p'; return; }
        if (ch == 'i' || ch == 'I') { c->pending_op = 'i'; return; }
        if (ch == 'd' || ch == 'D') { c->pending_op = 'd'; return; }
        if (ch == 'f' || ch == 'F') { c->pending_op = 'f'; return; }
        c->pending_side = -1; c->pending_op = 0;
    } else if (c->pending_side >= 0) {
        if (ch == 'p' || ch == 'P') { c->pending_op = 'p'; return; }
        if (ch == 'i' || ch == 'I') { c->pending_op = 'i'; return; }
        if (ch == 'd' || ch == 'D') { c->pending_op = 'd'; return; }
        if (ch == 'f' || ch == 'F') { c->pending_op = 'f'; return; }
        if (ch == ' ' || ch == '\r' || ch == '\n') return;
        c->pending_side = -1;
    }
    switch (ch) {
    case '1': tune_start(c, +1, now_us); print_status_raw(c, "RUN F"); break;
    case '2': tune_start(c, -1, now_us); print_status_raw(c, "RUN R"); break;
    case 'r': case 'R':
        c->tune_active = 0;
        mh_command(c->core, MH_CMD_RESET_FAULT, 0, 0, 0, 0, now_us);
        print_status_raw(c, "RESET");
        break;
    case 'h': case 'H':
        c->leg_request = 1; break;
    case 'l': case 'L':
        c->leg_request = 2; break;
    case 'n': case 'N':
        c->leg_request = 3; break;
    case 'k': case 'K':
        c->leg_request = 4; break;
    case '0':
        c->tune_active = 0;
        mh_command(c->core, MH_CMD_RELEASE, 0, 0, 0, 0, now_us);
        print_status_raw(c, "STOP");
        break;
    case '+':
        c->tune_mag += 10; if (c->tune_mag > 300) c->tune_mag = 300;
        if (c->tune_active) tune_start(c, c->tune_dir, now_us);
        mh_console_printf(c, "\r\ntarget=%+ld rpm\r\n", (long)(c->tune_dir * c->tune_mag));
        break;
    case '-':
        c->tune_mag -= 10; if (c->tune_mag < 0) c->tune_mag = 0;
        if (c->tune_active) tune_start(c, c->tune_dir, now_us);
        mh_console_printf(c, "\r\ntarget=%+ld rpm\r\n", (long)(c->tune_dir * c->tune_mag));
        break;
    case 'v': case 'V':
        c->wave_on = c->wave_on ? 0u : 1u;
        c->last_wave_us = now_us;
        if (c->wave_on)
            tx_push(c, "\r\nWAVE ON: JustFloat 8ch @200Hz: tgt0,act0,tgt1,act1,tgt2,act2,tgt3,act3 (physical rpm)\r\n", 94);
        else
            tx_push(c, "\r\nWAVE OFF\r\n", 12);
        break;
    case '?':
        print_status_raw(c, "INFO");
        print_gains_raw(c, "INFO");
        break;
    case 'p': case 'P': c->pending_side = -1; c->pending_op = 'p'; break;
    case 'i': case 'I': c->pending_side = -1; c->pending_op = 'i'; break;
    case 'd': case 'D': c->pending_side = -1; c->pending_op = 'd'; break;
    case 'f': case 'F': c->pending_side = -1; c->pending_op = 'f'; break;
    case 'a': case 'A': c->pending_side = 0; break;
    case 'b': case 'B': c->pending_side = 1; break;
    case 'c': case 'C': c->pending_side = 2; break;
    case 'e': case 'E': c->pending_side = 3; break;
    default: break;
    }
}

void mh_console_init(MhConsole *c, MhCore *core, MhLegs *legs)
{
    memset(c, 0, sizeof *c);
    c->core = core;
    c->legs = legs;
    c->pending_side = -1;
    c->tune_mag = 30;
    c->tune_dir = 1;
    uart1_init();
    mh_console_printf(c, "\r\nMC02 mecanum speed-loop tune (CAN1 ID1..4, physical rpm)\r\n");
    mh_console_printf(c, "'1'=run F, '2'=run R, '0'=stop, 'r'=reset fault, '+'/'-'=+/-10rpm, 'v'=wave 8ch, '?'=info\r\n");
    mh_console_printf(c, "gains: p+/p-/i+/i- (all) or ap+/bp+/cp+/ep+ (w0..w3); steps P=0.5 I=1.0\r\n");
}

void mh_console_poll_rx(MhConsole *c, uint32_t now_us)
{
    while (USART1->ISR & USART_ISR_RXNE_RXFNE) {
        const uint32_t isr = USART1->ISR;
        const uint8_t ch = (uint8_t)(USART1->RDR & 0xffu);
        if (isr & (USART_ISR_ORE | USART_ISR_FE | USART_ISR_NE | USART_ISR_PE)) {
            USART1->ICR = 0xffffffffu;
            continue;
        }
        if ((int32_t)(now_us - c->rx_ignore_until_us) < 0) continue; /* 启动清噪 */
        mh_console_handle(c, ch, now_us);
    }
}

void mh_console_periodic(MhConsole *c, uint32_t now_us)
{
    if (c->wave_on) {
        if ((uint32_t)(now_us - c->last_wave_us) >= 5000u) {
            c->last_wave_us = now_us;
            wave_send(c, now_us);
        }
    } else if ((uint32_t)(now_us - c->last_status_us) >= 200000u) {
        c->last_status_us = now_us;
        print_status_raw(c, "STAT");
    }
    mh_console_tx_poll(c);
}
