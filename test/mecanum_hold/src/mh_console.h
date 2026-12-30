#ifndef MH_CONSOLE_H
#define MH_CONSOLE_H
#include "mh_core.h"
#include "mh_legs.h"
#include <stdint.h>

#define MH_UART_TX_RING 2048u
#define MH_WAVE_CH 8u

typedef struct {
    MhCore *core;
    MhLegs *legs;
    char tx_ring[MH_UART_TX_RING];
    volatile uint16_t tx_head, tx_tail;
    uint32_t tx_drops;
    uint32_t last_status_us, last_wave_us;
    uint8_t wave_on;
    uint8_t tune_active;
    int32_t tune_mag;      /* 目标物理 rpm 幅值 */
    int8_t tune_dir;       /* +1/-1 */
    uint32_t tune_hb;
    uint32_t rx_ignore_until_us;
    int8_t leg_request; /* 0无 1半收保持 2放腿 3使能保持当前位置 4失能 */
    int8_t pending_side;   /* -1=all, 0..3 */
    char pending_op;       /* 'p'/'i' */
} MhConsole;

void mh_console_init(MhConsole *c, MhCore *core, MhLegs *legs);
void mh_console_poll_rx(MhConsole *c, uint32_t now_us);
void mh_console_periodic(MhConsole *c, uint32_t now_us);
void mh_console_tx_poll(MhConsole *c);
void mh_console_printf(MhConsole *c, const char *fmt, ...);
#endif
