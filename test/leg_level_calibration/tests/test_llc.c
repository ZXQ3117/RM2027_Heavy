/* Host tests for leg_level_calibration pure core (no HAL). */
#include "llc_core.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

static int fails = 0;
#define CHECK(c) do { if (!(c)) { printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); fails++; } } while (0)

static void mk_reply(uint8_t data[8], uint8_t dev, uint16_t raw, uint16_t vel,
                     uint8_t status, uint16_t tq, uint8_t tmos, uint8_t trotor)
{
    memset(data, 0, 8);
    data[0] = (uint8_t)((status << 4) | (dev & 0x0f));
    data[1] = (uint8_t)(raw >> 8);
    data[2] = (uint8_t)(raw & 0xff);
    data[3] = (uint8_t)(vel >> 4);
    data[4] = (uint8_t)(((vel & 0x0f) << 4) | ((tq >> 8) & 0x0f));
    data[5] = (uint8_t)(tq & 0xff);
    data[6] = tmos;
    data[7] = trotor;
}

int main(void)
{
    LlcCore c;
    llc_init(&c, 1000000u);
    /* 1) tick sends LEFT first, only after gap due (initially due) */
    uint8_t dev = llc_tick(&c, 1000000u);
    CHECK(dev == LLC_LEFT_DEV);
    CHECK(c.state == LLC_ST_TX_WAIT);
    CHECK(llc_tick(&c, 1000500u) == 0); /* one in flight */
    /* reply before TX done must be rejected as unsolicited */
    uint8_t data[8];
    mk_reply(data, LLC_LEFT_DEV, 34000, 2048, 1, 2050, 25, 26);
    LlcSample s;
    uint32_t rx_us = 1001300u;
    CHECK(!llc_rx(&c, data, rx_us, 1000900u, &s));
    CHECK(c.stats.unsolicited == 1);

    /* 2) TX completed OK -> RX wait; matching reply accepted as fresh */
    llc_tx_done(&c, true, 1001000u);
    CHECK(c.state == LLC_ST_RX_WAIT);
    CHECK(llc_rx(&c, data, rx_us, 1001100u, &s));
    CHECK(s.side == LLC_SIDE_LEFT && s.dev == LLC_LEFT_DEV && s.seq == 1);
    CHECK(s.raw == 34000 && s.vel_raw == 2048 && s.tq_raw == 2050);
    CHECK(s.status == 1 && s.tmos == 25 && s.trotor == 26);
    CHECK(s.latency_us == 300u);
    CHECK(c.stats.seq[0] == 1 && c.stats.rx_count[0] == 1);

    /* duplicate same frame after accepted is unsolicited, not a new sample */
    CHECK(!llc_rx(&c, data, rx_us + 10, 1001100u, &s));
    CHECK(c.stats.seq[0] == 1 && c.stats.unsolicited == 2);

    /* 3) gap: right query not due until now+gap, then sends RIGHT */
    CHECK(llc_tick(&c, 1001500u) == 0);
    dev = llc_tick(&c, 1001100u + LLC_QUERY_GAP_US);
    CHECK(dev == LLC_RIGHT_DEV);
    CHECK(c.stats.queries_left == 1 && c.stats.queries_right == 1);

    /* wrong device reply in RX wait rejected, transaction preserved */
    llc_tx_done(&c, true, 1005000u);
    mk_reply(data, LLC_LEFT_DEV, 35000, 2048, 1, 2048, 23, 24);
    CHECK(!llc_rx(&c, data, 1005500u, 1005500u, &s));
    CHECK(c.stats.wrong_dev == 1);
    CHECK(c.state == LLC_ST_RX_WAIT);
    /* correct right reply accepted */
    mk_reply(data, LLC_RIGHT_DEV, 30100, 2049, 1, 2110, 25, 26);
    CHECK(llc_rx(&c, data, 1005600u, 1005600u, &s));
    CHECK(s.side == LLC_SIDE_RIGHT && s.seq == 1 && s.raw == 30100);
    CHECK(c.stats.seq[1] == 1);

    /* 4) reply timeout advances to IDLE and counts per side */
    dev = llc_tick(&c, 1005600u + LLC_QUERY_GAP_US);
    CHECK(dev == LLC_LEFT_DEV);
    llc_tx_done(&c, true, 1009000u);
    CHECK(llc_tick(&c, 1009000u + LLC_REPLY_TIMEOUT_US + 1u) == 0);
    CHECK(c.stats.timeouts[0] == 1);
    CHECK(c.state == LLC_ST_IDLE);
    /* after timeout gap, next is RIGHT */
    CHECK(llc_tick(&c, 1009000u + LLC_REPLY_TIMEOUT_US + 1u + LLC_QUERY_GAP_US) == LLC_RIGHT_DEV);

    /* 5) TX failure stays IDLE, no reply accepted */
    llc_tx_done(&c, false, 1010000u);
    CHECK(c.state == LLC_ST_IDLE);
    CHECK(c.stats.tx_fail == 1);
    CHECK(!llc_rx(&c, data, 1010100u, 1010100u, &s));
    CHECK(c.stats.other_tx == 0);

    /* 6) conversions */
    CHECK(llc_side_from_dev(4) == 0 && llc_side_from_dev(3) == 1 && llc_side_from_dev(1) == -1);
    CHECK(fabsf(llc_raw_to_rad(32768) - 0.0f) < 1e-3f);
    CHECK(fabsf(llc_raw_to_rad(65535) - 12.5f) < 1e-3f);
    CHECK(fabsf(llc_vel_to_radps(2048) - 0.00244f) < 1e-3f);
    CHECK(fabsf(llc_tq_to_nm(2048) - 0.0068f) < 1e-3f);
    CHECK(fabsf(llc_tq_to_nm(4095) - 28.0f) < 1e-3f);

    /* 7) pure constants: TMax/PMax/VMax and TASK-024 raw references */
    CHECK(LLC_MAGIC == 0x4c4c4331u);
    CHECK(LLC_LEFT_DEV == 4u && LLC_RIGHT_DEV == 3u);

    if (fails == 0) printf("ok llc_core host tests\n");
    return fails ? 1 : 0;
}
