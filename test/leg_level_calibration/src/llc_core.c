#include "llc_core.h"
#include <string.h>

int llc_side_from_dev(uint8_t dev)
{
    if (dev == LLC_LEFT_DEV) return LLC_SIDE_LEFT;
    if (dev == LLC_RIGHT_DEV) return LLC_SIDE_RIGHT;
    return -1;
}

float llc_raw_to_rad(uint16_t raw)
{
    return ((2.0f * (float)raw / 65535.0f) - 1.0f) * 12.5f;
}

float llc_vel_to_radps(uint16_t raw)
{
    return ((2.0f * (float)raw / 4095.0f) - 1.0f) * 10.0f;
}

float llc_tq_to_nm(uint16_t raw)
{
    return ((2.0f * (float)(raw & 0x0fffu) / 4095.0f) - 1.0f) * 28.0f;
}

void llc_build_reg_read(uint8_t dev, uint8_t rid, uint8_t out[4])
{
    out[0] = dev; out[1] = 0x00u; out[2] = 0x33u; out[3] = rid;
}

void llc_init(LlcCore *c, uint32_t now_us)
{
    memset(c, 0, sizeof *c);
    c->state = LLC_ST_IDLE;
    c->cur_dev = 0;
    c->gap_due_us = now_us;
    c->state_us = now_us;
}

uint8_t llc_tick(LlcCore *c, uint32_t now_us)
{
    if (c->state == LLC_ST_RX_WAIT) {
        if ((uint32_t)(now_us - c->state_us) > LLC_REPLY_TIMEOUT_US) {
            const int side = llc_side_from_dev(c->cur_dev);
            if (side >= 0) c->stats.timeouts[side]++;
            c->state = LLC_ST_IDLE;
            c->gap_due_us = now_us + LLC_QUERY_GAP_US;
        }
        return 0;
    }
    if (c->state == LLC_ST_TX_WAIT) return 0;
    if ((int32_t)(now_us - c->gap_due_us) < 0) return 0;
    const uint8_t dev = (c->stats.last_dev == LLC_LEFT_DEV) ? LLC_RIGHT_DEV : LLC_LEFT_DEV;
    c->cur_dev = dev;
    c->state = LLC_ST_TX_WAIT;
    c->state_us = now_us;
    c->stats.last_dev = dev;
    if (dev == LLC_LEFT_DEV) c->stats.queries_left++;
    else c->stats.queries_right++;
    return dev;
}

void llc_tx_done(LlcCore *c, bool ok, uint32_t now_us)
{
    if (c->state != LLC_ST_TX_WAIT) return;
    c->state_us = now_us;
    if (ok) {
        c->state = LLC_ST_RX_WAIT;
        c->stats.tx_done++;
    } else {
        c->stats.tx_fail++;
        c->state = LLC_ST_IDLE;
        c->gap_due_us = now_us + LLC_QUERY_GAP_US;
    }
}

bool llc_rx(LlcCore *c, const uint8_t data[8], uint32_t rx_us, uint32_t now_us,
            LlcSample *out)
{
    c->stats.rx_frames++;
    if (c->state != LLC_ST_RX_WAIT) {
        c->stats.unsolicited++;
        return false;
    }
    if (!data) return false;
    const uint8_t dev = (uint8_t)(data[0] & 0x0fu);
    if (dev != c->cur_dev) {
        c->stats.wrong_dev++;
        return false;
    }
    const int side = llc_side_from_dev(dev);
    if (side < 0) {
        c->stats.wrong_dev++;
        return false;
    }
    if (out) {
        out->side = (uint8_t)side;
        out->dev = dev;
        out->seq = ++c->stats.seq[side];
        out->raw = (uint16_t)(((uint16_t)data[1] << 8) | data[2]);
        out->vel_raw = (uint16_t)(((uint16_t)data[3] << 4) | (data[4] >> 4));
        out->tq_raw = (uint16_t)(((uint16_t)(data[4] & 0x0fu) << 8) | data[5]);
        out->status = (uint8_t)(data[0] >> 4);
        out->tmos = data[6];
        out->trotor = data[7];
        out->rx_us = rx_us;
        const uint32_t lat = (uint32_t)(rx_us - c->state_us);
        out->latency_us = ((int32_t)lat < 0) ? 0u : lat;
    }
    c->stats.rx_count[side]++;
    c->state = LLC_ST_IDLE;
    c->gap_due_us = now_us + LLC_QUERY_GAP_US;
    return true;
}
