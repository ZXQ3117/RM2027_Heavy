#include "walk_power_io.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

void wpio_init(WalkPowerIo *io)
{
    if (!io) return;
    memset(io, 0, sizeof *io);
}

void wpio_set_model_load_allowed(WalkPowerIo *io, bool allowed)
{
    if (io) io->model_load_allowed = allowed;
}

void wpio_set_virtual(WalkPowerIo *io, bool enabled, float watts)
{
    if (!io) return;
    io->virtual_enabled = enabled;
    if (enabled && watts >= 0.0f && watts <= 500.0f) io->virtual_w = watts;
}

bool wpio_virtual_sample(const WalkPowerIo *io, LnsPowerSample2 *meas, uint32_t now_us)
{
    if (!io || !io->virtual_enabled || !meas) return false;
    if (!isfinite(io->virtual_w) || io->virtual_w < 0.0f) return false;
    meas->voltage_v = 24.0f;
    meas->current_a = io->virtual_w / 24.0f;
    meas->power_w = io->virtual_w;
    meas->stamp_us = now_us ? now_us : 1u;
    meas->measured_valid = true;
    meas->fresh = true;
    return true;
}

void wpio_sample_freshness(LnsPowerSample2 *meas, uint32_t now_us)
{
    if (!meas) return;
    if (!meas->measured_valid) { meas->fresh = false; return; }
    const uint32_t age = (uint32_t)(now_us - meas->stamp_us);
    meas->fresh = age <= LNS_POWER_STALE_US;
}

static uint8_t parse_line(const char *line, LnsPowerModel *model,
                          LnsPowerSample2 *meas, WalkPowerIo *io,
                          uint32_t now_us)
{
    if (line[0] == 'M') {
        char tag = 0;
        float v = 0.0f, i = 0.0f, p = 0.0f;
        if (sscanf(line, "%c,%f,%f,%f", &tag, &v, &i, &p) != 4 ||
            !isfinite(v) || !isfinite(i) || !isfinite(p))
            return WPIO_REJECT_FORMAT;
        meas->voltage_v = v;
        meas->current_a = i;
        meas->power_w = p;
        meas->stamp_us = now_us ? now_us : 1u;
        meas->measured_valid = true;
        meas->fresh = true;
        return WPIO_MEAS_OK;
    }
    if (line[0] == 'K') {
        if (!io->model_load_allowed) return WPIO_REJECT_BUSY;
        char tag = 0;
        float idle = 0.0f, bw = 0.0f, aw = 0.0f, cw = 0.0f;
        float bd = 0.0f, ad = 0.0f, cd = 0.0f;
        if (sscanf(line, "%c,%f,%f,%f,%f,%f,%f,%f", &tag, &idle, &bw, &aw, &cw,
                   &bd, &ad, &cd) != 8 ||
            !isfinite(idle) || !isfinite(bw) || !isfinite(aw) || !isfinite(cw) ||
            !isfinite(bd) || !isfinite(ad) || !isfinite(cd))
            return WPIO_REJECT_FORMAT;
        if (idle < 0.0f || bw < 0.0f || aw < 0.0f || cw < 0.0f ||
            bd < 0.0f || ad < 0.0f || cd < 0.0f)
            return WPIO_REJECT_VALUES;
        /* 拒绝全零系数（未标定/占位值不得被当作有效模型） */
        if (idle == 0.0f && bw == 0.0f && aw == 0.0f && cw == 0.0f &&
            bd == 0.0f && ad == 0.0f && cd == 0.0f)
            return WPIO_REJECT_VALUES;
        model->idle_chassis_w = idle;
        model->b_w = bw; model->a_w = aw; model->c_w = cw;
        model->b_d = bd; model->a_d = ad; model->c_d = cd;
        if (model->limit_w <= 0.0f) model->limit_w = 50.0f;
        if (model->work_w <= 0.0f || model->work_w > model->limit_w)
            model->work_w = 0.8f * model->limit_w;
        model->calibrated_chassis = true;
        return WPIO_MODEL_OK;
    }
    if (line[0] == 'V') {
        if (strcmp(line, "V,off") == 0 || strcmp(line, "V,OFF") == 0) {
            io->virtual_enabled = false;
            return WPIO_VIRTUAL_OFF;
        }
        char tag = 0;
        float w = 0.0f;
        if (sscanf(line, "%c,%f", &tag, &w) != 2 || !isfinite(w))
            return WPIO_REJECT_FORMAT;
        if (w < 0.0f || w > 500.0f) return WPIO_REJECT_VALUES;
        io->virtual_enabled = true;
        io->virtual_w = w;
        return WPIO_VIRTUAL_ON;
    }
    if (line[0] == 'Z' && (line[1] == '\0' || line[1] == ',')) {
        meas->measured_valid = false;
        meas->fresh = false;
        meas->voltage_v = 0.0f;
        meas->current_a = 0.0f;
        meas->power_w = 0.0f;
        return WPIO_MEAS_CLEARED;
    }
    return WPIO_REJECT_UNKNOWN;
}

uint8_t wpio_feed_char(WalkPowerIo *io, char ch, LnsPowerModel *model,
                       LnsPowerSample2 *meas, uint32_t now_us)
{
    if (!io) return WPIO_IGNORED;
    if (!io->active) {
        if (ch == '$') {
            io->active = true;
            io->len = 0u;
            io->buf[0] = '\0';
            return WPIO_CONSUMED;
        }
        return WPIO_IGNORED;
    }
    if (ch == '\r' || ch == '\n') {
        io->buf[io->len] = '\0';
        io->active = false;
        const uint8_t n = io->len;
        io->len = 0u;
        if (n == 0u) return WPIO_REJECT_UNKNOWN;
        return parse_line(io->buf, model, meas, io, now_us);
    }
    if (ch >= 32 && ch < 127) {
        if ((unsigned)io->len + 1u >= sizeof io->buf) {
            io->active = false;
            io->len = 0u;
            return WPIO_REJECT_OVERFLOW;
        }
        io->buf[io->len++] = ch;
    }
    /* 其它控制字符忽略但仍消费 */
    return WPIO_CONSUMED;
}
