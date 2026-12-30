#include "cm_rc.h"
#include <math.h>
#include <string.h>

static float stick_fraction(int raw)
{
    int mag = raw < 0 ? -raw : raw;
    if (mag <= CM_RC_DEADBAND) return 0.0f;
    if (mag > CM_RC_FULL) mag = CM_RC_FULL;
    const float f = (float)(mag - CM_RC_DEADBAND) / (float)(CM_RC_FULL - CM_RC_DEADBAND);
    return raw < 0 ? -f : f;
}

static uint8_t switch_index(uint16_t raw)
{
    /* 沿用新步兵 ET08/RF206S 六档实测中心 */
    static const int centres[6] = {1896, 1694, 1493, 554, 353, 151};
    int best = 201;
    uint8_t idx = 0xFFu;
    for (uint8_t i = 0; i < 6u; ++i) {
        int d = (int)raw - centres[i];
        if (d < 0) d = -d;
        if (d < best) { best = d; idx = i; }
    }
    return idx;
}

void cm_rc_init(CmRcState *rc, uint32_t now_us)
{
    memset(rc, 0, sizeof *rc);
    rc->sb_cand = rc->sb_stable = 0xFFu;
    rc->c_cand = rc->c_stable = 0xFFu;
    rc->sa = rc->sb = rc->sc = rc->sd = 0xFFu;
    rc->sb_cand = rc->sb_stable = 0xFFu;
    rc->sd_cand = rc->sd_stable = 0xFFu;
    rc->c_cand = rc->c_stable = 0xFFu;
    rc->speed_scale = CM_RC_SPEED_SCALE;
    rc->last_good_us = now_us;
}

bool cm_rc_decode(const uint8_t frame[CM_SBUS_FRAME_BYTES], CmRcFrame *out)
{
    if (frame == NULL || out == NULL || frame[0] != 0x0Fu || frame[24] != 0u || (frame[23] & 0xF0u) != 0u)
        return false;
    CmRcFrame f;
    memset(&f, 0, sizeof f);
    uint32_t bits = 0u;
    unsigned count = 0u, pos = 1u;
    for (unsigned i = 0; i < 16u; ++i) {
        while (count < 11u) {
            bits |= (uint32_t)frame[pos++] << count;
            count += 8u;
        }
        f.raw[i] = (uint16_t)(bits & 0x7FFu);
        bits >>= 11;
        count -= 11u;
    }
    const int right_x = (int)f.raw[0] - 1024;
    const int right_y = (int)f.raw[1] - 1024;
    const int left_y = (int)f.raw[2] - 1024;
    const int left_x = (int)f.raw[3] - 1024;
    f.forward = stick_fraction(left_y);
    f.left = stick_fraction(left_x);
    f.turn = stick_fraction(right_x);
    f.leg = stick_fraction(right_y);
    const uint8_t sasb = switch_index(f.raw[4]);
    const uint8_t sdsc = switch_index(f.raw[5]);
    f.switch_valid = sasb <= 5u && sdsc <= 5u;
    if (f.switch_valid) {
        f.sa = sasb < 3u ? 0u : 2u;
        f.sb = (uint8_t)(sasb % 3u);
        f.sd = sdsc < 3u ? 0u : 2u;
        f.sc = (uint8_t)(sdsc % 3u);
    } else {
        f.sa = f.sb = f.sc = f.sd = 0xFFu;
    }
    f.frame_lost = ((frame[23] >> 2) & 1u) != 0u;
    f.failsafe = ((frame[23] >> 3) & 1u) != 0u;
    *out = f;
    return true;
}

static uint8_t mode_from_sb(uint8_t sb)
{
    if (sb == 0u) return 1u;
    if (sb == 1u) return 2u;
    if (sb == 2u) return 5u;
    return 0u;
}

static void go_offline(CmRcState *rc)
{
    rc->online = false;
    rc->selected = false;
    rc->leg_enabled = false;
    rc->ready = false;
    rc->neutral = false;
    rc->confirm_edge = false;
    rc->center_us = 0;
    rc->forward = rc->left = rc->turn = rc->leg = 0.0f;
    rc->c_armed = false;
    rc->sb_cand = rc->sb_stable = 0xFFu;
    rc->sd_cand = rc->sd_stable = 0xFFu;
    rc->c_cand = rc->c_stable = 0xFFu;
    rc->leg = 0.0f;
}

bool cm_rc_on_frame(CmRcState *rc, const uint8_t frame[CM_SBUS_FRAME_BYTES], uint32_t now_us)
{
    CmRcFrame f;
    if (!cm_rc_decode(frame, &f)) { rc->bad++; return false; }
    for (int i = 0; i < 16; ++i) rc->raw[i] = f.raw[i];
    rc->sbus_flags = frame[23];
    if (f.failsafe) { rc->lost++; go_offline(rc); return true; }
    if (f.frame_lost) { rc->lost++; return true; } /* 丢帧不刷新输入/心跳 */
    rc->good++;
    rc->last_good_us = now_us;
    rc->online = true;
    rc->sa = f.sa; rc->sb = f.sb; rc->sc = f.sc; rc->sd = f.sd;
    rc->switch_valid = f.switch_valid;
    rc->forward = f.forward; rc->left = f.left; rc->turn = f.turn;
    rc->leg_stick = CM_RC_LEG_SIGN * f.leg;
    rc->selected = rc->online && rc->switch_valid && rc->sa == 0u;
    rc->neutral = f.forward == 0.0f && f.left == 0.0f && f.turn == 0.0f && f.leg == 0.0f;
    if (!f.switch_valid) { rc->ready = false; rc->center_us = 0; rc->confirm_edge = false; rc->c_armed = false; return true; }
    rc->speed_scale = CM_RC_SPEED_SCALE;
    return true;
}

void cm_rc_tick(CmRcState *rc, uint32_t now_us)
{
    rc->confirm_edge = false;
    if (rc->online && (uint32_t)(now_us - rc->last_good_us) > CM_RC_TIMEOUT_US) {
        rc->timeouts++;
        go_offline(rc);
        return;
    }
    if (!rc->online || !rc->selected) {
        rc->ready = false; rc->center_us = 0; rc->c_armed = false;
        rc->sb_cand = rc->sb_stable = 0xFFu;
        rc->sd_cand = rc->sd_stable = 0xFFu;
        rc->c_cand = rc->c_stable = 0xFFu;
        rc->leg = 0.0f;
        return;
    }
    /* B 档位：50ms 去抖；档位变化释放 ready 要求重新回中 */
    if (rc->sb != rc->sb_cand) { rc->sb_cand = rc->sb; rc->sb_change_us = now_us; }
    if (rc->sb_cand != 0xFFu && (uint32_t)(now_us - rc->sb_change_us) >= CM_RC_SWITCH_DEBOUNCE_US && rc->sb_cand != rc->sb_stable) {
        rc->sb_stable = rc->sb_cand;
        rc->mode = mode_from_sb(rc->sb_stable);
        rc->ready = false; rc->center_us = 0; rc->c_armed = false;
    }
    /* D 档：上=右杆纵向云台预留(不作用腿)，下=右杆纵向控制后腿；D切换也要释放 ready 重新回中 */
    if (rc->sd != rc->sd_cand) { rc->sd_cand = rc->sd; rc->sd_change_us = now_us; }
    if (rc->sd_cand != 0xFFu && (uint32_t)(now_us - rc->sd_change_us) >= CM_RC_SWITCH_DEBOUNCE_US && rc->sd_cand != rc->sd_stable) {
        rc->sd_stable = rc->sd_cand;
        rc->ready = false; rc->center_us = 0; rc->c_armed = false;
    }
    rc->leg_enabled = (rc->sd_stable == 2u);
    rc->leg = rc->leg_enabled ? rc->leg_stick : 0.0f;
    /* C 档位：50ms 去抖；进入中/下档产生一次确认边沿；初始捕获不触发 */
    if (rc->sc != rc->c_cand) { rc->c_cand = rc->sc; rc->c_change_us = now_us; }
    const bool c_stable_now = rc->c_cand != 0xFFu && (uint32_t)(now_us - rc->c_change_us) >= CM_RC_SWITCH_DEBOUNCE_US;
    if (c_stable_now && rc->ready && rc->sb_stable != 0xFFu && rc->sb_stable == rc->sb && rc->c_cand != rc->c_stable) {
        const uint8_t prev = rc->c_stable;
        rc->c_stable = rc->c_cand;
        if (rc->c_armed && prev != 0xFFu && (rc->c_stable == 1u || rc->c_stable == 2u)) rc->confirm_edge = true;
    }
    if (!rc->ready) {
        /* 首次/重新获取：必须先中立 50ms，且 B 档稳定 */
        if (rc->neutral && rc->sb_stable != 0xFFu && rc->sb_stable == rc->sb &&
            rc->sd_stable != 0xFFu && rc->sd_stable == rc->sd && c_stable_now) {
            if (rc->center_us == 0u) rc->center_us = now_us ? now_us : 1u;
            if ((uint32_t)(now_us - rc->center_us) >= CM_RC_CENTER_HOLD_US) {
                rc->ready = true;
                rc->c_stable = rc->c_cand;
                rc->c_armed = true;
            }
        } else rc->center_us = 0;
    } else if (!rc->neutral && rc->sb != rc->sb_stable) {
        rc->ready = false;
    }
}
