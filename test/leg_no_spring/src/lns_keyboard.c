#include "lns_keyboard.h"
#include <string.h>

void lns_keyboard_init(LnsKeyboard *k)
{
    if (!k) return;
    memset(k, 0, sizeof *k);
    k->centered = true;
}

static void emit(const LnsKeyboard *k, LnsRadioIn *out)
{
    memset(out, 0, sizeof *out);
    out->valid = k->valid;
    out->enabled = k->armed;
    out->proceed = k->held;
    out->sd_transition = false;
    out->sticks_centered = k->centered;
    out->gear_idx = k->armed ? k->armed_gear : k->gear_idx;
    out->speed_tier = k->armed ? k->armed_speed_tier : k->speed_tier;
    out->travel_idx = k->armed ? k->armed_travel_idx : k->travel_idx;
    out->mode = k->armed ? k->armed_mode : k->mode;
    out->dir_retract = k->armed ? k->armed_dir : k->dir_retract;
    out->smooth = k->armed ? k->armed_smooth : k->smooth;
    out->stamp_ms = k->stamp_ms;
    out->breaks = k->breaks;
    out->lost = 0;
    out->pauses = k->pauses;
    out->stick_events = k->stick_events;
    out->good = k->good;
    out->checksum_ok = k->valid ? 1u : 0u;
}

void lns_keyboard_sample(LnsKeyboard *k, uint32_t word, uint32_t config,
                         uint32_t now_ms, LnsRadioIn *out)
{
    if (!k || !out) return;
    if (k->valid && (uint32_t)(now_ms - k->stamp_ms) >= (LNS_RADIO_TIMEOUT_US / 1000u)) {
        k->valid = false;
        k->armed = false;
        k->held = false;
        k->centered = true;
        ++k->breaks;
    }
    if (k->have_last && word == k->last) {
        emit(k, out);
        return;
    }
    const uint8_t next = (uint8_t)((k->last >> 24) + 1u);
    k->last = word;
    k->have_last = true;
    const bool arm = (word & LNS_YK_ARM) != 0;
    const unsigned profile = (word >> 12) & 7u;
    const unsigned keys = word & (LNS_YK_ARM - 1u);
    const int dx = (int)((word >> 16) & 255u) - ((word & 0x800000u) ? 256 : 0);
    const unsigned gear = config & 7u;
    const unsigned speed = (config >> 3) & 7u;
    const unsigned travel = (config >> 6) & 15u;
    const unsigned mode = (config >> 10) & 3u;
    const unsigned dirn = (config >> 12) & 1u;
    const unsigned smooth = (config >> 13) & 1u;
    const bool config_ok = (config >> LNS_DAP_CONFIG_VERSION_SHIFT) == LNS_DAP_CONFIG_VERSION &&
                           (config & 0x00ffc000u) == 0u &&
                           gear < LNS_GEAR_COUNT && speed < LNS_SPEED_TIERS &&
                           travel < LNS_TRAVEL_OPTIONS && mode <= 2u;
    const bool config_matches = arm ?
        (gear == k->gear_idx && speed == k->speed_tier &&
         travel == k->travel_idx && mode == k->mode &&
         dirn == k->dir_retract && smooth == k->smooth) : true;

    if ((!arm && (keys || dx)) || profile != LNS_DAP_PROFILE || !config_ok ||
        (arm && (!k->valid || (word >> 24) != next || (!k->armed && (keys || dx)))) ||
        !config_matches) {
        ++k->bad;
        ++k->breaks;
        k->valid = false;
        k->armed = false;
        k->held = false;
        k->centered = true;
        emit(k, out);
        return;
    }
    const bool held = (keys & LNS_YK_SPACE) != 0;
    if (k->armed && !arm) ++k->breaks;
    if (k->held && !held) ++k->pauses;
    k->valid = true;
    k->armed = arm;
    if (arm) {
        k->armed_gear = (uint8_t)gear;
        k->armed_speed_tier = (uint8_t)speed;
        k->armed_travel_idx = (uint8_t)travel;
        k->armed_mode = (uint8_t)mode;
        k->armed_dir = (uint8_t)dirn;
        k->armed_smooth = (uint8_t)smooth;
    } else {
        k->gear_idx = (uint8_t)gear;
        k->speed_tier = (uint8_t)speed;
        k->travel_idx = (uint8_t)travel;
        k->mode = (uint8_t)mode;
        k->dir_retract = (uint8_t)dirn;
        k->smooth = (uint8_t)smooth;
    }
    k->held = arm ? held : false;
    k->centered = ((keys & (LNS_YK_W | LNS_YK_S | LNS_YK_A | LNS_YK_D |
                            LNS_YK_Q | LNS_YK_E | LNS_YK_R | LNS_YK_F)) == 0) && dx == 0;
    if ((keys & ~(LNS_YK_SHIFT | LNS_YK_CTRL | LNS_YK_SPACE)) || dx)
        ++k->stick_events;
    k->stamp_ms = now_ms;
    ++k->good;
    emit(k, out);
}
