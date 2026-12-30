#include "cm_keyboard.h"
#include <string.h>

static const uint16_t k_motion = CM_K_W | CM_K_S | CM_K_A | CM_K_D | CM_K_Q | CM_K_E | CM_K_R | CM_K_F;

void cm_keyboard_init(CmKeyboard *k)
{
    memset(k, 0, sizeof *k);
    k->centered = true;
    k->gear = 1;
    k->speed_idx = 3; /* 1.0 rad/s */
    k->torque_idx = 3; /* 2.0 N·m */
}

void cm_keyboard_reset(CmKeyboard *k)
{
    uint8_t g = k->gear, s = k->speed_idx, t = k->torque_idx;
    cm_keyboard_init(k);
    k->gear = g; k->speed_idx = s; k->torque_idx = t;
}

void cm_keyboard_sample(CmKeyboard *k, uint32_t word, uint32_t config, uint32_t now_ms)
{
    k->confirm_edge = false;
    if (k->valid && (uint32_t)(now_ms - k->stamp_ms) >= CM_KEY_TIMEOUT_MS) {
        k->valid = false; k->armed = false; k->held = false; k->centered = true;
        k->prev_confirm = false; k->breaks++;
        k->prev_keys = 0; k->have_prev_keys = false; k->stage_req_edge = false;
    }
    if (k->have_last && word == k->last) {
        /* 重复帧不延长心跳 */
        return;
    }
    const bool had_last = k->have_last && k->last != 0u;
    const uint8_t next = (uint8_t)((k->last >> 24) + 1u);
    k->last = word; k->have_last = true;
    const bool arm = (word & CM_K_ARM) != 0;
    const uint8_t gear = (uint8_t)((word >> 12) & 7u);
    const bool confirm_raw = (word & CM_K_CONFIRM) != 0;
    const uint16_t keys = (uint16_t)(word & 0x0fffu & ~CM_K_ARM);
    const int8_t dx = (int8_t)((word >> 16) & 0xffu);
    const uint8_t speed_idx = (uint8_t)(config & 7u);
    const uint8_t torque_idx = (uint8_t)((config >> 3) & 7u);
#if defined(CM_STEP_POLICY)
    const uint8_t stage_code = (uint8_t)((config >> 6) & 7u);
    const uint8_t req_seq = (uint8_t)((config >> 9) & 0x7fu);
    const bool config_ok = ((config >> 24) == CM_CONFIG_VERSION_STEP) &&
                           (config & 0x00ff0000u) == 0u &&
                           speed_idx < 7u && torque_idx <= 3u;
#else
    const bool config_ok = ((config >> 24) == CM_CONFIG_VERSION) &&
                           (config & 0x00ffff00u) == 0u &&
                           speed_idx < 7u && torque_idx <= 3u;
#endif
    const bool gear_ok = gear == 1u || gear == 2u || gear == 4u || gear == 5u;
    const bool config_matches = arm && k->armed &&
        gear == k->armed_gear && speed_idx == k->armed_speed_idx &&
        torque_idx == k->armed_torque_idx;
    const bool seq_ok = !had_last || ((uint8_t)(word >> 24) == next);
    bool bad = false;
    if ((!arm && (keys || dx)) || !config_ok || !gear_ok || !seq_ok) bad = true;
    if (arm && !k->armed) {
        /* T 解锁必须从新鲜中立帧/已锁存配置开始：不得带动作键/鼠标增量，不得解锁同时换档 */
        if (!k->valid || (keys & k_motion) || dx != 0 || (keys & ~(CM_K_SPACE)) != 0 ||
            gear != k->gear || speed_idx != k->speed_idx || torque_idx != k->torque_idx) bad = true;
    }
    if (arm && k->armed && !config_matches) bad = true;
    if (bad) {
        k->bad++; k->breaks++;
        k->valid = false; k->armed = false; k->held = false; k->centered = true;
        k->prev_confirm = false; k->prev_keys = 0; k->have_prev_keys = false; k->stage_req_edge = false;
        return;
    }
    k->prev_keys = k->valid ? k->keys : 0u;
    k->have_prev_keys = k->valid;
    k->valid = true;
    k->keys = keys;
#if defined(CM_STEP_POLICY)
    /* 阶段请求为独立单次事件：请求序号变化(或冲突码变化)才产生一次边沿，长按/重发不重复触发。 */
    if (stage_code != 0u &&
        (req_seq != k->last_stage_req_seq || stage_code != k->last_stage_req_code)) {
        k->stage_req_code = stage_code;
        k->stage_req_seq = req_seq;
        k->stage_req_edge = true;
        k->last_stage_req_code = stage_code;
        k->last_stage_req_seq = req_seq;
    }
#endif
    k->dx = dx;
    k->stamp_ms = now_ms;
    k->good++;
    if (!arm && k->armed) k->breaks++;
    k->armed = arm;
    if (arm) {
        if (!k->armed_gear && k->gear == gear) { k->armed_gear = gear; }
        k->armed_gear = gear;
        k->armed_speed_idx = speed_idx;
        k->armed_torque_idx = torque_idx;
        k->held = (keys & CM_K_SPACE) != 0;
        const bool cr = confirm_raw;
        k->confirm_edge = cr && !k->prev_confirm;
        k->prev_confirm = cr;
    } else {
        k->gear = gear; k->speed_idx = speed_idx; k->torque_idx = torque_idx;
        k->held = false; k->prev_confirm = false;
    }
    k->centered = ((keys & k_motion) == 0u) && dx == 0;
    k->stage_req_us = now_ms; /* 调用方会用真实us覆盖；此处仅作初值 */
}
