#include "mh_legs.h"
#include "Board/Mc02CanProtocol.h"
#include <math.h>
#include <string.h>

#define MH_LEG_TX_INTERVAL_US 2000u
#define MH_LEG_ENABLE_WAIT_US 80000u
#define MH_LEG_FB_TIMEOUT_US 300000u

static float raw_to_rad(uint16_t raw)
{
    return ((2.0f * (float)raw / 65535.0f) - 1.0f) * 12.5f;
}
void mh_legs_init(MhLegs *l)
{
    memset(l, 0, sizeof *l);
    l->kp = 12.0f;
    l->kd = 1.5f;
    l->ramp_rate = 0.12f; /* rad/s，半收目标平滑移动 */
}

static uint16_t raw_from_rad_local(float rad);
static bool legs_begin(MhLegs *l, const int32_t raw[2], const int32_t tgt[2], uint32_t now_us)
{
    if (!raw || !tgt) return false;
    for (unsigned i = 0; i < 2; ++i) {
        l->start_raw[i] = raw[i];
        l->target_raw[i] = tgt[i];
        l->cur_raw[i] = raw[i];
        l->cur_pos_rad[i] = raw_to_rad((uint16_t)raw[i]);
        l->ramp_pos_rad[i] = l->cur_pos_rad[i];
        l->target_pos_rad[i] = raw_to_rad((uint16_t)tgt[i]);
        l->fb_valid[i] = true;
        l->last_fb_us[i] = now_us;
        l->status[i] = 0;
        l->enabled_sent[i] = false;
    }
    l->active = true;
    l->phase = 0;
    l->phase_us = now_us;
    l->fault = 0;
    l->next_leg = 0;
    l->last_tx_us = 0;
    l->clear_sent[0] = l->clear_sent[1] = false;
    l->enabled_sent[0] = l->enabled_sent[1] = false;
    return true;
}

bool mh_legs_hold(MhLegs *l, const int32_t raw[2], uint32_t now_us)
{
    if (!raw) return false;
    int32_t tgt[2];
    for (unsigned i = 0; i < 2; ++i) {
        const int32_t cur = raw[i];
        const int32_t retract = i == 0 ? MH_LEG_LEFT_RETRACT_RAW : MH_LEG_RIGHT_RETRACT_RAW;
        const int32_t ext = i == 0 ? MH_LEG_LEFT_START_RAW : MH_LEG_RIGHT_START_RAW;
        /* 半收目标 = 标定伸展基准端与收腿端的中点（不依赖当前是否已全收/全伸） */
        int32_t base = ext;
        if (i == 0 && cur > ext) base = cur;
        if (i == 1 && cur < ext) base = cur;
        tgt[i] = base + (retract - base) / 2;
        l->base_start_raw[i] = base; /* 记录放腿回位基准 */
    }
    l->base_start_valid = true;
    return legs_begin(l, raw, tgt, now_us);
}

bool mh_legs_lower(MhLegs *l, const int32_t raw[2], uint32_t now_us)
{
    if (!raw) return false;
    int32_t base[2];
    if (l->base_start_valid) { base[0] = l->base_start_raw[0]; base[1] = l->base_start_raw[1]; }
    else { base[0] = MH_LEG_LEFT_START_RAW; base[1] = MH_LEG_RIGHT_START_RAW; }
    return legs_begin(l, raw, base, now_us);
}

bool mh_legs_enable_hold(MhLegs *l, const int32_t raw[2], uint32_t now_us)
{
    if (!raw) return false;
    const int32_t tgt[2] = {raw[0], raw[1]};
    return legs_begin(l, raw, tgt, now_us);
}

static uint16_t raw_from_rad_local(float rad)
{
    float v = (rad / 12.5f + 1.0f) * 0.5f * 65535.0f;
    if (v < 0.0f) v = 0.0f;
    if (v > 65535.0f) v = 65535.0f;
    return (uint16_t)(v + 0.5f);
}

bool mh_legs_retarget(MhLegs *l, const int32_t target_raw[2], uint32_t now_us)
{
    (void)now_us;
    if (!l || !target_raw || !l->active) return false;
    for (unsigned i = 0; i < 2; ++i) {
        l->target_raw[i] = target_raw[i];
        l->target_pos_rad[i] = raw_to_rad(raw_from_rad_local(raw_to_rad((uint16_t)target_raw[i])));
    }
    return true;
}

static bool disable_sent[2];
static uint32_t disable_last_us;

void mh_legs_release(MhLegs *l, uint32_t now_us)
{
    (void)now_us;
    l->active = false;
    l->phase = 0;
    l->enabled_sent[0] = l->enabled_sent[1] = false;
    disable_sent[0] = disable_sent[1] = false;
    disable_last_us = 0;
}
int mh_legs_next_disable_frame(MhLegs *l, uint32_t now_us, uint8_t *dev, uint16_t *id,
                               uint8_t *dlc, uint8_t data[8])
{
    (void)l;
    if (disable_sent[0] && disable_sent[1]) return 0;
    if (disable_last_us && (uint32_t)(now_us - disable_last_us) < MH_LEG_TX_INTERVAL_US) return 0;
    const unsigned idx = disable_sent[0] ? 1u : 0u;
    const uint8_t d = idx == 0 ? MH_LEG_LEFT_ID : MH_LEG_RIGHT_ID;
    *dev = d; *id = d; *dlc = 8;
    memset(data, 0xff, 7); data[7] = 0xfdu;
    disable_sent[idx] = true;
    disable_last_us = now_us;
    return 1;
}

void mh_legs_feedback(MhLegs *l, uint8_t dev, uint8_t status, uint16_t pos_raw,
                      uint16_t vel_raw, uint16_t torque_raw, uint8_t temp_mos,
                      uint8_t temp_rotor, uint32_t rx_us, uint32_t now_us)
{
    (void)now_us;
    int idx = -1;
    if (dev == MH_LEG_LEFT_ID) idx = 0;
    else if (dev == MH_LEG_RIGHT_ID) idx = 1;
    if (idx < 0) return;
    l->cur_raw[idx] = pos_raw;
    l->cur_pos_rad[idx] = raw_to_rad(pos_raw);
    l->raw_rpm[idx] = (int16_t)vel_raw;
    l->raw_torque[idx] = (int16_t)torque_raw;
    /* DM4340 MIT反馈力矩：12位无符号字段(0..4095) → 有符号 N·m，范围 ±28 N·m */
    {
        unsigned tq = (unsigned)torque_raw & 0x0fffu;
        l->torque_nm[idx] = ((2.0f * (float)tq / 4095.0f) - 1.0f) * 28.0f;
    }
    l->status[idx] = status;
    l->temp_mos[idx] = temp_mos;
    l->temp_rotor[idx] = temp_rotor;
    l->fb_valid[idx] = true;
    l->last_fb_us[idx] = rx_us;
}

int mh_legs_next_frame(MhLegs *l, uint32_t now_us, uint8_t *dev, uint16_t *id,
                       uint8_t *dlc, uint8_t data[8])
{
    if (!l->active) return 0;
    if (l->last_tx_us && (uint32_t)(now_us - l->last_tx_us) < MH_LEG_TX_INTERVAL_US) return 0;
    if (l->phase == 0) {
        /* 先依次发送 0xFB 清除可能残留的 D 超时故障 */
        if (l->clear_sent[0] && l->clear_sent[1]) {
            l->phase = 1;
            l->phase_us = now_us;
        } else {
            const unsigned idx = l->clear_sent[0] ? 1u : 0u;
            const uint8_t d = idx == 0 ? MH_LEG_LEFT_ID : MH_LEG_RIGHT_ID;
            *dev = d; *id = d; *dlc = 8;
            memset(data, 0xff, 7); data[7] = 0xfbu;
            l->clear_sent[idx] = true;
            l->last_tx_us = now_us;
            return 1;
        }
    }
    if (l->phase == 1) {
        /* 等待清错生效后依次使能左、右关节 */
        if ((uint32_t)(now_us - l->phase_us) < 20000u) return 0;
        if (!(l->enabled_sent[0] && l->enabled_sent[1])) {
            const unsigned idx = l->enabled_sent[0] ? 1u : 0u;
            const uint8_t d = idx == 0 ? MH_LEG_LEFT_ID : MH_LEG_RIGHT_ID;
            *dev = d; *id = d; *dlc = 8;
            memset(data, 0xff, 7); data[7] = 0xfcu;
            l->enabled_sent[idx] = true;
            l->last_tx_us = now_us;
            return 1;
        }
        /* 使能后立即进入MIT控制，不能等待超过 RID9 超时(20ms) */
        l->phase = 3;
        l->phase_us = now_us;
    }
    if (l->phase == 3) {
        const unsigned idx = l->next_leg & 1u;
        l->next_leg = (uint8_t)(idx ^ 1u);
        const uint8_t d = idx == 0 ? MH_LEG_LEFT_ID : MH_LEG_RIGHT_ID;
        *dev = d; *id = d; *dlc = 8;
        if (!Mc02Can_EncodeDamiaoMIT(l->ramp_pos_rad[idx], 0.0f, l->kp, l->kd, 0.0f,
                                     12.5f, 10.0f, 28.0f, data)) return 0;
        l->last_tx_us = now_us;
        return 2;
    }
    return 0;
}

void mh_legs_tick(MhLegs *l, uint32_t now_us)
{
    if (!l->active) return;
    const float dt = (float)MH_TICK_US * 1e-6f;
    for (unsigned i = 0; i < 2; ++i) {
        /* 位置斜坡向目标靠近 */
        const float diff = l->target_pos_rad[i] - l->ramp_pos_rad[i];
        const float step = l->ramp_rate * dt;
        if (fabsf(diff) <= step) l->ramp_pos_rad[i] = l->target_pos_rad[i];
        else l->ramp_pos_rad[i] += (diff > 0 ? step : -step);
        /* 反馈/温度/状态保护（使能等待阶段不判反馈超时） */
        if (l->phase < 3) continue;
        if ((uint32_t)(now_us - l->phase_us) < 120000u) continue; /* 启动宽限，等首帧MIT反馈 */
        if (!l->fb_valid[i] || (uint32_t)(now_us - l->last_fb_us[i]) > MH_LEG_FB_TIMEOUT_US) {
            l->fault = 1; l->active = false; return;
        }
        if (l->temp_mos[i] >= MH_LEG_TEMP_FAULT_C || l->temp_rotor[i] >= MH_LEG_TEMP_FAULT_C) { l->fault = 2; l->active = false; return; }
        if (l->status[i] > 1) { l->fault = 3; l->active = false; return; }
        if (fabsf(l->cur_pos_rad[i] - l->ramp_pos_rad[i]) > 0.8f) {
            l->fault = 4; l->active = false; return;
        }
    }
}
