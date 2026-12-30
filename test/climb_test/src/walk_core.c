#include "walk_core.h"
#include <math.h>
#include <string.h>

#define WC_PI 3.14159265358979323846f

float wc_mps_to_rotor_rpm(float mps)
{
    return (mps / WC_WHEEL_RADIUS) * (60.0f / (2.0f * WC_PI)) * WC_MECANUM_GEAR;
}

float wc_rotor_rpm_to_omega(float rotor_rpm)
{
    return rotor_rpm * (2.0f * WC_PI) / (60.0f * WC_MECANUM_GEAR);
}

bool wc_zero_frames_confirmed(uint32_t done_base, uint32_t done_now, bool pending, uint32_t need)
{
    return !pending && need > 0u && (uint32_t)(done_now - done_base) >= need;
}

float wc_brake_only_current(float raw_phys, float omega_radps, float brake_limit)
{
    if (brake_limit <= 0.0f) return 0.0f;
    if (fabsf(omega_radps) < WC_STOP_OMEGA_RADPS) return 0.0f;
    if (!(omega_radps * raw_phys < 0.0f)) return 0.0f; /* 同向=主动推进，禁止 */
    if (raw_phys > brake_limit) return brake_limit;
    if (raw_phys < -brake_limit) return -brake_limit;
    return raw_phys;
}

const char *wc_gate_name(uint8_t code)
{
    static const char *const n[] = {"OK", "LEG_NOT_DISABLED", "LEG_POSE", "TRACK_STATE",
                                    "WHEEL_FB", "POWER", "NOT_STILL", "IMU",
                                    "LEG_TRACK", "HOLD_TIMEOUT", "SUPPORT"};
    return code <= WC_GATE_SUPPORT ? n[code] : "?";
}

void wc_init(WalkCore *w)
{
    memset(w, 0, sizeof *w);
    w->scale = 1.0f;
    w->peak_scale = 1.0f;
}

void wc_reset(WalkCore *w)
{
    wc_init(w);
}

static float ramp_axis(float cur, float tgt, float accel, float decel, float dt)
{
    const float diff = tgt - cur;
    /* 目标幅值增大且同向：按加速度斜坡；减速/回零/换向：按减速度斜坡，
     * 换向先减到0再在下一拍反向加速，避免直接反打。 */
    const bool speeding = (cur == 0.0f || cur * tgt > 0.0f) && fabsf(tgt) > fabsf(cur);
    const float step = (speeding ? accel : decel) * dt;
    if (fabsf(diff) <= step) return tgt;
    return cur + copysignf(step, diff);
}

void wc_step(WalkCore *w, uint32_t dt_us, float tgt_vx, float tgt_vy, float tgt_wz,
             float max_rotor_rpm, const float wheel_omega[WC_WHEELS])
{
    if (dt_us > 20000u) dt_us = 20000u;
    const float dt = (float)dt_us * 1e-6f;
    w->vx = ramp_axis(w->vx, tgt_vx, WC_LIN_ACCEL_MPS2, WC_LIN_DECEL_MPS2, dt);
    w->vy = ramp_axis(w->vy, tgt_vy, WC_LIN_ACCEL_MPS2, WC_LIN_DECEL_MPS2, dt);
    w->wz = ramp_axis(w->wz, tgt_wz, WC_YAW_ACCEL_RADPS2, WC_YAW_DECEL_RADPS2, dt);
    w->ramp_done = fabsf(w->vx - tgt_vx) < 1e-5f && fabsf(w->vy - tgt_vy) < 1e-5f &&
                   fabsf(w->wz - tgt_wz) < 1e-5f;

    const float k = WC_HALF_LW;
    const float v[WC_WHEELS] = {
        w->vx + w->vy + k * w->wz,
        w->vx - w->vy - k * w->wz,
        w->vx + w->vy - k * w->wz,
        w->vx - w->vy + k * w->wz
    };
    float rpm[WC_WHEELS];
    float max_abs = 0.0f;
    for (unsigned i = 0; i < WC_WHEELS; ++i) {
        rpm[i] = wc_mps_to_rotor_rpm(v[i]);
        const float a = fabsf(rpm[i]);
        if (a > max_abs) max_abs = a;
    }
    float limit_rpm = max_rotor_rpm > 0.0f ? max_rotor_rpm : wc_mps_to_rotor_rpm(WC_WHEEL_MAX_MPS);
    w->peak_cmd_rpm = max_abs;
    float scale = 1.0f;
    if (max_abs > limit_rpm && max_abs > 1e-6f) scale = limit_rpm / max_abs;
    w->scale = scale;
    if (scale < w->peak_scale) w->peak_scale = scale;
    w->saturated = scale < 0.9999f;
    if (w->saturated && dt_us > 0u) w->sat_us += dt_us;
    for (unsigned i = 0; i < WC_WHEELS; ++i) {
        w->wheel_rpm[i] = rpm[i] * scale;
        w->wheel_mps[i] = (w->wheel_rpm[i] / (60.0f / (2.0f * WC_PI))) / WC_MECANUM_GEAR * WC_WHEEL_RADIUS;
    }

    /* 实际停稳判定：四轮输出轴角速度 <0.05rad/s 连续150ms */
    bool still = true;
    for (unsigned i = 0; i < WC_WHEELS; ++i)
        if (fabsf(wheel_omega[i]) > WC_STOP_OMEGA_RADPS) still = false;
    if (still) {
        const uint32_t add = dt_us;
        w->still_us = (w->still_us > 0xffffffffu - add) ? 0xffffffffu : w->still_us + add;
    } else {
        w->still_us = 0u;
    }
    w->stopped = w->still_us >= WC_STOP_HOLD_US;
}
