#include "jog_core.h"
#include <math.h>

float jog_raw_to_rad(uint16_t raw)
{
    return ((2.0f * (float)raw / 65535.0f) - 1.0f) * JOG_PMAX_RAD;
}

uint16_t jog_rad_to_raw(float rad)
{
    float v = (rad / JOG_PMAX_RAD + 1.0f) * 0.5f * 65535.0f;
    if (v < 0.0f) v = 0.0f;
    if (v > 65535.0f) v = 65535.0f;
    return (uint16_t)(v + 0.5f);
}

void jog_calc_targets(const float base_rad[2], int32_t steps, float target_rad[2])
{
    /* [0]=左 ID4, [1]=右 ID3；伸腿：左 rad 增，右 rad 减 */
    target_rad[0] = base_rad[0] + (float)steps * JOG_STEP_RAD;
    target_rad[1] = base_rad[1] - (float)steps * JOG_STEP_RAD;
}

bool jog_ramp_toward(float *cur, float target, float max_delta)
{
    const float diff = target - *cur;
    if (fabsf(diff) <= max_delta) {
        *cur = target;
        return true;
    }
    *cur += (diff > 0.0f) ? max_delta : -max_delta;
    return false;
}

int jog_sample_fault(uint8_t status, uint8_t temp_c, float torque_nm,
                     float torque_limit_nm)
{
    if (temp_c >= JOG_TEMP_LIMIT_C) return 1;
    if (status > 1u) return 2;
    if (fabsf(torque_nm) > torque_limit_nm) return 3;
    return 0;
}

bool jog_temp_fault(uint8_t temp_mos_c, uint8_t temp_rotor_c)
{
    return temp_mos_c >= JOG_TEMP_LIMIT_C || temp_rotor_c >= JOG_TEMP_LIMIT_C;
}

bool jog_pos_error_fault(float cur_rad, float ref_rad, float limit_rad)
{
    return fabsf(cur_rad - ref_rad) > limit_rad;
}

float jog_integrate(float integ, float err, float ki, float dt, float limit)
{
    float v = integ + ki * err * dt;
    if (v > limit) v = limit;
    if (v < -limit) v = -limit;
    return v;
}
