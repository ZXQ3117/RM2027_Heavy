#include "jog_core.h"
#include <math.h>
#include <stdio.h>
#include <string.h>
static int fails = 0;
#define CHECK(c) do { if (!(c)) { printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); fails++; } } while (0)
int main(void)
{
    /* conversion */
    CHECK(fabsf(jog_raw_to_rad(32768)) < 1e-3f);
    CHECK(fabsf(jog_raw_to_rad(65535) - 12.5f) < 1e-2f);
    uint16_t r = jog_rad_to_raw(0.5f);
    CHECK(fabsf(jog_raw_to_rad(r) - 0.5f) < 0.003f);
    /* 1 degree = ~46 raw counts */
    uint16_t r2 = jog_rad_to_raw(jog_raw_to_rad(34004) + JOG_STEP_RAD);
    CHECK((int)r2 - 34004 >= 45 && (int)r2 - 34004 <= 47);

    /* step directions */
    float base[2] = {0.5f, -1.0f}, tgt[2] = {0};
    jog_calc_targets(base, +2, tgt);
    CHECK(fabsf(tgt[0] - (0.5f + 2.0f * JOG_STEP_RAD)) < 1e-5f);
    CHECK(fabsf(tgt[1] - (-1.0f - 2.0f * JOG_STEP_RAD)) < 1e-5f);
    jog_calc_targets(base, -1, tgt);
    CHECK(fabsf(tgt[0] - (0.5f - JOG_STEP_RAD)) < 1e-5f);
    CHECK(fabsf(tgt[1] - (-1.0f + JOG_STEP_RAD)) < 1e-5f);

    /* ramp limit and arrival */
    float cur = 0.0f;
    CHECK(!jog_ramp_toward(&cur, 0.1f, 0.01f));
    CHECK(fabsf(cur - 0.01f) < 1e-6f);
    float cur2 = 0.0f;
    CHECK(jog_ramp_toward(&cur2, 0.005f, 0.01f));
    CHECK(fabsf(cur2 - 0.005f) < 1e-6f);
    float cur3 = 0.0f;
    CHECK(!jog_ramp_toward(&cur3, -0.1f, 0.01f));
    CHECK(fabsf(cur3 + 0.01f) < 1e-6f);

    /* protection */
    CHECK(jog_sample_fault(1, 20, 0.0f, 24.0f) == 0);
    CHECK(jog_sample_fault(1, 65, 0.0f, 24.0f) == 0);
    CHECK(jog_sample_fault(1, 79, 0.0f, 24.0f) == 0);
    CHECK(jog_sample_fault(1, 80, 0.0f, 24.0f) == 1);
    /* TASK-025: MOS/转子双字段 79/80 边界 */
    CHECK(!jog_temp_fault(79, 79));
    CHECK(jog_temp_fault(80, 79));
    CHECK(jog_temp_fault(79, 80));
    CHECK(jog_temp_fault(80, 80));
    CHECK(jog_sample_fault(2, 20, 0.0f, 24.0f) == 2);
    CHECK(jog_sample_fault(1, 20, -25.0f, 24.0f) == 3);
    CHECK(jog_sample_fault(1, 20, 24.0f, 24.0f) == 0);
    CHECK(jog_pos_error_fault(0.51f, 0.0f, 0.5f));
    CHECK(!jog_pos_error_fault(0.49f, 0.0f, 0.5f));
    /* integral feedforward clamp & direction */
    float iv = 0.0f;
    iv = jog_integrate(iv, 0.01745f, 1500.0f, 0.1f, 20.0f);
    CHECK(iv > 2.5f && iv < 2.7f);
    iv = jog_integrate(19.0f, 0.1f, 1500.0f, 1.0f, 20.0f);
    CHECK(iv == 20.0f);
    iv = jog_integrate(-19.0f, -0.1f, 1500.0f, 1.0f, 20.0f);
    CHECK(iv == -20.0f);
    if (fails == 0) printf("ok jog_core host tests\n");
    return fails ? 1 : 0;
}
