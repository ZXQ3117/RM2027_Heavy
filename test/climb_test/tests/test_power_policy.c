/* TASK-027 第9-10节：功率实际输出系数与限矩档 原构建/step构建对照回归 */
#include "cm_core.h"
#include <math.h>
#include <stdio.h>
static int fails = 0;
#define CHECK(c) do { if (!(c)) { printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #c); fails++; } } while (0)

int main(void)
{
    /* 无模型/实测、低于40W、40-50W(约0.83)、超过50W(0)、模型冲突(0) */
    const float advised[5] = {0.0f, 1.0f, 0.8333f, 0.0f, 0.0f};
    const bool valid[5] = {false, true, true, true, false};
#if defined(CM_STEP_POLICY)
    /* 测试构建：模式5全部阶段实际输出系数1.0，功率/超限/过期/冲突计算状态不伪造 */
    CHECK(fabsf(cm_power_output_scale(CM_MODE_CLIMB, CM_STAGE_A, false, 0.0f) - 1.0f) < 1e-6f);
    CHECK(fabsf(cm_power_output_scale(CM_MODE_CLIMB, CM_STAGE_B, false, 0.0f) - 1.0f) < 1e-6f);
    for (int i = 0; i < 5; ++i) {
        for (uint8_t st = CM_STAGE_A; st <= CM_STAGE_F; ++st)
            CHECK(fabsf(cm_power_output_scale(CM_MODE_CLIMB, st, valid[i], advised[i]) - 1.0f) < 1e-6f);
    }
    /* 退出模式5恢复原策略：模式1/4等使用建议缩放；无有效值旧逻辑保持1.0(行走门禁另由g_walk_power_scale=0) */
    CHECK(fabsf(cm_power_output_scale(CM_MODE_WHEEL, 0, true, 0.8333f) - 0.8333f) < 1e-4f);
    CHECK(fabsf(cm_power_output_scale(CM_MODE_WALK, 0, true, 0.0f) - 0.0f) < 1e-6f);
    CHECK(fabsf(cm_power_output_scale(CM_MODE_MANUAL, 0, true, 0.8333f) - 0.8333f) < 1e-4f);
    CHECK(fabsf(cm_power_output_scale(CM_MODE_RC, 0, false, 0.0f) - 1.0f) < 1e-6f);
    /* 第10节：step构建模式5最高档4.0；模式2/其他模式2.0；退出模式5 gear变化恢复2.0 */
    CHECK(fabsf(cm_torque_tier_for_mode(3, CM_MODE_CLIMB) - 4.0f) < 1e-5f);
    CHECK(fabsf(cm_torque_tier_for_mode(2, CM_MODE_CLIMB) - 1.5f) < 1e-5f);
    CHECK(fabsf(cm_torque_tier_for_mode(3, CM_MODE_MANUAL) - 2.0f) < 1e-5f);
    CHECK(fabsf(cm_torque_tier_for_mode(3, CM_MODE_WHEEL) - 2.0f) < 1e-5f);
#else
    (void)valid; (void)advised;
    /* 原构建/其他：模式5无有效功率B起封锁；有效时按建议缩放；最高档2.0 */
    CHECK(fabsf(cm_power_output_scale(CM_MODE_CLIMB, CM_STAGE_A, false, 0.0f) - 1.0f) < 1e-6f);
    CHECK(fabsf(cm_power_output_scale(CM_MODE_CLIMB, CM_STAGE_B, false, 0.0f) - 0.0f) < 1e-6f);
    CHECK(fabsf(cm_power_output_scale(CM_MODE_CLIMB, CM_STAGE_B, true, 0.8333f) - 0.8333f) < 1e-4f);
    CHECK(fabsf(cm_power_output_scale(CM_MODE_CLIMB, CM_STAGE_B, true, 0.0f) - 0.0f) < 1e-6f);
    CHECK(fabsf(cm_torque_tier_for_mode(3, CM_MODE_CLIMB) - 2.0f) < 1e-5f);
    CHECK(fabsf(cm_torque_tier_for_mode(3, CM_MODE_MANUAL) - 2.0f) < 1e-5f);
#endif
    if (fails) { printf("FAILED %d\n", fails); return 1; }
    printf("ok power policy %s\n",
#if defined(CM_STEP_POLICY)
           "step"
#else
           "old"
#endif
    );
    return 0;
}
