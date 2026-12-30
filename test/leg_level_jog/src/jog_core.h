#ifndef JOG_CORE_H
#define JOG_CORE_H

/* TASK-024 后腿关节 1° 步进点动 —— 纯逻辑辅助（可主机测试，无 HAL）
 * 左关节 CAN3 ID4：raw 增大 = 伸腿；右关节 CAN3 ID3：raw 减小 = 伸腿。
 * 每步 1°（输出轴），左 raw/rad 增，右 raw/rad 减。 */

#include <stdbool.h>
#include <stdint.h>

#define JOG_STEP_DEG       1.0f
#define JOG_STEP_RAD       0.017453292519943295f
#define JOG_PMAX_RAD       12.5f
#define JOG_VMAX_RADPS     10.0f
#define JOG_TMAX_NM        28.0f
#define JOG_RAW_PER_RAD    2621.4f /* 65535 / (2*12.5) */
#define JOG_ID_LEFT        4u
#define JOG_ID_RIGHT       3u
#define JOG_TEMP_LIMIT_C   80u

float jog_raw_to_rad(uint16_t raw);
uint16_t jog_rad_to_raw(float rad);
/* steps>0 = 伸腿：左 +steps°，右 -steps°；steps<0 反向。 */
void jog_calc_targets(const float base_rad[2], int32_t steps, float target_rad[2]);
/* 单次斜坡：cur 向 target 最多移动 max_delta，返回是否到达。 */
bool jog_ramp_toward(float *cur, float target, float max_delta);
/* 单关节单样本保护返回：0=正常，1=温度过高，2=状态故障，3=力矩超限。 */
int jog_sample_fault(uint8_t status, uint8_t temp_c, float torque_nm,
                     float torque_limit_nm);
/* TASK-025：MOS/转子任一 ≥JOG_TEMP_LIMIT_C 返回 true（80°C 故障退出，79°C 正常）。 */
bool jog_temp_fault(uint8_t temp_mos_c, uint8_t temp_rotor_c);
/* 位置跟踪误差保护：返回 true 表示误差已超过 limit。 */
bool jog_pos_error_fault(float cur_rad, float ref_rad, float limit_rad);
/* 位置误差积分前馈（N·m）：integ += ki*err*dt，钳位 ±limit。 */
float jog_integrate(float integ, float err, float ki, float dt, float limit);

#endif
