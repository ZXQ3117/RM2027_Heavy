/** @file ImuHeater.c @brief 纯 C 温控和保护，不启动 PWM，不发送 CAN 报文。 */
#include "ImuHeater.h"
#include <math.h>
#include <stddef.h>

#define KP_TICKS_PER_C      110.0f  /*!< 仿真比例增益，PWM 计数/摄氏度。 */
#define KI_TICKS_PER_C_S      8.0f  /*!< 仿真积分增益，PWM 计数/(摄氏度·秒)。 */
#define SENSOR_MIN_C        (-40.0f) /*!< 接受的最低 BMI088 工作温度，摄氏度。 */
#define TIME_HALF_RANGE     0x80000000UL /*!< 毫秒时钟半圈，区分更新和倒退。 */

/** @brief 把 value 限制在可用 PWM 计数内，返回浮点计数，供积分和总输出共用。 */
static float LimitTicks(float value)
{
  if (value < 0.0f) return 0.0f;
  if (value > (float)HEATER_MAX_TICKS) return (float)HEATER_MAX_TICKS;
  return value;
}


/** @brief 在 nowMs 清掉实例 heater 的残余积分和输出，记录关断原因 state。 */
static void StopHeating(ImuHeater *heater, ImuHeaterState state, uint32_t nowMs)
{
  heater->state = state;
  heater->lastMs = nowMs;
  heater->integral = 0.0f;
  heater->compare = 0U;
}


/** @brief 将实例 heater 置于等待测温状态，以 nowMs 作为新样本起点。 */
void ImuHeater_Init(ImuHeater *heater, uint32_t nowMs)
{
  StopHeating(heater, HEATER_WAIT_SAMPLE, nowMs);
}


/** @brief 处理 sample 并以 nowMs 检查超时，更新 heater，返回有保护的 PWM 计数。 */
uint16_t ImuHeater_Poll(ImuHeater *heater, uint32_t nowMs, const ImuTemperature *sample)
{
  if (heater == NULL || heater->state == HEATER_OVERTEMP) return 0U;

  /* 不依赖新样本触发超时。清零后只接受关断时刻之后取得的测温。 */
  if (heater->state == HEATER_REGULATING && nowMs - heater->lastMs >= HEATER_TIMEOUT_MS)
    StopHeating(heater, HEATER_SENSOR_FAULT, nowMs);

  if (sample == NULL) return heater->compare;

  if (!sample->valid || !isfinite(sample->celsius) || sample->celsius < SENSOR_MIN_C)
  {
    StopHeating(heater, HEATER_SENSOR_FAULT, nowMs);
    return 0U;
  }
  /* 有效的高温报告优先锁定，包括超过传感器工作范围的有限高值。 */
  if (sample->celsius >= HEATER_TRIP_C)
  {
    StopHeating(heater, HEATER_OVERTEMP, nowMs);
    return 0U;
  }
  if (nowMs - sample->timeMs >= HEATER_TIMEOUT_MS)
  {
    StopHeating(heater, HEATER_SENSOR_FAULT, nowMs);
    return 0U;
  }

  uint32_t elapsedMs = sample->timeMs - heater->lastMs;
  if (elapsedMs == 0U) return heater->compare; /* 重复测温不刷新时标、不重复积分。 */
  if (elapsedMs >= TIME_HALF_RANGE)
  {
    StopHeating(heater, HEATER_SENSOR_FAULT, nowMs);
    return 0U;
  }

  float error = HEATER_TARGET_C - sample->celsius;
  float proportional = KP_TICKS_PER_C * error;
  if (heater->state == HEATER_REGULATING)
  {
    float previous = proportional + heater->integral;
    /* 饱和时停止沿饱和方向积分，避免升温期间积累过大的余热指令。 */
    if (!((previous >= HEATER_MAX_TICKS && error > 0.0f) ||
          (previous <= 0.0f && error < 0.0f)))
      heater->integral = LimitTicks(heater->integral +
                                     KI_TICKS_PER_C_S * error * ((float)elapsedMs / 1000.0f));
  }
  heater->compare = (uint16_t)(LimitTicks(proportional + heater->integral) + 0.5f);
  heater->state = HEATER_REGULATING;
  heater->lastMs = sample->timeMs;
  return heater->compare;
}
