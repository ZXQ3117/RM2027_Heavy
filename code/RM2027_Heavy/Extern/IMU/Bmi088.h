/** @file Bmi088.h @brief MC02 板载 BMI088 的双器件身份、电源回读和测温接口。 */
#ifndef BMI088_H
#define BMI088_H  /*!< 防止重复包含 BMI088 采集接口。 */

#include "spi.h"
#include <stdint.h>

typedef enum
{
  BMI088_PROBE,       /*!< 上电或故障后等待探测。 */
  BMI088_POWER_WAIT,  /*!< 已使能加速度计，等待第二次电源写入。 */
  BMI088_SAMPLING     /*!< 已进入活动模式，等待下一次测温。 */
} Bmi088Phase;

typedef enum
{
  BMI088_IDLE,        /*!< 轮询没有产生新报告。 */
  BMI088_READY,       /*!< 已写完电源配置，尚未取得新温度。 */
  BMI088_SAMPLE,      /*!< 本轮已通过身份、电源和温度范围检查。 */
  BMI088_SPI_ERROR,   /*!< SPI 传输失败。 */
  BMI088_ID_ERROR,    /*!< 任一器件身份不符。 */
  BMI088_POWER_ERROR, /*!< 电源回读不符。 */
  BMI088_RANGE_ERROR  /*!< 本轮取得了原始温度，但超出工作范围。 */
} Bmi088Event;

typedef struct
{
  SPI_HandleTypeDef *spi; /*!< 初始化时绑定的常驻 SPI2 句柄。 */
  Bmi088Phase phase;      /*!< 由轮询更新的采集阶段。 */
  uint32_t lastMs;        /*!< 上次操作结束时的 HAL 毫秒时标。 */
  uint8_t accId;          /*!< 本次探测或采样读到的加速度计 ID，未读到时为 0。 */
  uint8_t gyroId;         /*!< 本次探测或采样读到的陀螺仪 ID，未读到时为 0。 */
  int32_t milliC;         /*!< 新温度，单位 0.001 ℃，仅 SAMPLE 和 RANGE_ERROR 事件可用。 */
} Bmi088;

/** @brief 板级启动时释放片选并准备首次探测，不在初始化过程中等待传感器。
 * @param[out] sensor 非空采集实例，保留至任务结束。
 * @param[in,out] spi 已初始化且在运行期间有效的 SPI2 句柄。
 */
void Bmi088_Init(Bmi088 *sensor, SPI_HandleTypeDef *spi);

/** @brief 板级任务每轮检查时间，到期后推进一次电源配置或测温。
 * @param[in,out] sensor 已初始化的非空实例，失败后自动安排重试。
 * @return 本轮事件。IDLE 不代表新样本，失败时禁止沿用旧温度。
 */
Bmi088Event Bmi088_Poll(Bmi088 *sensor);

/** @brief 生成供正式与专项串口共用的故障原因。
 * @param[in] event 本轮采集事件。
 * @return 只读静态字符串，非故障事件返回 "none"。
 */
const char *Bmi088_Reason(Bmi088Event event);

#endif
