/** @file Bmi088.c @brief 正式板1与只读专项共用的 SPI2 采集流程。 */
#include "Bmi088.h"
#include <stdbool.h>
#include <string.h>

#define ACC_ID         0x1EU    /*!< 加速度计身份寄存器的期望值。 */
#define GYRO_ID        0x0FU    /*!< 陀螺仪身份寄存器的期望值。 */
#define TEMP_MSB       0x22U    /*!< 加速度计温度高字节地址，下一地址为低字节。 */
#define POWER_CONF     0x7CU    /*!< 加速度计电源配置，活动模式写 0。 */
#define POWER_CTRL     0x7DU    /*!< 加速度计电源控制，位 2 置位启用采样。 */
#define ACC_ENABLE     0x04U    /*!< 加速度计电源使能位。 */
#define REPORT_MS      1500U    /*!< 温度报告及故障重试间隔，ms。 */
#define POWER_WAIT_MS 6U    /*!< HAL 毫秒时钟多留一拍，保证电源切换至少等待 5 ms。 */
#define SPI_TIMEOUT_MS 5U       /*!< 单次短 SPI 事务的软件等待上限，ms。 */

/** @brief 板级任务对单个器件完成一次片选事务，成功或失败后均拉高片选。
 * @param[in] accel true 选加速度计，false 选陀螺仪。
 * @param[in] tx 待发送字节，调用期间有效。
 * @param[out] rx 与 tx 等长的接收区，失败时内容不可使用。
 * @param[in] size 本次全双工传输的字节数。
 * @return HAL_OK 表示总线事务完成，器件身份另行核对。
 */
static HAL_StatusTypeDef Transfer(Bmi088 *sensor, bool accel, uint8_t *tx, uint8_t *rx, uint16_t size)
{
  GPIO_TypeDef *port = accel ? ACC_CS_GPIO_Port : GYRO_CS_GPIO_Port;
  const uint16_t pin = accel ? ACC_CS_Pin : GYRO_CS_Pin;
  HAL_GPIO_WritePin(port, pin, GPIO_PIN_RESET);
  HAL_StatusTypeDef result = HAL_SPI_TransmitReceive(sensor->spi, tx, rx, size, SPI_TIMEOUT_MS);
  HAL_GPIO_WritePin(port, pin, GPIO_PIN_SET);
  return result;
}


/** @brief 连续读一个或两个寄存器，加速度计在地址后多返回一个占位字节。
 * @param[in] accel true 读加速度计，false 读陀螺仪。
 * @param[in] reg 首个寄存器地址。
 * @param[out] data 至少 count 字节，仅在成功时改写。
 * @param[in] count 读取长度，1 或 2 字节。
 * @return true 表示有效载荷已复制。
 */
static bool ReadRegisters(Bmi088 *sensor, bool accel, uint8_t reg, uint8_t *data, uint8_t count)
{
  uint8_t tx[4] = {(uint8_t)(reg | 0x80U)};
  uint8_t rx[4];
  const uint8_t offset = accel ? 2U : 1U;
  if (!data || count == 0U || count > 2U) return false;
  if (Transfer(sensor, accel, tx, rx, offset + count) != HAL_OK) return false;
  memcpy(data, rx + offset, count);
  return true;
}


/** @brief 初始化阶段写入加速度计采样电源寄存器。
 * @param[in] reg 电源寄存器地址。 @param[in] value 单字节配置值。
 * @return true 表示 SPI 传输完成，生效状态在采样时读回。
 */
static bool WritePower(Bmi088 *sensor, uint8_t reg, uint8_t value)
{
  uint8_t tx[2] = {reg, value}, rx[2];
  return Transfer(sensor, true, tx, rx, sizeof tx) == HAL_OK;
}


/** @brief 仅清除采集状态，保证两路片选空闲为高。 */
void Bmi088_Init(Bmi088 *sensor, SPI_HandleTypeDef *spi)
{
  *sensor = (Bmi088){.spi = spi, .phase = BMI088_PROBE, .lastMs = HAL_GetTick()};
  HAL_GPIO_WritePin(ACC_CS_GPIO_Port, ACC_CS_Pin, GPIO_PIN_SET);
  HAL_GPIO_WritePin(GYRO_CS_GPIO_Port, GYRO_CS_Pin, GPIO_PIN_SET);
}


/** @brief 对 sensor 执行当前到期步骤，返回事件。每次重新探测前先做一次 SPI 模式切换读。 */
static Bmi088Event Advance(Bmi088 *sensor)
{
  if (sensor->phase == BMI088_POWER_WAIT)
  {
    if (!WritePower(sensor, POWER_CONF, 0U)) return BMI088_SPI_ERROR;
    sensor->phase = BMI088_SAMPLING;
    return BMI088_READY;
  }

  uint8_t discard, temp[2], power, conf;
  sensor->accId = 0U;
  sensor->gyroId = 0U;
  if (sensor->phase == BMI088_PROBE && !ReadRegisters(sensor, true, 0, &discard, 1))
    return BMI088_SPI_ERROR;
  if (!ReadRegisters(sensor, true, 0, &sensor->accId, 1) ||
      !ReadRegisters(sensor, false, 0, &sensor->gyroId, 1)) return BMI088_SPI_ERROR;
  if (sensor->accId != ACC_ID || sensor->gyroId != GYRO_ID) return BMI088_ID_ERROR;

  if (sensor->phase == BMI088_PROBE)
  {
    if (!WritePower(sensor, POWER_CTRL, ACC_ENABLE)) return BMI088_SPI_ERROR;
    sensor->phase = BMI088_POWER_WAIT;
    return BMI088_IDLE;
  }

  if (!ReadRegisters(sensor, true, POWER_CTRL, &power, 1) ||
      !ReadRegisters(sensor, true, POWER_CONF, &conf, 1)) return BMI088_SPI_ERROR;
  if (power != ACC_ENABLE || conf != 0U) return BMI088_POWER_ERROR;
  if (!ReadRegisters(sensor, true, TEMP_MSB, temp, 2)) return BMI088_SPI_ERROR;

  int raw = ((int)temp[0] << 3) | (temp[1] >> 5);
  if (raw >= 1024) raw -= 2048; /* 温度为 11 位补码，零点 23 ℃，每格 0.125 ℃。 */
  sensor->milliC = 23000 + raw * 125;
  if (sensor->milliC < -40000 || sensor->milliC > 85000) return BMI088_RANGE_ERROR;
  return BMI088_SAMPLE;
}


/** @brief 用操作结束时标安排下一步，电源写入间隔内直接返回，留给 CAN3 和遥控服务。 */
Bmi088Event Bmi088_Poll(Bmi088 *sensor)
{
  uint32_t waitMs = sensor->phase == BMI088_POWER_WAIT ? POWER_WAIT_MS : REPORT_MS;
  if (HAL_GetTick() - sensor->lastMs < waitMs) return BMI088_IDLE;

  Bmi088Event event = Advance(sensor);
  sensor->lastMs = HAL_GetTick();
  if (event != BMI088_IDLE && event != BMI088_READY && event != BMI088_SAMPLE)
    sensor->phase = BMI088_PROBE;
  return event;
}


/** @brief 把采集故障映射为串口字段，正常采集和等待阶段均无故障。 */
const char *Bmi088_Reason(Bmi088Event event)
{
  switch (event)
  {
    case BMI088_SPI_ERROR: return "spi";
    case BMI088_ID_ERROR: return "chip_id";
    case BMI088_POWER_ERROR: return "power";
    case BMI088_RANGE_ERROR: return "range";
    default: return "none";
  }
}
