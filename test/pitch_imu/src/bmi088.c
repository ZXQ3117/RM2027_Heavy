#include "bmi088.h"
#include "main.h"
#include <math.h>
#include <string.h>

/* 车体轴映射：实测车头下沉时原旧roll轴(atan2(ay,az))增大 => 妙板相对车体旋转90°：
 *   car_pitch = -old_roll（抬头为正；车头下沉为负）
 *   car_roll  = old_pitch（左右方向待现场再确认符号）
 * 已记住的水平平衡零位（旧轴 raw: pitch=-0.0030, roll=-0.0152）：
 *   car_pitch_zero = +0.0152 rad, car_roll_zero = -0.0030 rad */
#define PITCH_IMU_DEFAULT_ZERO_PITCH_RAD (0.0f)
#define PITCH_IMU_DEFAULT_ZERO_ROLL_RAD  (0.0f)

#define PIN_CS_ACCEL 0u  /* PC0 */
#define PIN_MOSI     1u  /* PC1 */
#define PIN_MISO     2u  /* PC2 */
#define PIN_CS_GYRO  3u  /* PC3 */
#define PIN_SCK      13u /* PB13 */

static inline void delay_half(void)
{
    for (volatile int i = 0; i < 24; ++i) __NOP();
}
static inline void pin_set(GPIO_TypeDef *port, uint32_t pin, bool high)
{
    if (high) port->BSRR = 1u << pin;
    else port->BSRR = 1u << (pin + 16u);
}
static inline void cs_accel(bool high) { pin_set(GPIOC, PIN_CS_ACCEL, high); }
static inline void cs_gyro(bool high)  { pin_set(GPIOC, PIN_CS_GYRO, high); }
static inline void mosi(bool high)     { pin_set(GPIOC, PIN_MOSI, high); }
static inline bool miso(void)          { return (GPIOC->IDR & (1u << PIN_MISO)) != 0u; }
static inline void sck(bool high)      { pin_set(GPIOB, PIN_SCK, high); }

/* SPI mode3：CPOL=1 idle高，CPHA=1 在上升沿采样 */
static uint8_t spi_byte(uint8_t tx)
{
    uint8_t rx = 0u;
    for (int b = 7; b >= 0; --b) {
        mosi((tx >> b) & 1u);
        sck(false);
        delay_half();
        sck(true);
        delay_half();
        rx = (uint8_t)((rx << 1) | (miso() ? 1u : 0u));
    }
    return rx;
}

static void gyro_read(uint8_t reg, uint8_t *data, unsigned len)
{
    cs_gyro(false);
    (void)spi_byte((uint8_t)(reg | 0x80u));
    for (unsigned i = 0; i < len; ++i) data[i] = spi_byte(0u);
    cs_gyro(true);
}
static void gyro_write(uint8_t reg, uint8_t val)
{
    cs_gyro(false);
    (void)spi_byte(reg);
    (void)spi_byte(val);
    cs_gyro(true);
}
static void accel_read(uint8_t reg, uint8_t *data, unsigned len)
{
    cs_accel(false);
    (void)spi_byte((uint8_t)(reg | 0x80u));
    (void)spi_byte(0u); /* 加速度计读需一个哑字节 */
    for (unsigned i = 0; i < len; ++i) data[i] = spi_byte(0u);
    cs_accel(true);
}
static void accel_write(uint8_t reg, uint8_t val)
{
    cs_accel(false);
    (void)spi_byte(reg);
    (void)spi_byte(val);
    cs_accel(true);
}
static void delay_ms(uint32_t ms) { HAL_Delay(ms); }

static void hw_gpio_init(void)
{
    RCC->AHB4ENR |= RCC_AHB4ENR_GPIOCEN | RCC_AHB4ENR_GPIOBEN;
    (void)RCC->AHB4ENR;
    /* PC0 PC3 PC1 输出推挽，PC2 输入，初始全部高（CS 空闲高、SCK 空闲高） */
    GPIOC->BSRR = (1u << PIN_CS_ACCEL) | (1u << PIN_CS_GYRO) | (1u << PIN_MOSI);
    GPIOB->BSRR = 1u << PIN_SCK;
    GPIOC->MODER = (GPIOC->MODER & ~((3u << (2 * PIN_CS_ACCEL)) | (3u << (2 * PIN_MOSI)) |
                                     (3u << (2 * PIN_CS_GYRO)) | (3u << (2 * PIN_MISO)))) |
                   (1u << (2 * PIN_CS_ACCEL)) | (1u << (2 * PIN_MOSI)) | (1u << (2 * PIN_CS_GYRO));
    GPIOC->OTYPER &= ~((1u << PIN_CS_ACCEL) | (1u << PIN_CS_GYRO) | (1u << PIN_MOSI));
    GPIOC->OSPEEDR |= (3u << (2 * PIN_CS_ACCEL)) | (3u << (2 * PIN_CS_GYRO)) |
                      (3u << (2 * PIN_MOSI)) | (3u << (2 * PIN_SCK));
    GPIOB->MODER = (GPIOB->MODER & ~(3u << (2 * PIN_SCK))) | (1u << (2 * PIN_SCK));
    GPIOB->OTYPER &= ~(1u << PIN_SCK);
    GPIOB->OSPEEDR |= 3u << (2 * PIN_SCK);
}

static bool hw_init(Bmi088Imu *imu)
{
    hw_gpio_init();
    cs_accel(true); cs_gyro(true); sck(true);
    uint8_t id = 0u;
    accel_read(0x00u, &id, 1u); delay_ms(2);
    accel_read(0x00u, &id, 1u);
    accel_write(0x7Eu, 0xB6u); delay_ms(40);
    accel_read(0x00u, &id, 1u); delay_ms(1);
    accel_read(0x00u, &id, 1u);
    imu->accel_id = id;
    bool acc_ok = (id == 0x1Eu);
    if (acc_ok) {
        static const uint8_t regs[][2] = {{0x7Du,0x04u},{0x7Cu,0x00u},{0x40u,0xABu},{0x41u,0x01u},{0x53u,0x08u},{0x58u,0x04u}};
        for (unsigned i = 0; i < sizeof regs / sizeof regs[0]; ++i) { accel_write(regs[i][0], regs[i][1]); delay_ms(2); }
    }
    gyro_read(0x00u, &id, 1u); delay_ms(1);
    gyro_read(0x00u, &id, 1u);
    imu->gyro_id = id;
    if (id == 0x0Fu) {
        gyro_write(0x14u, 0xB6u); delay_ms(30);
        static const uint8_t regs[][2] = {{0x0Fu,0x00u},{0x10u,0x81u},{0x11u,0x00u},{0x15u,0x80u},{0x16u,0x00u},{0x18u,0x01u}};
        for (unsigned i = 0; i < sizeof regs / sizeof regs[0]; ++i) gyro_write(regs[i][0], regs[i][1]);
    }
    bool gyro_ok = (id == 0x0Fu);
    imu->ready = acc_ok && gyro_ok;
    if (!imu->ready) imu->errors |= 1u;
    return imu->ready;
}

void pitch_imu_init(Bmi088Imu *imu, uint32_t now_us)
{
    memset(imu, 0, sizeof *imu);
    imu->last_poll_us = now_us;
    (void)hw_init(imu);
}

static int16_t le16(const uint8_t *b) { return (int16_t)((uint16_t)b[0] | ((uint16_t)b[1] << 8)); }

static void reset_calib(Bmi088Imu *imu)
{
    imu->calib_count = 0u;
    imu->calibrated = false;
    imu->valid = false;
    for (int i = 0; i < 3; ++i) { imu->calib_sum[i] = 0.0f; imu->calib_min[i] = 1e9f; imu->calib_max[i] = -1e9f; }
}

void pitch_imu_poll(Bmi088Imu *imu, uint32_t now_us)
{
    if (imu == NULL || !imu->ready) return;
    if ((uint32_t)(now_us - imu->last_poll_us) < PITCH_IMU_POLL_US) return;
    imu->last_poll_us = now_us;
    uint8_t gb[6] = {0}, ab[6] = {0};
    gyro_read(0x02u, gb, 6u);
    accel_read(0x12u, ab, 6u);
    for (int i = 0; i < 3; ++i) {
        imu->gyro_raw[i] = le16(&gb[2 * i]);
        imu->accel_raw[i] = le16(&ab[2 * i]);
        imu->gyro_rate[i] = (float)imu->gyro_raw[i] * 0.00106526443f;
        imu->accel[i] = (float)imu->accel_raw[i] * 0.00179443359375f;
    }
    imu->samples++;
    if (!imu->calibrated) {
        /* 静止零偏标定：三轴峰峰超限重新开始 */
        for (int i = 0; i < 3; ++i) {
            const float g = imu->gyro_rate[i];
            if (imu->calib_count == 0u) { imu->calib_sum[i] = 0.0f; imu->calib_min[i] = g; imu->calib_max[i] = g; }
            if (g < imu->calib_min[i]) imu->calib_min[i] = g;
            if (g > imu->calib_max[i]) imu->calib_max[i] = g;
            imu->calib_sum[i] += g;
        }
        bool spread_ok = true;
        for (int i = 0; i < 3; ++i)
            if (imu->calib_max[i] - imu->calib_min[i] > PITCH_IMU_CALIB_SPREAD) spread_ok = false;
        if (!spread_ok) {
            imu->calib_restarts++;
            reset_calib(imu);
            /* 保留上面样本作为新窗口首样本 */
            for (int i = 0; i < 3; ++i) {
                const float g = imu->gyro_rate[i];
                imu->calib_sum[i] = g; imu->calib_min[i] = g; imu->calib_max[i] = g;
            }
            imu->calib_count = 1u;
        } else {
            imu->calib_count++;
            if (imu->calib_count >= PITCH_IMU_CALIB_SAMPLES) {
                for (int i = 0; i < 3; ++i) imu->bias[i] = imu->calib_sum[i] / (float)imu->calib_count;
                for (int i = 0; i < 3; ++i) imu->gyro_rate[i] -= imu->bias[i];
                const float ax = imu->accel[0], ay = imu->accel[1], az = imu->accel[2];
                imu->pitch_acc = -atan2f(ay, az);                         /* car pitch 抬头+ */
                imu->roll_acc  = atan2f(-ax, sqrtf(ay * ay + az * az));   /* car roll */
                imu->pitch = imu->pitch_acc; imu->roll = imu->roll_acc; imu->yaw = 0.0f;
                imu->calibrated = true; imu->valid = true; imu->last_sample_us = now_us;
                imu->pitch_zero = PITCH_IMU_DEFAULT_ZERO_PITCH_RAD;
                imu->roll_zero = PITCH_IMU_DEFAULT_ZERO_ROLL_RAD;
                imu->yaw_zero = 0.0f; imu->zero_valid = true;
                imu->pitch_rel = imu->pitch - imu->pitch_zero;
                imu->roll_rel = imu->roll - imu->roll_zero;
                imu->yaw_rel = 0.0f;
                imu->pitch_rate = imu->gyro_rate[1]; imu->roll_rate = imu->gyro_rate[0]; imu->yaw_rate = imu->gyro_rate[2];
            }
        }
        return;
    }
    const float gx = imu->gyro_rate[0] - imu->bias[0];
    const float gy = imu->gyro_rate[1] - imu->bias[1];
    const float gz = imu->gyro_rate[2] - imu->bias[2];
    /* 车体轴：pitch 绕传感器X(=-gx)，roll 绕传感器Y(=gy)，yaw=gz */
    const float car_pitch_rate = -gx;
    const float car_roll_rate = gy;
    imu->pitch_rate = car_pitch_rate; imu->roll_rate = car_roll_rate; imu->yaw_rate = gz;
    float dt = (float)(uint32_t)(now_us - imu->last_sample_us) * 1e-6f;
    if (dt <= 0.0f || dt > 0.05f) dt = 0.01f;
    imu->last_sample_us = now_us;
    imu->yaw += gz * dt;
    const float ax = imu->accel[0], ay = imu->accel[1], az = imu->accel[2];
    const float norm = sqrtf(ax * ax + ay * ay + az * az);
    imu->pitch_acc = -atan2f(ay, az);
    imu->roll_acc  = atan2f(-ax, sqrtf(ay * ay + az * az));
    const float alpha = PITCH_IMU_TAU_S / (PITCH_IMU_TAU_S + dt);
    const float p_pred = imu->pitch + car_pitch_rate * dt;
    const float r_pred = imu->roll + car_roll_rate * dt;
    if (norm > 0.3f * 9.8f && norm < 1.8f * 9.8f) {
        imu->pitch = alpha * p_pred + (1.0f - alpha) * imu->pitch_acc;
        imu->roll = alpha * r_pred + (1.0f - alpha) * imu->roll_acc;
    } else {
        /* 加速度异常时只保留陀螺积分，不用坏加速度修正 */
        imu->pitch = p_pred;
        imu->roll = r_pred;
    }
    if (imu->zero_valid) {
        imu->pitch_rel = imu->pitch - imu->pitch_zero;
        imu->roll_rel = imu->roll - imu->roll_zero;
        imu->yaw_rel = imu->yaw - imu->yaw_zero;
    } else {
        imu->pitch_rel = imu->pitch;
        imu->roll_rel = imu->roll;
        imu->yaw_rel = imu->yaw;
    }
    imu->valid = true;
}

bool pitch_imu_capture_zero(Bmi088Imu *imu)
{
    if (imu == NULL || !imu->ready || !imu->valid || !imu->calibrated) return false;
    imu->pitch_zero = imu->pitch;
    imu->roll_zero = imu->roll;
    imu->yaw_zero = imu->yaw;
    imu->pitch_rel = 0.0f; imu->roll_rel = 0.0f; imu->yaw_rel = 0.0f;
    imu->zero_valid = true;
    return true;
}
