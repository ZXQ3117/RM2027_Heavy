#ifndef PITCH_IMU_H
#define PITCH_IMU_H
#include <stdbool.h>
#include <stdint.h>

/* 板载 BMI088（MC02 SPI2 复用引脚：PC0加速计CS/PC3陀螺CS/PC1 MOSI/PC2 MISO/PB13 SCK，GPIO 位操作）
 * 输出车体俯仰/横滚互补滤波姿态；首次静止样本零偏标定完成前 valid=false。 */
#define PITCH_IMU_POLL_US       10000u
#define PITCH_IMU_TIMEOUT_US    100000u
#define PITCH_IMU_CALIB_SAMPLES 200u
#define PITCH_IMU_CALIB_SPREAD  0.15f /* rad/s 三轴峰峰上限 */
#define PITCH_IMU_TAU_S         2.0f

typedef struct {
    bool ready;     /* 硬件 ID/配置成功 */
    bool valid;     /* 已标定且样本新鲜 */
    bool calibrated;
    uint32_t errors;
    uint32_t samples;
    uint8_t accel_id, gyro_id;
    uint32_t last_poll_us, last_sample_us;
    uint32_t calib_count, calib_restarts;
    float calib_sum[3], calib_min[3], calib_max[3];
    float bias[3];        /* rad/s */
    float gyro_rate[3];   /* rad/s 去偏后 */
    float accel[3];       /* m/s^2 */
    float pitch, roll;    /* rad（互补滤波绝对重力角） */
    float yaw;            /* rad（陀螺积分相对航向，会漂移，仅作相对yaw） */
    float pitch_rel, roll_rel, yaw_rel; /* 相对零位 */
    float pitch_zero, roll_zero, yaw_zero;
    bool zero_valid;
    float pitch_acc, roll_acc;
    float pitch_rate, roll_rate, yaw_rate;
    int16_t gyro_raw[3], accel_raw[3];
} Bmi088Imu;

void pitch_imu_init(Bmi088Imu *imu, uint32_t now_us);
void pitch_imu_poll(Bmi088Imu *imu, uint32_t now_us);
bool pitch_imu_capture_zero(Bmi088Imu *imu);
#endif
