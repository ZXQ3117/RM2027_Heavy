#ifndef PITCH_MAILBOX_H
#define PITCH_MAILBOX_H
#include <stdint.h>
#define PITCH_MAILBOX_MAGIC 0x50495443u /* 'PITC' */
#define PITCH_MAILBOX_VERSION 1u
#define PITCH_CMD_MAGIC 0x50495401u
enum { PITCH_CMD_NONE=0, PITCH_CMD_ENABLE=1, PITCH_CMD_DISABLE=2, PITCH_CMD_ESTOP=3,
       PITCH_CMD_RESET_FAULT=4, PITCH_CMD_SET_TARGET=5, PITCH_CMD_CAPTURE_ZERO=6,
       PITCH_CMD_SET_MODE=7, PITCH_CMD_RECORD_LOW=8, PITCH_CMD_RECORD_HIGH=9, PITCH_CMD_SET_DIR=10, PITCH_CMD_SET_GAIN=11, PITCH_CMD_SET_VEL_OPEN=12, PITCH_CMD_SET_VEL_TARGET=13, PITCH_CMD_SET_LIMITS_MRAD=14 };
/* All fields 32-bit fixed layout, read/write via SWD (g_pitch). */
typedef struct {
    uint32_t magic;
    uint32_t version;
    uint32_t readonly;
    uint32_t state;
    uint32_t fault;
    uint32_t mode;
    uint32_t mode_confirmed;
    uint32_t enabled;
    uint32_t hb_seq;
    uint32_t cmd_seq;
    uint32_t cmd;
    uint32_t arg0;
    uint32_t arg1;
    uint32_t cmd_ack_seq;
    uint32_t status;
    int32_t  pitch_angle_mrad;
    int32_t  pitch_vel_mradps;
    int32_t  pitch_raw;
    int32_t  pitch_rpm;
    int32_t  pitch_current;
    int32_t  pitch_temp_c;
    int32_t  pitch_age_ms;
    int32_t  pitch_frames;
    int32_t  pitch_bad;
    uint32_t pitch_zero_valid;
    int32_t  pitch_zero_counts;
    uint32_t limits_valid;
    uint32_t low_recorded;
    uint32_t high_recorded;
    int32_t  angle_min_mrad;
    int32_t  angle_max_mrad;
    int32_t  target_mrad;
    int32_t  vel_ref_mradps;
    int32_t  out_cmd;
    int32_t  vel_kp_milli;
    int32_t  vel_ki_milli;
    int32_t  vel_kff_milli;
    int32_t  angle_kp_milli;
    int32_t  angle_kd_milli;
    int32_t  angle_ki_milli;
    int32_t  vel_limit_mrad;
    int32_t  out_limit_raw;
    int32_t  velocity_open;
    int32_t  target_vel_mradps;
    uint32_t cal_save_ok;
    uint32_t cal_save_count;
    uint32_t cal_load_ok;
    int32_t  lock_raw;
    int32_t  lock_rpm;
    int32_t  lock_current;
    int32_t  lock_temp_c;
    int32_t  lock_age_ms;
    int32_t  lock_frames;
    int32_t  imu_ready;
    int32_t  imu_calibrated;
    int32_t  imu_valid;
    int32_t  imu_acc_id;
    int32_t  imu_gyro_id;
    int32_t  imu_pitch_mrad;
    int32_t  imu_roll_mrad;
    int32_t  imu_yaw_mrad;
    int32_t  imu_pitch_rate_mradps;
    int32_t  imu_roll_rate_mradps;
    int32_t  imu_yaw_rate_mradps;
    int32_t  imu_accel_z_mg;
    int32_t  imu_samples;
    int32_t  imu_errors;
    uint32_t tx_frames;
    uint32_t tx_ok;
    uint32_t tx_fail;
    uint32_t tx_last_id;
    uint32_t rx_frames;
} PitchMailbox;
#endif
