#ifndef MH_LEGS_H
#define MH_LEGS_H
#include "mh_core.h"
#include <stdint.h>

/* CAN3 后腿半收/保持（仅 ID4 左关节、ID3 右关节；DM4340 MIT1 Master0）
 * 目标：以当前反馈位置与标定收腿端的中点作为半收位置，MIT 位置保持。 */
#define MH_LEG_LEFT_ID  4u
#define MH_LEG_RIGHT_ID 3u
#define MH_LEG_LEFT_RETRACT_RAW  34002
#define MH_LEG_RIGHT_RETRACT_RAW 30090
#define MH_LEG_LEFT_START_RAW    36330
#define MH_LEG_RIGHT_START_RAW   27000
#define MH_LEG_TEMP_FAULT_C      80u /* TASK-025：关节MOS/转子任一≥80°C故障退出 */

typedef struct {
    bool active;
    bool clear_sent[2];
    bool enabled_sent[2];
    uint8_t phase;
    uint32_t phase_us;
    int32_t start_raw[2], target_raw[2], cur_raw[2];
    int32_t base_start_raw[2];
    bool base_start_valid;
    float cur_pos_rad[2], ramp_pos_rad[2], target_pos_rad[2];
    int16_t raw_rpm[2], raw_torque[2];
    float torque_nm[2]; /* 实际反馈力矩，DM4340 TMAX=28 N·m */
    uint8_t status[2], temp_mos[2], temp_rotor[2];
    bool fb_valid[2];
    uint32_t last_fb_us[2];
    uint32_t fault;
    uint32_t last_tx_us;
    uint8_t next_leg;
    float kp, kd, ramp_rate;
} MhLegs;

void mh_legs_init(MhLegs *l);
bool mh_legs_hold(MhLegs *l, const int32_t raw[2], uint32_t now_us);
bool mh_legs_lower(MhLegs *l, const int32_t raw[2], uint32_t now_us);
bool mh_legs_enable_hold(MhLegs *l, const int32_t raw[2], uint32_t now_us);
/* 后腿已使能保持时直接改目标，不重新使能/轮询，避免 RID9 超时 */
bool mh_legs_retarget(MhLegs *l, const int32_t target_raw[2], uint32_t now_us);
void mh_legs_release(MhLegs *l, uint32_t now_us);
void mh_legs_feedback(MhLegs *l, uint8_t dev, uint8_t status, uint16_t pos_raw,
                      uint16_t vel_raw, uint16_t torque_raw, uint8_t temp_mos,
                      uint8_t temp_rotor, uint32_t rx_us, uint32_t now_us);
/* 返回本次要发送的帧类型: 0=无, 1=使能特殊帧, 2=MIT控制帧; dev=3/4 */
int mh_legs_next_frame(MhLegs *l, uint32_t now_us, uint8_t *dev, uint16_t *id,
                       uint8_t *dlc, uint8_t data[8]);
void mh_legs_tick(MhLegs *l, uint32_t now_us);
/* 释放时依次返回失能帧 0xFD；返回 0 表示发送完成 */
int mh_legs_next_disable_frame(MhLegs *l, uint32_t now_us, uint8_t *dev, uint16_t *id,
                               uint8_t *dlc, uint8_t data[8]);
#endif
