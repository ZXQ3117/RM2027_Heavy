#ifndef MH_MAILBOX_H
#define MH_MAILBOX_H
#include "mh_core.h"
#include "mh_legs.h"
#include <stdint.h>

#define MH_MAILBOX_MAGIC 0x4d484c44u /* "MHLD" */

typedef struct {
    uint32_t magic;
    uint32_t cmd_seq;
    uint32_t cmd;
    int32_t  arg0, arg1, arg2, arg3;
    uint32_t hb_seq;
    int32_t  hb_mode;        /* 1=SPEED 心跳携带 rpm[4] */
    int32_t  hb_rpm[4];
    uint32_t cmd_ack_seq;
    uint32_t status;
    uint32_t state;
    uint32_t fault;
    int32_t  fault_detail;
    int32_t  sign[4];
    /* 参数（float 以位模式存放） */
    float ktheta, omega_max, kpv, ki, int_limit, current_limit;
    float deadband_in, deadband_out, slew_limit, hold_offset;
    /* 每轮反馈与控制量 */
    int32_t  angle[4];
    int32_t  rpm[4];
    int32_t  current[4];
    int32_t  temp[4];
    int32_t  cum_counts[4];
    float    theta[4];
    float    theta_ref[4];
    float    omega_ref[4];
    float    rpm_ref[4];
    float    e_theta[4];
    float    e_rpm[4];
    float    integral[4];
    float    u_phys[4];
    float    raw_cmd[4];
    int32_t  out_current[4];
    uint32_t age_ms[4];
    uint32_t tick_ms;
    uint32_t fb_frames, fb_errors;
    uint32_t tx_frames, tx_done, tx_fail, rx_frames;
    /* CAN3 后腿半收/保持（ID4 左关节、ID3 右关节） */
    uint32_t leg_hold_active;
    int32_t  leg_target_raw[2];   /* 0=左ID4, 1=右ID3 */
    int32_t  leg_raw[2];
    int32_t  leg_status[2];
    int32_t  leg_temp[2];          /* MOS温度 */
    uint32_t leg_age_ms[2];
    uint32_t leg_fault;
    float    leg_kp, leg_kd, leg_ramp_rate;
    uint32_t leg_target_rad_x10000[2];
    float    leg_torque_nm[2];
    int32_t  leg_rotor_temp[2];    /* 转子温度（TASK-025） */
    uint32_t reserved[2];
} MhMailbox;

extern volatile MhMailbox g_mh;
void mh_mailbox_init(void);
void mh_mailbox_publish(const MhCore *c, const MhLegs *l, uint32_t now_us);
#endif
