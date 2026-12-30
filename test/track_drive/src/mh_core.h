#ifndef MH_CORE_H
#define MH_CORE_H
#include <stdbool.h>
#include <stdint.h>

/* TASK-023 四麦轮串级PID与驻车位置保持核心（纯逻辑，可主机测试）
 * CAN1: ID1 右前 sign=-1, ID2 左前 sign=+1, ID3 左后 sign=+1, ID4 右后 sign=-1
 * 物理前进坐标：输出轴角度 theta 正=向前滚动；电流 u 正=向前驱动。 */

#define MH_WHEELS 4u
#define MH_TICK_US 1000u /* 速度内环1kHz（C620反馈1kHz；TASK-023允许评估高频内环） */
#define MH_FB_TIMEOUT_US 30000u
#define MH_FB_LOST_US 80000u
#define MH_CMD_TIMEOUT_US 250000u
#define MH_COUNTS 8192.0f
#define MH_GEAR_RATIO 19.2032086f   /* 3591/187 */
#define MH_WHEEL_RADIUS_M 0.075f    /* 名义150mm直径 */
#define MH_WHEEL_TEMP_FAULT_C 80u   /* TASK-025：C620过温故障退出阈值统一80°C（55°C降额保留） */

enum { MH_ST_DISABLED = 0, MH_ST_ARMED, MH_ST_SPEED, MH_ST_HOLD, MH_ST_FAULT };
enum { MH_CMD_NONE = 0, MH_CMD_ARM, MH_CMD_DISARM, MH_CMD_SPEED, MH_CMD_HOLD,
       MH_CMD_RELEASE, MH_CMD_ESTOP, MH_CMD_RESET_FAULT, MH_CMD_SET_PARAM };
enum { MH_PARAM_KTHETA = 0, MH_PARAM_OMEGA_MAX, MH_PARAM_KPV, MH_PARAM_KI,
       MH_PARAM_INT_LIMIT, MH_PARAM_CURRENT_LIMIT, MH_PARAM_DEADBAND_IN,
       MH_PARAM_DEADBAND_OUT, MH_PARAM_SLEW, MH_PARAM_HOLD_OFFSET, MH_PARAM_KD, MH_PARAM_FF };
enum { MH_FAULT_NONE = 0, MH_FAULT_FEEDBACK = 1, MH_FAULT_CONTINUITY = 2,
       MH_FAULT_TEMP = 3, MH_FAULT_OVERCURRENT = 4, MH_FAULT_ESTOP = 5,
       MH_FAULT_STALL = 6, MH_FAULT_TORQUE_DIFF = 7, MH_FAULT_DIRECTION = 8,
       MH_FAULT_INTERNAL = 9 };

typedef struct {
    bool have_raw;
    uint16_t raw_angle;
    int32_t cum_counts;       /* 多圈累计原始计数（本连续参考段） */
    int32_t last_cum;
    bool cont_valid;
    bool epoch_bumped;
    uint32_t last_fb_us;
    int16_t raw_rpm;
    float rpm_filt; /* 物理rpm低通滤波（控制反馈） */
    int16_t raw_current;
    uint8_t temp_c;
    float theta_rad;          /* 输出轴角 = sign*Δcount*2π/(8192*G) */
    float omega_radps;        /* 输出轴角速度（由转速反馈换算） */
    /* 控制中间量（诊断/日志） */
    float hold_theta_ref, theta_ref, omega_ref, rpm_ref, e_theta, e_rpm;
    float integral, u_phys, raw_cmd;
    float prev_err, d_filt;
    bool have_prev_err;
    bool hold_dead; /* HOLD位置死区滞回状态 */
    bool in_deadband;
    uint32_t stall_us, high_us, dir_bad_us, oc_us;
} MhWheel;

typedef struct {
    int32_t sign[MH_WHEELS];
    uint8_t wheel_mask; /* bit i=1 该轮主动控制；其余轮仅被动反馈监控（leg_push 前轮0x03） */
    MhWheel w[MH_WHEELS];
    /* 参数 */
    float ktheta, omega_max, kpv[MH_WHEELS], ki[MH_WHEELS], kd[MH_WHEELS], int_limit, current_limit;
    float deadband_in, deadband_out, slew_limit, hold_offset, ff_raw;
    /* 状态 */
    uint8_t state;
    uint32_t fault;
    int32_t fault_detail;
    uint32_t last_status;
    uint32_t last_hb_seq, last_hb_us;
    bool hb_seen;
    int32_t speed_rpm[MH_WHEELS]; /* SPEED 模式目标转子物理rpm */
    uint32_t hold_us;
    float hold_start_theta[MH_WHEELS];
    uint16_t out_current[4];
    uint32_t fb_frames, fb_errors;
} MhCore;

void mh_init(MhCore *c);
uint32_t mh_command(MhCore *c, uint32_t cmd, int32_t arg0, int32_t arg1, int32_t arg2,
                    int32_t arg3, uint32_t now_us);
void mh_feedback(MhCore *c, uint8_t wheel, uint16_t angle_raw, int16_t rpm,
                 int16_t current_raw, uint8_t temp_c, uint32_t rx_us, uint32_t now_us);
void mh_tick(MhCore *c, uint32_t now_us, uint32_t hb_seq, int32_t mode_req,
             int32_t speed_rpm0, int32_t speed_rpm1, int32_t speed_rpm2, int32_t speed_rpm3);
bool mh_enter_hold(MhCore *c, uint32_t now_us);
void mh_fault(MhCore *c, uint32_t fault, int32_t detail);
float mh_counts_to_theta(int32_t counts, int32_t sign);
#endif
