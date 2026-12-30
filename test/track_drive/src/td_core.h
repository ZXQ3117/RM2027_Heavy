#ifndef TD_CORE_H
#define TD_CORE_H
#include <stdbool.h>
#include <stdint.h>

/* TASK-026 MC02 双履带测试与速度同步优化（纯逻辑，可主机测试）
 * CAN3: side0=左履带 ID2 sign=-1, side1=右履带 ID1 sign=+1（物理前进：左 raw 减、右 raw 增）。
 * DM4310 MIT kp=kd=0，仅外部合成力矩 t_ff（12位量化后校验，每侧独立限幅）。
 * 速度外环 PI + 参考斜坡 + 双侧同步降速 + 保护；后轮钉死由主循环 mh_core 负责。 */

#define TD_AXES 2u
#define TD_LEFT_ID   2u
#define TD_RIGHT_ID  1u
#define TD_SIDE_LEFT  1u
#define TD_SIDE_RIGHT 2u
#define TD_SIDE_BOTH  3u
#define TD_SIGN_L   (-1.0f)
#define TD_SIGN_R   (+1.0f)
#define TD_PMAX_RAD 12.5f
#define TD_VMAX_RADPS 30.0f
#define TD_TMAX_NM 10.0f

#define TD_TEMP_FAULT_C      80u
#define TD_TX_PERIOD_US      2000u /* 双/单侧交替发送基准（每侧约4ms） */
#define TD_FB_TIMEOUT_US     60000u /* 名义4ms/侧；60ms 无新反馈故障 */
#define TD_DISABLE_TIMEOUT_US 1000000u
#define TD_SPEED_COUNT       7u
#define TD_SPEED_DEFAULT_IDX 3u /* 用户要求默认角速度 1.0 rad/s */
#define TD_TORQUE_MIN_NM     0.1f
#define TD_TORQUE_MAX_NM     2.0f
#define TD_TORQUE_STEP_NM    0.1f
#define TD_TORQUE_DEFAULT_NM 0.5f
#define TD_ACCEL_RADPS2      0.8f
/* 左右履带机械结构不同：速度环 Kp/Ki/静摩擦前馈分侧独立 */
#define TD_KP_L_DEFAULT      0.55f /* 左侧降Kp 0.90→0.55，压制粘滑 */
#define TD_KP_R_DEFAULT      1.50f
#define TD_KI_L_DEFAULT        0.50f
#define TD_KI_R_DEFAULT      0.50f
#define TD_FF_L_DEFAULT        0.70f
#define TD_FF_LOW_L_DEFAULT  0.90f /* 左侧低速附加前馈 0.60→0.90 */
#define TD_FF_R_DEFAULT      0.60f
#define TD_FF_LOW_R_DEFAULT  0.55f /* 右低速附加前馈 0.40→0.55 */
#define TD_KP_MAX            5.0f
#define TD_KI_MAX            5.0f
#define TD_FF_MAX            1.5f
#define TD_LOW_FF_REF_FULL   0.60f /* |ref|<=0.6 低速附加前馈全量 */
#define TD_LOW_FF_REF_ZERO   1.20f /* |ref|>=1.2 低速附加前馈为0 */
#define TD_LOW_FF_VEL_FULL   0.08f /* 实际 |ω|<=0.08 低速附加前馈全量（突破静摩擦） */
#define TD_LOW_FF_VEL_ZERO   0.22f /* 实际 |ω|>=0.22 低速附加前馈为0（防止低速过冲） */
#define TD_TORQUE_SLEW_NMPS  3.0f
#define TD_VEL_FILTER_ALPHA  0.12f
#define TD_STALL_TIME_US     600000u
#define TD_STALL_VEL_RADPS   0.05f
#define TD_SAT_FRAC          0.90f
#define TD_TORQUE_FB_MARGIN_NM 0.3f
#define TD_TORQUE_FB_TIME_US 200000u
#define TD_OVER_LOW_FACTOR   1.3f
#define TD_OVER_LOW_MARGIN   0.05f
#define TD_OVER_LOW_TIME_US  100000u
#define TD_OVER_HIGH_FACTOR  1.6f
#define TD_OVER_HIGH_MARGIN  0.10f
#define TD_OVER_HIGH_TIME_US 300000u
#define TD_SYNC_DIFF_FRAC    0.20f
#define TD_SYNC_TIME_US      200000u
#define TD_SYNC_RELEASE_FRAC 0.10f
#define TD_SYNC_RELEASE_US   300000u
#define TD_SYNC_FAIL_FRAC    0.50f
#define TD_SYNC_FAIL_US      1000000u
#define TD_SYNC_LP_TAU_S     0.15f  /* 同步用速度差低通（抑制反馈抖动误清零） */
#define TD_SYNC_ODOM_RAD     0.30f  /* 累计角差触发候选（电机轴 rad，双 odom 有效时） */
#define TD_SYNC_ODOM_FAIL_RAD 0.80f /* 持续明显角差停止推进候选 */
#define TD_STOP_VEL_RADPS    0.08f /* 适配DM4310 12位速度反馈量化噪声（约0.0366 rad/s） */
#define TD_STOP_SETTLE_US    100000u
#define TD_STOP_TIMEOUT_US   5000000u
#define TD_PRECHECK_TIMEOUT_US 500000u
#define TD_ENABLE_TIMEOUT_US 500000u
#define TD_ENABLE_GRACE_US   800000u

enum { TD_ST_IDLE = 0, TD_ST_PRECHECK, TD_ST_ENABLE, TD_ST_RUN, TD_ST_STOPPING,
       TD_ST_DISABLING, TD_ST_DONE, TD_ST_FAULT };
enum { TD_FAULT_NONE = 0, TD_FAULT_FEEDBACK = 1, TD_FAULT_TEMP = 2, TD_FAULT_TORQUE = 3,
       TD_FAULT_SPEED = 4, TD_FAULT_STALL = 5, TD_FAULT_SYNC = 6, TD_FAULT_ESTOP = 7,
       TD_FAULT_STATUS = 8, TD_FAULT_DISABLE = 9, TD_FAULT_CONFIG = 10 };
enum { TD_END_NONE = 0, TD_END_STOPPED = 1, TD_END_SYNC = 2, TD_END_FAULT = 3 };

typedef struct {
    uint16_t pos_raw, vel_raw, tq_raw;
    float pos_rad, omega, omega_filt, torque_fb;
    uint8_t status, tmos, trotor;
    bool valid;
    uint32_t last_fb_us;
    bool odom_valid, prev_valid;
    float prev_pos, theta_motor; /* 物理前进方向电机轴累计转角，未验证跨圈则 odom_valid=false */
} TdTrack;

typedef struct {
    uint8_t state, fault, end_reason;
    uint8_t side_mask;
    int8_t dir; /* +1前进/-1后退 */
    uint8_t speed_idx;
    float speed_tier, torque_limit_nm;
    float omega_ref[TD_AXES], omega[TD_AXES];
    float torque_cmd[TD_AXES];
    float torque_state[TD_AXES]; /* 未量化力矩斜坡内部状态 */
    float sync_lp[TD_AXES];      /* 同步差判断用低通角速度 */
    float kp[TD_AXES], ki[TD_AXES], ff_nm[TD_AXES], ff_low_nm[TD_AXES]; /* 左右分侧独立参数：高速段FF+低速附加FF */
    float integral[TD_AXES];
    TdTrack track[TD_AXES];
    uint32_t state_us, last_tick_us;
    uint32_t stall_us[TD_AXES], tol_over_us[TD_AXES];
    uint32_t over_low_us[TD_AXES], over_high_us[TD_AXES];
    uint32_t sync_diff_us, sync_fail_us, sync_rel_us;
    bool sync_active, overspeed_derate;
    uint32_t stop_settle_us;
    uint8_t disable_mask, disable_sent_mask, disabled_ack_mask;
    uint32_t disable_sent_at[TD_AXES];
    bool attitude_valid;
    float roll_rad, pitch_rad;
    uint32_t ticks;
} TdCore;

float td_raw_pos_to_rad(uint16_t raw);
float td_raw_vel_to_radps(uint16_t raw);
float td_raw_tq_to_nm(uint16_t raw);
float td_quantize_torque_nm(float tq_nm);
float td_speed_tier(uint8_t idx);
bool td_active(const TdCore *c);
const char *td_state_name(uint8_t st);
const char *td_fault_name(uint8_t f);
const char *td_end_name(uint8_t e);

void td_init(TdCore *c);
bool td_set_side_mask(TdCore *c, uint8_t mask);
bool td_set_dir(TdCore *c, int8_t dir);
bool td_set_speed_idx(TdCore *c, uint8_t idx);
bool td_set_torque_limit(TdCore *c, float nm);
bool td_torque_step(TdCore *c, int8_t up_down);
bool td_set_gains_side(TdCore *c, uint8_t side, float kp, float ki, float ff_nm);
bool td_start(TdCore *c, uint32_t now_us);
void td_on_enabled(TdCore *c, uint32_t now_us);
void td_feedback(TdCore *c, uint8_t side, uint16_t pos_raw, uint16_t vel_raw, uint16_t tq_raw,
                 uint8_t status, uint8_t temp_mos, uint8_t temp_rotor,
                 uint32_t rx_us, uint32_t now_us);
void td_set_disable_sent(TdCore *c, uint8_t mask, uint32_t now_us);
void td_request_stop(TdCore *c, uint32_t now_us);
void td_request_estop(TdCore *c, uint32_t now_us);
bool td_reset(TdCore *c, uint32_t now_us);
void td_set_attitude(TdCore *c, bool valid, float roll_rad, float pitch_rad);
void td_tick(TdCore *c, uint32_t now_us);
#endif
