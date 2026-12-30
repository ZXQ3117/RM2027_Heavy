#ifndef CM_CORE_H
#define CM_CORE_H
#include "cm_keyboard.h"
#include "cm_rc.h"
#include "walk_core.h"
#include <stdbool.h>
#include <stdint.h>

/* TASK-027 MC02 履带后腿联合爬坡测试核心（纯逻辑，可主机测试）
 * CAN3: 履带 side0=左ID2 sign=-1 / side1=右ID1 sign=+1；后腿 side0=左ID4 sign=+1(伸腿x+) / side1=右ID3 sign=+1(伸腿x+物理).
 * 四麦轮输出由主循环 mh_core 执行，本核心仅给出模式/目标 rpm。
 * 目标：模式1四轮、模式2履带+后腿手动、模式5爬坡分阶段(A-F)；默认 OFF 零输出。 */

#define CM_TRACK_LEFT_ID 2u
#define CM_TRACK_RIGHT_ID 1u
#define CM_TRACK_SIGN_L (-1.0f)
#define CM_TRACK_SIGN_R (+1.0f)
#define CM_LEG_LEFT_ID 4u
#define CM_LEG_RIGHT_ID 3u
#define CM_LEG_HOME_LEFT 34196
#define CM_LEG_HOME_RIGHT 29946
#define CM_LEG_X_MIN (-0.10f)
#define CM_LEG_X_MAX (0.85f)
#define CM_LEG_SPEED_RADPS 0.12f
#define CM_LEG_LIMIT_NM 20.0f /* 首轮沿用已测短时限幅；实际加载需按载荷/温升复核 */
#define CM_LEG_KP 120.0f
#define CM_LEG_KD 6.0f
#define CM_LEG_KI 300.0f
#define CM_FB_TIMEOUT_US 60000u
#define CM_TEMP_FAULT_C 80u
#define CM_TRACK_TX_PERIOD_US 2000u

/* 履带参数沿用 TASK-026 分侧整定（CM_TRACK_*） */
#define CM_TRK_KP_L 0.55f
#define CM_TRK_KP_R 1.50f
#define CM_TRK_KI 0.50f
#define CM_TRK_FF_L 0.70f
#define CM_TRK_FF_R 0.60f
#define CM_TRK_FFLOW_L 0.90f
#define CM_TRK_FFLOW_R 0.55f
#define CM_TRK_FF_LOW_FULL 0.60f
#define CM_TRK_FF_LOW_ZERO 1.20f
#define CM_TRK_FF_VEL_FULL 0.08f
#define CM_TRK_FF_VEL_ZERO 0.22f
#define CM_TRK_ACCEL 0.8f
#define CM_TRK_SLEW 3.0f
#define CM_TRK_FILTER_ALPHA 0.12f
#define CM_TRK_STOP_VEL 0.08f
#define CM_TRK_TORQUE_FB_MARGIN 0.3f
#define CM_TRK_TORQUE_FB_US 200000u
#define CM_TRK_SYNC_DIFF_FRAC 0.20f
#define CM_TRK_SYNC_TIME_US 200000u
#define CM_TRK_SYNC_FAIL_FRAC 0.50f
#define CM_TRK_SYNC_FAIL_US 1000000u
#define CM_TRK_SYNC_LP_TAU 0.15f
#define CM_TRK_OVER_LOW_FACTOR 1.3f
#define CM_TRK_OVER_LOW_MARGIN 0.05f
#define CM_TRK_OVER_LOW_US 100000u
#define CM_TRK_OVER_HIGH_FACTOR 1.6f
#define CM_TRK_OVER_HIGH_MARGIN 0.10f
#define CM_TRK_OVER_HIGH_US 300000u
#define CM_IMU_ROLL_DERATE_RAD 0.0349066f /* 2° */
#define CM_IMU_ROLL_STOP_RAD   0.0523599f /* 3° */
#define CM_IMU_ROLL_STOP_US    300000u
/* 陀螺仪航向外环（四麦轮级联之上）：yaw角误差 -> 期望yaw rate -> 四轮差速 */
#define CM_YAW_KP             2.0f
#define CM_YAW_KD             0.15f
#define CM_YAW_RATE_MAX       0.80f
#define CM_YAW_WHEEL_SIGN     (+1.0f) /* 修正wheel_center_mix后：正wz=左/CCW转(yaw+)；若现场相反改-1 */
/* 爬坡履带航向外环：yaw角误差 -> 左右履带差速（仍各自正/反转）；符号或量级可调 */
#define CM_TRK_YAW_DIFF_PER_RATE 0.50f
#define CM_TRK_YAW_DIFF_MAX      0.35f
#define CM_TRK_YAW_SIGN          1.0f
/* 爬坡履带 pitch 外环：pitch误差 -> 左右履带共同前进速度修正 */
#define CM_TRK_PITCH_KP          1.50f
#define CM_TRK_PITCH_KD          0.15f
#define CM_TRK_PITCH_CORR_MAX    0.50f
#define CM_TRK_PITCH_SIGN        (-1.0f) /* 保留兼容：新逻辑改为非负降速系数，不产生反向 */
#define CM_TRK_PITCH_DEAD_RAD    0.0873f /* 约5°内允许B阶段自然抬头 */
#define CM_TRK_PITCH_REDUCE_MAX  0.80f   /* 履带降速系数上限（1-0.8=最低20%推进） */
#define CM_TRK_YAW_DIFF_FRAC     0.25f   /* 差速上限<=0.25*推进速度 */
/* 爬坡后腿姿态外环：IMU pitch/roll -> 蹬/收腿速度（叠加在手动R/F上） */
#define CM_LEG_ATT_PITCH_KP      1.00f
#define CM_LEG_ATT_PITCH_KD      0.10f
#define CM_LEG_ATT_ROLL_KP       1.00f
#define CM_LEG_ATT_ROLL_KD       0.10f
#define CM_LEG_ATT_RATE_MAX      0.10f
/* 外环逐项启停位（运行时可用 SWD 写 cm.outer_enable 或串口数字键切换；默认全开） */
#define CM_OUTER_WHEEL_YAW       0x01u
#define CM_OUTER_TRK_YAW         0x02u
#define CM_OUTER_TRK_PITCH       0x04u
#define CM_OUTER_LEG_PITCH       0x08u
#define CM_OUTER_LEG_ROLL        0x10u
#define CM_OUTER_ALL             0x1Fu
/* P0 阶段/确认检查 */
#define CM_A_LEVEL_REF_TOL       0.005f
#define CM_A_LEVEL_X_TOL         0.030f
#define CM_A_LEVEL_VEL_TOL       0.050f
#define CM_E_RETRACT_MAX_X       (-0.005f)
/* 2026-12-27 当前装双8kg气弹簧被动自然停车复标（旧坐标，16次/12s稳定）:
 * rawL=34139 -> xL=(34139-34196)/2621.4=-0.021744 rad;
 * rawR=29873 -> xR=(29946-29873)/2621.4=+0.027848 rad。 */
#define CM_PARK_REF_L            (-0.02174f)
#define CM_PARK_REF_R            (+0.02785f)
#define CM_E_PARK_TOL            0.010f
#define CM_LEG_TRACK_TOL         0.050f
#define CM_LEG_STILL_VEL         0.050f
enum { CM_CFM_OK = 0, CM_CFM_NOT_NEUTRAL, CM_CFM_TRK_STILL, CM_CFM_FB,
       CM_CFM_A_NOT_LEVEL, CM_CFM_LEG_STILL, CM_CFM_LEG_TRACK,
       CM_CFM_E_NOT_RETRACTED, CM_CFM_PAUSED, CM_CFM_WHEEL_STILL, CM_CFM_WALK_GATE,
       CM_CFM_WRONG_STAGE };
/* TASK-027第11节：模式5阶段选择结果/拒绝原因（板端回报，GUI显示） */
enum { CM_STAGE_RES_NONE = 0, CM_STAGE_RES_ACCEPTED = 1, CM_STAGE_RES_IDEMPOTENT = 2,
       CM_STAGE_RES_REJECTED = 3, CM_STAGE_RES_CONFIRM_OK = 4, CM_STAGE_RES_CONFIRM_REJ = 5 };
enum { CM_STAGE_REJ_NONE = 0, CM_STAGE_REJ_NOT_ARMED = 1, CM_STAGE_REJ_NOT_MODE5 = 2,
       CM_STAGE_REJ_CONFLICT = 3, CM_STAGE_REJ_C_UNAVAILABLE = 4, CM_STAGE_REJ_JUMP = 5,
       CM_STAGE_REJ_BACK = 6, CM_STAGE_REJ_KEYS_HELD = 7, CM_STAGE_REJ_SAFE = 8,
       CM_STAGE_REJ_INVALID = 9, CM_STAGE_REJ_WHEEL_STOP = 10,
       CM_STAGE_REJ_WHEEL_HOLD = 11, CM_STAGE_REJ_LEG_STILL = 12,
       CM_STAGE_REJ_LEG_TRACK = 13, CM_STAGE_REJ_LEG_POSE = 14,
       CM_STAGE_REJ_TRK_STILL = 15 };
/* 模式5新键位运动键掩码：K_A/K_D=左右箭头横移, K_E=V右转, K_F=下箭头收腿 */
#define CM_STEP_MOTION_MASK (CM_K_W | CM_K_S | CM_K_A | CM_K_D | CM_K_Q | CM_K_E | CM_K_R | CM_K_F)
#define CM_TRK_STALL_US 600000u
#define CM_TRK_STALL_VEL 0.05f
#define CM_TRK_SAT_FRAC 0.90f

#define CM_WHEEL_TURBO_OUTPUT_PER_RADPS 0.300f /* 轮速映射：速度档*比例*此值=名义线速度m/s；原0.075过慢，放大4倍（档6 Shift=0.9m/s，普通=0.54m/s） */
#define CM_MECANUM_GEAR 19.2032086f
#define CM_WHEEL_RADIUS 0.075f
#define CM_HALF_LW 0.48f /* (0.41+0.55)/2 */

enum { CM_MODE_OFF = 0, CM_MODE_WHEEL = 1, CM_MODE_MANUAL = 2, CM_MODE_RC = 3,
       CM_MODE_WALK = 4, CM_MODE_CLIMB = 5 };
enum { CM_STAGE_A = 0, CM_STAGE_B, CM_STAGE_C, CM_STAGE_D, CM_STAGE_E, CM_STAGE_F, CM_STAGE_DONE };
/* TASK-033 伸腿保持后行走入口阶段（mode=4 时复用 cm.stage 字段） */
enum { CM_WALK_ST_PREP = 0, CM_WALK_ST_EXTEND, CM_WALK_ST_HOLD, CM_WALK_ST_STRAIGHT,
       CM_WALK_ST_FULL, CM_WALK_ST_LOWER, CM_WALK_ST_RECOVER, CM_WALK_ST_DONE };
enum { CM_WHEEL_OFF = 0, CM_WHEEL_HOLD = 1, CM_WHEEL_SPEED = 2, CM_WHEEL_ZERO = 3 };
#define CM_WALK_PARK_TOL_RAD 0.030f /* 常态入口双腿自然停车姿态确认窗口(约1.7°) */
#define CM_WALK_WHEEL_FB_US 30000u
#define CM_WALK_HOLD_LIMIT_US 60000000u /* 伸腿保持明确时限60s：不自动释放，仅禁止起步并提示回落 */
#define CM_WALK_LEG_TRACK_RAD 0.020f
enum { CM_FAULT_NONE = 0, CM_FAULT_FEEDBACK = 1, CM_FAULT_TEMP = 2, CM_FAULT_TORQUE = 3,
       CM_FAULT_SPEED = 4, CM_FAULT_STALL = 5, CM_FAULT_SYNC = 6, CM_FAULT_ESTOP = 7,
       CM_FAULT_STATUS = 8, CM_FAULT_CONFIG = 9, CM_FAULT_WHEEL = 10 };
enum { CM_END_NONE = 0, CM_END_PAUSED = 1, CM_END_STOPPED = 2, CM_END_FAULT = 3, CM_END_DONE = 4 };

typedef struct {
    uint16_t pos_raw, vel_raw, tq_raw;
    float pos_rad, omega, omega_filt, torque_fb;
    uint8_t status, tmos, trotor;
    bool valid;
    uint32_t last_fb_us;
    bool odom_valid, prev_valid;
    float prev_pos, theta_motor;
} CmTrack;

typedef struct {
    int32_t raw;
    float x; /* 伸腿正向坐标 rad（相对水平） */
    float vel;
    float torque;
    uint8_t status, tmos, trotor;
    bool valid;
    uint32_t last_fb_us;
} CmLeg;

typedef struct {
    CmKeyboard kb;
    uint8_t mode, stage, fault, end_reason;
    uint32_t state_us, last_tick_us;
    uint32_t faults[4]; /* 故障位：track/leg/wheel */
    uint32_t disable_sent_mask, disabled_ack_mask;
    uint32_t disable_sent_at[4]; /* IDs 1..4: trackR,trackL,legR,legL */
    bool safe_hold;   /* 保护/失联/暂停支撑保持：不立即失能，保持腿部位置与轮组驻车 */
    bool paused;
    uint32_t arm_us;

    /* 履带 */
    CmTrack trk[2];
    float trk_kp[2], trk_ki[2], trk_ff[2], trk_ff_low[2];
    float trk_ref[2], trk_integral[2], trk_torque_state[2], trk_torque_cmd[2];
    float trk_sync_lp[2];
    uint32_t trk_sync_us, trk_sync_fail_us;
    bool trk_sync_active;
    float trk_torque_raw[2]; /* 限幅/量化前的PID原始指令，模式5日志用 */
    uint32_t trk_tol_us[2], trk_stall_us[2], trk_over_us[2];
    float trk_limit_nm;
    bool track_enable;

    /* 后腿 */
    CmLeg leg[2];
    float leg_ref[2], leg_integral[2], leg_ref_vel;
    float leg_torque_cmd[2];
    float leg_limit_nm;
    uint32_t leg_over_us[2];
    bool leg_ref_valid;
    bool leg_enable;
    /* 遥控(SBUS/ET08)输入与来源仲裁 */
    bool rc_selected, rc_online, rc_ready, rc_armed, rc_rearm_hold, rc_confirm_pending;
    uint8_t rc_mode, rc_sa, rc_sb, rc_sc, rc_sd;
    bool rc_leg_mode, rc_friction_req, rc_bup_reserved;
    float rc_fwd, rc_left, rc_turn, rc_leg, rc_speed_scale;
    /* 陀螺仪姿态（爬坡横滚保护） */
    bool imu_valid;
    float imu_pitch, imu_roll, imu_pitch_rate, imu_roll_rate;
    float imu_yaw, imu_yaw_rate;
    float yaw_ref;
    bool yaw_ref_valid;
    uint32_t imu_roll_over_us;

    /* 轮组目标（主循环执行 mh_core） */
    uint8_t wheel_mode;
    float wheel_rpm_cmd[4];
    float speed_tier;
    float torque_tier_limit;
    /* TASK-033 行走车体核心与反馈/门禁 */
    WalkCore walk;
    uint8_t wheel_mask_cmd;          /* 主循环同步到 mh.wheel_mask */
    float wheel_omega[4];            /* 四轮输出轴实测角速度 rad/s */
    bool wheel_fb_valid[4];
    uint32_t wheel_fb_us[4];
    bool walk_power_valid;
    float walk_power_scale;
    bool wheel_hold_ready;           /* 主循环回报 mh 已处于 HOLD（驻车已建立） */
    uint8_t walk_gate;               /* 最近一拍入口/运行门禁原因 */
    uint32_t walk_gate_seq;
    bool walk_hold_req;              /* 常态按需驻车HOLD选择(G切换) */
    bool walk_hold_expired;
    uint8_t walk_lp_state;           /* 主循环回报 LpCore 状态 */
    bool walk_lp_fault;
    bool walk_leg_track_ok;          /* LpCore HOLD跟踪误差在窗内 */
    float walk_leg_torque[2];        /* LpCore 反馈力矩 N·m */
    bool walk_leg_start_req;         /* cm->主循环：请求启动5°伸腿 */
    bool walk_leg_lower_req;         /* cm->主循环：请求受控回落 */
    bool walk_start_armed;           /* 新按键起步锁存：确认后需先见中立再给新输入 */
    bool walk_input_latched;         /* 失权/暂停后旧按键作废：恢复需先见中立再接受新输入 */
    bool walk_hold_all4;             /* 驱动后/暂停后四轮HOLD(0x0F)；初始伸腿保持仅前轮HOLD */
    bool walk_perm_lost;             /* STRAIGHT/FULL失权后保持停止，须回HOLD并G重新确认 */
    bool walk_drive_seen;            /* STRAIGHT阶段已发生过实际驱动 */
    uint32_t walk_hold_start_us;
    uint32_t walk_f_hold_us;         /* 伸腿模式中性+F保持计时，防误触回落 */
    uint32_t walk_prep_us;

    uint32_t ticks;
    /* P0: reset事务 / A阶段显式授权 / G确认拒绝原因 */
    bool reset_pending;
    uint8_t reset_need_mask;
    bool a_level_authorized, a_level_done;
    uint8_t confirm_reject_code;
    uint32_t confirm_reject_seq;
    /* 外环逐项开关 + 上坡调试输出（HR日志用） */
    uint8_t outer_enable;
    float outer_yaw_corr_left;   /* 有效yaw外环输出(left+ rad/s) */
    float outer_leg_att_pitch;   /* 有效后腿pitch外环共同蹬伸速度(rad/s, +伸) */
    float outer_leg_att_roll;    /* 有效后腿roll外环差动速度(rad/s, 左+右-) */
    float outer_trk_yaw_diff;    /* 有效履带yaw差速输出(left=fwd-diff,right=fwd+diff) */
    float outer_trk_pitch_corr;  /* 有效履带pitch共同速度修正(叠加到fwd) */
    /* TASK-027第11节：模式5阶段选择/拒绝回报、支撑计时与腿部承载统计 */
    bool stage_motion_inhibit;   /* 拒绝后清除推进请求，保持支撑，等待重新选择 */
    uint8_t stage_result;        /* CM_STAGE_RES_* */
    uint8_t stage_reject;        /* CM_STAGE_REJ_* / CM_CFM_* */
    uint8_t stage_event_req_code;
    uint32_t stage_event_seq;
    uint32_t stage_event_latency_us;
    uint32_t stage_entry_us;
    uint32_t stage_leg_load_us[2];
    float stage_leg_tq_peak[2];
    uint8_t stage_leg_temp_peak[2];
    uint32_t prev_stage_leg_load_us[2];
    float prev_stage_leg_tq_peak[2];
    uint8_t prev_stage_leg_temp_peak[2];
    uint8_t prev_stage_id;
    /* 腿部相对同步基线：按各自起点/目标的相对行程判定，消除自然停车左右零偏 */
    float leg_sync_base_x[2];
    bool leg_sync_base_valid;
    /* E阶段收腿下限（避免继续压簧）/ F阶段后轮随动平滑接入 */
    bool leg_floor_valid;
    float leg_floor[2];
    float f_rear_blend;
    bool f_rear_engaged;
    uint32_t f_rear_ground_us;
    float f_rear_meas_rpm[4];
} CmCore;

float cm_speed_tier(uint8_t idx);
float cm_torque_tier(uint8_t idx);
float cm_quantize_torque_nm(float tq_nm);
const char *cm_mode_name(uint8_t mode);
const char *cm_stage_name(uint8_t stage);
const char *cm_fault_name(uint8_t f);
const char *cm_end_name(uint8_t e);
const char *cm_confirm_reject_name(uint8_t c);
const char *cm_stage_reject_name(uint8_t r);
const char *cm_stage_result_name(uint8_t r);
float cm_torque_tier_for_mode(uint8_t idx, uint8_t gear);
/* 第9节：按构建/模式计算实际输出功率缩放系数（建议缩放另存于lns_power结果） */
float cm_power_output_scale(uint8_t mode, uint8_t stage, bool pwr_valid, float advised_scale);

void cm_init(CmCore *c, uint32_t now_us);
void cm_keyboard_input(CmCore *c, uint32_t word, uint32_t config, uint32_t now_ms, uint32_t now_us);
void cm_rc_input(CmCore *c, const CmRcState *rc, uint32_t now_us);
void cm_imu_update(CmCore *c, bool valid, float pitch, float roll, float pitch_rate, float roll_rate, float yaw, float yaw_rate, uint32_t now_us);
void cm_track_feedback(CmCore *c, uint8_t side, uint16_t pos_raw, uint16_t vel_raw, uint16_t tq_raw,
                       uint8_t status, uint8_t tmos, uint8_t trotor, uint32_t rx_us, uint32_t now_us);
void cm_leg_feedback(CmCore *c, uint8_t side, uint16_t pos_raw, uint16_t vel_raw, uint16_t tq_raw,
                     uint8_t status, uint8_t tmos, uint8_t trotor, uint32_t rx_us, uint32_t now_us);
void cm_wheel_fault(CmCore *c, uint32_t fault, uint32_t now_us);
void cm_estop(CmCore *c, uint32_t now_us);
bool cm_reset(CmCore *c, uint32_t now_us);
void cm_set_disable_sent(CmCore *c, uint8_t dev_id, uint32_t now_us);
void cm_tick(CmCore *c, uint32_t now_us);
/* TASK-033 主循环接口 */
void cm_wheel_feedback_state(CmCore *c, const float omega[4], const bool valid[4],
                             const uint32_t last_fb_us[4]);
void cm_walk_power_update(CmCore *c, bool valid, float scale);
void cm_wheel_hold_ready_update(CmCore *c, bool ready);
void cm_walk_leg_status(CmCore *c, uint8_t lp_state, bool lp_fault, bool track_ok,
                        float torque0_nm, float torque1_nm);
const char *cm_walk_stage_name(uint8_t st);
#endif
