#ifndef LNS_TYPES_H
#define LNS_TYPES_H

#include <stdbool.h>
#include <stdint.h>
#include "lns_config.h"

enum {
    LNS_SIDES = 2,
    LNS_PLAN_MAX = 8,
    LNS_EVENTS = 64,
    LNS_LOG_SAMPLES = 2048
};

typedef enum {
    LNS_STAGE_BOOT = 0,       /* 只读盘点/等待解锁 */
    LNS_STAGE_PREFLIGHT,      /* T 解锁后预检：参数、状态、功率、现场 */
    LNS_STAGE_ENABLE_CAPTURE, /* 逐台使能、独立确认、捕获 home */
    LNS_STAGE_WAIT_RUN,       /* 等待空格新请求 */
    LNS_STAGE_PRELOAD,        /* 预载：小请求 + 承重前馈斜坡 */
    LNS_STAGE_EXTEND,         /* 同步伸腿轨迹 */
    LNS_STAGE_HOLD,           /* 端点保持 */
    LNS_STAGE_LOWER,          /* 重力辅助/正支撑制动力矩受控回落 */
    LNS_STAGE_SETTLE,         /* 承托接管后卸载支撑补偿并静默复查准备 */
    LNS_STAGE_DISABLING,      /* 逐台失能、独立静止复查、结果保存 */
    LNS_STAGE_DONE,           /* 完成（通过或失败退出），等待 T 放回 */
    LNS_STAGE_FAULT           /* 硬故障锁存，进入/仍在停机确认 */
} LnsStage;

typedef enum {
    LNS_OK = 0,
    LNS_RSN_CONFIG, LNS_RSN_SITE, LNS_RSN_REGISTER, LNS_RSN_TIMEOUT_REG, LNS_RSN_POLL,
    LNS_RSN_WHEELS, LNS_RSN_BUS, LNS_RSN_BUS_OFF, LNS_RSN_FIFO, LNS_RSN_PROTOCOL,
    LNS_RSN_UNEXPECTED_FRAME, LNS_RSN_LINK_TIMEOUT, LNS_RSN_REPLY, LNS_RSN_TX,
    LNS_RSN_RADIO_LOST, LNS_RSN_SA_DOWN, LNS_RSN_STICK, LNS_RSN_GEAR_CHANGE,
    LNS_RSN_RADIO_EVENT, LNS_RSN_DM_FAULT, LNS_RSN_DM_STATE, LNS_RSN_FEEDBACK,
    LNS_RSN_JUMP, LNS_RSN_SPEED, LNS_RSN_LIMIT, LNS_RSN_REVERSE, LNS_RSN_SKEW,
    LNS_RSN_FOLLOW, LNS_RSN_STALL, LNS_RSN_TORQUE, LNS_RSN_OVERLOAD, LNS_RSN_TEMP_STOP,
    LNS_RSN_VOLTAGE, LNS_RSN_DRIFT, LNS_RSN_HOLD_LOST, LNS_RSN_PHASE_TIMEOUT,
    LNS_RSN_TOTAL_TIMEOUT, LNS_RSN_PAUSE_TIMEOUT, LNS_RSN_WAIT_TIMEOUT,
    LNS_RSN_STOP_UNCONFIRMED, LNS_RSN_STOP_NOT_QUIET, LNS_RSN_GEAR, LNS_RSN_INTERNAL,
    LNS_RSN_HIGH_TORQUE, LNS_RSN_POWER_LIMIT, LNS_RSN_POWER_INVALID,
    LNS_RSN_PRELOAD_TIMEOUT, LNS_RSN_PRELOAD_LIMIT, LNS_RSN_ATTITUDE, LNS_RSN_ROLL,
    LNS_RSN_MODE, LNS_RSN_LOWER_FOLLOW, LNS_RSN_LIMIT_PRED, LNS_REASON_COUNT
} LnsReason;

typedef enum {
    LNS_FK_CONTROL = 1,
    LNS_FK_ENABLE,
    LNS_FK_DISABLE,
    LNS_FK_REG_READ,
    LNS_FK_STATUS_POLL
} LnsFrameKind;

typedef enum {
    LNS_BK_NONE = 0,
    LNS_BK_CONTROL,
    LNS_BK_ENABLE,
    LNS_BK_DISABLE,
    LNS_BK_REG,
    LNS_BK_POLL
} LnsBatchKind;

typedef struct {
    uint8_t bus, dlc;
    uint16_t id;
    uint8_t data[8];
} LnsFrame;

typedef struct {
    uint8_t kind;
    uint8_t device;
    uint8_t rid;
    uint8_t expect;
    uint16_t id;
    uint8_t dlc;
    uint8_t data[8];
} LnsPlanFrame;

typedef struct {
    uint8_t batch_kind;
    uint8_t count;
    float torque_limit_nm;
    LnsPlanFrame frame[LNS_PLAN_MAX];
} LnsPlan;

typedef struct {
    bool valid, enabled, fault;
    uint8_t status;
    uint8_t mos_temp, rotor_temp;
    uint16_t raw_pos;
    uint16_t raw_torque;
    float position_rad, speed_radps, torque_nm;
    uint32_t stamp_us;
} LnsMotorSample;

typedef struct {
    bool valid, fault;
    uint16_t raw_angle;
    uint8_t temp_c;
    int16_t current_raw;
    float speed_rpm;
    int32_t cum_counts;
    uint32_t stamp_us;
} LnsWheelSample;

typedef struct {
    LnsMotorSample leg[2];
    LnsMotorSample track[2];
    LnsWheelSample wheel[LNS_WHEEL_COUNT];
    uint8_t fd_replies;
    uint8_t dm_trip;
    uint8_t wheel_trip;
} LnsFeedback;

typedef struct {
    bool valid;
    uint32_t stamp_us;
    float power_w;
    float voltage_v;
    float current_a;
} LnsPowerSample;

typedef struct {
    bool valid;
    uint32_t stamp_us;
    float pitch_rad;    /* 车尾抬高/前倾按实测符号约定，保护用绝对偏差 */
    float roll_rad;
    float pitch_rate_radps;
    float roll_rate_radps;
} LnsAttitude;

typedef struct {
    bool bus_ok;
    bool bus_off;
    bool fifo_overflow;
    uint32_t rx_errors;
    bool adc_valid;
    float supply_v;
    LnsPowerSample power;
    LnsAttitude attitude;
} LnsEnv;

/* DAP 键鼠统一输入快照。 */
typedef struct {
    bool valid;
    bool enabled;            /* T 解锁/申请 */
    bool proceed;            /* 空格保持/运行许可 */
    bool sd_transition;
    bool sticks_centered;
    uint8_t gear_idx;        /* 0=0.5 N·m 单轴空载, 1=8.5 N·m 承重, 2=12.0 禁 */
    uint8_t speed_tier;      /* 0/1/2/3/4 = 0.5/1.0/1.5/0.3/0.6 rad/s (TASK-020) */
    uint8_t travel_idx;      /* 0..4 = 5/15/30/45/60° */
    uint8_t mode;            /* 0=双腿,1=仅左7,2=仅右8 */
    uint8_t dir_retract;     /* 单轴空载诊断方向：0=伸腿(x+，朝下垂方向),1=收腿/上抬(x-物理方向) */
    uint8_t smooth;          /* 1=双腿收腿使用 TASK-008 平滑连续轨迹/拟合前馈 */
    uint8_t checksum_ok;
    uint32_t stamp_ms;
    uint32_t breaks, lost, pauses, stick_events, good;
} LnsRadioIn;

typedef struct {
    uint8_t stage;
    bool paused;
    bool sd_wait;
    uint8_t gear;            /* 0/1/2 */
    uint8_t step;
    uint8_t round;
    uint8_t warn;
    uint8_t first_fault;
    uint8_t fault_side;      /* bit0 左7/bit1 右8, 0 group */
    uint16_t flags;
    float x[2];              /* 统一伸腿坐标，正=伸腿，相对各侧 home */
    float xref[2];
    float v[2];
    float u_cmd[2];          /* 伸腿坐标指令力矩（限幅/变化率后） */
    float ff[2];
    float u_wire[2];         /* 写入 MIT 转矩字段的电机坐标力矩 */
    float fb_torque[2];      /* 伸腿坐标反馈力矩 */
    float p_start[2];        /* home 电机位置 rad */
    float x_peak[2];
    float x_min[2];
    uint16_t raw_pos[2];
    float target_rad;
    float gear_limit_nm;
    uint32_t us, run_us;
    uint32_t pass;
    uint32_t tick_count;
    uint32_t reply_dur_us, reply_max_us;
    float hold_ref[2];
    uint32_t hold_elapsed_ms;
    uint32_t wait_elapsed_ms;
    uint32_t pause_us;
    uint32_t frame_count;
    uint32_t control_frames;
    uint32_t stop_frames;
    uint32_t protocol_errors;
    float u_goal[2];
    float u_sent[2];
    uint8_t speed_tier;
    uint8_t travel_idx;
    uint8_t mode;
    bool torque_track_warn[2];
    float power_w;
    float pitch_rad, roll_rad;
    bool power_valid;
    bool attitude_valid;
} LnsDiag;

#endif
