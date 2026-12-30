#ifndef PITCH_CORE_H
#define PITCH_CORE_H
#include <stdbool.h>
#include <stdint.h>

/* TASK-036 板2 Pitch 串级PID/IMU 纯逻辑核心（不依赖 HAL，可主机测试）
 * 反馈：CAN2 GM6020 本机ID1/项目5 -> 反馈0x205；自锁M2006 0x206只记录不控制。
 * 安全：默认UNKNOWN失能；只读构建永不输出；模式须显式确认；心跳丢失撤销许可且不自动恢复；
 * 急停/硬故障锁存并输出零帧，禁止故障自动慢降、禁止自动重新使能。 */

typedef enum { PITCH_MODE_UNKNOWN = 0, PITCH_MODE_VOLTAGE = 1, PITCH_MODE_CURRENT = 2 } PitchCanMode;
typedef enum { PITCH_ST_OFF = 0, PITCH_ST_ARMED = 1, PITCH_ST_FAULT = 2, PITCH_ST_READONLY = 3 } PitchState;
enum { PITCH_FAULT_NONE = 0, PITCH_FAULT_FEEDBACK = 1, PITCH_FAULT_TEMP = 2, PITCH_FAULT_ANGLE_JUMP = 3,
       PITCH_FAULT_OVERSPEED = 4, PITCH_FAULT_LIMIT = 5, PITCH_FAULT_ESTOP = 6, PITCH_FAULT_HB = 7 };

typedef struct {
    bool readonly;             /* 只读构建：禁止输出/使能 */
    bool mode_confirmed;       /* 上位机/用户显式确认控制模式后才为真 */
    PitchCanMode mode;         /* 当前确认模式；UNKNOWN禁止发送控制帧 */
    PitchState state;
    uint32_t fault;
    bool enabled;              /* 明确许可输出 */
    bool hb_seen;
    uint32_t last_hb_seq, last_hb_us;
    bool hb_lost_latched;      /* 心跳超时撤销许可，恢复后须重新enable */
    bool zero_flush;           /* 使能撤销/故障后发送零帧计数 */
    uint8_t zero_flush_ticks;
    uint32_t now_us;

    /* GM6020 0x205 反馈 */
    bool have_pitch;
    uint32_t pitch_frames;
    uint32_t pitch_bad;
    uint32_t pitch_last_us;
    uint16_t pitch_angle_raw;
    int16_t pitch_rpm_raw;
    int16_t pitch_current_raw;
    uint8_t pitch_temp_c;
    int32_t pitch_unwrapped;   /* 0..8191 跨零解卷绕累计 */
    int32_t pitch_zero_counts;
    uint16_t pitch_zero_raw;
    bool pitch_zero_raw_valid;
    bool pitch_zero_valid;
    float pitch_angle_rad;     /* 减速比/方向换算后的输出角 */
    float pitch_vel_radps;
    float gear_ratio;          /* 电机轴到输出轴机械比，默认1 */
    int8_t direction;          /* 输出方向符号，默认+1 */
    float angle_min_rad, angle_max_rad;
    bool limits_valid;
    bool low_recorded, high_recorded;

    /* 自锁0x206只读记录（不参与控制） */
    bool have_lock;
    uint32_t lock_frames;
    uint32_t lock_last_us;
    int16_t lock_angle_raw;
    int16_t lock_rpm_raw;
    int16_t lock_current_raw;
    uint8_t lock_temp_c;

    /* 串级PID参数（输出单位由PitchCanMode及out_limit决定） */
    float vel_kp, vel_ki, vel_kff;
    float angle_kp, angle_kd, angle_ki;
    float vel_limit;           /* rad/s 外环限速 */
    float out_limit;           /* raw 指令限幅（电压或电流模式由现场确认后设置） */
    float angle_i_limit;
    float target_angle_rad;
    bool velocity_open_mode;   /* 速度内环调试：跳过角度外环，直接以target_vel_radps为速度目标 */
    float target_vel_radps;
    float vel_ref_radps;
    float vel_integral;
    float angle_integral;
    int16_t out_cmd;           /* 最终发往0x1FF槽1/0x1FE槽1的raw指令；失能/故障=0 */
} PitchCore;

void pitch_core_init(PitchCore *c, bool readonly, uint32_t now_us);
/* 显式确认控制模式；readonly构建也可记录但不会使能输出 */
bool pitch_core_set_mode(PitchCore *c, PitchCanMode mode, bool confirmed);
void pitch_core_on_gm6020(PitchCore *c, uint16_t angle_raw, int16_t rpm, int16_t current_raw,
                          uint8_t temp_c, uint32_t now_us);
void pitch_core_on_lock(PitchCore *c, uint16_t angle_raw, int16_t rpm, int16_t current_raw,
                        uint8_t temp_c, uint32_t now_us);
bool pitch_core_capture_zero(PitchCore *c, uint32_t now_us);
bool pitch_core_record_limit(PitchCore *c, bool high, uint32_t now_us);
bool pitch_core_set_direction(PitchCore *c, int8_t dir);
bool pitch_core_set_velocity_open(PitchCore *c, bool open, float default_target_radps);
bool pitch_core_set_velocity_target(PitchCore *c, float radps);
bool pitch_core_set_limits_rad(PitchCore *c, float low_rad, float high_rad);

typedef struct {
    int8_t direction;
    uint8_t zero_valid, zero_raw_valid, low_recorded, high_recorded, limits_valid;
    uint16_t zero_raw;
    float angle_min_rad, angle_max_rad;
} PitchCal;
void pitch_core_export_cal(const PitchCore *c, PitchCal *cal);
void pitch_core_restore_cal(PitchCore *c, const PitchCal *cal);
void pitch_core_heartbeat(PitchCore *c, uint32_t hb_seq, uint32_t now_us);
bool pitch_core_enable(PitchCore *c, uint32_t now_us);
void pitch_core_disable(PitchCore *c, uint32_t now_us);
void pitch_core_estop(PitchCore *c, uint32_t now_us);
void pitch_core_reset_fault(PitchCore *c, uint32_t now_us);
bool pitch_core_set_target(PitchCore *c, float angle_rad);
void pitch_core_tick(PitchCore *c, uint32_t now_us, uint32_t dt_us);
bool pitch_core_feedback_fresh(const PitchCore *c, uint32_t now_us);
bool pitch_core_should_send_zero(const PitchCore *c);
int32_t pitch_core_angle_counts(const PitchCore *c);
#endif
