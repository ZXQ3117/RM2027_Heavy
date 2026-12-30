#ifndef GANTRY_CORE_H
#define GANTRY_CORE_H
#include <stdbool.h>
#include <stdint.h>

/* TASK-022 三轴龙门架标定核心（纯逻辑，可主机测试）
 * 轴0 CAN2 ID1 左链条升降；轴1 ID2 右链条升降；轴2 ID3 云台前伸/回退。
 * 物理方向定义：升降向上为正、前伸朝车头为正；sign[axis] 把原始累计码映射为物理码。 */
#define GC_AXES 3
#define GC_AXIS_LIFT_L 0u
#define GC_AXIS_LIFT_R 1u
#define GC_AXIS_EXTEND 2u
#define GC_TICK_US 4000u
#define GC_FB_TIMEOUT_US 30000u
#define GC_FB_LOST_US 80000u
#define GC_CMD_TIMEOUT_US 250000u /* 容忍SWD主机读邮箱抖动；松开运行仍会平滑停止 */
#define GC_MAX_RPM 300.0f
#define GC_MAX_CURRENT 16000.0f
#define GC_DEFAULT_RPM 25.0f
#define GC_DEFAULT_CURRENT 1500.0f
#define GC_DEFAULT_SYNC_LIMIT 6000.0f

enum { GC_ST_DISABLED = 0, GC_ST_ARMED, GC_ST_JOG, GC_ST_STOPPING, GC_ST_HOLD, GC_ST_FAULT,
       GC_ST_MOVE = 6 };
enum { GC_CMD_NONE = 0, GC_CMD_ARM, GC_CMD_DISARM, GC_CMD_HOLD, GC_CMD_ESTOP,
       GC_CMD_ZERO, GC_CMD_SET_SIGN, GC_CMD_RECORD_ENDPOINT, GC_CMD_SET_PARAM,
       GC_CMD_RESET_FAULT, GC_CMD_RESTORE_CAL,
       GC_CMD_MOVE_TO = 11, GC_CMD_MOVE_STOP = 12, GC_CMD_SET_GAIN = 13 };
/* TASK-035 gantry_position 定点状态/拒绝原因 */
enum { GC_MOVE_RES_NONE = 0, GC_MOVE_RES_RUNNING = 1, GC_MOVE_RES_DONE = 2,
       GC_MOVE_RES_ABORTED = 3, GC_MOVE_RES_TIMEOUT = 4, GC_MOVE_RES_REJECTED = 5 };
enum { GC_MOVE_REJ_NONE = 0, GC_MOVE_REJ_NOT_HOLD = 1, GC_MOVE_REJ_UNCAL = 2,
       GC_MOVE_REJ_FEEDBACK = 3, GC_MOVE_REJ_RANGE = 4, GC_MOVE_REJ_BUSY = 5,
       GC_MOVE_REJ_GROUP = 6, GC_MOVE_REJ_TARGET = 7 };
#define GC_MOVE_POS_TOL 200.0f
#define GC_TRIM_MAX_COUNTS 800.0f /* 目标附近两侧跨目标时允许独立小纠偏的最大单轴误差 */
#define GC_MOVE_VEL_TOL 300.0f
#define GC_MOVE_STABLE_US 200000u
#define GC_FF_START_RAMP_US 600000u /* 起步前馈电流斜坡，避免整幅ff_up瞬间冲击导致抖动 */
#define GC_FAULT_DESCEND_CPS 1000.0f /* 故障保护后受控慢速下降最大速度 counts/s */
#define GC_FAULT_DESCEND_DECEL 1200.0f /* 近底位距离限速减速度 */
#define GC_FAULT_DESCEND_ILIM 6000.0f /* 故障下降最大制动电流 raw */
#define GC_FAULT_KP 0.8f /* 故障慢降专用速度比例增益 raw/(counts/s) */
#define GC_FAULT_KI 1.0f /* 故障慢降专用速度积分增益 */
#define GC_MOVE_TIMEOUT_US 20000000u
#define GC_POS_OUT_KP 4.0f
#define GC_POS_OUT_KD 0.60f /* 外环速度阻尼D：vdes = Kp*err - Kd*v_phys */
enum { GC_EP_LIFT_LOW = 0, GC_EP_LIFT_HIGH = 1, GC_EP_EXT_LOW = 2, GC_EP_EXT_HIGH = 3 };
enum { GC_PARAM_RPM = 0, GC_PARAM_CURRENT = 1, GC_PARAM_SYNC_LIMIT = 2 };
/* 左右轴分开调参：SET_GAIN arg0=axis(0/1/2), arg1=GAIN_ID, arg2=value*1000 */
enum { GC_GAIN_POS_KP = 0, GC_GAIN_POS_KD = 1, GC_GAIN_VEL_KFF = 2, GC_GAIN_VEL_KP = 3,
       GC_GAIN_VEL_KI = 4, GC_GAIN_HOLD_KP = 5, GC_GAIN_HOLD_KI = 6, GC_GAIN_HOLD_KV = 7,
       GC_GAIN_FF_UP = 8, GC_GAIN_FF_DOWN = 9, GC_GAIN_HOLD_FF = 10 };
enum { GC_FAULT_NONE = 0, GC_FAULT_FEEDBACK = 1, GC_FAULT_SKEW = 2, GC_FAULT_TEMP = 3,
       GC_FAULT_OVERLOAD = 4, GC_FAULT_ESTOP = 5, GC_FAULT_DIRECTION = 6,
       GC_FAULT_HOLD_LOST = 7, GC_FAULT_LIMIT = 8, GC_FAULT_INTERNAL = 9 };
enum { GC_RES_OK = 0, GC_RES_REJECTED = 1 };

typedef struct {
    /* 反馈与累计 */
    int32_t sign[GC_AXES];
    int32_t cum_counts[GC_AXES];
    int32_t last_angle[GC_AXES];
    bool have_angle[GC_AXES];
    bool cont_valid[GC_AXES];
    uint32_t last_fb_us[GC_AXES];
    int16_t angle[GC_AXES];
    int16_t raw_rpm[GC_AXES];
    int16_t raw_current[GC_AXES];
    int16_t temp[GC_AXES];
    float v_phys[GC_AXES];       /* 平滑物理速度 counts/s */
    /* 零位与端点标定（相对零位的有符号物理 counts） */
    bool zero_valid;
    int32_t zero_counts[GC_AXES];
    int32_t lift_low[2], lift_high[2];
    int32_t ext_low, ext_high;
    uint8_t endpoint_mask;
    int32_t lift_common_min, lift_common_max, ext_min, ext_max;
    uint8_t limit_mask;          /* bit0 升降有效, bit1 前伸有效 */
    /* 参数与运行状态 */
    float rpm_param, current_param, sync_limit;
    /* 每轴独立PID增益（TASK-035左右不对称负载分开调） */
    float pos_kp[GC_AXES], pos_kd[GC_AXES];
    float vel_kff[GC_AXES], vel_kp[GC_AXES], vel_ki[GC_AXES];
    float hold_kp[GC_AXES], hold_ki[GC_AXES], hold_kv[GC_AXES];
    float ff_up[GC_AXES], ff_down[GC_AXES]; /* 运动方向前馈电流偏置(raw): vref>=0用ff_up, vref<0用-ff_down */
    float hold_ff[GC_AXES]; /* HOLD保持向上力矩补偿(raw, 正=向上 assist) */
    uint8_t state;
    uint32_t fault;
    int32_t fault_detail;
    bool fault_descend;          /* 故障后受控慢速下降激活 */
    uint32_t fault_descend_us;   /* 故障下降经过时间 */
    uint32_t last_hb_seq, last_hb_us;
    bool hb_seen;
    int32_t jog_axis, jog_dir, jog_rpm, jog_current;
    float ref[GC_AXES], vref[GC_AXES], integral[GC_AXES];
    float hold_pos[GC_AXES];
    uint8_t hold_mask;
    float lift_diff_base;
    bool jog_decaying;
    bool stall_latched;
    bool hold_input_lost;        /* HOLD期间心跳超时标志：继续位置保持但保护持续有效 */
    uint32_t jog_start_us;
    uint16_t out_current[4];     /* 0x200 组帧原始电流，槽3恒0 */
    uint32_t fb_errors;
    uint32_t last_status;
    float active_ilim;
    uint32_t dir_bad_us[GC_AXES];
    uint32_t hold_drift_us[GC_AXES];
    uint32_t stall_us[GC_AXES];
    /* TASK-035 gantry_position：运动/保持分组、定点与板端日志项 */
    uint8_t move_mask;          /* 0x3=升降, 0x4=前伸; 与hold_mask互斥 */
    uint8_t move_group;         /* 0=lift,1=extend */
    uint8_t move_result;        /* GC_MOVE_RES_* */
    uint8_t move_reject;        /* GC_MOVE_REJ_* */
    uint8_t move_done_mask;     /* 最近到位轴掩码 */
    uint8_t move_reject_seq;
    float move_target[GC_AXES];
    uint32_t move_elapsed_us;
    uint32_t move_timeout_us;             /* 按行程/限速估算的动态超时 */
    uint32_t move_stable_us[GC_AXES];
    float axis_ilim[GC_AXES];   /* 各轴当前有效电流限幅（保留非运动轴） */
    bool need_fresh_cmd;        /* 输入失联后需中立心跳/新指令才接受运动 */
    float lift_diff_now;
    /* 左右升降共享参考同步（参考收后腿逻辑）：共同进度参考+同步差限速/冻结+落后侧追赶 */
    uint8_t lift_sync_active;
    float lift_sync_start[2], lift_sync_end[2]; /* 各轴起点、请求最终目标 */
    float lift_sync_delta[2];                  /* 各轴请求位移 */
    float lift_progress, lift_vprogress;       /* 共同归一化进度0..1 与进度速度1/s */
    float lift_sync_err;                       /* 同步误差(相对规划参考的跟踪误差差) */
    float lift_arm_diff;                       /* ARM 时捕获的左右位置差（单独记录） */
    uint8_t limit_bypass_lo, limit_bypass_hi;  /* ARM时已处于端点外的一侧不误报越界 */
    float lift_sync_ref, lift_sync_vref;       /* 兼容旧字段：当前参考位移/参考速度 */
    float move_req_target[3];                  /* 原始请求终点 */
    float move_ref[3];                         /* 动态规划参考位置 */
    float speed_integral[GC_AXES], hold_integral[GC_AXES];
    float hold_learned[GC_AXES]; /* 自适应保持支撑基线：MOVE期间记录上一拍实际输出，HOLD时作为重力支撑前馈 */
    float last_u[GC_AXES];
    uint8_t hold_reinit_mask;
    /* 板端4ms日志项（gantry_position及main日志用） */
    float log_target[GC_AXES];
    float log_kff[GC_AXES];
    float log_pi[GC_AXES];
    float log_sync[GC_AXES];
    float log_u_before[GC_AXES];
    float log_u_after[GC_AXES];
} GantryCore;

void gc_init(GantryCore *gc);
uint32_t gc_command(GantryCore *gc, uint32_t cmd, int32_t arg0, int32_t arg1,
                    int32_t arg2, uint32_t now_us);
void gc_feedback(GantryCore *gc, uint8_t axis, uint16_t angle_raw, int16_t rpm,
                 int16_t current_raw, uint8_t temp_c, uint32_t rx_us, uint32_t now_us);
void gc_tick(GantryCore *gc, uint32_t now_us, uint32_t hb_seq, int32_t axis, int32_t dir,
             int32_t rpm, int32_t current);
float gc_phys_pos(const GantryCore *gc, uint8_t axis); /* 相对零位物理 counts（零位无效时仍可看原始） */
bool gc_axis_fresh(const GantryCore *gc, uint8_t axis, uint32_t now_us);
void gc_fault(GantryCore *gc, uint32_t fault, int32_t detail);
/* 恢复方向与相对行程：要求三轴反馈新鲜连续；零位以当前累计计数重新建立（忽略旧zero_counts），
 * 因此调用前必须把机构人工放到确认过的物理初始位。端点保持相对零位的行程值。 */
uint32_t gc_restore_cal(GantryCore *gc, const int32_t sign[3], const int32_t zero[3],
                        const int32_t lift_low[2], const int32_t lift_high[2],
                        int32_t ext_low, int32_t ext_high, uint32_t endpoint_mask,
                        uint32_t now_us);
#endif
