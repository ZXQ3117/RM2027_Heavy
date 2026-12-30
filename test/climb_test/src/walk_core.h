#ifndef WALK_CORE_H
#define WALK_CORE_H
#include <stdbool.h>
#include <stdint.h>

/* TASK-033 麦轮行走车体层（纯逻辑，可主机测试）
 * 车体速度斜坡 -> 麦轮混控 -> 按最大轮速等比缩放四轮，保留平移/旋转比例。
 * 轮序沿用 mh_core: 0=RF(ID1),1=LF(ID2),2=LR(ID3),3=RR(ID4)。 */

#define WC_WHEELS 4u
#define WC_HALF_LW 0.48f            /* (轴距0.41+轮距0.55)/2 m */
#define WC_WHEEL_RADIUS 0.075f
#define WC_MECANUM_GEAR 19.2032086f /* 3591/187 */
#define WC_LIN_ACCEL_MPS2 0.08f     /* 车体平移加速度斜坡：低速重车起步缓升，档1约1s到目标 */
#define WC_LIN_DECEL_MPS2 1.00f     /* 松键/停车/换向减速度斜坡 */
#define WC_YAW_ACCEL_RADPS2 1.50f   /* 转向角加速度斜坡 */
#define WC_YAW_DECEL_RADPS2 3.00f
#define WC_WHEEL_MAX_MPS 0.90f      /* 普通行走轮缘名义上限(档6 Shift) */
#define WC_WALK_MAX_ROTOR_RPM 300.0f /* 伸腿行走直行/全向上限：300转子rpm≈0.123m/s（原100rpm起步过弱） */
#define WC_STOP_OMEGA_RADPS 0.05f   /* 与 HOLD 停稳门槛一致 */
#define WC_STOP_HOLD_US 150000u     /* 连续停稳150ms才算自然停稳 */

/* 常态行走/伸腿行走入口门禁拒绝原因（可见于日志/状态） */
enum {
    WC_GATE_OK = 0,
    WC_GATE_LEG_NOT_DISABLED = 1, /* 常态：双腿已使能 */
    WC_GATE_LEG_POSE = 2,         /* 常态：腿姿态不在自然停车位 */
    WC_GATE_TRACK_STATE = 3,      /* 履带非失能/反馈无效 */
    WC_GATE_WHEEL_FB = 4,         /* 四轮反馈缺失/不新鲜 */
    WC_GATE_POWER = 5,            /* 无有效功率模型/实测 */
    WC_GATE_NOT_STILL = 6,        /* HOLD 捕获要求四轮停稳 */
    WC_GATE_IMU = 7,              /* 伸腿保持/行走要求 IMU 有效 */
    WC_GATE_LEG_TRACK = 8,        /* 腿部跟踪/负载/姿态未确认 */
    WC_GATE_HOLD_TIMEOUT = 9,     /* 保持超时，禁止起步，仅允许受控回落 */
    WC_GATE_SUPPORT = 10          /* 支撑/承重确认未满足 */
};

typedef struct {
    float vx, vy, wz;            /* 斜坡后的车体速度 m/s,m/s,rad/s */
    float wheel_mps[WC_WHEELS];
    float wheel_rpm[WC_WHEELS];
    float scale;                 /* 最近一拍等比缩放(1=未限幅) */
    float peak_scale;            /* <=1 最小缩放记录，用于判断饱和 */
    float peak_cmd_rpm;          /* 缩放前最大轮速命令绝对值 */
    bool saturated;              /* 本拍发生最大轮速等比缩放 */
    uint32_t sat_us;             /* 累计饱和时间 */
    bool ramp_done;              /* 车体斜坡到达目标 */
    bool stopped;                /* 实测四轮连续停稳 */
    uint32_t still_us;
} WalkCore;

void wc_init(WalkCore *w);
void wc_reset(WalkCore *w);
/* tgt_* 为期望车体速度（已含比例/功率缩放）；max_rotor_rpm <=0 时使用 WC_WHEEL_MAX_MPS。
 * wheel_omega 为四轮输出轴实测角速度 rad/s（来自 mh.w[i].omega_radps）。 */
void wc_step(WalkCore *w, uint32_t dt_us, float tgt_vx, float tgt_vy, float tgt_wz,
             float max_rotor_rpm, const float wheel_omega[WC_WHEELS]);
float wc_mps_to_rotor_rpm(float mps);
/* 滤波后转子rpm -> 输出轴角速度rad/s（用于停稳判定，避免低速编码器差分抖动） */
float wc_rotor_rpm_to_omega(float rotor_rpm);
/* 零电流0x200帧实际发送完成确认：无在途帧且完成计数自释放基线起至少增加need帧 */
bool wc_zero_frames_confirmed(uint32_t done_base, uint32_t done_now, bool pending, uint32_t need);
/* 仅必要制动时的物理电流限幅：同向加速/静止(<0.05rad/s)输出0；反向制动限幅±brake_limit */
float wc_brake_only_current(float raw_phys, float omega_radps, float brake_limit);
const char *wc_gate_name(uint8_t code);
#endif
