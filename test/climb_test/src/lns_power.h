#ifndef LNS_POWER_H
#define LNS_POWER_H
#include <stdbool.h>
#include <stdint.h>

/* TASK-014：底盘行走六轴(1-4 M3508 + 5/6 DM4310) 50W 与 7/8 关节独立功耗计算 */
typedef struct {
    float current_raw; /* C620 反馈转矩电流原始值 [-16384,16384] */
    float rpm;         /* 转子 rpm */
    bool status_known; /* 以下状态由真实反馈填充时置位 */
    bool valid;
    bool fault;
    bool enabled;
    uint32_t stamp_us;
} LnsWheelPowerInput;

typedef struct {
    float torque_nm;
    float speed_radps;
    bool status_known;
    bool valid;
    bool fault;
    bool enabled;
    uint32_t stamp_us;
} LnsDmPowerInput;

typedef struct {
    bool calibrated_chassis; /* 行走域(1-6)标定有效 */
    bool calibrated_joint;   /* 关节域(7-8)标定有效 */
    float idle_chassis_w;
    float idle_joint_w;
    float b_w, a_w, c_w;     /* M3508四轮 */
    float b_d, a_d, c_d;     /* DM4310履带5/6 */
    float b_j, a_j, c_j;     /* DM4340关节7/8 */
    float work_w;            /* 50W限额下的工作目标候选(默认40) */
    float limit_w;           /* 标称硬预算(默认50) */
    float referee_limit_w;   /* 有效裁判限额；0=无 */
} LnsPowerModel;

typedef struct {
    bool measured_valid;
    bool fresh;
    uint32_t stamp_us;
    float voltage_v;
    float current_a;
    float power_w;
} LnsPowerSample2;

typedef struct {
    bool model_valid;
    float mechanical_w;      /* sum tau*omega（带符号，供回馈记录） */
    float estimated_w;       /* 固定+六轴/两轴模型估算 */
    float measured_w;        /* 实测输入功率（无效时不参与预算） */
    bool measured_valid;
    bool fresh;
    float demand_w;          /* 当前需求（估计或实测保守包络） */
    float fixed_w;
    float A;                 /* 可缩放平方损耗项 */
    float B;                 /* 可缩放机械项 */
    float scale;             /* 行走统一缩放；关节为1 */
    float limited_w;         /* 缩放后预测 */
    bool over_work;          /* 达到工作目标，抑制新增动力 */
    bool over_limit;         /* 达到硬预算 */
    bool over_lower;         /* 接近预算需受控降载（0.92上限候选） */
    bool limited_model_valid; /* 限后预测是否来自有效模型；false表示实测反馈模式/无效 */
    bool measurement_present; /* 上报了测量样本但校验失败/过期等 */
    bool measurement_conflict; /* 已接入测量源但本拍不一致/非法 */
    float measured_signed_w;   /* 有符号电功率（负=回馈） */
    float measured_reg_max_w;  /* 回馈功率绝对值记录 */
    bool measured_only;      /* 模型无效但实测有效：实际测量反馈限功率模式 */
    float work_w_eff, lower_w_eff, limit_w_eff;
} LnsPowerDomainResult;

#define LNS_POWER_LOWER_W 46.0f
#define LNS_POWER_RESUME_W 38.0f
#define LNS_POWER_STALE_US 20000u

float lns_power_wheel_term(const LnsPowerModel *m, const LnsWheelPowerInput *w);
float lns_power_dm_term(const LnsPowerModel *m, const LnsDmPowerInput *d);
/* P(s)=P_fixed+A*s^2+B*s，返回 0..1 缩放 */
float lns_power_scale(float fixed_w, float A, float B, float remaining_w); /* TASK-015: remaining_w 为已扣除 fixed 后的净额度 */
void lns_power_eval_chassis(const LnsPowerModel *m,
                            const LnsWheelPowerInput wheels[4],
                            const LnsDmPowerInput tracks[2],
                            const LnsDmPowerInput joints[2],
                            const LnsPowerSample2 *chassis_meas,
                            const LnsPowerSample2 *joint_meas,
                            uint32_t now_us,
                            LnsPowerDomainResult *out_chassis,
                            LnsPowerDomainResult *out_joint);
#endif
