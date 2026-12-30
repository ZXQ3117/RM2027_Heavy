#include "lns_power.h"
#include <math.h>

static bool fresh_power(const LnsPowerSample2 *s, uint32_t now_us)
{
    if (!s || !s->measured_valid || !s->fresh) return false;
    if (!isfinite(s->voltage_v) || !isfinite(s->current_a) || !isfinite(s->power_w)) return false;
    if ((int32_t)(now_us - s->stamp_us) < 0) return false;
    if (now_us - s->stamp_us > LNS_POWER_STALE_US) return false;
    if (s->voltage_v <= 1.0f || s->voltage_v > 80.0f) return false;
    if (s->current_a < -200.0f || s->current_a > 200.0f) return false;
    const float ui = s->voltage_v * s->current_a;
    const float tol = fmaxf(0.5f, 0.02f * fmaxf(fabsf(ui), fabsf(s->power_w)));
    if (fabsf(s->power_w - ui) > tol) return false;
    return true;
}

static bool axis_status_ok(bool status_known, bool valid, bool fault, bool enabled,
                           uint32_t stamp_us, uint32_t now_us)
{
    if (!status_known) return true;
    /* 确认失能/被动转动的轴仍可由有效反馈估算动态功耗；仅活动轴要求时标新鲜 */
    if (!valid || fault) return false;
    if (enabled) {
        if (stamp_us == 0u || stamp_us > now_us || now_us - stamp_us > LNS_POWER_STALE_US)
            return false;
    }
    return true;
}

float lns_power_wheel_term(const LnsPowerModel *m, const LnsWheelPowerInput *w)
{
    const float x = fabsf(w->current_raw) / 1000.0f;
    const float v = fabsf(w->rpm) / 1000.0f;
    float p = m->b_w * fabsf(x * v) + m->a_w * x * x + m->c_w * v * v;
    return p > 0.0f ? p : 0.0f;
}

float lns_power_dm_term(const LnsPowerModel *m, const LnsDmPowerInput *d)
{
    const float t = d->torque_nm;
    const float w = d->speed_radps;
    float p = m->b_d * fabsf(t * w) + m->a_d * t * t + m->c_d * w * w;
    return p > 0.0f ? p : 0.0f;
}

float lns_power_scale(float fixed_w, float A, float B, float remaining_w)
{
    (void)fixed_w;
    if (remaining_w <= 0.0f) return 0.0f;
    if (A <= 0.0f) {
        if (B <= 0.0f) return 1.0f; /* A=B=0 且剩余额度>0：无需缩放 */
        float s = remaining_w / B; /* remaining_w 已是扣除固定项后的净额度 */
        return s > 1.0f ? 1.0f : (s < 0.0f ? 0.0f : s);
    }
    const float disc = B * B + 4.0f * A * remaining_w;
    if (disc < 0.0f) return 0.0f;
    float s = 2.0f * remaining_w / (B + sqrtf(disc));
    if (s > 1.0f) s = 1.0f;
    if (s < 0.0f) s = 0.0f;
    return s;
}

static bool finite_nonneg(float v) { return isfinite(v) && v >= 0.0f; }
static bool params_ok_chassis(const LnsPowerModel *m)
{
    if (!m || !m->calibrated_chassis) return false;
    const float v[] = {m->idle_chassis_w, m->b_w, m->a_w, m->c_w,
                       m->b_d, m->a_d, m->c_d, m->work_w, m->limit_w, m->referee_limit_w};
    for (unsigned i = 0; i < sizeof(v) / sizeof(v[0]); ++i)
        if (!finite_nonneg(v[i])) return false;
    if (m->limit_w <= 0.0f || m->work_w <= 0.0f || m->work_w > m->limit_w) return false;
    /* 全零系数不是有效标定模型，避免把零功耗模型当作可无限输出 */
    if (m->idle_chassis_w == 0.0f && m->b_w == 0.0f && m->a_w == 0.0f && m->c_w == 0.0f &&
        m->b_d == 0.0f && m->a_d == 0.0f && m->c_d == 0.0f) return false;
    return true;
}
static bool params_ok_joint(const LnsPowerModel *m)
{
    if (!m || !m->calibrated_joint) return false;
    const float v[] = {m->idle_joint_w, m->b_j, m->a_j, m->c_j};
    for (unsigned i = 0; i < sizeof(v) / sizeof(v[0]); ++i)
        if (!finite_nonneg(v[i])) return false;
    return true;
}

static void eval_domain(const LnsPowerModel *m, bool chassis, bool params_ok, bool input_valid,
                        float fixed_w, float A, float B, float mechanical_w,
                        const LnsPowerSample2 *meas, uint32_t now_us,
                        LnsPowerDomainResult *out)
{
    out->model_valid = params_ok && input_valid && isfinite(fixed_w) &&
                       isfinite(A) && isfinite(B) && isfinite(mechanical_w);
    out->mechanical_w = mechanical_w;
    out->fixed_w = fixed_w;
    out->A = A; out->B = B;
    out->estimated_w = out->model_valid ? (fixed_w + A + B) : 0.0f; /* 未标定不冒充有效估算 */
    out->measured_valid = fresh_power(meas, now_us);
    out->fresh = out->measured_valid;
    out->measurement_present = (meas && meas->measured_valid);
    out->measurement_conflict = out->measurement_present && !out->measured_valid;
    if (out->measured_valid) {
        const float ui = meas->voltage_v * meas->current_a;
        /* 保留真实带符号功率；正耗电与回馈分开，预算只使用正耗电 */
        float ps = meas->power_w;
        if (fabsf(ui) > fabsf(ps)) ps = ui;
        out->measured_signed_w = ps;
        out->measured_w = ps > 0.0f ? ps : 0.0f;
        out->measured_reg_max_w = ps < 0.0f ? -ps : 0.0f;
    } else {
        out->measured_w = 0.0f;
        out->measured_signed_w = 0.0f;
        out->measured_reg_max_w = 0.0f;
    }
    /* 需求：实测有效与模型预测取较大保守包络；关节仅记录不参与行走预算 */
    float demand = out->estimated_w;
    if (out->measured_valid && out->measured_w > demand) demand = out->measured_w;
    out->demand_w = demand;
    out->scale = 1.0f;
    out->limited_w = demand;
    out->over_work = false;
    out->over_limit = false;
    out->over_lower = false;
    out->limited_model_valid = out->model_valid;
    out->work_w_eff = m->work_w;
    out->limit_w_eff = m->limit_w;
    out->lower_w_eff = 0.92f * m->limit_w;
    if (!chassis) {
        /* 关节独立域：无用户指定功率上限，仅记录需求/实测 */
        return;
    }
    if (!out->model_valid && !out->measured_valid) {
        /* 模型与实测均无效：不批准新的行走请求（scale=0） */
        out->scale = 0.0f;
        out->limited_w = 0.0f;
        out->limited_model_valid = false;
        return;
    }
    /* 行走上限夹紧 min(50W, 配置上限, 有效裁判限额)，阈值按比例统一缩放 */
    const float base_limit = m->limit_w;
    float limit = base_limit > 50.0f ? 50.0f : base_limit;
    if (m->referee_limit_w > 0.0f && m->referee_limit_w < limit)
        limit = m->referee_limit_w;
    const float ratio = base_limit > 0.0f ? (m->work_w / base_limit) : 0.80f;
    float work = ratio * limit;
    out->work_w_eff = work;
    out->limit_w_eff = limit;
    out->lower_w_eff = 0.92f * limit;
    if (out->measurement_conflict) {
        /* 已接入计量源但本拍数据冲突/非法：禁止新增行走推进，等待一致测量 */
        out->scale = 0.0f;
        out->limited_w = 0.0f;
        out->limited_model_valid = false;
        out->over_limit = true;
        return;
    }
    if (!out->model_valid) {
        /* 模型无效但实测有效：实际测量反馈模式，不用无效A/B/fixed计算 NaN */
        out->measured_only = true;
        out->limited_model_valid = false;
        out->measured_valid = true;
        out->over_limit = out->measured_w >= limit;
        out->over_work = out->measured_w >= work;
        out->over_lower = out->measured_w >= out->lower_w_eff;
        if (out->over_limit) { out->scale = 0.0f; out->limited_w = out->measured_w; }
        else if (out->over_work) { out->scale = work / out->measured_w; out->limited_w = out->measured_w * out->scale; }
        else { out->scale = 1.0f; out->limited_w = out->measured_w; }
        return;
    }
    /* 实际行走测量超限优先 */
    if (out->measured_valid && out->measured_w >= limit) {
        out->scale = 0.0f;
        out->limited_w = out->estimated_w;
        out->over_limit = true;
        out->over_lower = true;
        out->over_work = true;
        return;
    }
    out->over_work = demand >= work;
    out->over_limit = demand >= limit;
    out->over_lower = demand >= out->lower_w_eff;
    if (out->fixed_w >= work) {
        /* 固定损耗已超工作目标（如高转速损耗/静耗）：禁止新增推进，限后预测为固定项 */
        out->scale = 0.0f;
        out->limited_w = out->fixed_w;
        out->over_work = true;
        if (out->fixed_w >= limit) out->over_limit = true;
        return;
    }
    if (demand > work) {
        /* 仅缩放六轴可缩放部分(A*s^2+B*s)，fixed 不缩放 */
        const float target = work;
        if (out->measured_valid && out->measured_w > target) {
            /* 实测已超工作目标：抑制新增动力，按比例缩放到工作目标 */
        }
        const float remaining = target - fixed_w;
        float s = lns_power_scale(fixed_w, A, B, remaining);
        /* 若实测已超 target，进一步按实测/目标比例收紧上限 */
        if (out->measured_valid && out->measured_w > 0.0f) {
            const float s_meas = fmaxf(0.0f, target / out->measured_w);
            if (s_meas < 1.0f && out->measured_w > target) s = fminf(s, s_meas);
        }
        out->scale = s;
        out->limited_w = fixed_w + A * s * s + B * s;
    }
}

void lns_power_eval_chassis(const LnsPowerModel *m,
                            const LnsWheelPowerInput wheels[4],
                            const LnsDmPowerInput tracks[2],
                            const LnsDmPowerInput joints[2],
                            const LnsPowerSample2 *chassis_meas,
                            const LnsPowerSample2 *joint_meas,
                            uint32_t now_us,
                            LnsPowerDomainResult *out_chassis,
                            LnsPowerDomainResult *out_joint)
{
    float A_c = 0.0f, B_c = 0.0f, C_c = 0.0f;
    float mech_c = 0.0f;     /* 仅同轴真实 N·m·rad/s（履带）；轮组原始特征单列 */
    float wheel_feat = 0.0f;
    bool valid = true;
    for (unsigned i = 0; i < 4; ++i) {
        const float xr = wheels[i].current_raw, rpm = wheels[i].rpm;
        if (!isfinite(xr) || !isfinite(rpm)) valid = false;
        if (!axis_status_ok(wheels[i].status_known, wheels[i].valid, wheels[i].fault,
                            wheels[i].enabled, wheels[i].stamp_us, now_us)) valid = false;
        const float x = fabsf(xr) / 1000.0f;
        const float v = fabsf(rpm) / 1000.0f;
        B_c += m->b_w * fabsf(x * v);
        A_c += m->a_w * x * x;
        C_c += m->c_w * v * v; /* 保持当前速度周期内固定项 */
        const float sign = (xr * rpm >= 0.0f) ? 1.0f : -1.0f;
        wheel_feat += sign * fabsf(x * v);
    }
    for (unsigned i = 0; i < 2; ++i) {
        const float t = tracks[i].torque_nm, w = tracks[i].speed_radps;
        if (!isfinite(t) || !isfinite(w)) valid = false;
        if (!axis_status_ok(tracks[i].status_known, tracks[i].valid, tracks[i].fault,
                            tracks[i].enabled, tracks[i].stamp_us, now_us)) valid = false;
        B_c += m->b_d * fabsf(t * w);
        A_c += m->a_d * t * t;
        C_c += m->c_d * w * w;
        mech_c += t * w;
    }
    /* 固定项含静耗+速度损耗；A仅电流/力矩平方可缩放项；B线性机械项 */
    const float fixed_c = m->idle_chassis_w + C_c;
    eval_domain(m, true, params_ok_chassis(m), valid, fixed_c, A_c, B_c, mech_c,
                chassis_meas, now_us, out_chassis);
    /* 轮组原始特征单独附在关节/底盘输出不可用字段外：用 out_chassis.mechanical_w 保持同轴mech；
     * 轮组原始特征记录到 demand/estimated? 不混入；见下方诊断静态不存。 */

    float A_j = 0.0f, B_j = 0.0f, C_j = 0.0f, mech_j = 0.0f;
    bool jvalid = true;
    for (unsigned i = 0; i < 2; ++i) {
        const float t = joints[i].torque_nm, w = joints[i].speed_radps;
        if (!isfinite(t) || !isfinite(w)) jvalid = false;
        if (!axis_status_ok(joints[i].status_known, joints[i].valid, joints[i].fault,
                            joints[i].enabled, joints[i].stamp_us, now_us)) jvalid = false;
        B_j += m->b_j * fabsf(t * w);
        A_j += m->a_j * t * t;
        C_j += m->c_j * w * w;
        mech_j += t * w;
    }
    (void)wheel_feat;
    eval_domain(m, false, params_ok_joint(m), jvalid, m->idle_joint_w + C_j, A_j, B_j,
                mech_j, joint_meas, now_us, out_joint);
}
