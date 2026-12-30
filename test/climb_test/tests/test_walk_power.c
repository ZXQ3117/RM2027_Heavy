#include "walk_power_io.h"
#include "lns_power.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

static int fails = 0;
#define CHECK(c) do { if (!(c)) { printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #c); fails++; } } while (0)

static uint8_t feed_line(WalkPowerIo *io, LnsPowerModel *m, LnsPowerSample2 *s,
                         const char *line, uint32_t now)
{
    uint8_t ev = WPIO_IGNORED;
    for (const char *p = line; *p; ++p) {
        const uint8_t e = wpio_feed_char(io, *p, m, s, now);
        if (e != WPIO_CONSUMED) ev = e;
    }
    return ev;
}

static void make_wheel_inputs(LnsWheelPowerInput wp[4], LnsDmPowerInput tr[2],
                              float current_raw, float rpm, uint32_t now)
{
    for (unsigned i = 0; i < 4; ++i) {
        wp[i].current_raw = current_raw; wp[i].rpm = rpm;
        wp[i].status_known = true; wp[i].valid = true; wp[i].fault = false;
        wp[i].enabled = true; wp[i].stamp_us = now;
    }
    for (unsigned i = 0; i < 2; ++i) {
        tr[i].torque_nm = 0.0f; tr[i].speed_radps = 0.0f;
        tr[i].status_known = true; tr[i].valid = true; tr[i].fault = false;
        tr[i].enabled = false; tr[i].stamp_us = now;
    }
}

static float eval_scale(const LnsPowerModel *m, const LnsPowerSample2 *meas,
                        uint32_t now, float cur, float rpm,
                        LnsPowerDomainResult *out)
{
    LnsWheelPowerInput wp[4]; LnsDmPowerInput tr[2], jt[2];
    make_wheel_inputs(wp, tr, cur, rpm, now);
    memset(jt, 0, sizeof jt);
    LnsPowerSample2 jmeas = {0};
    LnsPowerDomainResult jres;
    memset(&jres, 0, sizeof jres);
    lns_power_eval_chassis(m, wp, tr, jt, meas, &jmeas, now, out, &jres);
    return out->scale;
}

int main(void)
{
    LnsPowerModel m;
    memset(&m, 0, sizeof m);
    m.work_w = 40.0f; m.limit_w = 50.0f; m.calibrated_chassis = false;
    LnsPowerSample2 s;
    memset(&s, 0, sizeof s);
    WalkPowerIo io;
    wpio_init(&io);
    LnsPowerDomainResult res;
    uint32_t now = 100000u;

    /* 无模型/无实测：门禁输入无效，scale=0 */
    CHECK(fabsf(eval_scale(&m, &s, now, 0, 0, &res)) < 1e-6f);
    CHECK(!res.model_valid && !res.measured_valid);

    /* 单键/非$字符不由行协议消费 */
    CHECK(wpio_feed_char(&io, '?', &m, &s, now) == WPIO_IGNORED);
    CHECK(wpio_feed_char(&io, '$', &m, &s, now) == WPIO_CONSUMED);
    CHECK(wpio_feed_char(&io, 'M', &m, &s, now) == WPIO_CONSUMED);
    CHECK(wpio_feed_char(&io, ',', &m, &s, now) == WPIO_CONSUMED);

    /* 实测样本：$M,24V,1A,24W -> 实测有效，24W<40W scale=1 */
    CHECK(feed_line(&io, &m, &s, "24.0,1.0,24.0\r", now) == WPIO_MEAS_OK);
    CHECK(s.measured_valid && s.fresh && fabsf(s.voltage_v - 24.0f) < 1e-4f &&
          fabsf(s.current_a - 1.0f) < 1e-4f && fabsf(s.power_w - 24.0f) < 1e-4f);
    CHECK(s.stamp_us == now);
    CHECK(wpio_feed_char(&io, '?', &m, &s, now) == WPIO_IGNORED); /* 行结束恢复单键 */
    CHECK(fabsf(eval_scale(&m, &s, now, 0, 0, &res) - 1.0f) < 1e-5f);
    CHECK(res.measured_valid && res.measured_only && !res.model_valid);
    CHECK(fabsf(res.measured_w - 24.0f) < 1e-3f);

    /* 时标边界：20ms内有效，超过20ms过期 */
    wpio_sample_freshness(&s, now + LNS_POWER_STALE_US);
    CHECK(s.fresh);
    CHECK(eval_scale(&m, &s, now + LNS_POWER_STALE_US, 0, 0, &res) > 0.99f);
    wpio_sample_freshness(&s, now + LNS_POWER_STALE_US + 1u);
    CHECK(!s.fresh);
    CHECK(fabsf(eval_scale(&m, &s, now + LNS_POWER_STALE_US + 1u, 0, 0, &res)) < 1e-6f);
    CHECK(!res.measured_valid);

    /* 实测 48W：超工作目标40W，按40/48缩放 */
    now += 100000u;
    CHECK(feed_line(&io, &m, &s, "$M,24,2.0,48.0\n", now) == WPIO_MEAS_OK);
    const float sc48 = eval_scale(&m, &s, now, 0, 0, &res);
    CHECK(res.measured_valid && res.over_work && !res.over_limit);
    CHECK(sc48 > 0.82f && sc48 < 0.845f);

    /* 实测 72W：超50W硬限，scale=0 */
    now += 1000u;
    CHECK(feed_line(&io, &m, &s, "$M,24,3.0,72.0\r", now) == WPIO_MEAS_OK);
    CHECK(fabsf(eval_scale(&m, &s, now, 0, 0, &res)) < 1e-6f);
    CHECK(res.over_limit);

    /* P 与 V*I 不一致：测量冲突 -> scale=0 */
    now += 1000u;
    CHECK(feed_line(&io, &m, &s, "$M,24,1.0,30.0\r", now) == WPIO_MEAS_OK);
    CHECK(fabsf(eval_scale(&m, &s, now, 0, 0, &res)) < 1e-6f);
    CHECK(res.measurement_conflict && !res.measured_valid);

    /* 电压越界：lns 判无效 -> scale=0 */
    now += 1000u;
    CHECK(feed_line(&io, &m, &s, "$M,0,1.0,0.0\r", now) == WPIO_MEAS_OK);
    CHECK(fabsf(eval_scale(&m, &s, now, 0, 0, &res)) < 1e-6f);
    CHECK(!res.measured_valid);

    /* $Z 清除实测样本（模型仍无效） */
    now += 1000u;
    CHECK(feed_line(&io, &m, &s, "$Z\r", now) == WPIO_MEAS_CLEARED);
    CHECK(!s.measured_valid && !s.fresh);
    CHECK(fabsf(eval_scale(&m, &s, now, 0, 0, &res)) < 1e-6f);

    /* 非法/未知/超长行；$K仅停机允许装载 */
    CHECK(feed_line(&io, &m, &s, "$M,1,2\r", now) == WPIO_REJECT_FORMAT);
    CHECK(feed_line(&io, &m, &s, "$M,nan,1,1\r", now) == WPIO_REJECT_FORMAT);
    CHECK(feed_line(&io, &m, &s, "$K,5,5,0,0,1,0,0\r", now) == WPIO_REJECT_BUSY);
    CHECK(!m.calibrated_chassis);
    wpio_set_model_load_allowed(&io, true);
    CHECK(feed_line(&io, &m, &s, "$K,0,0,0,0,0,0,0\r", now) == WPIO_REJECT_VALUES);
    CHECK(!m.calibrated_chassis);
    CHECK(feed_line(&io, &m, &s, "$K,1,2\r", now) == WPIO_REJECT_FORMAT);
    CHECK(feed_line(&io, &m, &s, "$K,inf,0,0,0,0,0,0\r", now) == WPIO_REJECT_FORMAT);
    CHECK(feed_line(&io, &m, &s, "$K,-1,0,0,0,0,0,0\r", now) == WPIO_REJECT_VALUES);
    CHECK(feed_line(&io, &m, &s, "$Q\r", now) == WPIO_REJECT_UNKNOWN);
    CHECK(feed_line(&io, &m, &s, "$\r", now) == WPIO_REJECT_UNKNOWN);
    /* 超长行溢出后恢复非行状态 */
    CHECK(wpio_feed_char(&io, '$', &m, &s, now) == WPIO_CONSUMED);
    uint8_t ev = WPIO_CONSUMED;
    for (int i = 0; i < 130; ++i) {
        ev = wpio_feed_char(&io, 'A', &m, &s, now);
        if (ev != WPIO_CONSUMED) break;
    }
    CHECK(ev == WPIO_REJECT_OVERFLOW);
    CHECK(wpio_feed_char(&io, '?', &m, &s, now) == WPIO_IGNORED);
    /* 负值/非法模型不得改变模型状态 */
    CHECK(!m.calibrated_chassis);

    /* 合法 $K 模型：置 calibrated_chassis，低载使用模型估算，超40W限功率 */
    now += 1000u;
    CHECK(feed_line(&io, &m, &s, "$K,5,5,0,0,1,0,0\r", now) == WPIO_MODEL_OK);
    CHECK(m.calibrated_chassis && fabsf(m.idle_chassis_w - 5.0f) < 1e-4f &&
          fabsf(m.b_w - 5.0f) < 1e-4f && fabsf(m.limit_w - 50.0f) < 1e-4f);
    /* 低载：current=200raw/rpm=2000 -> B小，scale=1 */
    CHECK(fabsf(eval_scale(&m, &s, now, 200.0f, 2000.0f, &res) - 1.0f) < 1e-4f);
    CHECK(res.model_valid && !res.measured_valid && res.estimated_w > 5.0f && res.estimated_w < 20.0f);
    /* 高载：按模型缩放到40W工作目标，估算有限且限后不超40W */
    const float sc_hi = eval_scale(&m, &s, now, 1000.0f, 5000.0f, &res);
    CHECK(res.model_valid && res.over_work && sc_hi > 0.0f && sc_hi < 1.0f);
    CHECK(isfinite(res.estimated_w) && res.limited_w <= 40.1f);

    /* 实测优先级：模型有效+实测超50W -> scale=0 */
    CHECK(feed_line(&io, &m, &s, "$M,24,3.0,72.0\r", now) == WPIO_MEAS_OK);
    CHECK(fabsf(eval_scale(&m, &s, now, 1000.0f, 5000.0f, &res)) < 1e-6f);
    CHECK(res.over_limit);
    /* 模型有效+实测冲突(P!=V*I) -> scale=0，不得回退模型继续输出 */
    CHECK(feed_line(&io, &m, &s, "$M,24,1.0,30.0\r", now) == WPIO_MEAS_OK);
    CHECK(fabsf(eval_scale(&m, &s, now, 200.0f, 2000.0f, &res)) < 1e-6f);
    CHECK(res.measurement_conflict && !res.measured_valid);
    /* $Z 后模型仍有效 */
    CHECK(feed_line(&io, &m, &s, "$Z\r", now) == WPIO_MEAS_CLEARED);
    CHECK(m.calibrated_chassis);
    CHECK(eval_scale(&m, &s, now, 200.0f, 2000.0f, &res) > 0.99f);
    /* 直接构造全零且已标定的模型：lns 也必须判模型无效 */
    LnsPowerModel mz; memset(&mz, 0, sizeof mz);
    mz.calibrated_chassis = true; mz.work_w = 40.0f; mz.limit_w = 50.0f;
    CHECK(fabsf(eval_scale(&mz, &s, now, 200.0f, 2000.0f, &res)) < 1e-6f);
    CHECK(!res.model_valid && !res.measured_valid);

    /* 虚拟功率占位：$V,<watts> 启用/$V,off 关闭；24W scale1、48W按40/48缩放、72W硬限0 */
    WalkPowerIo vio; wpio_init(&vio);
    LnsPowerModel vm; memset(&vm, 0, sizeof vm); vm.work_w = 40.0f; vm.limit_w = 50.0f;
    LnsPowerSample2 vs; memset(&vs, 0, sizeof vs);
    CHECK(!wpio_virtual_sample(&vio, &vs, now));
    CHECK(feed_line(&vio, &vm, &vs, "$V,24\r", now) == WPIO_VIRTUAL_ON);
    CHECK(vio.virtual_enabled && fabsf(vio.virtual_w - 24.0f) < 1e-4f);
    CHECK(wpio_virtual_sample(&vio, &vs, now));
    CHECK(vs.measured_valid && vs.fresh && vs.voltage_v == 24.0f &&
          fabsf(vs.current_a - 1.0f) < 1e-4f && fabsf(vs.power_w - 24.0f) < 1e-4f);
    CHECK(fabsf(eval_scale(&vm, &vs, now, 0, 0, &res) - 1.0f) < 1e-4f);
    CHECK(res.measured_only && !res.model_valid && fabsf(res.measured_w - 24.0f) < 1e-3f);
    CHECK(feed_line(&vio, &vm, &vs, "$V,48\r", now) == WPIO_VIRTUAL_ON);
    CHECK(wpio_virtual_sample(&vio, &vs, now));
    const float v48 = eval_scale(&vm, &vs, now, 0, 0, &res);
    CHECK(v48 > 0.82f && v48 < 0.845f);
    CHECK(feed_line(&vio, &vm, &vs, "$V,72\r", now) == WPIO_VIRTUAL_ON);
    CHECK(wpio_virtual_sample(&vio, &vs, now));
    CHECK(fabsf(eval_scale(&vm, &vs, now, 0, 0, &res)) < 1e-6f && res.over_limit);
    CHECK(feed_line(&vio, &vm, &vs, "$V,-1\r", now) == WPIO_REJECT_VALUES);
    CHECK(feed_line(&vio, &vm, &vs, "$V,abc\r", now) == WPIO_REJECT_FORMAT);
    CHECK(feed_line(&vio, &vm, &vs, "$V,off\r", now) == WPIO_VIRTUAL_OFF);
    CHECK(!vio.virtual_enabled && !wpio_virtual_sample(&vio, &vs, now));
    CHECK(fabsf(eval_scale(&vm, &vs, now, 0, 0, &res)) < 1e-6f); /* vs仍是旧72W样本但测过期? 直接重新用新空样本 */
    memset(&vs, 0, sizeof vs);
    CHECK(fabsf(eval_scale(&vm, &vs, now, 0, 0, &res)) < 1e-6f);

    if (fails) { printf("FAILED %d\n", fails); return 1; }
    printf("ok walk power io host tests\n");
    return 0;
}
