#include "walk_sched.h"
#include <stdio.h>
#include <string.h>

static int fails = 0;
#define CHECK(c) do { if (!(c)) { printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #c); fails++; } } while (0)

#define KIND_LEG 0
#define KIND_TRK 1
static uint8_t leg_bit(uint8_t side) { return side == 0u ? 0x08u : 0x04u; }
static uint8_t trk_bit(uint8_t side) { return side == 0u ? 0x02u : 0x01u; }

typedef struct { uint32_t t; uint8_t a, s; } LogEnt;

typedef struct {
    WalkSched sch;
    uint32_t now;
    uint8_t lp_state; bool lp_fault;
    uint8_t leg_status[2]; bool leg_valid[2]; uint32_t leg_fb_us[2];
    uint8_t trk_status[2]; bool trk_valid[2]; uint32_t trk_fb_us[2];
    bool lp_dis_ack[2];
    uint8_t cm_dis_sent, cm_dis_ack;
    uint32_t dis_sent_us[2][2];
    bool pending; uint32_t pending_done, pending_submit; WcsCmd pending_cmd;
    bool resp_pending[2][2]; uint32_t resp_due[2][2]; uint8_t resp_status[2][2];
    bool drop_resp[2][2];
    bool fail_submit_once, fail_tx_once;
    uint32_t max_fb_age[2][2];
    uint32_t max_perm_leg_gap[2], max_perm_trk_gap[2]; /* 1ms tick间隔上限 */
    uint32_t last_leg_tick[2], last_trk_tick[2];
    uint32_t nlog; LogEnt log[8192];
} Sim;

static void sim_log(Sim *s, uint32_t t, uint8_t a, uint8_t side)
{
    if (s->nlog < sizeof s->log / sizeof s->log[0])
        s->log[s->nlog++] = (LogEnt){t, a, side};
}
static void sim_comm_gap(Sim *s, uint8_t kind, uint8_t side)
{
    uint32_t *last = kind == KIND_LEG ? &s->last_leg_tick[side] : &s->last_trk_tick[side];
    uint32_t *mx = kind == KIND_LEG ? &s->max_perm_leg_gap[side] : &s->max_perm_trk_gap[side];
    if (*last != 0u) {
        const uint32_t gap = s->now - *last;
        if (gap > *mx) *mx = gap;
    }
    *last = s->now;
}
static uint8_t response_status(const Sim *s, WcsCmd cmd)
{
    switch (cmd.action) {
    case WS_ACT_LEG_CLEAR:
    case WS_ACT_LEG_REENABLE_CLEAR:
    case WS_ACT_LEG_DISABLE:
        return 0u;
    case WS_ACT_LEG_ENABLE:
    case WS_ACT_LEG_REENABLE_SET:
        return 1u;
    case WS_ACT_LEG_MIT:
        return s->leg_status[cmd.side] == 1u ? 1u : s->leg_status[cmd.side];
    case WS_ACT_LEG_QUERY:
        return s->leg_status[cmd.side];
    case WS_ACT_TRACK_QUERY:
    case WS_ACT_TRACK_DISABLE:
    default:
        return 0u;
    }
}

/* 按实际主循环顺序模拟：TX完成 -> RX反馈 -> 构造WcsInput -> 每1ms调度机会 */
/* 由于需要场景控制reset_pending，改用显式参数字段：重写为带字段版本 */
typedef struct {
    Sim b;
    bool reset_pending;
    uint8_t reset_need_mask;
} SimExt;

static SimExt g_sim;

static void ext_tick(void)
{
    Sim *s = &g_sim.b;
    s->now += 1000u;
    for (unsigned kind = 0; kind < 2; ++kind) {
        for (unsigned side = 0; side < 2; ++side) {
            if (s->resp_pending[kind][side] && s->now >= s->resp_due[kind][side]) {
                s->resp_pending[kind][side] = false;
                if (s->drop_resp[kind][side]) continue;
                const uint8_t st = s->resp_status[kind][side];
                if (kind == KIND_LEG) {
                    s->leg_status[side] = st;
                    s->leg_valid[side] = true;
                    s->leg_fb_us[side] = s->now;
                    if (st == 0u && s->dis_sent_us[KIND_LEG][side] != 0u &&
                        (int32_t)(s->now - s->dis_sent_us[KIND_LEG][side]) >= 0) {
                        if (s->lp_state == LP_ST_DISABLING || s->lp_state == LP_ST_FAULT || s->lp_fault)
                            s->lp_dis_ack[side] = true;
                        if (s->cm_dis_sent & leg_bit((uint8_t)side)) s->cm_dis_ack |= leg_bit((uint8_t)side);
                    }
                } else {
                    s->trk_status[side] = st;
                    s->trk_valid[side] = true;
                    s->trk_fb_us[side] = s->now;
                    if (st == 0u && s->dis_sent_us[KIND_TRK][side] != 0u &&
                        (int32_t)(s->now - s->dis_sent_us[KIND_TRK][side]) >= 0 &&
                        (s->cm_dis_sent & trk_bit((uint8_t)side)))
                        s->cm_dis_ack |= trk_bit((uint8_t)side);
                }
            }
        }
    }
    if (s->pending && s->now >= s->pending_done) {
        s->pending = false;
        const WcsCmd cmd = s->pending_cmd;
        bool ok = true;
        if (s->fail_tx_once) { ok = false; s->fail_tx_once = false; }
        wcs_tx_event(&s->sch, cmd, s->now, ok);
        if (ok) {
            const uint8_t side = cmd.side & 1u;
            if (cmd.action == WS_ACT_LEG_DISABLE) {
                s->cm_dis_sent |= leg_bit(side);
                s->dis_sent_us[KIND_LEG][side] = s->pending_submit;
            } else if (cmd.action == WS_ACT_TRACK_DISABLE) {
                s->cm_dis_sent |= trk_bit(side);
                s->dis_sent_us[KIND_TRK][side] = s->pending_submit;
            }
            const bool leg_act = (cmd.action >= WS_ACT_LEG_DISABLE && cmd.action <= WS_ACT_LEG_QUERY);
            const uint8_t kind = leg_act ? KIND_LEG : KIND_TRK;
            s->resp_pending[kind][side] = true;
            s->resp_due[kind][side] = s->now + 2000u;
            s->resp_status[kind][side] = response_status(s, cmd);
        }
    }
    for (unsigned kind = 0; kind < 2; ++kind) {
        for (unsigned side = 0; side < 2; ++side) {
            const bool valid = kind == KIND_LEG ? s->leg_valid[side] : s->trk_valid[side];
            const uint32_t fb = kind == KIND_LEG ? s->leg_fb_us[side] : s->trk_fb_us[side];
            if (valid && fb != 0u) {
                const uint32_t age = s->now - fb;
                if (age > s->max_fb_age[kind][side]) s->max_fb_age[kind][side] = age;
            }
        }
    }
    if (s->pending) return; /* 主循环忙等下一拍，无新提交机会 */
    WcsInput in; memset(&in, 0, sizeof in);
    in.lp_state = s->lp_state; in.lp_fault = s->lp_fault;
    for (unsigned side = 0; side < 2; ++side) {
        in.lp_leg_status[side] = s->leg_status[side];
        in.lp_leg_valid[side] = s->leg_valid[side];
        in.lp_leg_fb_us[side] = s->leg_fb_us[side];
        in.lp_disabled_ack[side] = s->lp_dis_ack[side];
        in.track_status[side] = s->trk_status[side];
        in.track_valid[side] = s->trk_valid[side];
        in.track_fb_us[side] = s->trk_fb_us[side];
    }
    in.reset_pending = g_sim.reset_pending;
    in.reset_need_mask = g_sim.reset_need_mask;
    in.cm_disable_sent_mask = s->cm_dis_sent;
    in.cm_disabled_ack_mask = s->cm_dis_ack;
    const WcsCmd cmd = wcs_next(&s->sch, &in, s->now);
    if (cmd.action == WS_ACT_NONE) return;
    sim_log(s, s->now, cmd.action, cmd.side);
    if (cmd.action == WS_ACT_LEG_ENABLED_DONE) {
        wcs_submit_result(&s->sch, cmd, s->now, true);
        return;
    }
    if (s->fail_submit_once) {
        s->fail_submit_once = false;
        wcs_submit_result(&s->sch, cmd, s->now, false);
        return;
    }
    wcs_submit_result(&s->sch, cmd, s->now, true);
    s->pending = true;
    s->pending_done = s->now + 1000u;
    s->pending_submit = s->now;
    s->pending_cmd = cmd;
    const bool leg_act = (cmd.action >= WS_ACT_LEG_DISABLE && cmd.action <= WS_ACT_LEG_QUERY);
    sim_comm_gap(s, leg_act ? KIND_LEG : KIND_TRK, cmd.side & 1u);
}

static void run_ms(unsigned ms) { for (unsigned i = 0; i < ms; ++i) ext_tick(); }
static void reset_sim(uint8_t lp_state)
{
    memset(&g_sim, 0, sizeof g_sim);
    Sim *s = &g_sim.b;
    s->now = 1000000u;
    s->lp_state = lp_state;
    wcs_init(&s->sch, s->now);
}

int main(void)
{
    Sim *s = &g_sim.b;

    /* A. 空闲(模式4 PREP/IDLE)：四轴只读查询均得到服务，最大间隔/反馈帧龄受控 */
    reset_sim(LP_ST_IDLE);
    run_ms(200);
    CHECK(s->sch.count_leg_query[0] >= 15 && s->sch.count_leg_query[1] >= 15);
    CHECK(s->sch.count_track_query[0] >= 8 && s->sch.count_track_query[1] >= 8);
    CHECK(s->sch.max_leg_any_gap_us[0] <= 15000u && s->sch.max_leg_any_gap_us[1] <= 15000u);
    CHECK(s->sch.max_track_any_gap_us[0] <= 25000u && s->sch.max_track_any_gap_us[1] <= 25000u);
    CHECK(s->max_fb_age[KIND_LEG][0] <= 20000u && s->max_fb_age[KIND_LEG][1] <= 20000u);
    CHECK(s->max_fb_age[KIND_TRK][0] <= 30000u && s->max_fb_age[KIND_TRK][1] <= 30000u);
    printf("sched idle: legQ=%u/%u trkQ=%u/%u maxLegGap=%u/%u us maxTrkGap=%u/%u us fbAgeL=%u/%u fbAgeT=%u/%u us\n",
           s->sch.count_leg_query[0], s->sch.count_leg_query[1],
           s->sch.count_track_query[0], s->sch.count_track_query[1],
           s->sch.max_leg_any_gap_us[0], s->sch.max_leg_any_gap_us[1],
           s->sch.max_track_any_gap_us[0], s->sch.max_track_any_gap_us[1],
           s->max_fb_age[KIND_LEG][0], s->max_fb_age[KIND_LEG][1],
           s->max_fb_age[KIND_TRK][0], s->max_fb_age[KIND_TRK][1]);

    /* B. ENABLE：清错双侧->20ms->使能双侧->2ms->ENABLED_DONE；期间履带查询不饿死 */
    reset_sim(LP_ST_ENABLE);
    run_ms(80);
    uint8_t seq[8]; unsigned nseq = 0;
    for (uint32_t i = 0; i < s->nlog && nseq < 8; ++i) {
        const uint8_t a = s->log[i].a;
        if (a == WS_ACT_LEG_CLEAR || a == WS_ACT_LEG_ENABLE || a == WS_ACT_LEG_ENABLED_DONE) {
            seq[nseq] = (uint8_t)((a << 1) | s->log[i].s); nseq++;
        }
    }
    CHECK(nseq >= 5);
    CHECK((seq[0] >> 1) == WS_ACT_LEG_CLEAR && (seq[0] & 1) == 0);
    CHECK((seq[1] >> 1) == WS_ACT_LEG_CLEAR && (seq[1] & 1) == 1);
    CHECK((seq[2] >> 1) == WS_ACT_LEG_ENABLE && (seq[2] & 1) == 0);
    CHECK((seq[3] >> 1) == WS_ACT_LEG_ENABLE && (seq[3] & 1) == 1);
    CHECK((seq[4] >> 1) == WS_ACT_LEG_ENABLED_DONE);
    CHECK(s->sch.count_enable_done == 1u);
    CHECK(s->sch.count_track_query[0] >= 2 && s->sch.count_track_query[1] >= 2);
    CHECK(s->leg_status[0] == 1u && s->leg_status[1] == 1u);
    CHECK(s->sch.max_track_any_gap_us[0] <= 25000u && s->sch.max_track_any_gap_us[1] <= 25000u);

    /* C. 活动态 PRELOAD/HOME/EXTEND/HOLD/LOWER：MIT每腿250Hz+履带只读50Hz，不饿死 */
    reset_sim(LP_ST_PRELOAD);
    s->leg_status[0] = s->leg_status[1] = 1u;
    s->leg_valid[0] = s->leg_valid[1] = true;
    s->leg_fb_us[0] = s->leg_fb_us[1] = s->now;
    s->trk_status[0] = s->trk_status[1] = 0u;
    s->trk_valid[0] = s->trk_valid[1] = true;
    s->trk_fb_us[0] = s->trk_fb_us[1] = s->now;
    run_ms(100);
    CHECK(s->sch.count_leg_mit[0] >= 20 && s->sch.count_leg_mit[1] >= 20);
    CHECK(s->sch.max_leg_mit_gap_us[0] <= 8000u && s->sch.max_leg_mit_gap_us[1] <= 8000u);
    CHECK(s->sch.count_track_query[0] >= 4 && s->sch.count_track_query[1] >= 4);
    CHECK(s->sch.max_track_any_gap_us[0] <= 30000u && s->sch.max_track_any_gap_us[1] <= 30000u);
    CHECK(s->max_fb_age[KIND_LEG][0] <= 20000u && s->max_fb_age[KIND_LEG][1] <= 20000u);
    CHECK(s->max_fb_age[KIND_TRK][0] <= 40000u && s->max_fb_age[KIND_TRK][1] <= 40000u);
    const uint8_t states[4] = {LP_ST_HOME, LP_ST_EXTEND, LP_ST_HOLD, LP_ST_LOWER};
    for (unsigned k = 0; k < 4; ++k) {
        s->lp_state = states[k];
        run_ms(60);
        CHECK(s->sch.count_leg_mit[0] >= 20 && s->sch.count_leg_mit[1] >= 20);
        CHECK(s->max_fb_age[KIND_LEG][0] <= 20000u && s->max_fb_age[KIND_LEG][1] <= 20000u);
    }
    CHECK(s->sch.max_track_any_gap_us[0] <= 30000u && s->sch.max_track_any_gap_us[1] <= 30000u);
    printf("sched active: MIT=%u/%u maxMitGap=%u/%u us maxLegGap=%u/%u maxTrkGap=%u/%u us fbAgeL=%u/%u fbAgeT=%u/%u\n",
           s->sch.count_leg_mit[0], s->sch.count_leg_mit[1],
           s->sch.max_leg_mit_gap_us[0], s->sch.max_leg_mit_gap_us[1],
           s->sch.max_leg_any_gap_us[0], s->sch.max_leg_any_gap_us[1],
           s->sch.max_track_any_gap_us[0], s->sch.max_track_any_gap_us[1],
           s->max_fb_age[KIND_LEG][0], s->max_fb_age[KIND_LEG][1],
           s->max_fb_age[KIND_TRK][0], s->max_fb_age[KIND_TRK][1]);

    /* D. PRELOAD补清错/补使能：状态13先补清错后补使能恢复1；MIT持续 */
    reset_sim(LP_ST_PRELOAD);
    s->leg_status[0] = 1u; s->leg_status[1] = 13u;
    s->leg_valid[0] = s->leg_valid[1] = true;
    s->leg_fb_us[0] = s->leg_fb_us[1] = s->now;
    s->trk_valid[0] = s->trk_valid[1] = true;
    s->trk_fb_us[0] = s->trk_fb_us[1] = s->now;
    bool saw_clear = false, saw_set = false;
    for (unsigned k = 0; k < 400; ++k) {
        ext_tick();
        for (uint32_t i = (s->nlog > 1 ? s->nlog - 1 : 0); i < s->nlog; ++i) {
            if (s->log[i].a == WS_ACT_LEG_REENABLE_CLEAR && s->log[i].s == 1) saw_clear = true;
            if (s->log[i].a == WS_ACT_LEG_REENABLE_SET && s->log[i].s == 1) saw_set = true;
        }
    }
    CHECK(saw_clear && saw_set && s->leg_status[1] == 1u);
    CHECK(s->sch.max_leg_mit_gap_us[0] <= 8000u && s->sch.max_leg_mit_gap_us[1] <= 8000u);

    /* E. DISABLING缺ACK：失能优先，侧1无应答每200ms重试；侧0一次确认；履带查询持续 */
    reset_sim(LP_ST_DISABLING);
    s->leg_status[0] = s->leg_status[1] = 1u;
    s->leg_valid[0] = s->leg_valid[1] = true;
    s->leg_fb_us[0] = s->leg_fb_us[1] = s->now;
    s->trk_valid[0] = s->trk_valid[1] = true;
    s->trk_fb_us[0] = s->trk_fb_us[1] = s->now;
    s->drop_resp[KIND_LEG][1] = true; /* 侧1失能应答丢失 */
    run_ms(1000);
    CHECK(s->sch.count_leg_disable[0] == 1u);
    CHECK(s->sch.count_leg_disable[1] >= 5u); /* 首次 + 200ms重试 */
    CHECK(s->lp_dis_ack[0] && !s->lp_dis_ack[1]);
    CHECK(s->sch.count_track_query[0] >= 30 && s->sch.count_track_query[1] >= 30);
    CHECK(s->sch.max_track_any_gap_us[0] <= 40000u && s->sch.max_track_any_gap_us[1] <= 40000u);
    printf("sched disable-noack: disable=%u/%u trackQ=%u/%u maxTrkGap=%u/%u us\n",
           s->sch.count_leg_disable[0], s->sch.count_leg_disable[1],
           s->sch.count_track_query[0], s->sch.count_track_query[1],
           s->sch.max_track_any_gap_us[0], s->sch.max_track_any_gap_us[1]);

    /* F. 复位：已失能PREP/IDLE仍对四轴发失能并等新鲜ACK */
    reset_sim(LP_ST_IDLE);
    g_sim.reset_pending = true; g_sim.reset_need_mask = 0x0Fu;
    s->leg_status[0] = s->leg_status[1] = 0u;
    s->leg_valid[0] = s->leg_valid[1] = true; s->leg_fb_us[0] = s->leg_fb_us[1] = s->now;
    s->trk_status[0] = s->trk_status[1] = 0u;
    s->trk_valid[0] = s->trk_valid[1] = true; s->trk_fb_us[0] = s->trk_fb_us[1] = s->now;
    run_ms(150);
    CHECK(s->sch.count_leg_disable[0] == 1u && s->sch.count_leg_disable[1] == 1u);
    CHECK(s->sch.count_track_disable[0] == 1u && s->sch.count_track_disable[1] == 1u);
    CHECK(s->cm_dis_ack == 0x0Fu);
    /* 复位中侧1(履带)ACK丢失：重试持续，侧0/腿不重复 */
    reset_sim(LP_ST_FAULT);
    s->lp_fault = true;
    g_sim.reset_pending = true; g_sim.reset_need_mask = 0x0Fu;
    s->leg_status[0] = s->leg_status[1] = 1u;
    s->leg_valid[0] = s->leg_valid[1] = true; s->leg_fb_us[0] = s->leg_fb_us[1] = s->now;
    s->trk_status[0] = s->trk_status[1] = 0u;
    s->trk_valid[0] = s->trk_valid[1] = true; s->trk_fb_us[0] = s->trk_fb_us[1] = s->now;
    s->drop_resp[KIND_TRK][1] = true;
    s->drop_resp[KIND_LEG][1] = true; /* 故障侧1缺ACK */
    run_ms(700);
    CHECK(s->sch.count_track_disable[0] == 1u);
    CHECK(s->sch.count_track_disable[1] >= 3u);
    CHECK(s->sch.count_leg_disable[0] == 1u);
    CHECK(s->sch.count_leg_disable[1] >= 3u);
    CHECK(!s->lp_dis_ack[1] && s->lp_dis_ack[0]);
    CHECK(s->cm_dis_ack != 0u);

    /* G. 在途发送时复位：完成当前帧后优先发失能，不继续MIT/查询 */
    reset_sim(LP_ST_HOLD);
    s->leg_status[0] = s->leg_status[1] = 1u;
    s->leg_valid[0] = s->leg_valid[1] = true; s->leg_fb_us[0] = s->leg_fb_us[1] = s->now;
    s->trk_valid[0] = s->trk_valid[1] = true; s->trk_fb_us[0] = s->trk_fb_us[1] = s->now;
    run_ms(30);
    while (!s->pending) ext_tick(); /* 确保有在途帧 */
    g_sim.reset_pending = true; g_sim.reset_need_mask = 0x0Fu;
    s->cm_dis_sent = 0u; s->cm_dis_ack = 0u;
    const uint32_t log_before = s->nlog;
    /* 等当前在途完成后的第一个新动作 */
    bool first_ok = false;
    for (int k = 0; k < 50 && !first_ok; ++k) {
        ext_tick();
        if (s->nlog > log_before) {
            const uint8_t a = s->log[log_before].a;
            first_ok = (a == WS_ACT_LEG_DISABLE || a == WS_ACT_TRACK_DISABLE);
        }
    }
    CHECK(first_ok);

    /* H. 提交失败/发送完成失败：快速重试，MIT不长期丢失 */
    reset_sim(LP_ST_PRELOAD);
    s->leg_status[0] = s->leg_status[1] = 1u;
    s->leg_valid[0] = s->leg_valid[1] = true; s->leg_fb_us[0] = s->leg_fb_us[1] = s->now;
    s->trk_valid[0] = s->trk_valid[1] = true; s->trk_fb_us[0] = s->trk_fb_us[1] = s->now;
    run_ms(30);
    s->fail_submit_once = true;
    run_ms(100);
    CHECK(s->sch.submit_fail_count >= 1u);
    CHECK(s->sch.max_leg_mit_gap_us[0] <= 10000u && s->sch.max_leg_mit_gap_us[1] <= 10000u);
    s->fail_tx_once = true;
    run_ms(100);
    CHECK(s->sch.max_leg_mit_gap_us[0] <= 12000u && s->sch.max_leg_mit_gap_us[1] <= 12000u);

    if (fails) { printf("FAILED %d\n", fails); return 1; }
    printf("ok walk sched host tests\n");
    return 0;
}
