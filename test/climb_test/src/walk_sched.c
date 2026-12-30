#include "walk_sched.h"
#include <string.h>

static const uint8_t k_track_bit[2] = {0x02u, 0x01u}; /* side0左ID2 bit1, side1右ID1 bit0 */
static const uint8_t k_leg_bit[2] = {0x08u, 0x04u};   /* side0左ID4 bit3, side1右ID3 bit2 */

const char *wcs_action_name(uint8_t action)
{
    static const char *const n[] = {
        "NONE", "TRACK_QUERY", "TRACK_DISABLE", "LEG_DISABLE", "LEG_CLEAR",
        "LEG_ENABLE", "LEG_REENABLE_CLEAR", "LEG_REENABLE_SET", "LEG_MIT",
        "LEG_QUERY", "LEG_ENABLED_DONE"
    };
    return action <= WS_ACT_LEG_ENABLED_DONE ? n[action] : "?";
}

static bool due(uint32_t last, uint32_t interval, uint32_t now)
{
    return last == 0u || (uint32_t)(now - last) >= interval;
}
static bool lp_state_is_query(uint8_t st)
{
    return st == LP_ST_IDLE || st == LP_ST_PRECHECK || st == LP_ST_DONE;
}
static uint32_t stamp(uint32_t now) { return now ? now : 1u; }

static void note_leg_any(WalkSched *s, uint8_t side, uint32_t now)
{
    if (s->last_leg_any_us[side] != 0u) {
        const uint32_t gap = now - s->last_leg_any_us[side];
        if (gap > s->max_leg_any_gap_us[side]) s->max_leg_any_gap_us[side] = gap;
    }
    s->last_leg_any_us[side] = now ? now : 1u;
}
static void note_track_any(WalkSched *s, uint8_t side, uint32_t now)
{
    if (s->last_track_any_us[side] != 0u) {
        const uint32_t gap = now - s->last_track_any_us[side];
        if (gap > s->max_track_any_gap_us[side]) s->max_track_any_gap_us[side] = gap;
    }
    s->last_track_any_us[side] = now ? now : 1u;
}

void wcs_init(WalkSched *s, uint32_t now_us)
{
    (void)now_us;
    memset(s, 0, sizeof *s);
    s->prev_lp_state = LP_ST_IDLE;
}

void wcs_lp_started(WalkSched *s)
{
    s->en_step = 0u;
    s->en_us = s->en_us2 = 0u;
    s->leg_dis_issued = 0u;
    s->track_dis_issued = 0u;
    s->leg_dis_retry_us[0] = s->leg_dis_retry_us[1] = 0u;
    s->track_dis_retry_us[0] = s->track_dis_retry_us[1] = 0u;
    s->last_reenable_us[0] = s->last_reenable_us[1] = 0u;
    s->last_mit_us[0] = s->last_mit_us[1] = 0u;
    s->last_leg_query_us[0] = s->last_leg_query_us[1] = 0u;
    s->mit_rr = s->query_rr = s->dis_rr = 0u;
}

static WcsCmd mk(uint8_t action, uint8_t side)
{
    WcsCmd c; c.action = action; c.side = side; return c;
}

WcsCmd wcs_next(WalkSched *s, const WcsInput *in, uint32_t now_us)
{
    const uint32_t now = now_us;
    const uint8_t prev_state = s->prev_lp_state;
    const bool lp_dis = (in->lp_state == LP_ST_DISABLING || in->lp_state == LP_ST_FAULT || in->lp_fault);
    const bool active = (in->lp_state >= LP_ST_PRELOAD && in->lp_state <= LP_ST_UNLOAD);
    const bool prev_active = (prev_state >= LP_ST_PRELOAD && prev_state <= LP_ST_UNLOAD);
    if (active && !prev_active) {
        s->last_reenable_us[0] = stamp(now);
        s->last_reenable_us[1] = stamp(now);
    }
    /* 进入ENABLE时重置序列起点（wcs_lp_started也重置，这里防御外部直接切状态测试） */
    if (in->lp_state == LP_ST_ENABLE && prev_state != LP_ST_ENABLE) {
        s->en_step = 0u; s->en_us = 0u; s->en_us2 = 0u;
    }
    s->prev_lp_state = in->lp_state;
    s->prev_lp_fault = in->lp_fault;

    /* 1) 失能最高优先：腿（LpCore失能/FAULT或cm复位需ACK）与履带复位/非0状态 */
    bool leg_need[2], track_need[2];
    for (unsigned side = 0; side < 2; ++side) {
        const bool lp_need = lp_dis && !in->lp_disabled_ack[side];
        const bool rst_leg = in->reset_pending && (in->reset_need_mask & k_leg_bit[side]) &&
                             !(in->cm_disabled_ack_mask & k_leg_bit[side]);
        leg_need[side] = lp_need || rst_leg;
        if (!leg_need[side]) s->leg_dis_issued &= (uint8_t)~(1u << side);
        const bool rst_trk = in->reset_pending && (in->reset_need_mask & k_track_bit[side]) &&
                             !(in->cm_disabled_ack_mask & k_track_bit[side]);
        const bool bad_trk = in->track_valid[side] && in->track_status[side] != 0u;
        track_need[side] = rst_trk || bad_trk;
        if (!track_need[side]) s->track_dis_issued &= (uint8_t)~(1u << side);
    }
    for (unsigned k = 0; k < 4u; ++k) {
        const uint8_t idx = (uint8_t)((s->dis_rr + k) & 3u);
        const uint8_t kind = idx >> 1; /* 0=leg,1=track */
        const uint8_t side = idx & 1u;
        const bool need = kind == 0u ? leg_need[side] : track_need[side];
        if (!need) continue;
        const uint8_t mask = (uint8_t)(1u << side);
        const uint8_t issued = kind == 0u ? s->leg_dis_issued : s->track_dis_issued;
        const uint32_t retry = kind == 0u ? s->leg_dis_retry_us[side] : s->track_dis_retry_us[side];
        if (!(issued & mask) || (uint32_t)(now - retry) >= WS_DISABLE_RETRY_US) {
            return mk(kind == 0u ? WS_ACT_LEG_DISABLE : WS_ACT_TRACK_DISABLE, side);
        }
    }

    /* 2) LpCore 使能序列：清错0xFB双侧 -> 20ms -> 使能0xFC双侧 -> 2ms -> lp_on_enabled */
    if (in->lp_state == LP_ST_ENABLE && !lp_dis) {
        switch (s->en_step) {
        case 0u: return mk(WS_ACT_LEG_CLEAR, 0u);
        case 1u:
            if (s->en_us != 0u && (uint32_t)(now - s->en_us) >= WS_ENABLE_FRAME_GAP_US)
                return mk(WS_ACT_LEG_CLEAR, 1u);
            break;
        case 2u:
            if (s->en_us != 0u && (uint32_t)(now - s->en_us) >= WS_ENABLE_CLEAR_TO_SET_US)
                return mk(WS_ACT_LEG_ENABLE, 0u);
            break;
        case 3u:
            if (s->en_us != 0u && (uint32_t)(now - s->en_us) >= WS_ENABLE_FRAME_GAP_US)
                return mk(WS_ACT_LEG_ENABLE, 1u);
            break;
        case 4u:
            if (s->en_us2 != 0u && (uint32_t)(now - s->en_us2) >= WS_ENABLE_DONE_GAP_US)
                return mk(WS_ACT_LEG_ENABLED_DONE, 0u);
            break;
        default: break;
        }
    }

    /* 3) PRELOAD/活动态缺状态1：限频补清错/补使能 */
    if (active) {
        for (unsigned k = 0; k < 2; ++k) {
            const uint8_t side = (uint8_t)((s->mit_rr + k) & 1u);
            if (in->lp_leg_status[side] != 1u &&
                due(s->last_reenable_us[side], WS_REENABLE_RETRY_US, now)) {
                const uint8_t act = (in->lp_leg_status[side] >= 8u) ?
                                    WS_ACT_LEG_REENABLE_CLEAR : WS_ACT_LEG_REENABLE_SET;
                return mk(act, side);
            }
        }
    }

    /* 4) 活动态后腿 MIT 控制：每腿目标250Hz，按最旧优先 */
    if (active) {
        uint8_t pick = 2u;
        bool pick_due = false;
        for (unsigned k = 0; k < 2; ++k) {
            const uint8_t side = (uint8_t)((s->mit_rr + k) & 1u);
            if (!due(s->last_mit_us[side], WS_LEG_MIT_INTERVAL_US, now)) continue;
            if (!pick_due || s->last_mit_us[side] < s->last_mit_us[pick]) {
                pick = side; pick_due = true;
            }
        }
        if (pick_due) return mk(WS_ACT_LEG_MIT, pick);
    }

    /* 5) 查询（按到期时间最早）：非活动腿查询（含失能等待中已发失能未ACK侧）与履带只读查询 */
    bool legq_due[2] = {false, false};
    bool legq_ok[2] = {false, false};
    for (unsigned side = 0; side < 2; ++side) {
        if (lp_dis) {
            /* 失能已提交但ACK未到：查询可让失能电机回status=0（≥10ms间隔） */
            legq_ok[side] = (s->leg_dis_issued & (1u << side)) && !in->lp_disabled_ack[side];
        } else if (lp_state_is_query(in->lp_state)) {
            legq_ok[side] = true;
        }
        if (legq_ok[side]) legq_due[side] = due(s->last_leg_query_us[side], WS_LEG_QUERY_INTERVAL_US, now);
    }
    bool trkq_due[2];
    for (unsigned side = 0; side < 2; ++side)
        trkq_due[side] = due(s->last_track_query_us[side], WS_TRACK_QUERY_INTERVAL_US, now);

    for (unsigned k = 0; k < 4u; ++k) {
        const uint8_t idx = (uint8_t)((s->query_rr + k) & 3u);
        const uint8_t kind = idx >> 1;
        const uint8_t side = idx & 1u;
        if (kind == 0u && legq_due[side]) return mk(WS_ACT_LEG_QUERY, side);
        if (kind == 1u && trkq_due[side]) return mk(WS_ACT_TRACK_QUERY, side);
    }
    return mk(WS_ACT_NONE, 0u);
}

static void note_gap(uint32_t *last, uint32_t *max_gap, uint32_t now)
{
    if (*last != 0u) {
        const uint32_t gap = (uint32_t)(now - *last);
        if (gap > *max_gap) *max_gap = gap;
    }
    *last = stamp(now);
}

void wcs_submit_result(WalkSched *s, WcsCmd cmd, uint32_t now_us, bool ok)
{
    const uint32_t now = stamp(now_us);
    if (!ok) { s->submit_fail_count++; return; }
    const uint8_t side = cmd.side & 1u;
    switch (cmd.action) {
    case WS_ACT_TRACK_DISABLE:
        note_track_any(s, side, now);
        s->count_track_disable[side]++;
        s->track_dis_issued |= (uint8_t)(1u << side);
        s->track_dis_retry_us[side] = now;
        s->dis_rr = (uint8_t)(((side | 2u) + 1u) & 3u);
        break;
    case WS_ACT_LEG_DISABLE:
        note_leg_any(s, side, now);
        s->count_leg_disable[side]++;
        s->leg_dis_issued |= (uint8_t)(1u << side);
        s->leg_dis_retry_us[side] = now;
        s->dis_rr = (uint8_t)((((side) & 1u) + 1u) & 3u);
        break;
    case WS_ACT_TRACK_QUERY:
        note_track_any(s, side, now);
        note_gap(&s->last_track_query_us[side], &s->max_track_query_gap_us[side], now);
        s->count_track_query[side]++;
        s->query_rr = (uint8_t)(((side | 2u) + 1u) & 3u);
        break;
    case WS_ACT_LEG_QUERY:
        note_leg_any(s, side, now);
        note_gap(&s->last_leg_query_us[side], &s->max_leg_query_gap_us[side], now);
        s->count_leg_query[side]++;
        s->query_rr = (uint8_t)((side + 1u) & 1u);
        break;
    case WS_ACT_LEG_MIT:
        note_leg_any(s, side, now);
        note_gap(&s->last_mit_us[side], &s->max_leg_mit_gap_us[side], now);
        s->count_leg_mit[side]++;
        s->mit_rr = (uint8_t)(side ^ 1u);
        break;
    case WS_ACT_LEG_CLEAR:
        note_leg_any(s, side, now);
        if (s->en_step == 0u) { s->en_step = 1u; s->en_us = now; }
        else if (s->en_step == 1u) { s->en_step = 2u; s->en_us = now; }
        break;
    case WS_ACT_LEG_ENABLE:
        note_leg_any(s, side, now);
        if (s->en_step == 2u) { s->en_step = 3u; s->en_us = now; }
        else if (s->en_step == 3u) { s->en_step = 4u; s->en_us2 = now; }
        break;
    case WS_ACT_LEG_REENABLE_CLEAR:
        /* 清错后约20ms再补使能，避免等待完整150ms重试周期 */
        note_leg_any(s, side, now);
        s->last_reenable_us[side] = now - WS_REENABLE_RETRY_US + WS_ENABLE_CLEAR_TO_SET_US;
        break;
    case WS_ACT_LEG_REENABLE_SET:
        note_leg_any(s, side, now);
        s->last_reenable_us[side] = now;
        break;
    case WS_ACT_LEG_ENABLED_DONE:
        s->en_step = 5u;
        s->count_enable_done++;
        break;
    default:
        break;
    }
}

void wcs_tx_event(WalkSched *s, WcsCmd cmd, uint32_t now_us, bool ok)
{
    if (ok) return;
    const uint8_t side = cmd.side & 1u;
    const uint32_t now = stamp(now_us);
    switch (cmd.action) {
    case WS_ACT_TRACK_DISABLE:
        s->track_dis_issued &= (uint8_t)~(1u << side);
        s->track_dis_retry_us[side] = 0u;
        break;
    case WS_ACT_LEG_DISABLE:
        s->leg_dis_issued &= (uint8_t)~(1u << side);
        s->leg_dis_retry_us[side] = 0u;
        break;
    case WS_ACT_TRACK_QUERY: s->last_track_query_us[side] = 0u; break;
    case WS_ACT_LEG_QUERY: s->last_leg_query_us[side] = 0u; break;
    case WS_ACT_LEG_MIT: s->last_mit_us[side] = 0u; break;
    case WS_ACT_LEG_CLEAR:
        if (s->en_step == 1u) { s->en_step = 0u; s->en_us = 0u; }
        else if (s->en_step == 2u) { s->en_step = 1u; s->en_us = now - WS_ENABLE_FRAME_GAP_US; }
        break;
    case WS_ACT_LEG_ENABLE:
        if (s->en_step == 3u) { s->en_step = 2u; s->en_us = now - WS_ENABLE_CLEAR_TO_SET_US; }
        else if (s->en_step == 4u) { s->en_step = 3u; s->en_us = now - WS_ENABLE_FRAME_GAP_US; }
        break;
    case WS_ACT_LEG_REENABLE_CLEAR:
    case WS_ACT_LEG_REENABLE_SET:
        s->last_reenable_us[side] = 0u;
        break;
    default:
        break;
    }
}
