#ifndef WALK_SCHED_H
#define WALK_SCHED_H
#include "lp_core.h"
#include <stdbool.h>
#include <stdint.h>

/* TASK-033 第6节：模式4单板 CAN2 统一调度（纯逻辑，可主机按主循环顺序回归）
 * 同时服务两履带只读查询与两腿查询/使能/力矩/失能；失能最高优先级，
 * 其后为 LpCore 使能序列、PRELOAD 补使能、后腿 MIT、四轴查询。
 * 侧约定与 LpCore 一致：side0=左(ID4腿/ID2履带)，side1=右(ID3腿/ID1履带)。 */

#define WS_LEG_MIT_INTERVAL_US      4000u  /* 每腿目标250Hz (MIT交替) */
#define WS_LEG_QUERY_INTERVAL_US    10000u /* 非活动/故障查询目标100Hz */
#define WS_TRACK_QUERY_INTERVAL_US  20000u /* 履带只读查询目标50Hz */
#define WS_DISABLE_RETRY_US         200000u
#define WS_REENABLE_RETRY_US        150000u
#define WS_ENABLE_FRAME_GAP_US      2000u
#define WS_ENABLE_CLEAR_TO_SET_US   20000u
#define WS_ENABLE_DONE_GAP_US       2000u

enum {
    WS_ACT_NONE = 0,
    WS_ACT_TRACK_QUERY,
    WS_ACT_TRACK_DISABLE,
    WS_ACT_LEG_DISABLE,
    WS_ACT_LEG_CLEAR,          /* 0xFB 清错 (使能序列) */
    WS_ACT_LEG_ENABLE,         /* 0xFC 使能 (使能序列) */
    WS_ACT_LEG_REENABLE_CLEAR, /* PRELOAD 补清错 */
    WS_ACT_LEG_REENABLE_SET,   /* PRELOAD 补使能 */
    WS_ACT_LEG_MIT,
    WS_ACT_LEG_QUERY,
    WS_ACT_LEG_ENABLED_DONE    /* 非CAN动作：通知 LpCore lp_on_enabled */
};

typedef struct {
    uint8_t action;
    uint8_t side;
} WcsCmd;

typedef struct {
    uint8_t lp_state;           /* LP_ST_* */
    bool lp_fault;
    uint8_t lp_leg_status[2];
    bool lp_leg_valid[2];
    uint32_t lp_leg_fb_us[2];
    bool lp_disabled_ack[2];
    uint8_t track_status[2];
    bool track_valid[2];
    uint32_t track_fb_us[2];
    bool reset_pending;
    uint8_t reset_need_mask;
    uint8_t cm_disable_sent_mask;
    uint8_t cm_disabled_ack_mask;
} WcsInput;

typedef struct {
    uint32_t last_mit_us[2], last_leg_query_us[2], last_track_query_us[2];
    uint32_t last_leg_any_us[2], last_track_any_us[2];
    uint32_t max_leg_any_gap_us[2], max_track_any_gap_us[2];
    uint32_t max_leg_mit_gap_us[2], max_leg_query_gap_us[2], max_track_query_gap_us[2];
    uint32_t count_leg_mit[2], count_leg_query[2], count_leg_disable[2];
    uint32_t count_track_query[2], count_track_disable[2], count_enable_done;
    uint32_t submit_fail_count;
    uint8_t en_step;
    uint32_t en_us, en_us2;
    uint32_t last_reenable_us[2];
    uint8_t leg_dis_issued, track_dis_issued;
    uint32_t leg_dis_retry_us[2], track_dis_retry_us[2];
    uint8_t mit_rr, query_rr, dis_rr;
    uint8_t prev_lp_state;
    bool prev_lp_fault;
} WalkSched;

void wcs_init(WalkSched *s, uint32_t now_us);
void wcs_lp_started(WalkSched *s);
WcsCmd wcs_next(WalkSched *s, const WcsInput *in, uint32_t now_us);
void wcs_submit_result(WalkSched *s, WcsCmd cmd, uint32_t now_us, bool ok);
void wcs_tx_event(WalkSched *s, WcsCmd cmd, uint32_t now_us, bool ok);
const char *wcs_action_name(uint8_t action);
#endif
