#ifndef B1D_LOGIC_H
#define B1D_LOGIC_H
#include <stdbool.h>
#include <stdint.h>
/* 板1九轴只读联检的查询事务匹配纯逻辑（TASK-030第8节回归用） */
#define B1D_QUERY_TIMEOUT_US 30000u
typedef struct {
    bool tx_pending, waiting;
    uint8_t dev, rid;
    bool is_status;
    uint32_t submit_us, deadline_us;
    uint32_t tx_ok, tx_fail, rd_match, qstatus_match, timeouts, mismatch, late, duplicates;
} B1dQuery;
typedef enum {
    B1D_RX_IGNORE = 0,
    B1D_RX_READ_MATCH,
    B1D_RX_STATUS_MATCH,
    B1D_RX_MISMATCH,
    B1D_RX_LATE,
    B1D_RX_DUPLICATE
} B1dRxResult;
void b1d_q_init(B1dQuery *q);
bool b1d_q_begin_tx(B1dQuery *q, uint8_t dev, uint8_t rid, bool is_status, uint32_t now_us);
void b1d_q_tx_done(B1dQuery *q, bool tx_success, uint32_t now_us);
bool b1d_q_timeout(B1dQuery *q, uint32_t now_us);
B1dRxResult b1d_q_read_reply(B1dQuery *q, uint8_t dev, uint8_t rid, uint32_t rx_us, uint32_t now_us);
B1dRxResult b1d_q_status_frame(B1dQuery *q, uint8_t dev, uint32_t rx_us, uint32_t now_us);
bool b1d_q_busy(const B1dQuery *q);
#endif
/* 每轮窗口跟踪（按轮统计零帧连续轮数/过期轮数/窗口最大间隔） */
typedef struct {
    uint32_t prev_frames;
    uint32_t window_frames;
    uint32_t consecutive_zero;
    uint32_t stale_rounds;
    uint32_t max_gap_us;
} B1dRoundTrack;
void b1d_track_init(B1dRoundTrack *t, uint32_t initial_frames);
void b1d_track_round(B1dRoundTrack *t, uint32_t total_frames, bool fresh, uint32_t gap_us);
