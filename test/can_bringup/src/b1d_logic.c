#include "b1d_logic.h"
#include <string.h>
void b1d_q_init(B1dQuery *q) { memset(q, 0, sizeof *q); }
bool b1d_q_begin_tx(B1dQuery *q, uint8_t dev, uint8_t rid, bool is_status, uint32_t now_us)
{
    if (!q || q->tx_pending || q->waiting) return false;
    q->dev = dev; q->rid = rid; q->is_status = is_status; q->submit_us = now_us;
    q->tx_pending = true; return true;
}
void b1d_q_tx_done(B1dQuery *q, bool tx_success, uint32_t now_us)
{
    if (!q || !q->tx_pending) return;
    q->tx_pending = false;
    if (tx_success) { q->tx_ok++; q->waiting = true; q->deadline_us = now_us + B1D_QUERY_TIMEOUT_US; }
    else q->tx_fail++;
}
bool b1d_q_timeout(B1dQuery *q, uint32_t now_us)
{
    if (!q || !q->waiting) return false;
    if ((int32_t)(now_us - q->deadline_us) < 0) return false;
    q->waiting = false; q->timeouts++; return true;
}
bool b1d_q_busy(const B1dQuery *q) { return q && (q->tx_pending || q->waiting); }
B1dRxResult b1d_q_read_reply(B1dQuery *q, uint8_t dev, uint8_t rid, uint32_t rx_us, uint32_t now_us)
{
    if (q && !q->waiting && q->tx_pending && !q->is_status && dev == q->dev && rid == q->rid &&
        (int32_t)(rx_us - q->submit_us) < 0) { q->late++; return B1D_RX_LATE; }
    if (!q || !q->waiting || q->is_status || dev != q->dev || rid != q->rid) {
        if (q) q->mismatch++;
        return B1D_RX_MISMATCH;
    }
    (void)now_us;
    /* 发送提交前到达/事务时标之前到达的旧帧不匹配，计入迟到；等待事务继续 */
    if ((int32_t)(rx_us - q->submit_us) < 0) { q->late++; return B1D_RX_LATE; }
    q->waiting = false; q->rd_match++; return B1D_RX_READ_MATCH;
}
B1dRxResult b1d_q_status_frame(B1dQuery *q, uint8_t dev, uint32_t rx_us, uint32_t now_us)
{
    (void)now_us;
    if (!q || !q->waiting || !q->is_status || dev != q->dev) return B1D_RX_IGNORE;
    if ((int32_t)(rx_us - q->submit_us) < 0) { q->late++; return B1D_RX_LATE; }
    q->waiting = false; q->qstatus_match++; return B1D_RX_STATUS_MATCH;
}

void b1d_track_init(B1dRoundTrack *t, uint32_t initial_frames)
{
    if (!t) return;
    memset(t, 0, sizeof *t);
    t->prev_frames = initial_frames;
}
void b1d_track_round(B1dRoundTrack *t, uint32_t total_frames, bool fresh, uint32_t gap_us)
{
    if (!t) return;
    t->window_frames = total_frames - t->prev_frames;
    t->prev_frames = total_frames;
    if (t->window_frames == 0u) t->consecutive_zero++;
    else t->consecutive_zero = 0u;
    if (!fresh) t->stale_rounds++;
    if (gap_us > t->max_gap_us) t->max_gap_us = gap_us;
}
