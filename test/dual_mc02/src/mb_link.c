#include "mb_link.h"
#include <string.h>

uint8_t mb_link_crc8(const uint8_t d[7])
{
    uint8_t crc = 0x00u;
    for (unsigned i = 0; i < 7u; ++i) {
        crc ^= d[i];
        for (unsigned b = 0; b < 8u; ++b)
            crc = (crc & 0x80u) ? (uint8_t)((crc << 1) ^ 0x07u) : (uint8_t)(crc << 1);
    }
    return crc;
}
static uint8_t seq_inc(uint8_t s) { return s == 255u ? 1u : (uint8_t)(s + 1u); }
/* 1..255 有效序号环上 from->to 的前进距离；0非法不参与 */
static int seq_fwd_dist(uint8_t from, uint8_t to)
{
    if (from == 0u || to == 0u || from == to) return 0;
    int d = (int)to - (int)from;
    if (d < 0) d += 255;
    return d; /* 1..254 */
}
static const MbEchoRec *hist_find(const MbLink *l, uint8_t echo, uint32_t since_us, uint32_t now_us)
{
    if (echo == 0u) return NULL;
    for (unsigned i = 0; i < MB_ECHO_HIST; ++i) {
        const MbEchoRec *r = &l->hist[i];
        if (!r->valid || r->seq != echo) continue;
        if (since_us != 0u && (int32_t)(r->us - since_us) < 0) continue;
        if ((uint32_t)(now_us - r->us) > MB_LINK_ECHO_MAX_AGE_US) continue;
        return r;
    }
    return NULL;
}
static void revoke_actions(MbLink *l)
{
    if (l->role == MB_BOARD1) {
        l->req_flags &= MB_REQ_STATUS; /* 状态查询保留，动作请求撤销 */
        l->req_confirmed = false;
        l->req_dirty = false;
        l->req_min_tx_us = 0u;
    }
    l->session_valid = false;
    l->echo_ok = false;
    l->echo_tx_us = 0u;
}
static void begin_loss(MbLink *l, uint32_t now_us)
{
    l->rx_timeout_seq = l->rx_last_seq;
    l->peer_online = false;
    l->rx_seen = false;
    l->rx_last_seq = 0u;
    l->resync_pending = true;
    l->awaiting_session = true;
    l->resync_since_us = now_us;
    l->session_since_us = now_us;
    l->rx_flags = 0u; l->rx_fault = 0u; l->rx_echo = 0u;
    l->startup_flag = true;      /* 进入新会话声明，直到双向握手重新确认 */
    l->peer_boot_active = false; /* 允许接收对端startup帧重新同步 */
    revoke_actions(l);
}

void mb_link_init(MbLink *l, uint8_t role, uint32_t now_us)
{
    memset(l, 0, sizeof *l);
    l->role = (role == MB_BOARD2) ? MB_BOARD2 : MB_BOARD1;
    l->last_tx_us = now_us;
    l->last_rx_us = now_us;
    l->tx_next_seq = 1u;
    l->startup_flag = true;
    if (l->role == MB_BOARD1) l->req_flags = MB_REQ_STATUS;
}

bool mb_link_encode(uint8_t role, uint8_t seq, uint8_t flags, uint8_t arg4,
                    uint8_t arg5, uint8_t echo, uint8_t out[8])
{
    if (!out || (role != MB_BOARD1 && role != MB_BOARD2) || seq == 0u) return false;
    memset(out, 0, 8);
    out[0] = MB_LINK_VERSION;
    out[1] = (role == MB_BOARD1) ? MB_LINK_MSG_REQUEST : MB_LINK_MSG_STATUS;
    out[2] = seq;
    out[3] = flags;
    out[4] = arg4;
    out[5] = arg5;
    out[6] = echo;
    out[7] = mb_link_crc8(out);
    return true;
}

bool mb_link_poll_tx(MbLink *l, uint32_t now_us, uint16_t *out_id, uint8_t out_data[8])
{
    if (!l || !out_id || !out_data) return false;
    if ((uint32_t)(now_us - l->last_tx_us) < MB_LINK_PERIOD_US) return false;
    l->last_tx_us = now_us;
    l->tx_pending_seq = l->tx_next_seq;
    uint8_t flags, arg4, arg5;
    if (l->role == MB_BOARD2) {
        flags = (uint8_t)(l->local_flags | MB_ST_ONLINE);
        if (l->local_fault != 0u) {
            /* 板2故障：保留在线/故障标志用于诊断，清除一切准备/有效位 */
            flags = (uint8_t)((flags & MB_ST_ONLINE) | MB_ST_LOCAL_FAULT);
            l->local_mode = (uint8_t)(l->local_mode & 0x03u);
        } else {
            flags &= (uint8_t)~MB_ST_LOCAL_FAULT;
            if (!(l->session_valid && l->echo_ok))
                flags &= (uint8_t)~(MB_ST_FRICTION_VALID | MB_ST_UPPER_VALID | MB_ST_DIAL_READY);
            if (!(l->rx_flags & MB_REQ_DIAL_PERMIT)) flags &= (uint8_t)~MB_ST_DIAL_READY;
        }
        arg4 = l->local_fault;
        arg5 = (uint8_t)((l->local_mode & 0x03u) | (l->startup_flag ? 0x80u : 0u));
        *out_id = MB_LINK_ID_B2_TO_B1;
    } else {
        flags = l->req_flags & MB_REQ_FLAGS_ALL;
        if (!(flags & MB_REQ_STATUS)) flags |= MB_REQ_STATUS;
        if (l->req_dirty && (flags & MB_REQ_DIAL_PERMIT)) {
            /* 新请求第一次发出时记录时间；commit 后用它要求新确认 */
        }
        arg4 = 0u; arg5 = (uint8_t)(l->startup_flag ? 0x80u : 0u);
        *out_id = MB_LINK_ID_B1_TO_B2;
    }
    const uint8_t echo = l->rx_seen ? l->rx_last_seq : 0u;
    return mb_link_encode(l->role, l->tx_pending_seq, flags, arg4, arg5, echo, out_data);
}

void mb_link_abort_tx(MbLink *l) { if (l) l->tx_pending_seq = 0u; }

void mb_link_commit_tx(MbLink *l, uint8_t seq, uint32_t now_us)
{
    if (!l || seq == 0u || seq != l->tx_pending_seq) return;
    l->tx_last_seq = seq;
    l->tx_next_seq = seq_inc(seq);
    l->hist[l->hist_head].seq = seq;
    l->hist[l->hist_head].us = now_us;
    l->hist[l->hist_head].valid = 1u;
    l->hist_head = (uint8_t)((l->hist_head + 1u) % MB_ECHO_HIST);
    l->tx_frames++;
    l->tx_pending_seq = 0u;
    if (l->role == MB_BOARD1 && l->req_dirty && (l->req_flags & MB_REQ_DIAL_PERMIT)) {
        l->req_min_tx_us = now_us ? now_us : 1u;
        l->req_dirty = false;
        l->req_confirmed = false;
    }
}

int mb_link_rx(MbLink *l, uint16_t id, const uint8_t data[8], uint8_t dlc,
               uint32_t frame_us, uint32_t now_us)
{
    if (!l || !data) return -1;
    const uint16_t want_id = (l->role == MB_BOARD1) ? MB_LINK_ID_B2_TO_B1 : MB_LINK_ID_B1_TO_B2;
    const uint8_t want_type = (l->role == MB_BOARD1) ? MB_LINK_MSG_STATUS : MB_LINK_MSG_REQUEST;
    if (id != want_id || dlc != MB_LINK_DLC) { l->rx_bad++; return -1; }
    if (data[0] != MB_LINK_VERSION || data[1] != want_type || data[7] != mb_link_crc8(data)) {
        l->rx_bad++; return -1;
    }
    const uint8_t seq = data[2];
    if (seq == 0u) { l->rx_bad++; return -1; }
    /* 真实到达时标：排队超过100ms或早于上一帧（单调）拒收，不改变会话状态 */
    if ((uint32_t)(now_us - frame_us) > MB_LINK_TIMEOUT_US ||
        ((l->rx_seen || l->peer_online) && (int32_t)(frame_us - l->last_rx_us) < 0)) {
        l->rx_stale++; return -1;
    }
    const uint8_t flags = data[3];
    if (l->role == MB_BOARD1) {
        if (flags & (uint8_t)~MB_ST_FLAGS_ALL) { l->rx_bad++; return -1; }
        if (!(flags & MB_ST_ONLINE)) { l->rx_bad++; return -1; }
        if (((flags & MB_ST_LOCAL_FAULT) != 0u) != (data[4] != 0u)) { l->rx_bad++; return -1; }
        if ((flags & MB_ST_DIAL_READY) &&
            !((flags & MB_ST_FRICTION_VALID) && (flags & MB_ST_UPPER_VALID))) { l->rx_bad++; return -1; }
        if ((data[5] & 0x7fu) > 3u) { l->rx_bad++; return -1; }
    } else {
        if (flags & (uint8_t)~MB_REQ_FLAGS_ALL) { l->rx_bad++; return -1; }
        if (data[4] != 0u || (data[5] & 0x7fu) != 0u) { l->rx_bad++; return -1; }
    }
    const bool peer_startup = (data[5] & 0x80u) != 0u;
    if (!peer_startup) l->peer_boot_active = false;
    const uint8_t echo = data[6];

    /* --- 对端启动/新会话声明：不依赖序号跳变，立即撤销旧许可并重置接收序列 --- */
    if (peer_startup && !l->peer_boot_active) {
        l->peer_boot_active = true;
        l->peer_boot_resets++;
        revoke_actions(l);
        l->session_valid = false; l->echo_ok = false; l->echo_tx_us = 0u;
        l->resync_pending = false; l->resync_since_us = 0u; l->rx_timeout_seq = 0u;
        l->awaiting_session = true; l->session_since_us = now_us;
        l->startup_flag = true; /* 本端也声明新会话直到双方新回显确认 */
        l->rx_seen = true; l->rx_last_seq = seq;
        l->last_rx_us = frame_us; l->peer_online = true;
        l->rx_flags = flags; l->rx_fault = data[4]; l->rx_echo = echo;
        l->rx_frames++;
        return 1;
    }
    /* --- 恢复状态（超时/丢会话之后）：所有校验通过才提交状态，失败保持未变 --- */
    if (l->resync_pending) {
        if ((int32_t)(frame_us - l->resync_since_us) < 0 && frame_us != l->resync_since_us) {
            l->rx_stale++; return -1; /* 超时前到达/排队的延迟帧不能恢复 */
        }
        const MbEchoRec *post = hist_find(l, echo, l->resync_since_us, now_us);
        int cont_delta = 0;
        uint32_t max_fwd = 1u + ((uint32_t)(now_us - l->last_rx_us) / MB_LINK_PERIOD_US) * 2u + 2u;
        if (max_fwd > MB_SEQ_WINDOW) max_fwd = MB_SEQ_WINDOW;
        if (l->rx_timeout_seq != 0u) cont_delta = seq_fwd_dist(l->rx_timeout_seq, seq);
        const bool cont_ok = cont_delta >= 1 && (uint32_t)cont_delta <= max_fwd;
        if (!post && !cont_ok) { l->rx_stale++; return -1; }
        /* 验证通过后一次提交 */
        const uint32_t resync_at = l->resync_since_us;
        l->resync_pending = false;
        l->resync_since_us = 0u;
        l->rx_timeout_seq = 0u;
        l->rx_seen = true;
        l->rx_last_seq = seq;
        l->last_rx_us = frame_us;
        l->rx_flags = flags; l->rx_fault = data[4]; l->rx_echo = echo;
        l->peer_online = true;
        if (post) {
            /* 重启/新会话：回显了超时后本端新发出的序号 */
            l->session_count++;
            l->session_valid = true;
            l->awaiting_session = false;
            l->echo_ok = true;
            l->startup_flag = false;
            l->echo_tx_us = post->us;
            l->last_echo_ok_us = now_us;
            l->session_since_us = post->us;
            if (l->role == MB_BOARD1 && l->req_min_tx_us != 0u &&
                (int32_t)(post->us - l->req_min_tx_us) >= 0)
                l->req_confirmed = true;
        } else {
            /* 同会话续接：恢复在线/交换回显，但会话要等超时后新发送对应的回显 */
            l->session_valid = false;
            l->awaiting_session = true;
            l->echo_ok = false;
            l->echo_tx_us = 0u;
            l->session_since_us = resync_at ? resync_at : frame_us;
        }
        l->rx_frames++;
        return 1;
    }

    /* --- 正常在线状态 --- */
    if (l->rx_seen && seq == l->rx_last_seq) {
        l->rx_duplicates++;
        return 0; /* 重复帧不刷新、不更新状态 */
    }
    uint32_t elapsed = (uint32_t)(now_us - l->last_rx_us);
    uint32_t allowed = 1u + (elapsed / MB_LINK_PERIOD_US) * 2u + 2u;
    if (allowed > MB_SEQ_WINDOW) allowed = MB_SEQ_WINDOW;
    int delta = l->rx_seen ? seq_fwd_dist(l->rx_last_seq, seq) : 0;
    if (l->rx_seen && seq == 0u) { l->rx_bad++; return -1; }
    if (l->rx_seen && (delta <= 0 || (uint32_t)delta > MB_SEQ_WINDOW)) {
        /* 对端重启/回退/窗外：立即撤销旧许可并进入重新握手，不能等超时 */
        begin_loss(l, now_us);
        l->rx_stale++;
        return -1;
    }
    if (l->rx_seen && (uint32_t)delta > allowed) {
        /* 与前向时间间隔不符的异常跳变：撤销会话并重新握手 */
        begin_loss(l, now_us);
        l->rx_stale++;
        return -1;
    }
    /* 回显有效性：必须对应当前会话要求之后本端真实提交发送的序号，100ms内；相同回显不续期 */
    const uint32_t since = l->awaiting_session ? l->session_since_us : 0u;
    const MbEchoRec *rec = hist_find(l, echo, since, now_us);
    const bool echo_valid = (rec != NULL);
    /* 正常接受（在线/序号/状态更新）；回显无效时撤销会话与动作请求，保留状态查询/诊断 */
    l->rx_seen = true;
    l->rx_last_seq = seq;
    l->last_rx_us = frame_us;
    l->rx_flags = flags; l->rx_fault = data[4]; l->rx_echo = echo;
    l->peer_online = true;
    if (echo_valid) {
        l->echo_ok = true;
        l->session_valid = true;
        l->awaiting_session = false;
        l->startup_flag = false; /* 双向握手已确认，可停止声明新会话 */
        l->echo_tx_us = rec->us; /* 基于发送时刻，不因重复/后续接收刷新 */
        l->last_echo_ok_us = now_us;
        l->session_since_us = rec->us;
        const bool healthy_ready = (data[4] == 0u) &&
            ((flags & (MB_ST_LOCAL_FAULT | MB_ST_FRICTION_VALID | MB_ST_UPPER_VALID | MB_ST_DIAL_READY)) ==
             (MB_ST_FRICTION_VALID | MB_ST_UPPER_VALID | MB_ST_DIAL_READY));
        if (l->role == MB_BOARD1) {
            if (l->req_confirmed && !healthy_ready) {
                /* 已确认的动作准备状态丢失/故障：撤销旧请求与确认，恢复需重新授权 */
                revoke_actions(l);
            } else if (healthy_ready && l->req_min_tx_us != 0u &&
                       (int32_t)(rec->us - l->req_min_tx_us) >= 0) {
                l->req_confirmed = true;
            }
        }
    } else {
        /* 回显陈旧/缺失/不匹配：撤销会话和动作许可，但允许继续在线诊断 */
        l->echo_ok = false;
        l->session_valid = false;
        l->echo_tx_us = 0u;
        if (!l->awaiting_session) { l->awaiting_session = true; l->session_since_us = now_us; }
        revoke_actions(l);
        l->awaiting_session = true;
    }
    l->rx_frames++;
    return 1;
}

void mb_link_tick(MbLink *l, uint32_t now_us)
{
    if (!l) return;
    if (l->peer_online && (uint32_t)(now_us - l->last_rx_us) >= MB_LINK_TIMEOUT_US) {
        l->rx_timeouts++;
        begin_loss(l, now_us);
        return;
    }
    /* 双向新鲜度按“本端被回显的发送时刻”100ms失效；重复同一回显不会续期 */
    if (l->session_valid && l->echo_tx_us != 0u &&
        (uint32_t)(now_us - l->echo_tx_us) >= MB_LINK_TIMEOUT_US) {
        revoke_actions(l);
        l->awaiting_session = true;
        l->session_since_us = now_us;
        l->startup_flag = true;
    } else if (l->echo_ok && l->echo_tx_us != 0u &&
               (uint32_t)(now_us - l->echo_tx_us) >= MB_LINK_TIMEOUT_US) {
        l->echo_ok = false; l->session_valid = false;
        revoke_actions(l);
        l->awaiting_session = true; l->session_since_us = now_us;
        l->startup_flag = true;
    }
}

void mb_link_set_board2_local(MbLink *l, uint8_t flags, uint8_t fault, uint8_t mode)
{
    if (!l || l->role != MB_BOARD2) return;
    l->local_flags = flags & MB_ST_FLAGS_ALL;
    l->local_fault = fault;
    l->local_mode = (uint8_t)(mode & 0x03u);
    if (fault != 0u) {
        l->local_flags &= (uint8_t)~(MB_ST_FRICTION_VALID | MB_ST_UPPER_VALID | MB_ST_DIAL_READY);
    }
}

void mb_link_set_board1_request(MbLink *l, uint8_t req_flags)
{
    if (!l || l->role != MB_BOARD1) return;
    uint8_t nf = (uint8_t)((l->req_flags & MB_REQ_STATUS) | (req_flags & MB_REQ_FLAGS_ALL));
    if (!(nf & MB_REQ_STATUS)) nf |= MB_REQ_STATUS;
    const uint8_t old_act = l->req_flags & MB_REQ_DIAL_PERMIT;
    const uint8_t new_act = nf & MB_REQ_DIAL_PERMIT;
    if (old_act != new_act) {
        l->req_confirmed = false;
        l->req_min_tx_us = 0u;
        l->req_dirty = (new_act != 0u);
    }
    l->req_flags = nf;
}

bool mb_link_can_act(const MbLink *l, uint8_t req_mask, uint8_t status_mask)
{
    if (!l || !l->peer_online || !l->session_valid || !l->echo_ok) return false;
    if (l->rx_fault != 0u || (l->rx_flags & (MB_ST_LOCAL_FAULT | MB_ST_ONLINE)) != MB_ST_ONLINE)
        return false; /* 对端局部故障：状态可诊断，但否决跨板动作 */
    if ((l->req_flags & req_mask) != req_mask) return false;
    if ((l->rx_flags & status_mask) != status_mask) return false;
    if ((req_mask & MB_REQ_DIAL_PERMIT) && !l->req_confirmed) return false; /* 必须本次请求之后的新确认 */
    return true;
}
