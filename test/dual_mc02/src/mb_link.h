#ifndef MB_LINK_H
#define MB_LINK_H
#include <stdbool.h>
#include <stdint.h>

/* TASK-029 MC02 板间链路 v1（板1底盘 <-> 板2 Pitch），两板 CAN3 直连
 * 经典 CAN 标准帧 1Mbit/s，DLC8，小端；周期20ms，超时100ms。
 * 0x310 板1->板2 请求；0x311 板2->板1 状态。
 * 字节: [0]ver=1 [1]type(0x11请求/0x12状态) [2]seq(1..255,0保留) [3]flags
 *       [4]请求参数/状态fault_code [5]请求保留=0/状态mode [6]回显对端最近有效seq [7]crc8(0x07,byte0..6)
 * 状态机：peer_online=收到合法序号帧并在100ms内；echo_ok=对端回显确认了本端近期确实发出的序号；
 * session_valid=双向回显握手成立；action permit 需 session_valid+echo_ok+新鲜+明确请求标志。
 * 超时/对端重启撤销跨板许可和旧请求(仅保留状态查询)；恢复需新握手并由调用方重新给授权。
 * 序号1..255循环，接受有限前向窗口(1..64)；重复相邻seq不刷新超时；0/滞后/窗外拒收。
 * 超时后的重同步帧必须回显“超时之后”本端发出的序号，延迟旧帧/单向心跳不能恢复。 */

#define MB_LINK_VERSION 0x02u /* v2: b5 bit7=startup/session declaration */
#define MB_LINK_ID_B1_TO_B2 0x310u
#define MB_LINK_ID_B2_TO_B1 0x311u
#define MB_LINK_MSG_REQUEST 0x11u
#define MB_LINK_MSG_STATUS  0x12u
#define MB_LINK_DLC 8u
#define MB_LINK_PERIOD_US 20000u
#define MB_LINK_TIMEOUT_US 100000u
#define MB_LINK_ECHO_MAX_AGE_US MB_LINK_TIMEOUT_US /* 回显仅确认100ms内本端新提交发送 */
#define MB_SEQ_WINDOW 64u
#define MB_ECHO_HIST 8u

#define MB_REQ_STATUS       0x01u
#define MB_REQ_DIAL_PERMIT  0x02u
#define MB_REQ_FLAGS_ALL    (MB_REQ_STATUS | MB_REQ_DIAL_PERMIT)

#define MB_ST_ONLINE        0x01u
#define MB_ST_LOCAL_FAULT   0x02u
#define MB_ST_FRICTION_VALID 0x04u
#define MB_ST_UPPER_VALID   0x08u
#define MB_ST_DIAL_READY    0x10u
#define MB_ST_FLAGS_ALL     (MB_ST_ONLINE | MB_ST_LOCAL_FAULT | MB_ST_FRICTION_VALID | MB_ST_UPPER_VALID | MB_ST_DIAL_READY)

#define MB_BOARD1 1u
#define MB_BOARD2 2u

typedef struct { uint8_t seq; uint8_t valid; uint32_t us; } MbEchoRec;

typedef struct {
    uint8_t role;
    uint8_t tx_next_seq;     /* 下一次发送使用的序号（1..255） */
    uint8_t tx_pending_seq;  /* 已 poll 未 commit 的序号 */
    uint8_t tx_last_seq;     /* 最近一次成功提交的发送序号 */
    uint8_t rx_last_seq;
    uint8_t rx_timeout_seq; /* 超时瞬间保留的上一有效序号，供同会话续接 */
    bool rx_seen;
    bool peer_online;
    bool echo_ok;
    bool session_valid;
    bool resync_pending;
    bool awaiting_session;    /* 需确认超时会话之后本端新发送的回显才建立会话 */
    bool startup_flag;        /* 本端新会话声明：上电/超时/对端重启后保持置位直到双向握手确认 */
    bool peer_boot_active;    /* 已看到对端startup声明，持续帧不重复重置 */
    uint32_t peer_boot_resets;
    uint32_t resync_since_us;
    uint32_t session_since_us;
    uint32_t echo_tx_us;      /* 最近被有效回显的本端发送时刻（不因重复回显刷新） */
    uint32_t last_tx_us;
    uint32_t last_rx_us;
    uint32_t last_echo_ok_us;
    uint32_t session_count;
    uint8_t rx_flags;
    uint8_t rx_fault;
    uint8_t rx_echo;
    MbEchoRec hist[MB_ECHO_HIST];
    uint8_t hist_head;
    uint32_t tx_frames;      /* 已提交发送帧数 */
    uint32_t rx_frames;
    uint32_t rx_duplicates;
    uint32_t rx_bad;
    uint32_t rx_stale;
    uint32_t rx_timeouts;
    uint8_t local_flags;
    uint8_t local_fault;
    uint8_t local_mode;
    uint8_t req_flags;
    bool req_dirty;           /* 请求动作位改变后尚未发出新的请求帧 */
    bool req_confirmed;       /* 已收到对“本次请求之后发送”的新确认 */
    uint32_t req_min_tx_us;
} MbLink;

void mb_link_init(MbLink *l, uint8_t role, uint32_t now_us);
uint8_t mb_link_crc8(const uint8_t d[7]);
bool mb_link_encode(uint8_t role, uint8_t seq, uint8_t flags, uint8_t arg4,
                    uint8_t arg5, uint8_t echo, uint8_t out[8]);
/* 到周期则生成待发帧（不推进序号/历史）；SendRequest/实际提交后调用 mb_link_commit_tx */
bool mb_link_poll_tx(MbLink *l, uint32_t now_us, uint16_t *out_id, uint8_t out_data[8]);
void mb_link_commit_tx(MbLink *l, uint8_t seq, uint32_t now_us);
void mb_link_abort_tx(MbLink *l);
/* 接收：frame_us 为CAN驱动实际到达时标，now_us为当前时标；返回1新有效帧 0重复 -1拒绝 */
int mb_link_rx(MbLink *l, uint16_t id, const uint8_t data[8], uint8_t dlc,
               uint32_t frame_us, uint32_t now_us);
void mb_link_tick(MbLink *l, uint32_t now_us);
void mb_link_set_board2_local(MbLink *l, uint8_t flags, uint8_t fault, uint8_t mode);
void mb_link_set_board1_request(MbLink *l, uint8_t req_flags);
/* 跨板动作许可：双向握手+fresh+明确请求+对端状态有效位 */
bool mb_link_can_act(const MbLink *l, uint8_t req_mask, uint8_t status_mask);
#endif
