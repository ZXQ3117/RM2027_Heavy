#ifndef CM_RC_H
#define CM_RC_H
#include <stdbool.h>
#include <stdint.h>

#define CM_SBUS_FRAME_BYTES 25u
#define CM_RC_TIMEOUT_US 200000u
#define CM_RC_CENTER_HOLD_US 50000u
#define CM_RC_SWITCH_DEBOUNCE_US 50000u
#define CM_RC_DEADBAND 60
#define CM_RC_FULL 660
#define CM_RC_SPEED_SCALE 1.0f /* 遥控模拟量速度比例（D不再作为速度档；满杆×此值） */
#ifndef CM_RC_LEG_SIGN
#define CM_RC_LEG_SIGN 1.0f /* 右杆纵向：上=+1 蹬腿(伸)，下=-1 收腿；若方向相反改-1 */
#endif

typedef struct {
    uint16_t raw[16];
    uint8_t sa, sb, sc, sd; /* sa:0上/2下; sb/sc:0上/1中/2下; sd:0上/2下; 0xFF未知 */
    float forward, left, turn, leg; /* 归一化 [-1,1]，死区内为0 */
    bool frame_lost, failsafe, switch_valid;
} CmRcFrame;

typedef struct {
    bool online;
    uint32_t good, bad, lost, timeouts;
    uint32_t last_good_us;
    uint8_t sa, sb, sc, sd, mode; /* mode: 1/2/5/0 */
    float forward, left, turn, leg; /* leg仅在D下且右杆纵向；D上=0(云台预留) */
    float leg_stick;
    float speed_scale; /* D上=1.0快, D下=0.3慢 */
    bool selected;     /* 在线且A上 */
    bool leg_enabled;  /* D下：右杆纵向控制后腿；D上：腿不动作 */
    uint16_t raw[16];  /* 最近解码原始通道 0..15 诊断 */
    uint8_t sbus_flags;
    bool neutral;
    bool ready;
    bool confirm_edge;
    uint32_t center_us;
    uint8_t sb_cand, sb_stable;
    uint32_t sb_change_us;
    uint8_t sd_cand, sd_stable;
    uint32_t sd_change_us;
    uint8_t c_cand, c_stable;
    uint32_t c_change_us;
    bool c_armed;
    bool switch_valid;
} CmRcState;

void cm_rc_init(CmRcState *rc, uint32_t now_us);
bool cm_rc_decode(const uint8_t frame[CM_SBUS_FRAME_BYTES], CmRcFrame *out);
bool cm_rc_on_frame(CmRcState *rc, const uint8_t frame[CM_SBUS_FRAME_BYTES], uint32_t now_us);
void cm_rc_tick(CmRcState *rc, uint32_t now_us);
#endif
