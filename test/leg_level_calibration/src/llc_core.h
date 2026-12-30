#ifndef LLC_CORE_H
#define LLC_CORE_H

/* TASK-024 MC02 无气弹簧车身水平零位标定 —— 纯只读后腿状态查询核心
 * CAN3: 左关节 ID4 / 右关节 ID3，仅发送 0x7FF DLC8 [dev,0,0xCC,0,0,0,0,0] 状态查询。
 * 单在途事务：TX 完成事件 -> 等待匹配设备的新鲜 Master0 应答 -> 接受一个样本 -> 间隔后换侧。
 * 不会构造/发送使能、MIT 运动、清错、置零、写寄存器或保存帧。 */

#include <stdbool.h>
#include <stdint.h>

#define LLC_MAGIC              0x4c4c4331u /* "LLC1" */
#define LLC_LEFT_DEV           4u
#define LLC_RIGHT_DEV          3u
#define LLC_SIDE_LEFT          0u
#define LLC_SIDE_RIGHT         1u
#define LLC_QUERY_GAP_US       10000u
#define LLC_REPLY_TIMEOUT_US   30000u
#define LLC_TX_TIMEOUT_US      5000u

typedef enum {
    LLC_ST_IDLE = 0,
    LLC_ST_TX_WAIT = 1,
    LLC_ST_RX_WAIT = 2
} LlcState;

typedef struct {
    uint32_t seq[2];            /* 每侧已接受的新鲜样本计数 */
    uint32_t rx_count[2];
    uint32_t timeouts[2];       /* 应答超时（按查询侧） */
    uint32_t tx_fail;
    uint32_t tx_done;
    uint32_t last_dev;
    uint32_t queries_left;
    uint32_t queries_right;
    uint32_t other_tx;          /* 必须恒为 0：专项只发 0xCC 状态查询 */
    uint32_t wrong_dev;         /* 事务等待中收到非目标设备/错帧 */
    uint32_t unsolicited;       /* 非等待状态收到的应答/重复帧 */
    uint32_t rx_frames;         /* 收到的全部 CAN3 Master0 8字节帧 */
} LlcStats;

typedef struct {
    LlcState state;
    uint8_t cur_dev;
    uint32_t state_us;
    uint32_t gap_due_us;
    LlcStats stats;
} LlcCore;

typedef struct {
    uint8_t side;       /* 0=左(ID4) 1=右(ID3) */
    uint8_t dev;
    uint32_t seq;
    uint16_t raw;
    uint16_t vel_raw;
    uint16_t tq_raw;
    uint8_t status;
    uint8_t tmos;
    uint8_t trotor;
    uint32_t rx_us;
    uint32_t latency_us;
} LlcSample;

void llc_init(LlcCore *c, uint32_t now_us);
/* 返回本次应发送查询的设备号（3/4），0 表示当前不发送。 */
uint8_t llc_tick(LlcCore *c, uint32_t now_us);
/* 最近一次发送的 TX 事件结果：ok=true 表示真实 TXOK。 */
void llc_tx_done(LlcCore *c, bool ok, uint32_t now_us);
/* 喂入一帧 CAN3 Master0 8字节反馈；只有与在途事务匹配且新鲜才返回 true。 */
bool llc_rx(LlcCore *c, const uint8_t data[8], uint32_t rx_us, uint32_t now_us,
            LlcSample *out);

int llc_side_from_dev(uint8_t dev);
float llc_raw_to_rad(uint16_t raw);
float llc_vel_to_radps(uint16_t raw);
float llc_tq_to_nm(uint16_t raw);
/* 与 Mc02Can_EncodeDamiaoRead 相同的 0x7FF/0x33 查参请求格式（保留用于量程回读）。 */
void llc_build_reg_read(uint8_t dev, uint8_t rid, uint8_t out[4]);

#endif
