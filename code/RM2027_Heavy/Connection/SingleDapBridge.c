/**
  * @file    SingleDapBridge.c
  * @brief   板2正常应用内的单DAP升级桥（非阻塞状态机）。
  *
  * UART1: E7 B1 + 编码对原始帧(与 test/single_dap 协议一致)；
  * CAN3: 标准帧 0x321..0x324 请求 / 0x331..0x334 应答，载荷 argLE32+valueLE32。
  * 桥接在板级任务中每1ms推进，不阻塞板间链路心跳与板2诊断输出。
  */
#include "Board_Config.h"

#if RM2027_BOARD_ROLE == RM2027_ROLE_UPPER && defined(MC02_SINGLE_DAP_BRIDGE)

#include "SingleDapBridge.h"
#include "Common/iap_core.h"
#include "Mc02CanBus.h"
#include "Two_Board_Service.h"
#include "Uart1_Buffer.h"
#include <string.h>

#define BRIDGE_ENC_MAX        (2u * (14u + 256u)) /*!< 最大原始帧270字节，编码后540字节 */
#define BRIDGE_FAST_TIMEOUT_US 30000u             /*!< HELLO/DATA单字应答超时 */
#define BRIDGE_SLOW_TIMEOUT_US 4000000u           /*!< BEGIN/FINISH单次应答超时(3次=12s<上位机15s) */
#define BRIDGE_MAX_ATTEMPTS    3u
#define BRIDGE_TX_STUCK_US     50000u             /*!< 提交后驱动未回写完成时的保护时限 */

enum { BR_ST_IDLE = 0, BR_ST_SEND, BR_ST_WAIT_TX, BR_ST_WAIT_ACK };

typedef struct {
    /* UART解析器 */
    uint8_t parse_state;      /* 0=等E7,1=等B1,2=收集编码字节 */
    uint8_t enc[BRIDGE_ENC_MAX];
    uint16_t have;
    uint16_t need;
    uint8_t words_hint;

    /* 当前转发 */
    IapPacket pkt;
    uint8_t phase;
    uint8_t op;
    uint32_t word_idx;
    uint32_t cur_arg;
    uint32_t cur_value;
    uint8_t attempts;
    uint32_t attempt_us;
    Mc02CanTxRequest tx_req;
    bool ack_valid;
    uint32_t ack_status;
    SingleDapBridgeDiag diag;
} SingleDapBridge;

static SingleDapBridge s_br;

static uint32_t rd32le(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) |
           ((uint32_t)p[3] << 24);
}

static void parser_reset(void)
{
    s_br.parse_state = 0u;
    s_br.have = 0u;
    s_br.need = 0u;
    s_br.words_hint = 0u;
}

static void set_cur(void)
{
    if (s_br.op == IAP_OP_DATA) {
        s_br.cur_arg = s_br.pkt.arg + s_br.word_idx;
        s_br.cur_value = rd32le(s_br.pkt.data + s_br.word_idx);
    } else {
        s_br.cur_arg = s_br.pkt.arg;
        s_br.cur_value = s_br.pkt.value;
    }
}

static void finish_request(uint32_t status)
{
    uint8_t resp[16];
    s_br.phase = BR_ST_IDLE;
    s_br.diag.busy = false;
    s_br.diag.last_status = status;
    if (status == IAP_TIMEOUT) s_br.diag.timeouts++;
    if (iap_response_build(&s_br.pkt, status, resp) == sizeof resp) {
        Uart1Buffer_WriteBytes(resp, (uint16_t)sizeof resp);
        s_br.diag.responses++;
    }
    parser_reset();
}

static void begin_packet(const IapPacket *pkt)
{
    s_br.pkt = *pkt;
    s_br.op = pkt->op;
    s_br.word_idx = 0u;
    s_br.attempts = 0u;
    s_br.ack_valid = false;
    s_br.diag.packets++;
    bool ok;
    if (pkt->op == IAP_OP_DATA) {
        ok = pkt->words != 0u && pkt->value == 0u && (pkt->arg & 3u) == 0u &&
             pkt->arg <= IAP_APP_MAX - 4u * (uint32_t)pkt->words;
    } else {
        ok = pkt->words == 0u &&
             (pkt->op == IAP_OP_HELLO || pkt->op == IAP_OP_BEGIN || pkt->op == IAP_OP_FINISH);
    }
    if (!ok) {
        s_br.diag.bad_packets++;
        finish_request(IAP_BAD_PACKET);
        return;
    }
    s_br.phase = BR_ST_SEND;
    s_br.diag.busy = true;
    set_cur();
}

static void step_machine(uint32_t nowUs)
{
    for (unsigned guard = 0u; guard < 4u && s_br.phase != BR_ST_IDLE; ++guard) {
        switch (s_br.phase) {
        case BR_ST_SEND: {
            uint8_t txdata[8];
            iap_can_encode(s_br.cur_arg, s_br.cur_value, txdata);
            s_br.ack_valid = false;
            const HAL_StatusTypeDef st = Mc02Can_SendRequest(
                MC02_CAN_BUS3, iap_can_req_id(s_br.op), 8u, txdata, &s_br.tx_req);
            if (st == HAL_BUSY) return; /* 链路帧占用CAN3发送，下一拍重试且不耗尝试次数 */
            if (st != HAL_OK) {
                s_br.attempts++;
                s_br.diag.retries++;
                if (s_br.attempts >= BRIDGE_MAX_ATTEMPTS) finish_request(IAP_TIMEOUT);
                return;
            }
            s_br.attempts++;
            s_br.attempt_us = nowUs;
            s_br.phase = BR_ST_WAIT_TX;
            return;
        }
        case BR_ST_WAIT_TX:
            if (s_br.tx_req.Pending) {
                if ((uint32_t)(nowUs - s_br.attempt_us) >= BRIDGE_TX_STUCK_US) {
                    Mc02Can_Abort(&s_br.tx_req);
                }
                return;
            }
            if ((s_br.tx_req.Flags & FDCAN_TX_EVENT) == 0u) {
                s_br.diag.retries++;
                if (s_br.attempts >= BRIDGE_MAX_ATTEMPTS) finish_request(IAP_TIMEOUT);
                else s_br.phase = BR_ST_SEND;
                return;
            }
            s_br.attempt_us = nowUs;
            s_br.phase = BR_ST_WAIT_ACK;
            /* 不return：若应答已在等待发送完成期间到达则立即处理 */
            if (!s_br.ack_valid) return;
            /* fallthrough */
        case BR_ST_WAIT_ACK: {
            if (s_br.ack_valid) {
                const uint32_t status = s_br.ack_status;
                s_br.ack_valid = false;
                s_br.diag.acks++;
                if (s_br.op == IAP_OP_DATA) {
                    if ((status & IAP_STATUS_MASK) != IAP_OK) {
                        finish_request(status);
                        return;
                    }
                    s_br.word_idx += 4u;
                    if (s_br.word_idx >= 4u * (uint32_t)s_br.pkt.words) {
                        finish_request(IAP_OK);
                        return;
                    }
                    s_br.attempts = 0u;
                    set_cur();
                    s_br.phase = BR_ST_SEND;
                    continue; /* 同拍立即提交下一字请求 */
                }
                finish_request(status);
                return;
            }
            const uint32_t timeout = (s_br.op == IAP_OP_BEGIN || s_br.op == IAP_OP_FINISH)
                                         ? BRIDGE_SLOW_TIMEOUT_US : BRIDGE_FAST_TIMEOUT_US;
            if ((uint32_t)(nowUs - s_br.attempt_us) >= timeout) {
                s_br.diag.retries++;
                if (s_br.attempts >= BRIDGE_MAX_ATTEMPTS) {
                    finish_request(IAP_TIMEOUT);
                    return;
                }
                s_br.phase = BR_ST_SEND;
                continue;
            }
            return;
        }
        default:
            s_br.phase = BR_ST_IDLE;
            s_br.diag.busy = false;
            return;
        }
    }
}

/** @brief 读取一个UART字节送入解析器；帧完整且CRC/字段有效时输出请求包。 */
static bool parser_feed(uint8_t b, IapPacket *out)
{
    switch (s_br.parse_state) {
    case 0u:
        if (b == 0xE7u) s_br.parse_state = 1u;
        return false;
    case 1u:
        if (b == 0xB1u) {
            s_br.parse_state = 2u;
            s_br.have = 0u;
            s_br.need = 4u; /* 2字节头编码后4字节 */
        } else if (b != 0xE7u) {
            s_br.parse_state = 0u;
        }
        return false;
    case 2u:
        if (s_br.have >= BRIDGE_ENC_MAX) { parser_reset(); return false; }
        s_br.enc[s_br.have++] = b;
        if (s_br.need == 4u && s_br.have == 4u) {
            uint8_t hdr[4];
            memcpy(hdr, s_br.enc, sizeof hdr);
            if (!iap_decode_pairs(hdr, 2u)) { parser_reset(); return false; }
            const uint8_t op = hdr[0];
            const uint8_t words = hdr[1];
            if (words > 64u || op < IAP_OP_HELLO || op > IAP_OP_FINISH) {
                parser_reset();
                return false;
            }
            s_br.words_hint = words;
            s_br.need = (uint16_t)(2u * (14u + 4u * (uint32_t)words));
        }
        if (s_br.have == s_br.need) {
            const uint32_t raw_len = 14u + 4u * (uint32_t)s_br.words_hint;
            const bool ok = iap_decode_pairs(s_br.enc, raw_len) &&
                            iap_raw_decode(s_br.enc, raw_len, out);
            if (!ok) s_br.diag.bad_packets++;
            parser_reset();
            return ok;
        }
        return false;
    default:
        parser_reset();
        return false;
    }
}

/** @brief 转发期间丢弃UART1上行字节，避免接收环绕满或旧请求残留影响下一包。 */
static void drain_rx_discard(void)
{
    for (;;) {
        const int c = Uart1Buffer_ReadByte();
        if (c == -1) break;
        if (c == -2) { parser_reset(); continue; }
    }
    parser_reset();
}

/** @brief CAN3非链路帧处理：捕获匹配当前请求 arg 的板1 IAP ACK。 */
static void bridge_handle_can(uint16_t id, const uint8_t data[8])
{
    if (s_br.phase != BR_ST_WAIT_TX && s_br.phase != BR_ST_WAIT_ACK) return;
    if (id != iap_can_ack_id(s_br.op)) return;
    uint32_t arg = 0u, value = 0u;
    iap_can_decode(data, &arg, &value);
    if (arg != s_br.cur_arg) return;
    s_br.ack_status = value;
    s_br.ack_valid = true;
}

void SingleDapBridge_Init(void)
{
    memset(&s_br, 0, sizeof s_br);
    TwoBoardService_SetIapRxHandler(bridge_handle_can);
}

void SingleDapBridge_Poll(uint32_t nowUs)
{
    if (s_br.phase != BR_ST_IDLE) {
        drain_rx_discard();
        step_machine(nowUs);
        return;
    }
    for (;;) {
        const int c = Uart1Buffer_ReadByte();
        if (c == -1) break;
        if (c == -2) { parser_reset(); continue; }
        IapPacket pkt;
        if (parser_feed((uint8_t)c, &pkt)) {
            begin_packet(&pkt);
            if (s_br.phase != BR_ST_IDLE) {
                parser_reset();
                break;
            }
        }
    }
    if (s_br.phase != BR_ST_IDLE) step_machine(nowUs);
}

void SingleDapBridge_GetDiag(SingleDapBridgeDiag *out)
{
    if (out) *out = s_br.diag;
}

#endif /* RM2027_BOARD_ROLE && MC02_SINGLE_DAP_BRIDGE */
