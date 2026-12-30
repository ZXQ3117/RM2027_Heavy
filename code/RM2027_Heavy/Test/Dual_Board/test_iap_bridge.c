/**
  * @file    test_iap_bridge.c
  * @brief   板2正常应用单DAP桥状态机主机回归：UART帧解析、CAN3转发、ACK匹配、重试与错误。
  */
#include "SingleDapBridge.h"
#include "Common/iap_core.h"
#include "Mc02CanBus.h"
#include "Two_Board_Service.h"
#include <stdio.h>
#include <string.h>

static int fails = 0;
#define CHECK(c) do { if (!(c)) { printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #c); fails++; } } while (0)

/* ---- UART RX/TX 桩 ---- */
static uint8_t rx_fifo[2048];
static unsigned rx_head, rx_tail;
static uint8_t tx_resp[512];
static unsigned tx_len;
static int rx_fault_pending;

int Uart1Buffer_ReadByte(void)
{
    if (rx_fault_pending) { rx_fault_pending = 0; rx_tail = rx_head; return -2; }
    if (rx_tail == rx_head) return -1;
    return rx_fifo[(rx_tail++) % sizeof rx_fifo];
}
void Uart1Buffer_WriteBytes(const uint8_t *data, uint16_t length)
{
    if (tx_len + length <= sizeof tx_resp) {
        memcpy(tx_resp + tx_len, data, length);
        tx_len += length;
    }
}
static void rx_push(const uint8_t *p, size_t n)
{
    for (size_t i = 0; i < n; ++i) rx_fifo[(rx_head++) % sizeof rx_fifo] = p[i];
}

/* ---- CAN3/TwoBoardService 桩 ---- */
static TwoBoardIapRxFn iap_fn;
void TwoBoardService_SetIapRxHandler(TwoBoardIapRxFn fn) { iap_fn = fn; }

static struct {
    int count;
    int tx_count;
    uint16_t last_id;
    uint8_t last_data[8];
    bool busy_next;
    bool fail_tx_next;
    Mc02CanTxRequest *req;
} can;
static uint32_t now_us;

HAL_StatusTypeDef Mc02Can_SendRequest(uint8_t bus, uint16_t id, uint8_t dlc,
                                      const uint8_t *data, Mc02CanTxRequest *req)
{
    CHECK(bus == MC02_CAN_BUS3 && dlc == 8u && data && req);
    can.count++;
    if (can.busy_next) { can.busy_next = false; return HAL_BUSY; }
    can.last_id = id;
    memcpy(can.last_data, data, 8u);
    req->Pending = 1u;
    req->Flags = 0u;
    req->Bus = bus;
    can.req = req;
    can.tx_count++;
    return HAL_OK;
}
void Mc02Can_Abort(Mc02CanTxRequest *req)
{
    if (req) { req->Pending = 0u; req->Flags = 0u; }
    can.req = NULL;
}

static void complete_tx(bool ok)
{
    CHECK(can.req != NULL && can.req->Pending);
    if (can.fail_tx_next) ok = false;
    can.req->Flags = ok ? FDCAN_TX_EVENT : 0u;
    can.req->Pending = 0u;
    can.fail_tx_next = false;
    can.req = NULL;
}
static void inject_ack(uint16_t id, uint32_t arg, uint32_t value)
{
    uint8_t d[8];
    iap_can_encode(arg, value, d);
    CHECK(iap_fn != NULL);
    if (iap_fn) iap_fn(id, d);
}

static void reset_all(void)
{
    memset(&can, 0, sizeof can);
    rx_head = rx_tail = 0; tx_len = 0; rx_fault_pending = 0;
    now_us = 1000000u;
    iap_fn = NULL;
    SingleDapBridge_Init();
}
static void feed_wire(uint8_t op, uint32_t arg, uint32_t value, const uint8_t *data, uint32_t words)
{
    uint8_t wire[640];
    const size_t n = iap_wire_build(wire, sizeof wire, op, arg, value, data, words);
    CHECK(n > 2u);
    rx_push(wire, n);
}
static void poll_n(unsigned n)
{
    for (unsigned i = 0; i < n; ++i) {
        now_us += 1000u;
        SingleDapBridge_Poll(now_us);
    }
}
static bool get_response(uint8_t out[16])
{
    if (tx_len < 16u) return false;
    memcpy(out, tx_resp + tx_len - 16u, 16u);
    return true;
}
static uint32_t resp_status(const uint8_t out[16])
{
    CHECK(out[0] == 0xE7u && out[1] == 0xB1u);
    return (uint32_t)out[8] | ((uint32_t)out[9] << 8) | ((uint32_t)out[10] << 16) |
           ((uint32_t)out[11] << 24);
}

int main(void)
{
    uint8_t resp[16];

    /* 1) HELLO转发：进入WAIT_TX前不耗ACK；TX完成+ACK返回槽位状态 */
    reset_all();
    feed_wire(IAP_OP_HELLO, IAP_HELLO_AUTO_CHECK, 0u, NULL, 0u);
    poll_n(1);
    CHECK(can.count == 1 && can.last_id == 0x321u);
    uint32_t a = 0, v = 0;
    iap_can_decode(can.last_data, &a, &v);
    CHECK(a == IAP_HELLO_AUTO_CHECK && v == 0u);
    CHECK(can.req != NULL && can.req->Pending);
    /* 发送完成前就注入ACK（模拟ACK先于下一拍处理） */
    inject_ack(0x331u, IAP_HELLO_AUTO_CHECK, 0x00000100u);
    complete_tx(true);
    poll_n(2);
    CHECK(get_response(resp) && resp_status(resp) == 0x100u);
    CHECK(resp[2] == (uint8_t)(IAP_OP_HELLO | 0x80u));
    /* 完成后busy清除，下一包可进入 */
    SingleDapBridgeDiag diag;
    SingleDapBridge_GetDiag(&diag);
    CHECK(!diag.busy && diag.packets == 1u && diag.responses == 1u && diag.acks == 1u);

    /* 2) DATA多字：逐字0x323 arg=offset+i，值小端；2字后返回OK */
    reset_all();
    uint8_t payload[8] = {0x11,0x22,0x33,0x44,0x55,0x66,0x77,0x88};
    feed_wire(IAP_OP_DATA, 0x100u, 0u, payload, 2u);
    poll_n(1);
    CHECK(can.last_id == 0x323u && can.tx_count == 1);
    iap_can_decode(can.last_data, &a, &v);
    CHECK(a == 0x100u && v == 0x44332211u);
    complete_tx(true);
    poll_n(1); /* WAIT_TX -> WAIT_ACK，未见ACK */
    inject_ack(0x333u, 0x100u, IAP_OK);
    poll_n(1); /* 处理ACK并发送下一字 */
    CHECK(can.tx_count == 2 && can.last_id == 0x323u);
    iap_can_decode(can.last_data, &a, &v);
    CHECK(a == 0x104u && v == 0x88776655u);
    complete_tx(true);
    poll_n(1);
    inject_ack(0x333u, 0x104u, IAP_OK);
    poll_n(2);
    CHECK(get_response(resp) && resp_status(resp) == IAP_OK);
    CHECK(resp[2] == (uint8_t)(IAP_OP_DATA | 0x80u));

    /* 3) DATA中间字错误：立即返回错误并停止后续字 */
    reset_all();
    feed_wire(IAP_OP_DATA, 0x200u, 0u, payload, 2u);
    poll_n(1); complete_tx(true); poll_n(1);
    inject_ack(0x333u, 0x200u, IAP_WRITE_ERROR);
    poll_n(2);
    CHECK(get_response(resp) && resp_status(resp) == IAP_WRITE_ERROR);
    CHECK(can.tx_count == 1u);

    /* 4) CAN3忙(BUSY)不耗尝试次数；随后正常发送成功 */
    reset_all();
    can.busy_next = true;
    feed_wire(IAP_OP_FINISH, 0x1234u, 0xABCDu, NULL, 0u);
    poll_n(1); /* BUSY */
    CHECK(can.count == 1 && can.tx_count == 0);
    poll_n(1); /* 成功提交 */
    CHECK(can.tx_count == 1 && can.last_id == 0x324u);
    iap_can_decode(can.last_data, &a, &v);
    CHECK(a == 0x1234u && v == 0xABCDu);
    complete_tx(true); poll_n(1);
    inject_ack(0x334u, 0x1234u, IAP_OK);
    poll_n(2);
    CHECK(get_response(resp) && resp_status(resp) == IAP_OK);
    SingleDapBridge_GetDiag(&diag);
    CHECK(diag.retries == 0u);

    /* 5) TX失败重试3次后TIMEOUT，且每次重发同ID/Arg/Value */
    reset_all();
    feed_wire(IAP_OP_DATA, 0x300u, 0u, payload, 1u);
    for (unsigned i = 0; i < 3u; ++i) {
        poll_n(1);
        CHECK(can.req != NULL);
        complete_tx(false);
        poll_n(1);
    }
    poll_n(2);
    CHECK(get_response(resp) && resp_status(resp) == IAP_TIMEOUT);
    CHECK(can.tx_count == 3u);
    SingleDapBridge_GetDiag(&diag);
    CHECK(diag.timeouts == 1u && diag.retries >= 2u);

    /* 6) ACK超时：30ms后重试，3次后TIMEOUT */
    reset_all();
    feed_wire(IAP_OP_HELLO, 0x11111111u, 0u, NULL, 0u);
    poll_n(1);
    CHECK(can.tx_count == 1);
    complete_tx(true);
    poll_n(35); /* 超过30ms，重发 */
    CHECK(can.tx_count == 2);
    complete_tx(true);
    poll_n(35);
    CHECK(can.tx_count == 3);
    complete_tx(true);
    poll_n(40);
    CHECK(get_response(resp) && resp_status(resp) == IAP_TIMEOUT);
    CHECK(can.tx_count == 3u);

    /* 7) ACK arg不匹配/错误ID忽略；后续匹配ACK有效 */
    reset_all();
    feed_wire(IAP_OP_FINISH, 77u, 88u, NULL, 0u);
    poll_n(1); complete_tx(true); poll_n(1);
    inject_ack(0x334u, 78u, IAP_OK);       /* arg不匹配 */
    inject_ack(0x333u, 77u, IAP_OK);       /* ID不匹配 */
    poll_n(2);
    CHECK(tx_len == 0u);
    inject_ack(0x334u, 77u, IAP_OK);
    poll_n(2);
    CHECK(get_response(resp) && resp_status(resp) == IAP_OK);

    /* 8) 坏包：有效CRC但DATA words=0 -> BAD_PACKET且不发CAN；坏CRC/垃圾字节静默丢弃 */
    reset_all();
    feed_wire(IAP_OP_DATA, 0u, 0u, NULL, 0u);
    poll_n(2);
    CHECK(can.count == 0 && get_response(resp) && resp_status(resp) == IAP_BAD_PACKET);
    reset_all();
    uint8_t wire[128];
    size_t n = iap_wire_build(wire, sizeof wire, IAP_OP_HELLO, 5u, 0u, NULL, 0u);
    wire[n - 1u] ^= 0x01u; /* 破坏CRC */
    rx_push((const uint8_t *)"B2LINK,peer_online=0\r\n", 22u);
    rx_push(wire, n);
    poll_n(2);
    CHECK(can.count == 0 && tx_len == 0u);
    SingleDapBridge_GetDiag(&diag);
    CHECK(diag.bad_packets == 1u);

    /* 9) 转发中(UART_RX fault/新字节)不破坏状态；响应保持16字节 */
    reset_all();
    feed_wire(IAP_OP_HELLO, IAP_HELLO_AUTO_CHECK, 0u, NULL, 0u);
    poll_n(1);
    CHECK(can.req != NULL);
    rx_fault_pending = 1;
    uint8_t junk[4] = {0xAA,0xBB,0xCC,0xDD};
    rx_push(junk, sizeof junk);
    poll_n(2); /* busy期间丢弃 */
    complete_tx(true); poll_n(1);
    inject_ack(0x331u, IAP_HELLO_AUTO_CHECK, 0x2u);
    poll_n(2);
    CHECK(get_response(resp) && resp_status(resp) == 0x2u);
    CHECK(iap_fn != NULL);

    if (fails) { printf("FAILED %d\n", fails); return 1; }
    printf("ok iap bridge host tests\n");
    return 0;
}
