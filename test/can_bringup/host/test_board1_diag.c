#include "Board/Mc02CanProtocol.h"
#include <stdio.h>
#include <string.h>
static int fails = 0;
#define CHECK(c) do { if (!(c)) { printf("FAIL %d %s\n", __LINE__, #c); fails++; } } while (0)
int main(void)
{
    uint8_t fb[8] = {0}; uint8_t d[8] = {5,0,0x33,8,0,0,0,0};
    /* CAN1 only RX four wheel feedback, no TX at all */
    CHECK(Mc02Can_CheckRx(1, 0x201, 8, fb, true) == MC02_CAN_OK);
    CHECK(Mc02Can_CheckRx(1, 0x204, 8, fb, true) == MC02_CAN_OK);
    CHECK(Mc02Can_CheckRx(1, 0x205, 8, fb, true) == MC02_CAN_REJECT_ID);
    CHECK(Mc02Can_CheckTx(1, 0x200, 8, fb) == MC02_CAN_REJECT_ID);
    CHECK(Mc02Can_CheckTx(1, 0x1FF, 8, fb) == MC02_CAN_REJECT_ID);
    /* CAN2 only Damiao ID1..5 RX read-only + TX read/status query */
    for (uint8_t dev=1; dev<=5; ++dev) {
        uint8_t rx[8] = {dev, 0, 0, 0, 0, 0, 0, 0};
        CHECK(Mc02Can_CheckRx(2, 0x000, 8, rx, true) == MC02_CAN_OK);
        uint8_t q[4] = {dev, 0, 0x33, 8};
        CHECK(Mc02Can_CheckTx(2, 0x7FF, 4, q) == MC02_CAN_OK);
        uint8_t qs[8] = {dev, 0, 0xCC, 0, 0, 0, 0, 0};
        CHECK(Mc02Can_CheckTx(2, 0x7FF, 8, qs) == MC02_CAN_OK);
    }
    CHECK(Mc02Can_CheckTx(2, 0x7FF, 4, d) == MC02_CAN_OK); /* dev5 RID8 */
    CHECK(Mc02Can_CheckTx(2, 0x7FF, 4, (const uint8_t[4]){6,0,0x33,8}) == MC02_CAN_REJECT_PAYLOAD);
    CHECK(Mc02Can_CheckTx(2, 0x7FF, 4, (const uint8_t[4]){5,0,0x33,2}) == MC02_CAN_REJECT_PAYLOAD);
    CHECK(Mc02Can_CheckTx(2, 0x7FF, 4, (const uint8_t[4]){5,1,0x33,8}) == MC02_CAN_REJECT_PAYLOAD);
    CHECK(Mc02Can_CheckTx(2, 0x7FF, 4, (const uint8_t[4]){5,0,0x55,8}) == MC02_CAN_REJECT_PAYLOAD);
    CHECK(Mc02Can_CheckTx(2, 0x7FF, 8, (const uint8_t[8]){5,0,0xAA,1,0,0,0,0}) == MC02_CAN_REJECT_PAYLOAD);
    /* 控制帧全部拒绝：MIT/使能/失能/清错/ID |
       note id5 DLC8 MIT payload vs special; protocol must reject IDs1..5 motion */
    for (uint8_t dev=1; dev<=5; ++dev) {
        uint8_t ctl[8] = {0xff,0xff,0xff,0xff,0xff,0xff,0xff,0xfc};
        CHECK(Mc02Can_CheckTx(2, dev, 8, ctl) == MC02_CAN_REJECT_PAYLOAD);
        CHECK(Mc02Can_CheckTx(2, dev, 8, d) == MC02_CAN_REJECT_PAYLOAD);
    }
    CHECK(Mc02Can_CheckTx(2, 0x200, 8, fb) == MC02_CAN_REJECT_PAYLOAD);
    CHECK(Mc02Can_CheckTx(2, 0x1FF, 8, fb) == MC02_CAN_REJECT_PAYLOAD);
    /* wrong ID on CAN2 RX (DJI upper / dev0 / dev6) rejected */
    CHECK(Mc02Can_CheckRx(2, 0x201, 8, fb, true) == MC02_CAN_REJECT_ID);
    CHECK(Mc02Can_CheckRx(2, 0x205, 8, fb, true) == MC02_CAN_REJECT_ID);
    CHECK(Mc02Can_CheckRx(2, 0x208, 8, fb, true) == MC02_CAN_REJECT_ID);
    CHECK(Mc02Can_CheckRx(2, 0x000, 8, (const uint8_t[8]){0,0,0,0,0,0,0,0}, true) == MC02_CAN_REJECT_PAYLOAD);
    CHECK(Mc02Can_CheckRx(2, 0x000, 8, (const uint8_t[8]){6,0,0,0,0,0,0,0}, true) == MC02_CAN_REJECT_PAYLOAD);
    /* CAN3 disabled entirely */
    CHECK(Mc02Can_CheckRx(3, 0x000, 8, fb, true) == MC02_CAN_REJECT_ID);
    CHECK(Mc02Can_CheckRx(3, 0x310, 8, fb, true) == MC02_CAN_REJECT_ID);
    CHECK(Mc02Can_CheckTx(3, 0x000, 8, fb) == MC02_CAN_REJECT_ID);
    CHECK(Mc02Can_CheckTx(3, 1, 8, d) == MC02_CAN_REJECT_ID);
    if (fails) { printf("FAILED %d\n", fails); return 1; }
    printf("ok board1 diag route\n"); return 0;
}
