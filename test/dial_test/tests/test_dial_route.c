#include "Board/Mc02CanProtocol.h"
#include <stdio.h>
#include <string.h>
static int fails = 0;
#define CHECK(c) do { if (!(c)) { printf("FAIL %d %s\n", __LINE__, #c); fails++; } } while (0)
int main(void)
{
    uint8_t d[8] = {5,0,0x33,8,0,0,0,0}; /* dev5 read RID8 */
    uint8_t status[8] = {0x15,0,0,0,0,0,0,0};
    uint8_t q[8] = {5,0,0xCC,0,0,0,0,0};
    uint8_t mit[8] = {0};
    /* 只允许 CAN2 拨盘；上装反馈可收但隔离 */
    CHECK(Mc02Can_CheckRx(2, 0x201, 8, status, true) == MC02_CAN_OK);
    CHECK(Mc02Can_CheckRx(2, 0x202, 8, status, true) == MC02_CAN_OK);
    CHECK(Mc02Can_CheckRx(2, 0x203, 8, status, true) == MC02_CAN_OK);
    CHECK(Mc02Can_CheckRx(2, 0x205, 8, status, true) == MC02_CAN_OK);
    CHECK(Mc02Can_CheckRx(2, 0x208, 8, status, true) == MC02_CAN_OK);
    CHECK(Mc02Can_CheckRx(2, 0x000, 8, status, true) == MC02_CAN_OK);
    CHECK(Mc02Can_CheckRx(2, 0x000, 8, (const uint8_t[8]){4,0,0,0,0,0,0,0}, true) == MC02_CAN_REJECT_PAYLOAD);
    CHECK(Mc02Can_CheckRx(2, 0x204, 8, status, true) == MC02_CAN_REJECT_ID);
    CHECK(Mc02Can_CheckRx(1, 0x201, 8, status, true) == MC02_CAN_REJECT_ID); /* 其他总线拒绝 */
    CHECK(Mc02Can_CheckRx(3, 0x000, 8, status, true) == MC02_CAN_REJECT_ID);
    /* 只读查询允许 */
    CHECK(Mc02Can_CheckTx(2, 0x7FF, 4, d) == MC02_CAN_OK);
    CHECK(Mc02Can_CheckTx(2, 0x7FF, 4, (const uint8_t[4]){6,0,0x33,8}) == MC02_CAN_REJECT_PAYLOAD);
    CHECK(Mc02Can_CheckTx(2, 0x7FF, 4, (const uint8_t[4]){5,0,0x33,2}) == MC02_CAN_REJECT_PAYLOAD);
    CHECK(Mc02Can_CheckTx(2, 0x7FF, 8, q) == MC02_CAN_OK);
    CHECK(Mc02Can_CheckTx(2, 0x7FF, 8, (const uint8_t[8]){5,0,0xCC,1,0,0,0,0}) == MC02_CAN_REJECT_PAYLOAD);
    CHECK(Mc02Can_CheckTx(2, 0x200, 8, mit) == MC02_CAN_REJECT_ID);
    CHECK(Mc02Can_CheckTx(2, 0x1FF, 8, mit) == MC02_CAN_REJECT_ID);
    CHECK(Mc02Can_CheckTx(1, 0x200, 8, mit) == MC02_CAN_REJECT_ID);
    CHECK(Mc02Can_CheckTx(3, 1, 8, mit) == MC02_CAN_REJECT_ID);
#if defined(MC02_DIAL_JOG)
    CHECK(Mc02Can_CheckTx(2, 5, 8, mit) == MC02_CAN_OK);
    CHECK(Mc02Can_CheckTx(2, 6, 8, mit) == MC02_CAN_REJECT_ID);
#else
    CHECK(Mc02Can_CheckTx(2, 5, 8, mit) == MC02_CAN_REJECT_ID); /* 只读禁止控制 */
    CHECK(Mc02Can_CheckTx(2, 0x7FF, 8, mit) == MC02_CAN_REJECT_PAYLOAD);
#endif
    if (fails) { printf("FAILED %d\n", fails); return 1; }
    #if defined(MC02_DIAL_JOG)
    printf("ok dial route (jog)\n");
#else
    printf("ok dial route (ro)\n");
#endif
    return 0;
}
