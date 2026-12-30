#include "../Host_Trace/HostTrace.h"
#include "Common/Mc02CanProtocol.h"
#include "Two_Board.h"
#include <stdio.h>
static int fails = 0;
#define CHECK(c) HOST_CHECK(c, fails)
int main(void)
{
    uint8_t zero[8] = {0};
    uint8_t rd[4] = {1, 0, 0x33, 8};
    uint8_t link[8] = {LINK_VERSION};
    HOST_STEP("TASK-034 联检构建：CAN1/CAN2 发送入口全部拒绝");
    CHECK(Mc02Can_CheckTx(1, 0x200, 8, zero) == MC02_CAN_REJECT_ID);
    CHECK(Mc02Can_CheckTx(2, 0x200, 8, zero) == MC02_CAN_REJECT_ID);
    CHECK(Mc02Can_CheckTx(2, 0x1FE, 8, zero) == MC02_CAN_REJECT_ID);
    CHECK(Mc02Can_CheckTx(2, 0x1FF, 8, zero) == MC02_CAN_REJECT_ID);
    CHECK(Mc02Can_CheckTx(2, 0x7FF, 4, rd) == MC02_CAN_REJECT_ID);
    CHECK(Mc02Can_CheckTx(2, 0x000, 8, zero) == MC02_CAN_REJECT_ID);
    CHECK(Mc02Can_CheckTx(1, 5, 8, zero) == MC02_CAN_REJECT_ID);
    HOST_STEP("CAN3 仅本角色链路方向可发");
#if MC02_BOARD_ROLE == 1
    CHECK(Mc02Can_CheckTx(3, 0x310, 8, link) == MC02_CAN_OK);
    CHECK(Mc02Can_CheckTx(3, 0x311, 8, link) == MC02_CAN_REJECT_ID);
    CHECK(Mc02Can_CheckRx(1, 0x201, 8, zero, true) == MC02_CAN_OK);
#else
    CHECK(Mc02Can_CheckTx(3, 0x311, 8, link) == MC02_CAN_OK);
    CHECK(Mc02Can_CheckTx(3, 0x310, 8, link) == MC02_CAN_REJECT_ID);
    CHECK(Mc02Can_CheckRx(2, 0x201, 8, zero, true) == MC02_CAN_OK);
    CHECK(Mc02Can_CheckRx(2, 0x205, 8, zero, true) == MC02_CAN_OK);
    CHECK(Mc02Can_CheckRx(2, 0x206, 8, zero, true) == MC02_CAN_OK);
    CHECK(Mc02Can_CheckRx(2, 0x208, 8, zero, true) == MC02_CAN_REJECT_ID);
#endif
    if (fails) { printf("FAILED %d\n", fails); return 1; }
    printf("ok link-only tx block role%d\n", MC02_BOARD_ROLE); return 0;
}
