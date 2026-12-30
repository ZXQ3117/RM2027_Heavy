#include "Board/Mc02CanProtocol.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#define CHECK(c) do { if (!(c)) { fprintf(stderr, "FAIL %d: %s\n", __LINE__, #c); exit(1); } } while (0)
int main(void)
{
    uint8_t d[8] = {0};
    for (uint8_t dev = 1; dev <= 8; ++dev) {
        uint8_t r[4];
        CHECK(Mc02Can_EncodeDamiaoRead(dev, 8, r));
        CHECK(Mc02Can_CheckTx(3, 0x7FF, 4, r) == MC02_CAN_OK);
        d[0] = dev;
        CHECK(Mc02Can_CheckRx(3, 0, 8, d, true) == MC02_CAN_OK);
    }
    memset(d, 0, 8);
    uint8_t w8[8] = {6, 0, 0x55, 8, 1, 0, 0, 0};
    CHECK(Mc02Can_CheckTx(3, 0x7FF, 8, w8) == MC02_CAN_OK);
    w8[0] = 9; CHECK(Mc02Can_CheckTx(3, 0x7FF, 8, w8) == MC02_CAN_REJECT_PAYLOAD);
    w8[0] = 6; w8[3] = 7; CHECK(Mc02Can_CheckTx(3, 0x7FF, 8, w8) != MC02_CAN_OK);
    w8[3] = 8; w8[4] = 0; CHECK(Mc02Can_CheckTx(3, 0x7FF, 8, w8) == MC02_CAN_REJECT_PAYLOAD);
    uint8_t s4[4] = {1, 0, 0xAA, 1};
    CHECK(Mc02Can_CheckTx(3, 0x7FF, 4, s4) == MC02_CAN_OK);
    s4[3] = 0; CHECK(Mc02Can_CheckTx(3, 0x7FF, 4, s4) == MC02_CAN_REJECT_PAYLOAD);
    uint8_t ack4[8] = {1, 0, 0xAA, 1, 0, 0, 0, 0};
    CHECK(Mc02Can_CheckRx(3, 0, 4, ack4, true) == MC02_CAN_OK);
    CHECK(Mc02Can_CheckTx(3, 1, 8, d) == MC02_CAN_REJECT_ID);
    printf("ok mc02 can protocol ID-TOOL host tests\n");
    return 0;
}
