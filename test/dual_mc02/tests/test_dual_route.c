#include "Board/Mc02CanProtocol.h"
#include <stdio.h>
#include <string.h>
static int fails = 0;
#define CHECK(c) do { if (!(c)) { printf("FAIL %d %s\n", __LINE__, #c); fails++; } } while (0)
int main(void)
{
    uint8_t mit[8] = {1}, rd[8] = {0}, fb[8] = {0}, link[8] = {0};
    rd[0] = 1; rd[2] = 0x33; rd[3] = 8;
    link[0] = 1; link[1] = 0x11;
#if MC02_BOARD_ROLE == 1
    /* 板1：CAN1 仅四轮；CAN2 达妙；CAN3 仅收0x311/发0x310 */
    CHECK(Mc02Can_CheckRx(1, 0x201, 8, fb, true) == MC02_CAN_OK);
    CHECK(Mc02Can_CheckRx(1, 0x204, 8, fb, true) == MC02_CAN_OK);
    CHECK(Mc02Can_CheckRx(1, 0x205, 8, fb, true) == MC02_CAN_REJECT_ID);
    CHECK(Mc02Can_CheckTx(1, 0x200, 8, fb) == MC02_CAN_OK);
    CHECK(Mc02Can_CheckTx(1, 0x1FF, 8, fb) == MC02_CAN_REJECT_ID);
    CHECK(Mc02Can_CheckRx(2, 0x000, 8, mit, true) == MC02_CAN_OK);
    CHECK(Mc02Can_CheckTx(2, 1, 8, mit) == MC02_CAN_OK);
    CHECK(Mc02Can_CheckTx(2, 0x7FF, 4, rd) == MC02_CAN_OK);
    CHECK(Mc02Can_CheckRx(2, 0x201, 8, fb, true) == MC02_CAN_REJECT_ID);
    CHECK(Mc02Can_CheckRx(3, 0x311, 8, link, true) == MC02_CAN_OK);
    CHECK(Mc02Can_CheckRx(3, 0x310, 8, link, true) == MC02_CAN_REJECT_ID);
    CHECK(Mc02Can_CheckTx(3, 0x310, 8, link) == MC02_CAN_OK);
    CHECK(Mc02Can_CheckTx(3, 0x311, 8, link) == MC02_CAN_REJECT_ID);
    CHECK(Mc02Can_CheckRx(3, 0x000, 8, mit, true) == MC02_CAN_REJECT_ID);
    CHECK(Mc02Can_CheckTx(3, 1, 8, mit) == MC02_CAN_REJECT_ID);
#else
    /* TASK-034 板2：CAN1仅摩擦轮；CAN2新上装映射（Pitch0x205/自锁0x206，拒绝0x204/207/208） */
    CHECK(Mc02Can_CheckRx(1, 0x201, 8, fb, true) == MC02_CAN_OK);
    CHECK(Mc02Can_CheckRx(1, 0x202, 8, fb, true) == MC02_CAN_OK);
    CHECK(Mc02Can_CheckRx(1, 0x203, 8, fb, true) == MC02_CAN_REJECT_ID);
    CHECK(Mc02Can_CheckRx(1, 0x205, 8, fb, true) == MC02_CAN_REJECT_ID);
    CHECK(Mc02Can_CheckRx(1, 0x206, 8, fb, true) == MC02_CAN_REJECT_ID);
    CHECK(Mc02Can_CheckTx(1, 0x200, 8, fb) == MC02_CAN_OK);
    CHECK(Mc02Can_CheckTx(1, 0x1FF, 8, fb) == MC02_CAN_REJECT_ID);
    CHECK(Mc02Can_CheckRx(2, 0x201, 8, fb, true) == MC02_CAN_OK);
    CHECK(Mc02Can_CheckRx(2, 0x202, 8, fb, true) == MC02_CAN_OK);
    CHECK(Mc02Can_CheckRx(2, 0x203, 8, fb, true) == MC02_CAN_OK);
    CHECK(Mc02Can_CheckRx(2, 0x205, 8, fb, true) == MC02_CAN_OK);
    CHECK(Mc02Can_CheckRx(2, 0x206, 8, fb, true) == MC02_CAN_OK);
    CHECK(Mc02Can_CheckRx(2, 0x204, 8, fb, true) == MC02_CAN_REJECT_ID);
    CHECK(Mc02Can_CheckRx(2, 0x207, 8, fb, true) == MC02_CAN_REJECT_ID);
    CHECK(Mc02Can_CheckRx(2, 0x208, 8, fb, true) == MC02_CAN_REJECT_ID);
    CHECK(Mc02Can_Can1FrictionSlot(0x201) == 0 && Mc02Can_Can1FrictionSlot(0x202) == 1 && Mc02Can_Can1FrictionSlot(0x205) == -1);
    CHECK(Mc02Can_Can2FeedbackSlot(0x205) == 4 && Mc02Can_Can2FeedbackSlot(0x206) == 3 && Mc02Can_Can2FeedbackSlot(0x208) == -1);
    {
        const int16_t fr[2] = {100, -200};
        uint8_t g[8] = {0};
        Mc02Can_BuildCan1FrictionFrames(fr, g);
        const int16_t l = (int16_t)(((uint16_t)g[0] << 8) | g[1]);
        const int16_t r = (int16_t)(((uint16_t)g[2] << 8) | g[3]);
        CHECK(l == 100 && r == -200 && ((uint16_t)g[4] << 8 | g[5]) == 0 && ((uint16_t)g[6] << 8 | g[7]) == 0);
    }
    {
        const int16_t gantry[3] = {7, -8, 9};
        uint8_t g200[8], g1fe[8], g1ff[8];
        uint8_t zero[8] = {0};
        Mc02Can_SetCan2PitchMode(MC02_CAN2_PITCH_MODE_UNKNOWN);
        CHECK(!Mc02Can_BuildCan2UpperFrames(gantry, 123, -456, MC02_CAN2_PITCH_MODE_UNKNOWN, g200, g1fe, g1ff));
        CHECK(Mc02Can_CheckTx(2, 0x1FF, 8, zero) == MC02_CAN_REJECT_PAYLOAD);
        CHECK(Mc02Can_BuildCan2UpperFrames(gantry, 123, -456, MC02_CAN2_PITCH_MODE_VOLTAGE, g200, g1fe, g1ff));
        CHECK(Mc02Can_CheckTx(2, 0x200, 8, g200) == MC02_CAN_OK);
        Mc02Can_SetCan2PitchMode(MC02_CAN2_PITCH_MODE_VOLTAGE);
        CHECK(Mc02Can_CheckTx(2, 0x1FF, 8, g1ff) == MC02_CAN_OK);
        CHECK(Mc02Can_CheckTx(2, 0x1FE, 8, g1fe) == MC02_CAN_REJECT_PAYLOAD);
        Mc02Can_SetCan2PitchMode(MC02_CAN2_PITCH_MODE_CURRENT);
        CHECK(Mc02Can_BuildCan2UpperFrames(gantry, 123, -456, MC02_CAN2_PITCH_MODE_CURRENT, g200, g1fe, g1ff));
        CHECK(Mc02Can_CheckTx(2, 0x1FE, 8, g1fe) == MC02_CAN_OK);
        CHECK(Mc02Can_CheckTx(2, 0x1FF, 8, g1ff) == MC02_CAN_OK);
        Mc02Can_SetCan2PitchMode(MC02_CAN2_PITCH_MODE_VOLTAGE);
    }
    CHECK(Mc02Can_CheckTx(2, 1, 8, mit) == MC02_CAN_REJECT_ID);
    CHECK(Mc02Can_CheckRx(3, 0x310, 8, link, true) == MC02_CAN_OK);
    CHECK(Mc02Can_CheckRx(3, 0x311, 8, link, true) == MC02_CAN_REJECT_ID);
    CHECK(Mc02Can_CheckTx(3, 0x311, 8, link) == MC02_CAN_OK);
    CHECK(Mc02Can_CheckTx(3, 0x310, 8, link) == MC02_CAN_REJECT_ID);
    CHECK(Mc02Can_CheckRx(3, 0x310, 7, link, true) == MC02_CAN_REJECT_DLC);
    CHECK(Mc02Can_CheckRx(3, 0x000, 8, mit, true) == MC02_CAN_REJECT_ID);
#endif
    if (fails) { printf("FAILED %d\n", fails); return 1; }
    printf("ok dual route role%d\n", MC02_BOARD_ROLE); return 0;
}
