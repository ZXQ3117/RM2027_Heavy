#include "../Host_Trace/HostTrace.h"
#include "Common/Mc02CanProtocol.h"
#include <stdio.h>
#include <string.h>
static int fails = 0;
#define CHECK(c) HOST_CHECK(c, fails)

static int16_t be(const uint8_t b[8], unsigned slot)
{
    return (int16_t)(((uint16_t)b[slot * 2u] << 8) | b[slot * 2u + 1u]);
}

int main(void)
{
    uint8_t mit[8] = {1}, rd[8] = {0}, fb[8] = {0}, link[8] = {0};
    rd[0] = 1; rd[2] = 0x33; rd[3] = 8;
    link[0] = 1; link[1] = 0x11;
#if MC02_BOARD_ROLE == 1
    HOST_STEP("板1总线路由");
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
    HOST_STEP("板2 CAN1摩擦轮与CAN2新上装路由");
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
    CHECK(Mc02Can_CheckRx(2, 0x205, 8, fb, true) == MC02_CAN_OK); /* Pitch GM6020 本机1 */
    CHECK(Mc02Can_CheckRx(2, 0x206, 8, fb, true) == MC02_CAN_OK); /* 自锁 M2006/C610 ID6 */
    CHECK(Mc02Can_CheckRx(2, 0x204, 8, fb, true) == MC02_CAN_REJECT_ID); /* 空位 */
    CHECK(Mc02Can_CheckRx(2, 0x207, 8, fb, true) == MC02_CAN_REJECT_ID); /* 第二Pitch预留 */
    CHECK(Mc02Can_CheckRx(2, 0x208, 8, fb, true) == MC02_CAN_REJECT_ID); /* 旧Pitch映射 */
    CHECK(Mc02Can_CheckRx(2, 0x201, 7, fb, true) == MC02_CAN_REJECT_DLC);
    HOST_STEP("内部逻辑槽与线上地址区分");
    CHECK(Mc02Can_Can1FrictionSlot(0x201) == 0 && Mc02Can_Can1FrictionSlot(0x202) == 1 && Mc02Can_Can1FrictionSlot(0x205) == -1);
    CHECK(Mc02Can_Can2FeedbackSlot(0x201) == 0 && Mc02Can_Can2FeedbackSlot(0x202) == 1 && Mc02Can_Can2FeedbackSlot(0x203) == 2);
    CHECK(Mc02Can_Can2FeedbackSlot(0x206) == 3 && Mc02Can_Can2FeedbackSlot(0x205) == 4);
    CHECK(Mc02Can_Can2FeedbackSlot(0x204) == -1 && Mc02Can_Can2FeedbackSlot(0x207) == -1 && Mc02Can_Can2FeedbackSlot(0x208) == -1);
    HOST_STEP("板2 CAN2组帧与模式确认/未分配槽拒绝");
    {
        const int16_t gantry[3] = {7, -8, 9};
        const int16_t lock = 123, pitch = -456;
        uint8_t g200[8], g1fe[8], g1ff[8];
        uint8_t zero[8] = {0};
        Mc02Can_SetCan2PitchMode(MC02_CAN2_PITCH_MODE_UNKNOWN);
        CHECK(Mc02Can_GetCan2PitchMode() == MC02_CAN2_PITCH_MODE_UNKNOWN);
        CHECK(Mc02Can_CheckTx(2, 0x1FF, 8, zero) == MC02_CAN_REJECT_PAYLOAD); /* 未确认模式禁止输出 */
        CHECK(Mc02Can_CheckTx(2, 0x1FE, 8, zero) == MC02_CAN_REJECT_PAYLOAD);
        CHECK(!Mc02Can_BuildCan2UpperFrames(gantry, lock, pitch, MC02_CAN2_PITCH_MODE_UNKNOWN, g200, g1fe, g1ff));
        CHECK(Mc02Can_BuildCan2UpperFrames(gantry, lock, pitch, MC02_CAN2_PITCH_MODE_VOLTAGE, g200, g1fe, g1ff));
        CHECK(be(g200,0)==7 && be(g200,1)==-8 && be(g200,2)==9 && be(g200,3)==0);
        CHECK(be(g1fe,0)==0 && be(g1fe,1)==0 && be(g1fe,2)==0 && be(g1fe,3)==0);
        CHECK(be(g1ff,0)==-456 && be(g1ff,1)==123 && be(g1ff,2)==0 && be(g1ff,3)==0); /* 0x1FF=[Pitch,自锁,0,0] */
        CHECK(Mc02Can_CheckTx(2, 0x200, 8, g200) == MC02_CAN_OK);
        CHECK(Mc02Can_CheckTx(2, 0x1FF, 8, g1ff) == MC02_CAN_REJECT_PAYLOAD); /* 模式仍为UNKNOWN */
        CHECK(Mc02Can_CheckTx(2, 0x1FE, 8, g1fe) == MC02_CAN_REJECT_PAYLOAD);
        Mc02Can_SetCan2PitchMode(MC02_CAN2_PITCH_MODE_VOLTAGE);
        CHECK(Mc02Can_CheckTx(2, 0x1FF, 8, g1ff) == MC02_CAN_OK);
        uint8_t bad[8]; memcpy(bad, g200, 8); bad[7] = 1; /* 槽4非零 */
        CHECK(Mc02Can_CheckTx(2, 0x200, 8, bad) == MC02_CAN_REJECT_PAYLOAD);
        memcpy(bad, g1ff, 8); bad[4] = 1; /* 槽3非零 */
        CHECK(Mc02Can_CheckTx(2, 0x1FF, 8, bad) == MC02_CAN_REJECT_PAYLOAD);
        CHECK(Mc02Can_BuildCan2UpperFrames(gantry, lock, pitch, MC02_CAN2_PITCH_MODE_CURRENT, g200, g1fe, g1ff));
        CHECK(be(g200,0)==7 && be(g200,1)==-8 && be(g200,2)==9 && be(g200,3)==0);
        CHECK(be(g1fe,0)==-456 && be(g1fe,1)==0 && be(g1fe,2)==0 && be(g1fe,3)==0); /* 0x1FE=[Pitch,0,0,0] */
        CHECK(be(g1ff,0)==0 && be(g1ff,1)==123 && be(g1ff,2)==0 && be(g1ff,3)==0); /* 0x1FF=[0,自锁,0,0] */
        Mc02Can_SetCan2PitchMode(MC02_CAN2_PITCH_MODE_CURRENT);
        CHECK(Mc02Can_CheckTx(2, 0x1FE, 8, g1fe) == MC02_CAN_OK);
        CHECK(Mc02Can_CheckTx(2, 0x1FF, 8, g1ff) == MC02_CAN_OK);
        CHECK(Mc02Can_CheckTx(2, 0x1FF, 8, (const uint8_t[8]){1,0,0,0,0,0,0,0}) == MC02_CAN_REJECT_PAYLOAD); /* 电流模式槽1应零 */
        CHECK(Mc02Can_CheckTx(2, 0x1FE, 8, (const uint8_t[8]){0,0,1,0,0,0,0,0}) == MC02_CAN_REJECT_PAYLOAD); /* 槽2非零 */
        Mc02Can_SetCan2PitchMode(MC02_CAN2_PITCH_MODE_VOLTAGE); /* 恢复默认测试状态 */
    }
    CHECK(Mc02Can_CheckTx(2, 1, 8, mit) == MC02_CAN_REJECT_ID);
    CHECK(Mc02Can_CheckRx(3, 0x310, 8, link, true) == MC02_CAN_OK);
    CHECK(Mc02Can_CheckRx(3, 0x311, 8, link, true) == MC02_CAN_REJECT_ID);
    CHECK(Mc02Can_CheckTx(3, 0x311, 8, link) == MC02_CAN_OK);
    CHECK(Mc02Can_CheckTx(3, 0x310, 8, link) == MC02_CAN_REJECT_ID);
    CHECK(Mc02Can_CheckRx(3, 0x310, 7, link, true) == MC02_CAN_REJECT_DLC);
    CHECK(Mc02Can_CheckRx(3, 0x000, 8, mit, true) == MC02_CAN_REJECT_ID);
#if defined(MC02_SINGLE_DAP_BRIDGE)
    HOST_STEP("板2单DAP桥CAN3 IAP路由");
    CHECK(Mc02Can_CheckTx(3, 0x321, 8, mit) == MC02_CAN_OK);
    CHECK(Mc02Can_CheckTx(3, 0x321, 7, mit) == MC02_CAN_REJECT_DLC);
    CHECK(Mc02Can_CheckTx(3, 0x322, 8, mit) == MC02_CAN_OK);
    CHECK(Mc02Can_CheckTx(3, 0x323, 8, mit) == MC02_CAN_OK);
    CHECK(Mc02Can_CheckTx(3, 0x324, 8, mit) == MC02_CAN_OK);
    CHECK(Mc02Can_CheckTx(3, 0x320, 8, mit) == MC02_CAN_REJECT_ID);
    CHECK(Mc02Can_CheckTx(3, 0x325, 8, mit) == MC02_CAN_REJECT_ID);
    CHECK(Mc02Can_CheckRx(3, 0x331, 8, mit, true) == MC02_CAN_OK);
    CHECK(Mc02Can_CheckRx(3, 0x334, 8, mit, true) == MC02_CAN_OK);
    CHECK(Mc02Can_CheckRx(3, 0x331, 7, mit, true) == MC02_CAN_REJECT_DLC);
    CHECK(Mc02Can_CheckRx(3, 0x330, 8, mit, true) == MC02_CAN_REJECT_ID);
    CHECK(Mc02Can_CheckRx(3, 0x335, 8, mit, true) == MC02_CAN_REJECT_ID);
#else
    CHECK(Mc02Can_CheckTx(3, 0x321, 8, mit) == MC02_CAN_REJECT_ID);
    CHECK(Mc02Can_CheckRx(3, 0x331, 8, mit, true) == MC02_CAN_REJECT_ID);
#endif
#endif
    if (fails) { printf("FAILED %d\n", fails); return 1; }
    printf("ok dual route role%d\n", MC02_BOARD_ROLE); return 0;
}
