#include "Board/Mc02CanProtocol.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#define CHECK(c) do { if (!(c)) { fprintf(stderr, "FAIL %d: %s\n", __LINE__, #c); exit(1); } } while (0)
int main(void)
{
    uint8_t d[8] = {0};
    /* CAN1 RX: 0x201-0x206 DLC8；跨总线/错长度拒绝 */
    for (uint16_t id = 0x201; id <= 0x206; ++id) CHECK(Mc02Can_CheckRx(1, id, 8, d, true) == MC02_CAN_OK);
    CHECK(Mc02Can_CheckRx(1, 0x200, 8, d, true) == MC02_CAN_REJECT_ID);
    CHECK(Mc02Can_CheckRx(1, 0x207, 8, d, true) == MC02_CAN_REJECT_ID);
    CHECK(Mc02Can_CheckRx(1, 0x201, 4, d, true) == MC02_CAN_REJECT_DLC);
    CHECK(Mc02Can_CheckRx(1, 0x201, 8, d, false) == MC02_CAN_REJECT_FRAME_TYPE);
    CHECK(Mc02Can_CheckRx(1, 0x7FF, 4, d, true) == MC02_CAN_REJECT_ID);
    /* CAN2 RX: 离散允许 0x201/202/203 龙门架, 0x205 自锁, 0x208 Pitch */
    const uint16_t can2_ok[] = {0x201, 0x202, 0x203, 0x205, 0x208};
    for (unsigned i = 0; i < 5; ++i)
        CHECK(Mc02Can_CheckRx(2, can2_ok[i], 8, d, true) == MC02_CAN_OK);
    CHECK(Mc02Can_CheckRx(2, 0x204, 8, d, true) == MC02_CAN_REJECT_ID);
    CHECK(Mc02Can_CheckRx(2, 0x206, 8, d, true) == MC02_CAN_REJECT_ID);
    CHECK(Mc02Can_CheckRx(2, 0x207, 8, d, true) == MC02_CAN_REJECT_ID);
    CHECK(Mc02Can_CheckRx(2, 0x209, 8, d, true) == MC02_CAN_REJECT_ID);
    CHECK(Mc02Can_Can2FeedbackSlot(0x208) == 4 && Mc02Can_Can2FeedbackSlot(0x204) == -1);
    /* CAN3 RX: Master0 DLC8，实装活动设备 1..4；ID5 拨弹预留本轮拒绝 */
    memset(d, 0, 8);
    for (uint8_t dev = 1; dev <= 4; ++dev) { d[0] = (uint8_t)(dev | 0x10); CHECK(Mc02Can_CheckRx(3, 0, 8, d, true) == MC02_CAN_OK); }
    d[0] = 5; CHECK(Mc02Can_CheckRx(3, 0, 8, d, true) == MC02_CAN_REJECT_PAYLOAD);
    d[0] = 0; CHECK(Mc02Can_CheckRx(3, 0, 8, d, true) == MC02_CAN_REJECT_PAYLOAD);
    d[0] = 6; CHECK(Mc02Can_CheckRx(3, 0, 8, d, true) == MC02_CAN_REJECT_PAYLOAD);
    d[0] = 3; CHECK(Mc02Can_CheckRx(3, 3, 8, d, true) == MC02_CAN_REJECT_ID);
    CHECK(Mc02Can_CheckRx(3, 0, 4, d, true) == MC02_CAN_REJECT_DLC);

    /* TX 路由 */
    CHECK(Mc02Can_CheckTx(1, 0x200, 8, d) == MC02_CAN_OK);
    CHECK(Mc02Can_CheckTx(1, 0x1FF, 8, d) == MC02_CAN_OK);
    CHECK(Mc02Can_CheckTx(1, 0x1FF, 4, d) == MC02_CAN_REJECT_DLC);
    CHECK(Mc02Can_CheckTx(1, 0x7FF, 4, d) == MC02_CAN_REJECT_ID);
    CHECK(Mc02Can_CheckTx(2, 0x200, 8, d) == MC02_CAN_OK);
    CHECK(Mc02Can_CheckTx(2, 0x1FF, 8, d) == MC02_CAN_OK);
    CHECK(Mc02Can_CheckTx(2, 0x2FF, 8, d) == MC02_CAN_REJECT_ID);
    CHECK(Mc02Can_CheckTx(2, 0x7FF, 4, d) == MC02_CAN_REJECT_ID);
    CHECK(Mc02Can_CheckTx(3, 0x200, 8, d) == MC02_CAN_REJECT_ID);

    /* 达妙只读查参编码与白名单：本轮实装 1-4，拨弹5排除 */
    for (uint8_t dev = 1; dev <= 4; ++dev) {
        uint8_t r[4];
        CHECK(Mc02Can_EncodeDamiaoRead(dev, 9, r));
        CHECK(r[0] == dev && r[1] == 0 && r[2] == 0x33 && r[3] == 9);
        CHECK(Mc02Can_CheckTx(3, 0x7FF, 4, r) == MC02_CAN_OK);
        CHECK(Mc02Can_CheckTx(3, 0x7FF, 8, r) == MC02_CAN_REJECT_DLC);
        r[2] = 0x55; CHECK(Mc02Can_CheckTx(3, 0x7FF, 4, r) == MC02_CAN_REJECT_PAYLOAD);
        r[2] = 0xAA; CHECK(Mc02Can_CheckTx(3, 0x7FF, 4, r) == MC02_CAN_REJECT_PAYLOAD);
        r[2] = 0x33; r[3] = 0xEE; CHECK(Mc02Can_CheckTx(3, 0x7FF, 4, r) == MC02_CAN_REJECT_PAYLOAD);
        r[3] = 9; r[1] = 1; CHECK(Mc02Can_CheckTx(3, 0x7FF, 4, r) == MC02_CAN_REJECT_PAYLOAD);
    }
    uint8_t r4[4];
    CHECK(!Mc02Can_EncodeDamiaoRead(0, 9, r4));
    CHECK(!Mc02Can_EncodeDamiaoRead(5, 9, r4));
    CHECK(!Mc02Can_EncodeDamiaoRead(6, 9, r4));
    /* 状态轮询 0x7FF DLC8 [dev,0,0xCC,0..] */
    uint8_t poll8[8] = {1, 0, 0xCC, 0, 0, 0, 0, 0};
    CHECK(Mc02Can_CheckTx(3, 0x7FF, 8, poll8) == MC02_CAN_OK);
    poll8[0] = 5; CHECK(Mc02Can_CheckTx(3, 0x7FF, 8, poll8) == MC02_CAN_REJECT_PAYLOAD);
    poll8[0] = 1; poll8[7] = 1; CHECK(Mc02Can_CheckTx(3, 0x7FF, 8, poll8) == MC02_CAN_REJECT_PAYLOAD);
    /* MIT 运动帧仅 1-4；拨弹5本轮排除，读参同样排除 */
    for (uint16_t id = 1; id <= 4; ++id) CHECK(Mc02Can_CheckTx(3, id, 8, d) == MC02_CAN_OK);
    CHECK(Mc02Can_CheckTx(3, 5, 8, d) == MC02_CAN_REJECT_ID);
    CHECK(Mc02Can_CheckTx(3, 1, 4, d) == MC02_CAN_REJECT_DLC);

    /* 编解码 */
    int16_t cur[4] = {100, -200, 32767, -32768};
    uint8_t grp[8];
    Mc02Can_EncodeC620Group(cur, grp);
    CHECK(grp[0] == 0 && grp[1] == 100 && grp[2] == 0xFF && grp[3] == 0x38);
    Mc02C620Feedback cfb;
    uint8_t fb[8] = {0x1F, 0xFF, 0xFF, 0xFF, 0x80, 0x00, 40, 0};
    CHECK(Mc02Can_DecodeC620(0x205, fb, &cfb) && cfb.angle_raw == 0x1FFF && cfb.rpm == -1 && cfb.current_raw == -32768 && cfb.temp_c == 40);
    CHECK(!Mc02Can_DecodeC620(0x209, fb, &cfb));
    uint8_t mit[8];
    /* 履带1/2 DM4310(10Nm/30rad/s)，关节3/4 DM4340(28Nm/10rad/s) */
    CHECK(Mc02Can_EncodeDamiaoMITDevice(1, 0.0f, 0.0f, 0.0f, 0.0f, 9.0f, mit));
    CHECK(Mc02Can_EncodeDamiaoMITDevice(2, 0.0f, 0.0f, 0.0f, 0.0f, -9.0f, mit));
    CHECK(Mc02Can_EncodeDamiaoMITDevice(3, 0.0f, 0.0f, 0.0f, 0.0f, 27.0f, mit));
    CHECK(Mc02Can_EncodeDamiaoMITDevice(4, 0.0f, 0.0f, 0.0f, 0.0f, -27.0f, mit));
    CHECK(!Mc02Can_EncodeDamiaoMITDevice(1, 0, 0, 0, 0, 11.0f, mit));
    CHECK(!Mc02Can_EncodeDamiaoMITDevice(3, 0, 0, 0, 0, 29.0f, mit));
    CHECK(!Mc02Can_EncodeDamiaoMITDevice(5, 0, 0, 0, 0, 3.0f, mit));
    CHECK(!Mc02Can_EncodeDamiaoMITDevice(6, 0, 0, 0, 0, 3.0f, mit));
    float pmax = 0, vmax = 0, tmax = 0;
    CHECK(Mc02Can_DamiaoRange(1, &pmax, &vmax, &tmax) && tmax == 10.0f && vmax == 30.0f);
    CHECK(Mc02Can_DamiaoRange(3, &pmax, &vmax, &tmax) && tmax == 28.0f && vmax == 10.0f);
    CHECK(Mc02Can_DamiaoRange(4, &pmax, &vmax, &tmax) && tmax == 28.0f && vmax == 10.0f);
    CHECK(Mc02Can_DamiaoRange(5, &pmax, &vmax, &tmax) && tmax == 10.0f && vmax == 30.0f);
    /* Master0 反馈解码：状态+位置/速度/力矩/温度 (右关节 ID3) */
    uint8_t dmf[8] = {(uint8_t)(0x10 | 3), 0x80, 0x00, 0x80, 0x00, 0x00, 0x2A, 0x2B};
    Mc02DamiaoFeedback dfb;
    CHECK(Mc02Can_DecodeDamiaoFeedback(dmf, &dfb));
    CHECK(dfb.device == 3 && dfb.status == 1 && dfb.mos_temp == 42 && dfb.rotor_temp == 43);
    /* TASK-021 组帧隔离：CAN1 0x200 四轮 / 0x1FF 左/右摩擦轮槽1/2；CAN2 0x200 左/右/上龙门架+槽4零，
     * 0x1FF 自锁槽1、Pitch槽4，其余零 */
    int16_t wheels[4] = {11, 22, 33, 44}, friction[2] = {55, 66};
    uint8_t g1_200[8], g1_1ff[8];
    Mc02Can_BuildCan1Frames(wheels, friction, g1_200, g1_1ff);
    const int16_t exp1_200[4] = {11, 22, 33, 44}, exp1_1ff[4] = {55, 66, 0, 0};
    for (unsigned i = 0; i < 4; ++i) {
        CHECK((int16_t)(((uint16_t)g1_200[i*2] << 8) | g1_200[i*2+1]) == exp1_200[i]);
        CHECK((int16_t)(((uint16_t)g1_1ff[i*2] << 8) | g1_1ff[i*2+1]) == exp1_1ff[i]);
    }
    CHECK(Mc02Can_CheckTx(1, 0x200, 8, g1_200) == MC02_CAN_OK);
    CHECK(Mc02Can_CheckTx(1, 0x1FF, 8, g1_1ff) == MC02_CAN_OK);
    int16_t gantry[3] = {7, 8, 9};
    uint8_t g2_200[8], g2_1ff[8];
    Mc02Can_BuildCan2Frames(gantry, 123, -456, g2_200, g2_1ff);
    const int16_t exp2_200[4] = {7, 8, 9, 0}, exp2_1ff[4] = {123, 0, 0, -456};
    for (unsigned i = 0; i < 4; ++i) {
        CHECK((int16_t)(((uint16_t)g2_200[i*2] << 8) | g2_200[i*2+1]) == exp2_200[i]);
        CHECK((int16_t)(((uint16_t)g2_1ff[i*2] << 8) | g2_1ff[i*2+1]) == exp2_1ff[i]);
    }
    CHECK(Mc02Can_CheckTx(2, 0x200, 8, g2_200) == MC02_CAN_OK);
    CHECK(Mc02Can_CheckTx(2, 0x1FF, 8, g2_1ff) == MC02_CAN_OK);
    printf("ok mc02 can protocol host tests\n");
    return 0;
}
