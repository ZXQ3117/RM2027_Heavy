#include "CanMonitor.h"
#include "Mc02CanBus.h"
#include "Board_Config.h"
#include "Two_Board.h"
#include "../Host_Trace/HostTrace.h"
#include <string.h>
#include <stdio.h>

#define QCAP 256U
static Mc02CanFrame q1[QCAP], q2[QCAP];
static unsigned h1, t1, h2, t2;
static unsigned polls;

bool Mc02Can_TakeRxBus(uint8_t bus, Mc02CanFrame *out)
{
    HOST_ASSERT(out != NULL);
    if (bus == MC02_CAN_BUS1) { if (t1 >= h1) return false; *out = q1[t1++]; return true; }
    if (bus == MC02_CAN_BUS2) { if (t2 >= h2) return false; *out = q2[t2++]; return true; }
    return false;
}
static void push1(uint16_t id, uint8_t dlc, uint8_t d0, uint64_t rx)
{
    HOST_ASSERT(h1 < QCAP);
    Mc02CanFrame f; memset(&f, 0, sizeof f); f.bus = 1; f.id = id; f.dlc = dlc; f.data[0] = d0; f.rx_us = rx;
    q1[h1++] = f;
}
static void push2(uint16_t id, uint8_t dlc, uint8_t d0, uint64_t rx)
{
    HOST_ASSERT(h2 < QCAP);
    Mc02CanFrame f; memset(&f, 0, sizeof f); f.bus = 2; f.id = id; f.dlc = dlc; f.data[0] = d0; f.rx_us = rx;
    q2[h2++] = f;
}
static void reset(void){ h1=t1=h2=t2=0; polls=0; }

int main(void)
{
    CanMonitor_Init((uint8_t)MC02_BOARD_ROLE);
    const CanMonitorStats *st = CanMonitor_Get();
    HOST_ASSERT(st->role == MC02_BOARD_ROLE);
    HOST_STEP("CAN1/CAN2洪泛下每次每总线最多消费8帧，不阻塞其他总线");
    reset();
    for (unsigned i = 0; i < 40; ++i) push1((uint16_t)(0x201u + (i % 4u)), 8, 0, 1000u + (i % 10u));
    for (unsigned i = 0; i < 12; ++i) push2((uint16_t)(MC02_CAN3_MASTER_ID), 8, (uint8_t)(0x10u + 1u + (i % 4u)), 2000u + i);
    if (MC02_BOARD_ROLE == BOARD1) {
        CanMonitor_Poll(BOARD1, 10000u);
        HOST_ASSERT(st->bus[0].consumed == CANMON_MAX_FRAMES_PER_TICK);
        HOST_ASSERT(st->bus[1].consumed == CANMON_MAX_FRAMES_PER_TICK);
        HOST_ASSERT(t1 == 8u && t2 == 8u);
        for (int k = 0; k < 10; ++k) CanMonitor_Poll(BOARD1, 10000u);
        HOST_ASSERT(t1 == 40u && t2 == 12u);
        HOST_ASSERT(st->bus[0].feedback == 40u && st->bus[0].other == 0u);
        HOST_ASSERT(st->bus[0].id_mask == 0x0Fu);
        for (unsigned i = 0; i < 4; ++i) HOST_ASSERT(st->bus[0].id_counts[i] == 10u);
        HOST_ASSERT(st->bus[1].feedback == 12u && st->bus[1].damiao_mask == 0x1Eu);
        for (unsigned d = 1; d <= 4; ++d) HOST_ASSERT(st->bus[1].damiao_counts[d] == 3u);
        HOST_ASSERT(st->bus[0].last_age_us == 8991u && st->bus[0].max_age_us == 9000u);
        HOST_ASSERT(st->bus[1].last_age_us == 7989u);
    } else {
        reset();
        for (unsigned i = 0; i < 40; ++i) push1((uint16_t)(0x201u + (i % 2u)), 8, 0, 3000u + i);
        for (unsigned i = 0; i < 30; ++i) push2((uint16_t[]){0x201u,0x202u,0x203u,0x205u,0x206u,0x207u}[i % 6u], 8, 0, 4000u + i);
        CanMonitor_Init(BOARD2);
        CanMonitor_Poll(BOARD2, 20000u);
        HOST_ASSERT(t1 == 8u && t2 == 8u);
        for (int k = 0; k < 10; ++k) CanMonitor_Poll(BOARD2, 20000u);
        HOST_ASSERT(t1 == 40u && t2 == 30u);
        HOST_ASSERT(st->bus[0].feedback == 40u && st->bus[0].id_mask == 0x03u);
        HOST_ASSERT(st->bus[0].id_counts[0] == 20u && st->bus[0].id_counts[1] == 20u);
        HOST_ASSERT(st->bus[1].feedback == 25u && st->bus[1].other == 5u);
        HOST_ASSERT(st->bus[1].id_mask == 0x37u); /* 201/202/203 bit0-2, 205 bit4, 206 bit5 */
        HOST_ASSERT(st->bus[1].id_counts[4] == 5u && st->bus[1].id_counts[5] == 5u);
        HOST_ASSERT(st->bus[1].last_id == 0x207u && st->bus[1].last_age_us == 15971u);
        HOST_ASSERT(st->bus[1].max_age_us == 16000u);
    }
    HOST_STEP("CAN3不参与监控且角色不匹配时不消费");
    HOST_ASSERT(CanMonitor_BusIndex(MC02_CAN_BUS1) == 0 && CanMonitor_BusIndex(MC02_CAN_BUS2) == 1 && CanMonitor_BusIndex(MC02_CAN_BUS3) == -1);
    push1(0x201u, 8u, 0u, 50000u);
    const unsigned before = t1;
    CanMonitor_Poll((uint8_t)(MC02_BOARD_ROLE == BOARD1 ? BOARD2 : BOARD1), 60000u);
    HOST_ASSERT(t1 == before);
    printf("ok can monitor role%d\n", MC02_BOARD_ROLE);
    return 0;
}
