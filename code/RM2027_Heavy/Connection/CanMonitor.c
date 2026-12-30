/**
  * @file    CanMonitor.c
  * @brief   TASK-034 CAN1/CAN2 被动反馈监测与限量消费。
  */
#include "CanMonitor.h"
#include "Board_Config.h"
#include "Two_Board.h"
#include "Mc02CanBus.h"
#include <string.h>

static CanMonitorStats mon;

int CanMonitor_BusIndex(uint8_t bus)
{
    if (bus == MC02_CAN_BUS1) return 0;
    if (bus == MC02_CAN_BUS2) return 1;
    return -1;
}

void CanMonitor_Init(uint8_t role)
{
    memset(&mon, 0, sizeof mon);
    mon.role = role;
}

static bool classify_feedback(uint8_t role, uint8_t bus, const Mc02CanFrame *f,
                              uint8_t *id_index, uint8_t *dev, bool *is_feedback)
{
    *dev = 0u; *is_feedback = false; *id_index = 0xffu;
    if (role == BOARD1) {
        if (bus == MC02_CAN_BUS1) {
            if (f->id >= 0x201u && f->id <= 0x204u) {
                *id_index = (uint8_t)(f->id - 0x201u); *is_feedback = true; return true;
            }
            return false;
        }
        if (bus == MC02_CAN_BUS2) {
            if (f->id == MC02_CAN3_MASTER_ID && f->dlc == 8u) {
                const uint8_t d = (uint8_t)(f->data[0] & 0x0fu);
                if (d >= 1u && d <= 7u) { *dev = d; *is_feedback = true; return true; }
            }
            return false;
        }
        return false;
    }
    if (role == BOARD2) {
        if (bus == MC02_CAN_BUS1) {
            if (f->id == 0x201u || f->id == 0x202u) {
                *id_index = (uint8_t)(f->id - 0x201u); *is_feedback = true; return true;
            }
            return false;
        }
        if (bus == MC02_CAN_BUS2) {
            if (f->id >= 0x201u && f->id <= 0x208u) {
                /* 板2新映射有效反馈：0x201/202/203龙门架、0x205 Pitch、0x206自锁 */
                if (f->id == 0x201u || f->id == 0x202u || f->id == 0x203u ||
                    f->id == MC02_CAN2_FB_PITCH_GM6020_ID || f->id == MC02_CAN2_FB_LOCK_M2006_ID) {
                    *id_index = (uint8_t)(f->id - 0x201u); *is_feedback = true; return true;
                }
            }
            return false;
        }
        return false;
    }
    return false;
}

void CanMonitor_Poll(uint8_t role, uint32_t now_us)
{
    if (mon.role != role || (role != BOARD1 && role != BOARD2)) return;
    for (uint8_t bus = MC02_CAN_BUS1; bus <= MC02_CAN_BUS2; ++bus) {
        const int bi = CanMonitor_BusIndex(bus);
        if (bi < 0) continue;
        CanMonBusStats *st = &mon.bus[bi];
        for (unsigned n = 0; n < CANMON_MAX_FRAMES_PER_TICK; ++n) {
            Mc02CanFrame f;
            if (!Mc02Can_TakeRxBus(bus, &f)) break;
            st->consumed++;
            uint32_t rx32 = (uint32_t)f.rx_us;
            if ((int32_t)(rx32 - now_us) > 0) rx32 = now_us;
            const uint32_t age = now_us - rx32;
            st->last_id = f.id;
            st->last_age_us = age;
            if (age > st->max_age_us) st->max_age_us = age;
            uint8_t idx, dev; bool is_fb;
            (void)classify_feedback(role, bus, &f, &idx, &dev, &is_fb);
            if (is_fb) {
                st->feedback++;
                st->last_rx_us = rx32;
                st->last_dev = dev;
                if (dev != 0u) {
                    st->damiao_counts[dev]++;
                    st->damiao_mask = (uint8_t)(st->damiao_mask | (uint8_t)(1u << dev));
                } else if (idx < CANMON_ID_COUNT) {
                    st->id_counts[idx]++;
                    st->id_mask = (uint8_t)(st->id_mask | (uint8_t)(1u << idx));
                }
            } else {
                st->other++;
            }
        }
    }
}

const CanMonitorStats *CanMonitor_Get(void)
{
    return &mon;
}
