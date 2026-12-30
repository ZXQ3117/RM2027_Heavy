#include "gantry_core.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#define CHECK(c) do { if (!(c)) { fprintf(stderr, "FAIL %d: %s\n", __LINE__, #c); exit(1); } } while (0)
static uint32_t now;
static int16_t ang[3];
/* real helper */
static void feed(GantryCore *g, unsigned axis, uint32_t t, int16_t rpm, uint8_t temp)
{
    gc_feedback(g, (uint8_t)axis, (uint16_t)ang[axis], rpm, 0, temp, t, t);
}
static void feed3(GantryCore *g, uint32_t t)
{
    for (unsigned i = 0; i < 3; ++i) feed(g, i, t, 0, 25);
}
static void init_fresh(GantryCore *g)
{
    gc_init(g);
    for (unsigned i = 0; i < 3; ++i) ang[i] = (int16_t)(1000 + i * 100);
    now = 100000;
    feed3(g, now);
}
static uint32_t cmd(GantryCore *g, uint32_t c, int32_t a0, int32_t a1)
{
    return gc_command(g, c, a0, a1, 0, now);
}
static void move_angles(GantryCore *g, int d0, int d1, int d2)
{
    ang[0] = (int16_t)((ang[0] + d0) & 8191);
    ang[1] = (int16_t)((ang[1] + d1) & 8191);
    ang[2] = (int16_t)((ang[2] + d2) & 8191);
    now += 4000;
    feed3(g, now);
}
int main(void)
{
    /* 1. 8192 wrap and reverse */
    {
        GantryCore g; gc_init(&g); ang[0] = 8000; now = 1000;
        feed(&g, 0, now, 0, 25);
        ang[0] = 8191; now += 1000; feed(&g, 0, now, 0, 25);
        ang[0] = 10; now += 1000; feed(&g, 0, now, 0, 25);
        CHECK(g.cum_counts[0] == 202);
        ang[0] = 8191; now += 1000; feed(&g, 0, now, 0, 25);
        CHECK(g.cum_counts[0] == 191);
    }
    /* 2. zero capture, endpoints, limits */
    {
        GantryCore g; init_fresh(&g);
        CHECK(cmd(&g, GC_CMD_ARM, 0, 0) == GC_RES_OK);
        CHECK(cmd(&g, GC_CMD_ZERO, 0, 0) == GC_RES_OK && g.zero_valid);
        CHECK(g.zero_counts[0] == 0);
        /* positions: L+500 R+450, extend +300 */
        move_angles(&g, 500, 450, 300);
        CHECK(cmd(&g, GC_CMD_RECORD_ENDPOINT, GC_EP_LIFT_LOW, 0) == GC_RES_OK);
        CHECK(cmd(&g, GC_CMD_RECORD_ENDPOINT, GC_EP_EXT_LOW, 0) == GC_RES_OK);
        CHECK(g.lift_low[0] == 500 && g.lift_low[1] == 450 && g.ext_low == 300);
        move_angles(&g, 1000, 950, 700);
        CHECK(cmd(&g, GC_CMD_RECORD_ENDPOINT, GC_EP_LIFT_HIGH, 0) == GC_RES_OK);
        CHECK(cmd(&g, GC_CMD_RECORD_ENDPOINT, GC_EP_EXT_HIGH, 0) == GC_RES_OK);
        CHECK(g.lift_high[0] == 1500 && g.lift_high[1] == 1400);
        CHECK((g.limit_mask & 1u) && g.lift_common_min == 500 && g.lift_common_max == 1400);
        CHECK((g.limit_mask & 2u) && g.ext_min == 300 && g.ext_max == 1000);
        /* high endpoint limit blocks upward jog */
        CHECK(cmd(&g, GC_CMD_SET_PARAM, GC_PARAM_SYNC_LIMIT, 2000) == GC_RES_OK);
        CHECK(gc_command(&g, GC_CMD_NONE, 0, 0, 0, now) == GC_RES_REJECTED);
        uint32_t hb = 1;
        gc_tick(&g, now, hb, 0, +1, 10, 500);
        CHECK(g.state == GC_ST_JOG);
        for (int i = 0; i < 20; ++i) {
            now += 4000; feed3(&g, now);
            gc_tick(&g, now, hb, 0, +1, 10, 500);
        }
        CHECK(g.state == GC_ST_JOG);
        CHECK(fabsf(g.vref[0]) < 1e-3f && fabsf(g.vref[1]) < 1e-3f);
        cmd(&g, GC_CMD_DISARM, 0, 0);
        CHECK(g.state == GC_ST_DISABLED);
    }
    /* 3. feedback gap invalidates zero/endpoints */
    {
        GantryCore g; init_fresh(&g);
        CHECK(cmd(&g, GC_CMD_ZERO, 0, 0) == GC_RES_OK && g.zero_valid);
        now += 100000; /* >80ms 无反馈 */
        gc_tick(&g, now, 0, 0, 0, 0, 0);
        CHECK(!g.zero_valid && g.endpoint_mask == 0 && g.limit_mask == 0);
    }
    /* 4. sign change invalidates zero; wrong-direction protection during jog */
    {
        GantryCore g; init_fresh(&g);
        CHECK(cmd(&g, GC_CMD_ZERO, 0, 0) == GC_RES_OK);
        CHECK(cmd(&g, GC_CMD_SET_SIGN, 0, -1) == GC_RES_OK);
        CHECK(!g.zero_valid && g.sign[0] == -1);
        gc_init(&g); init_fresh(&g);
        CHECK(cmd(&g, GC_CMD_ARM, 0, 0) == GC_RES_OK);
        CHECK(cmd(&g, GC_CMD_SET_PARAM, GC_PARAM_SYNC_LIMIT, 5000) == GC_RES_OK);
        uint32_t hb = 1; now += 4000; feed3(&g, now);
        gc_tick(&g, now, hb, 1, +1, 10, 500);
        CHECK(g.state == GC_ST_JOG);
        /* feed opposite motion for >300+200ms: extend axis2 decreasing */
        for (int i = 0; i < 200 && g.state == GC_ST_JOG; ++i) {
            ang[2] = (int16_t)((ang[2] - 8) & 8191);
            now += 4000; feed3(&g, now);
            gc_tick(&g, now, ++hb, 1, +1, 10, 500);
        }
        CHECK(g.state == GC_ST_FAULT && g.fault == GC_FAULT_DIRECTION);
    }
    /* 5. jog heartbeat timeout -> STOPPING -> HOLD; ESTOP immediate */
    {
        GantryCore g; init_fresh(&g);
        CHECK(cmd(&g, GC_CMD_ARM, 0, 0) == GC_RES_OK);
        uint32_t hb = 1; now += 4000; feed3(&g, now);
        gc_tick(&g, now, hb, 1, +1, 10, 500);
        CHECK(g.state == GC_ST_JOG);
        for (int i = 0; i < 15; ++i) {
            ang[2] = (int16_t)((ang[2] + 3) & 8191);
            now += 4000; feed3(&g, now);
            gc_tick(&g, now, hb, 1, +1, 10, 500);
        }
        CHECK(g.vref[2] > 100.0f);
        /* 心跳停止 */
        for (int i = 0; i < 100 && g.state != GC_ST_HOLD; ++i) {
            now += 4000; feed3(&g, now);
            gc_tick(&g, now, hb, 1, +1, 10, 500);
            if (g.state == GC_ST_STOPPING && fabsf(g.vref[2]) < 10.0f) {
                now += 4000; feed3(&g, now);
                gc_tick(&g, now, hb, 1, +1, 10, 500);
            }
        }
        CHECK(g.state == GC_ST_HOLD);
        gc_command(&g, GC_CMD_ESTOP, 0, 0, 0, now);
        CHECK(g.state == GC_ST_FAULT && g.fault == GC_FAULT_ESTOP);
        CHECK(g.out_current[0] == 0 && g.out_current[1] == 0 && g.out_current[2] == 0 && g.out_current[3] == 0);
    }
    /* 6. lift skew protection */
    {
        GantryCore g; init_fresh(&g);
        CHECK(cmd(&g, GC_CMD_ARM, 0, 0) == GC_RES_OK);
        CHECK(cmd(&g, GC_CMD_SET_PARAM, GC_PARAM_SYNC_LIMIT, 200) == GC_RES_OK);
        uint32_t hb = 1; now += 4000; feed3(&g, now);
        gc_tick(&g, now, hb, 0, +1, 10, 500);
        CHECK(g.state == GC_ST_JOG);
        for (int i = 0; i < 80 && g.state == GC_ST_JOG; ++i) {
            ang[0] = (int16_t)((ang[0] + 6) & 8191); /* 仅左侧前进 */
            now += 4000; feed3(&g, now);
            gc_tick(&g, now, ++hb, 0, +1, 10, 500);
        }
        CHECK(g.state == GC_ST_FAULT && g.fault == GC_FAULT_SKEW);
        CHECK(g.out_current[0] == 0 && g.out_current[1] == 0);
    }
    /* 7. temp and overload faults（TASK-025：79°C不报过温，80°C故障；JOG与HOLD均覆盖，三轴） */
    {
        /* JOG: 三轴79可运行，任一轴80 -> TEMP fault */
        GantryCore g; init_fresh(&g);
        CHECK(cmd(&g, GC_CMD_ARM, 0, 0) == GC_RES_OK);
        uint32_t hb = 1; now += 4000;
        for (unsigned i = 0; i < 3; ++i) feed(&g, i, now, 0, 79);
        gc_tick(&g, now, hb, 1, +1, 10, 500);
        CHECK(g.state == GC_ST_JOG);
        now += 4000;
        for (unsigned i = 0; i < 3; ++i) feed(&g, i, now, 0, 79);
        gc_tick(&g, now, ++hb, 1, +1, 10, 500);
        CHECK(g.state == GC_ST_JOG && g.fault == GC_FAULT_NONE);
        now += 4000;
        feed(&g, 0, now, 0, 79); feed(&g, 1, now, 0, 79); feed(&g, 2, now, 0, 80);
        gc_tick(&g, now, ++hb, 1, +1, 10, 500);
        CHECK(g.state == GC_ST_FAULT && g.fault == GC_FAULT_TEMP && g.fault_detail == 2);
        CHECK(g.out_current[0] == 0 && g.out_current[1] == 0 && g.out_current[2] == 0);
        CHECK(cmd(&g, GC_CMD_RESET_FAULT, 0, 0) == GC_RES_OK && g.state == GC_ST_DISABLED);
    }
    {
        /* HOLD: 三轴79保持不故障；任一轴80 -> TEMP fault */
        GantryCore g; init_fresh(&g);
        CHECK(cmd(&g, GC_CMD_ARM, 0, 0) == GC_RES_OK);
        CHECK(cmd(&g, GC_CMD_HOLD, 0, 0) == GC_RES_OK && g.state == GC_ST_HOLD);
        now += 4000;
        for (unsigned i = 0; i < 3; ++i) feed(&g, i, now, 0, 79);
        gc_tick(&g, now, 0, 0, 0, 0, 0);
        CHECK(g.state == GC_ST_HOLD && g.fault == GC_FAULT_NONE);
        now += 4000;
        feed(&g, 0, now, 0, 80); feed(&g, 1, now, 0, 79); feed(&g, 2, now, 0, 79);
        gc_tick(&g, now, 0, 0, 0, 0, 0);
        CHECK(g.state == GC_ST_FAULT && g.fault == GC_FAULT_TEMP && g.fault_detail == 0);
        CHECK(g.out_current[0] == 0 && g.out_current[1] == 0 && g.out_current[2] == 0);
        CHECK(cmd(&g, GC_CMD_RESET_FAULT, 0, 0) == GC_RES_OK && g.state == GC_ST_DISABLED);
    }
    {
        /* 过载保护保留 */
        GantryCore g; init_fresh(&g);
        CHECK(cmd(&g, GC_CMD_ARM, 0, 0) == GC_RES_OK);
        uint32_t hb = 1; now += 4000;
        for (unsigned i = 0; i < 3; ++i) feed(&g, i, now, 0, 79);
        gc_tick(&g, now, hb, 1, +1, 10, 500);
        CHECK(g.state == GC_ST_JOG);
        now += 4000;
        gc_feedback(&g, 2, (uint16_t)ang[2], 0, (int16_t)2000, 79, now, now);
        feed(&g, 0, now, 0, 79); feed(&g, 1, now, 0, 79);
        gc_tick(&g, now, ++hb, 1, +1, 10, 500);
        CHECK(g.state == GC_ST_FAULT && g.fault == GC_FAULT_OVERLOAD);
    }
    /* 8. 端点前刹车包络：接近前伸端时目标速度被剩余距离限制，参考被夹紧在工作区内 */
    {
        GantryCore g; init_fresh(&g);
        CHECK(cmd(&g, GC_CMD_ZERO, 0, 0) == GC_RES_OK);
        for (int k = 0; k < 10; ++k) move_angles(&g, 0, 0, 500);
        CHECK(cmd(&g, GC_CMD_RECORD_ENDPOINT, GC_EP_EXT_HIGH, 0) == GC_RES_OK);
        for (int k = 0; k < 6; ++k) move_angles(&g, 0, 0, -500); /* 当前 pos=2000，距上端3000 */
        CHECK(cmd(&g, GC_CMD_ARM, 0, 0) == GC_RES_OK);
        CHECK(cmd(&g, GC_CMD_SET_PARAM, GC_PARAM_CURRENT, 6000) == GC_RES_OK);
        uint32_t hb = 1; now += 4000; feed3(&g, now);
        gc_tick(&g, now, hb, 1, +1, 100, 6000);
        CHECK(g.state == GC_ST_JOG);
        for (int i = 0; i < 120 && g.state == GC_ST_JOG; ++i) {
            now += 4000; feed3(&g, now);
            gc_tick(&g, now, ++hb, 1, +1, 100, 6000);
        }
        CHECK(g.state == GC_ST_JOG);
        CHECK(fabsf(g.vref[2]) > 1000.0f && fabsf(g.vref[2]) < 7000.0f);
        CHECK(g.ref[2] <= 4880.0f + 1e-3f);
    }
    /* 9. 标定恢复接口：跨复位后以当前累计计数重建零位（忽略旧zero_counts），保留相对端点 */
    {
        GantryCore g; init_fresh(&g);
        move_angles(&g, 500, 450, 300); /* 新参考段已有累计计数，模拟复位后当前位置 */
        const int32_t c0 = g.cum_counts[0], c1 = g.cum_counts[1], c2 = g.cum_counts[2];
        CHECK(c0 == 500 && c1 == 450 && c2 == 300);
        int32_t sg[3] = {1, 1, -1}, zc[3] = {0, 0, 374747}; /* 旧segment零位不应直接载入 */
        int32_t ll[2] = {0, 0}, lh[2] = {0, 0};
        CHECK(gc_restore_cal(&g, sg, zc, ll, lh, 11868, 375448, 0xCu, now) == GC_RES_OK);
        CHECK(g.zero_valid && g.sign[2] == -1 && (g.limit_mask & 2u));
        CHECK(g.zero_counts[0] == c0 && g.zero_counts[1] == c1 && g.zero_counts[2] == c2);
        CHECK(gc_phys_pos(&g, 0) == 0.0f && gc_phys_pos(&g, 1) == 0.0f && gc_phys_pos(&g, 2) == 0.0f);
        CHECK(g.ext_min == 11868 && g.ext_max == 375448);
        /* 恢复要求三轴反馈新鲜连续 */
        GantryCore g2; init_fresh(&g2);
        now += 31000; /* 超时>30ms */
        CHECK(gc_restore_cal(&g2, sg, zc, ll, lh, 11868, 375448, 0xCu, now) == GC_RES_REJECTED);
        now -= 31000;
        GantryCore g3; gc_init(&g3); /* 无反馈 */
        CHECK(gc_restore_cal(&g3, sg, zc, ll, lh, 11868, 375448, 0xCu, now) == GC_RES_REJECTED);
    }
    /* 10. 标定坐标一致性：sign=-1 且恢复零位后，收回命令输出正向原始电流并降低物理位置 */
    {
        GantryCore g; init_fresh(&g);
        int32_t sg[3] = {1, 1, -1}, zc[3] = {0, 0, 372228};
        int32_t ll[2] = {0, 0}, lh[2] = {0, 0};
        CHECK(gc_restore_cal(&g, sg, zc, ll, lh, -1000, 5000, 0xCu, now) == GC_RES_OK);
        CHECK(gc_phys_pos(&g, 2) == 0.0f);
        CHECK(cmd(&g, GC_CMD_ARM, 0, 0) == GC_RES_OK);
        uint32_t hb = 1; now += 4000; feed3(&g, now);
        gc_tick(&g, now, hb, 1, -1, 25, 3000);
        CHECK(g.state == GC_ST_JOG);
        for (int i = 0; i < 5; ++i) { now += 4000; feed3(&g, now); gc_tick(&g, now, ++hb, 1, -1, 25, 3000); }
        CHECK((int16_t)g.out_current[2] > 0);
        CHECK(g.ref[2] < 0.0f);
    }
    /* 10a. HOLD中重新ZERO同步保持参考，不得误报HOLD_LOST；HOLD中禁止改sign */
    {
        GantryCore g; init_fresh(&g);
        CHECK(cmd(&g, GC_CMD_ARM, 0, 0) == GC_RES_OK);
        CHECK(cmd(&g, GC_CMD_HOLD, 0, 0) == GC_RES_OK);
        move_angles(&g, 500, 500, 300);
        CHECK(cmd(&g, GC_CMD_ZERO, 0, 0) == GC_RES_OK && g.zero_valid);
        CHECK(gc_phys_pos(&g, 0) == 0.0f && gc_phys_pos(&g, 1) == 0.0f && gc_phys_pos(&g, 2) == 0.0f);
        CHECK(g.hold_pos[0] == 0.0f && g.hold_pos[1] == 0.0f && g.hold_pos[2] == 0.0f);
        for (int i = 0; i < 100; ++i) {
            now += 4000; feed3(&g, now);
            gc_tick(&g, now, 0, 0, 0, 0, 0);
        }
        CHECK(g.state == GC_ST_HOLD && g.fault == GC_FAULT_NONE);
        CHECK(cmd(&g, GC_CMD_SET_SIGN, 0, -1) == GC_RES_REJECTED);
    }
    /* 10b. HOLD统一保护：直接ARM->HOLD使用current_param限流；高电流/过温/反馈/心跳标志 */
    {
        GantryCore g; init_fresh(&g);
        CHECK(cmd(&g, GC_CMD_SET_PARAM, GC_PARAM_CURRENT, 3000) == GC_RES_OK);
        CHECK(cmd(&g, GC_CMD_ARM, 0, 0) == GC_RES_OK);
        CHECK(cmd(&g, GC_CMD_HOLD, 0, 0) == GC_RES_OK && g.state == GC_ST_HOLD);
        CHECK(g.active_ilim == 3000.0f);
        uint32_t hb = 1;
        now += 4000;
        /* 2000raw<current_param+1200，HOLD不得误报过载 */
        gc_feedback(&g, 0, (uint16_t)ang[0], 0, (int16_t)2000, 25, now, now);
        gc_feedback(&g, 1, (uint16_t)ang[1], 0, 0, 25, now, now);
        gc_feedback(&g, 2, (uint16_t)ang[2], 0, 0, 25, now, now);
        gc_tick(&g, now, hb, 0, 0, 0, 0);
        CHECK(g.state == GC_ST_HOLD && g.fault == GC_FAULT_NONE);
        /* 新心跳后停止心跳>250ms：仍保持但置位hold_input_lost */
        now += 4000;
        for (unsigned i = 0; i < 3; ++i) gc_feedback(&g, (uint8_t)i, (uint16_t)ang[i], 0, 0, 25, now, now);
        gc_tick(&g, now, ++hb, 0, 0, 0, 0);
        CHECK(!g.hold_input_lost);
        for (int i = 0; i < 75; ++i) {
            now += 4000;
            feed3(&g, now);
            gc_tick(&g, now, hb, 0, 0, 0, 0);
        }
        CHECK(g.state == GC_ST_HOLD && g.hold_input_lost);
        /* HOLD中持续反馈超温仍触发TEMP并清零输出 */
        gc_feedback(&g, 1, (uint16_t)ang[1], 0, 0, 80, now, now);
        gc_tick(&g, ++now, hb, 0, 0, 0, 0);
        CHECK(g.state == GC_ST_FAULT && g.fault == GC_FAULT_TEMP && g.fault_detail == 1);
        CHECK(g.out_current[0] == 0 && g.out_current[1] == 0 && g.out_current[2] == 0);
    }
    {
        /* HOLD过流保护：>current_param+1200 立即故障 */
        GantryCore g; init_fresh(&g);
        CHECK(cmd(&g, GC_CMD_ARM, 0, 0) == GC_RES_OK);
        CHECK(cmd(&g, GC_CMD_HOLD, 0, 0) == GC_RES_OK);
        now += 4000;
        gc_feedback(&g, 2, (uint16_t)ang[2], 0, (int16_t)4300, 25, now, now);
        gc_feedback(&g, 0, (uint16_t)ang[0], 0, 0, 25, now, now);
        gc_feedback(&g, 1, (uint16_t)ang[1], 0, 0, 25, now, now);
        gc_tick(&g, now, 1, 0, 0, 0, 0);
        CHECK(g.state == GC_ST_FAULT && g.fault == GC_FAULT_OVERLOAD && g.fault_detail == 2);
    }
    {
        /* HOLD反馈超时故障 */
        GantryCore g; init_fresh(&g);
        CHECK(cmd(&g, GC_CMD_ARM, 0, 0) == GC_RES_OK);
        CHECK(cmd(&g, GC_CMD_HOLD, 0, 0) == GC_RES_OK);
        now += 40000; /* >30ms无新反馈 */
        gc_tick(&g, now, 1, 0, 0, 0, 0);
        CHECK(g.state == GC_ST_FAULT && g.fault == GC_FAULT_FEEDBACK);
    }
    /* 11. 高速反馈不被低速限幅截断 */
    {
        GantryCore g; gc_init(&g); ang[2] = 0; now = 1000;
        feed(&g, 2, now, 0, 25);
        for (int i = 0; i < 20; ++i) {
            ang[2] = (int16_t)((ang[2] + 60) & 8191); /* 60 counts/ms = 60000 counts/s */
            now += 1000; feed(&g, 2, now, 0, 25);
        }
        CHECK(fabsf(g.v_phys[2]) > 40000.0f);
    }
    /* 12. 堵转无法推进时自动转入 STOPPING 而非温度/过载故障 */
    {
        GantryCore g; init_fresh(&g);
        CHECK(cmd(&g, GC_CMD_ARM, 0, 0) == GC_RES_OK);
        CHECK(cmd(&g, GC_CMD_SET_PARAM, GC_PARAM_CURRENT, 3000) == GC_RES_OK);
        uint32_t hb = 1; now += 4000; feed3(&g, now);
        gc_tick(&g, now, hb, 1, +1, 200, 3000);
        CHECK(g.state == GC_ST_JOG);
        for (int i = 0; i < 800 && g.state == GC_ST_JOG; ++i) {
            now += 4000; feed3(&g, now); /* 实际位置不动 */
            gc_tick(&g, now, ++hb, 1, +1, 200, 3000);
        }
        CHECK(g.state == GC_ST_STOPPING || g.state == GC_ST_HOLD);
        CHECK(g.fault == GC_FAULT_NONE);
        /* 持续心跳不应越过堵转锁存重新启动 */
        for (int i = 0; i < 50; ++i) {
            now += 4000; feed3(&g, now);
            gc_tick(&g, now, ++hb, 1, +1, 200, 3000);
            CHECK(g.state == GC_ST_STOPPING || g.state == GC_ST_HOLD);
        }
    }
    /* 13. 升降左右端点不同：按各轴自身端点限位，不应因另一轴超过公共端点而误报LIMIT */
    {
        GantryCore g; init_fresh(&g);
        int32_t sg[3] = {-1, -1, -1}, zc[3] = {0, 0, 0};
        int32_t ll[2] = {-2000, -2500}, lh[2] = {3000, 2800};
        CHECK(gc_restore_cal(&g, sg, zc, ll, lh, -2, 116233, 0xFu, now) == GC_RES_OK);
        CHECK((g.limit_mask & 1u) && (g.limit_mask & 2u));
        CHECK(g.lift_common_min == -2000 && g.lift_common_max == 2800);
        /* 左-1000、右-2200：右侧低于公共下限-2000但仍在自身下限-2500之上 */
        g.cum_counts[0] = 1000; g.cum_counts[1] = 2200;
        now += 4000; feed3(&g, now);
        CHECK(gc_phys_pos(&g, 0) == -1000.0f && gc_phys_pos(&g, 1) == -2200.0f);
        CHECK(cmd(&g, GC_CMD_ARM, 0, 0) == GC_RES_OK);
        CHECK(cmd(&g, GC_CMD_SET_PARAM, GC_PARAM_SYNC_LIMIT, 100000) == GC_RES_OK);
        uint32_t hb = 1;
        now += 4000; feed3(&g, now);
        gc_tick(&g, now, hb, 0, -1, 25, 1500);
        CHECK(g.state == GC_ST_JOG);
        for (int i = 0; i < 20 && g.state == GC_ST_JOG; ++i) {
            now += 4000; feed3(&g, now);
            gc_tick(&g, now, ++hb, 0, -1, 25, 1500);
        }
        CHECK(g.state == GC_ST_JOG && g.fault == GC_FAULT_NONE);
        /* 单步越过右侧自身下端+margin后应触发LIMIT */
        g.cum_counts[1] = 4200; /* pos=-4200 < -2500-1500 */
        now += 4000; feed3(&g, now);
        gc_tick(&g, now, ++hb, 0, -1, 25, 1500);
        CHECK(g.state == GC_ST_FAULT && g.fault == GC_FAULT_LIMIT && g.fault_detail == 1);
    }
    printf("ok gantry core host tests\n");
    return 0;
}
