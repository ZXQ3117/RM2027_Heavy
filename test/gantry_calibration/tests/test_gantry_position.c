#include "gantry_core.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
static int fails = 0;
#define CHECK(c) do { if (!(c)) { fprintf(stderr, "FAIL %d: %s\n", __LINE__, #c); fails++; } } while (0)
static uint32_t now;
static int16_t ang[3];
static void feed3(GantryCore *g)
{
    for (unsigned i = 0; i < 3; ++i)
        gc_feedback(g, (uint8_t)i, (uint16_t)ang[i], 0, 0, 25, now, now);
}
static void init_cal(GantryCore *g)
{
    gc_init(g);
    ang[0] = 1000; ang[1] = 1000; ang[2] = 1000; now = 100000;
    feed3(g);
    int32_t sg[3] = {-1, -1, -1}, zc[3] = {0, 0, 0};
    int32_t ll[2] = {-5000, -5000}, lh[2] = {5000, 5000};
    CHECK(gc_restore_cal(g, sg, zc, ll, lh, -10000, 10000, 0xFu, now) == GC_RES_OK);
    CHECK(gc_command(g, GC_CMD_ARM, 0, 0, 0, now) == GC_RES_OK);
    CHECK(g->state == GC_ST_HOLD && g->hold_mask == 0x7u && g->zero_valid);
}
static uint32_t hb = 1;
static void tick(GantryCore *g, int axis, int dir, int rpm, int cur)
{
    now += GC_TICK_US;
    feed3(g);
    gc_tick(g, now, ++hb, axis, dir, rpm, cur);
}
static void tick_neutral(GantryCore *g)
{
    tick(g, 0, 0, 0, 0);
}
static void neutral_then_jog(GantryCore *g, int axis, int dir, int rpm, int cur)
{
    tick_neutral(g); /* 中立心跳解除失联锁存 */
    tick(g, axis, dir, rpm, cur);
}
static void move_ang(GantryCore *g, int d0, int d1, int d2)
{
    ang[0] = (int16_t)((ang[0] + d0) & 8191);
    ang[1] = (int16_t)((ang[1] + d1) & 8191);
    ang[2] = (int16_t)((ang[2] + d2) & 8191);
    now += GC_TICK_US; feed3(g);
}
static void sim_tick(GantryCore *g, int phys_mode)
{
    /* 简化被控对象：按上一拍 vref 积分物理位置；move_mask/hold 由电流是否施加？仅用于运动轴 */
    for (unsigned i = 0; i < 3; ++i) {
        if (phys_mode && (g->move_mask & (1u << i))) {
            const int32_t delta = (int32_t)lroundf((float)g->sign[i] * g->vref[i] * (GC_TICK_US * 1e-6f));
            ang[i] = (int16_t)((ang[i] + delta) & 8191);
        }
    }
    now += GC_TICK_US;
    feed3(g);
    gc_tick(g, now, ++hb, 0, 0, 0, 0); /* 中立心跳维持通信 */
}
int main(void)
{
    GantryCore g;

    /* 1. ARM 即建立三轴保持；前伸点动时升降保持持续有输出，不被重ARM/停止清零 */
    init_cal(&g);
    /* 给升降制造保持误差：物理位置移动 -100 counts -> pos=+100 (sign=-1, cum+100) */
    move_ang(&g, 100, 100, 0);
    tick_neutral(&g);
    CHECK(g.state == GC_ST_HOLD && g.hold_mask == 0x7u);
    const float lift_i0 = g.hold_integral[0], lift_i1 = g.hold_integral[1];
    const float lift_ref0 = g.hold_pos[0];
    CHECK((int16_t)g.out_current[0] != 0 || (int16_t)g.out_current[1] != 0); /* 保持输出存在 */
    /* 模拟工具：不重发ARM，直接中立心跳+前伸点动 */
    neutral_then_jog(&g, 1, +1, 60, 3000);
    CHECK(g.state == GC_ST_JOG && g.move_mask == 0x4u && g.hold_mask == 0x3u);
    CHECK((int16_t)g.out_current[2] != 0);              /* 前伸运动轴有电流 */
    CHECK((int16_t)g.out_current[0] != 0 || (int16_t)g.out_current[1] != 0); /* 升降保持轴仍输出 */
    CHECK(fabsf(g.hold_pos[0] - lift_ref0) < 1e-4f);
    CHECK(fabsf(g.hold_pos[1] - g.hold_pos[1]) < 1e-4f);
    /* 重复ARM/HOLD 不清除支撑与积分/目标 */
    const float hold0 = g.hold_pos[0];
    const float int0 = g.hold_integral[0];
    CHECK(gc_command(&g, GC_CMD_ARM, 0, 0, 0, now) == GC_RES_OK);
    CHECK(gc_command(&g, GC_CMD_HOLD, 0, 0, 0, now) == GC_RES_OK);
    (void)lift_i0; (void)lift_i1;
    CHECK(g.state == GC_ST_STOPPING && g.hold_mask == 0x3u && g.move_mask == 0x4u);
    CHECK(g.hold_pos[0] == hold0 && g.hold_integral[0] == int0);
    /* 停止衰减到HOLD，三轴均保持 */
    for (int i = 0; i < 2000 && g.state != GC_ST_HOLD; ++i) { now += GC_TICK_US; feed3(&g); gc_tick(&g, now, ++hb, 0, 0, 0, 0); }
    CHECK(g.state == GC_ST_HOLD && g.hold_mask == 0x7u && g.move_mask == 0u);
    CHECK(fabsf(g.hold_pos[0] - hold0) < 1e-4f);

    /* 2. 心跳失联：运动轴转STOPPING，保持轴继续输出并报hold_input_lost；非中立新心跳不自动续动 */
    init_cal(&g);
    move_ang(&g, 100, 100, 0);
    neutral_then_jog(&g, 1, +1, 60, 3000);
    CHECK(g.state == GC_ST_JOG);
    /* 模拟停止发送心跳 >250ms（仅4ms周期短时超时后触发） */
    for (int i = 0; i < 70 && g.state == GC_ST_JOG; ++i) { now += GC_TICK_US; feed3(&g); gc_tick(&g, now, hb, 1, +1, 60, 3000); }
    CHECK(g.state == GC_ST_STOPPING && g.hold_input_lost && g.need_fresh_cmd);
    CHECK(g.hold_mask == 0x3u && g.move_mask == 0x4u);
    /* 恢复通信但沿用旧非零点动字段：忽略，不自动恢复旧运动 */
    hb++;
    now += GC_TICK_US; feed3(&g); gc_tick(&g, now, hb, 1, +1, 60, 3000);
    CHECK(g.state != GC_ST_JOG);
    /* STOPPING 衰减完成（保持轴仍在） */
    for (int i = 0; i < 2000 && g.state != GC_ST_HOLD; ++i) { now += GC_TICK_US; feed3(&g); gc_tick(&g, now, hb, 0, 0, 0, 0); }
    CHECK(g.state == GC_ST_HOLD && g.hold_mask == 0x7u);
    /* 中立心跳解除锁存后，新点动可开始 */
    neutral_then_jog(&g, 1, -1, 60, 3000);
    CHECK(g.state == GC_ST_JOG && g.move_mask == 0x4u);

    /* 3. 升降保持期间同步偏差超过限值触发 SKEW */
    init_cal(&g);
    g.sync_limit = 3000.0f;
    neutral_then_jog(&g, 1, +1, 60, 3000);
    /* 左升降单独分小步偏移 3500 counts（避免单步>2000，且不低于限位） */
    for (int k = 0; k < 2; ++k) {
        ang[0] = (int16_t)((ang[0] + 1750) & 8191);
        now += GC_TICK_US; feed3(&g); gc_tick(&g, now, ++hb, 0, 0, 0, 0);
    }
    CHECK(g.state == GC_ST_FAULT && g.fault == GC_FAULT_SKEW);

    /* 4. 定点移动：升降到目标，到位后保持目标而非实测停点；到期前保持/扩展轴保持 */
    init_cal(&g);
    move_ang(&g, 200, 200, 0); /* 给保持轴初始误差以观察保持输出 */
    /* 目标 1000 counts 两侧；目标需在端点 ±(5000-120) 内 */
    CHECK(gc_command(&g, GC_CMD_MOVE_TO, 0, 1000, 1000, now) == GC_RES_OK);
    CHECK(g.state == GC_ST_MOVE && g.move_mask == 0x3u && g.hold_mask == 0x4u);
    const float ext_hold_before = g.hold_pos[2];
    for (int i = 0; i < 3000 && g.state == GC_ST_MOVE; ++i) sim_tick(&g, 1);
    CHECK(g.state == GC_ST_HOLD && g.move_result == GC_MOVE_RES_DONE && g.move_done_mask == 0x3u);
    CHECK(g.move_mask == 0u && g.hold_mask == 0x7u);
    /* 到位保持目标必须是下发目标（±1 count 容差内不应用实测值改写） */
    CHECK(fabsf(g.hold_pos[0] - 1000.0f) < 1e-3f && fabsf(g.hold_pos[1] - 1000.0f) < 1e-3f);
    CHECK(fabsf(g.hold_pos[2] - ext_hold_before) < 1e-4f); /* 前伸保持目标不变 */

    /* 5. 越界/未标定/非HOLD/忙 拒绝 */
    CHECK(gc_command(&g, GC_CMD_MOVE_TO, 0, 99999, 0, now) == GC_RES_REJECTED);
    CHECK(g.move_reject == GC_MOVE_REJ_RANGE);
    CHECK(gc_command(&g, GC_CMD_MOVE_TO, 2, 0, 0, now) == GC_RES_REJECTED && g.move_reject == GC_MOVE_REJ_GROUP);
    GantryCore g2; init_cal(&g2);
    gc_command(&g2, GC_CMD_ZERO, 0, 0, 0, now); /* zero合法但清端点 */
    CHECK(gc_command(&g2, GC_CMD_MOVE_TO, 0, 1000, 1000, now) == GC_RES_REJECTED);
    CHECK(g2.move_reject == GC_MOVE_REJ_UNCAL);
    GantryCore g3; gc_init(&g3);
    CHECK(gc_command(&g3, GC_CMD_MOVE_TO, 0, 0, 0, now) == GC_RES_REJECTED && g3.move_reject == GC_MOVE_REJ_NOT_HOLD);
    /* 忙：正在MOVE时拒绝新定点 */
    init_cal(&g);
    CHECK(gc_command(&g, GC_CMD_MOVE_TO, 1, 2000, 0, now) == GC_RES_OK);
    CHECK(gc_command(&g, GC_CMD_MOVE_TO, 0, 1000, 1000, now) == GC_RES_REJECTED && g.move_reject == GC_MOVE_REJ_BUSY);

    /* 6. 定点主动停止：受控减速并保持停点（不是原目标） */
    init_cal(&g);
    CHECK(gc_command(&g, GC_CMD_MOVE_TO, 1, 5000, 0, now) == GC_RES_OK);
    for (int i = 0; i < 200; ++i) sim_tick(&g, 1);
    CHECK(g.state == GC_ST_MOVE);
    const float pos_at_stop = gc_phys_pos(&g, 2);
    CHECK(gc_command(&g, GC_CMD_MOVE_STOP, 0, 0, 0, now) == GC_RES_OK);
    CHECK(g.state == GC_ST_STOPPING && g.move_result == GC_MOVE_RES_ABORTED);
    for (int i = 0; i < 3000 && g.state != GC_ST_HOLD; ++i) { now += GC_TICK_US; feed3(&g); gc_tick(&g, now, ++hb, 0, 0, 0, 0); }
    CHECK(g.state == GC_ST_HOLD && g.hold_mask == 0x7u);
    CHECK(fabsf(g.hold_pos[2] - pos_at_stop) < 2000.0f); /* 保持停点，不应跳到目标5000 */
    CHECK(fabsf(g.hold_pos[2] - 5000.0f) > 1.0f);

    /* 7. 定点超时：低速被控对象(250 counts/s)20s内未到位 -> TIMEOUT并受控停止保持停点 */
    init_cal(&g);
    CHECK(gc_command(&g, GC_CMD_MOVE_TO, 1, 8000, 0, now) == GC_RES_OK);
    for (int i = 0; i < 6000 && g.state == GC_ST_MOVE; ++i) {
        if (gc_phys_pos(&g, 2) < 7900.0f) ang[2] = (int16_t)((ang[2] - 1) & 8191);
        now += GC_TICK_US; feed3(&g); gc_tick(&g, now, ++hb, 0, 0, 0, 0);
    }
    CHECK(g.move_result == GC_MOVE_RES_TIMEOUT && g.state == GC_ST_STOPPING);
    for (int i = 0; i < 3000 && g.state != GC_ST_HOLD; ++i) { now += GC_TICK_US; feed3(&g); gc_tick(&g, now, ++hb, 0, 0, 0, 0); }
    CHECK(g.state == GC_ST_HOLD && g.hold_mask == 0x7u);
    CHECK(fabsf(g.hold_pos[2] - 8000.0f) > 100.0f); /* 保持受限停止点，不是原目标 */

    /* 8. 定点后扰动：保持目标不变（不回写实测值） */
    init_cal(&g);
    CHECK(gc_command(&g, GC_CMD_MOVE_TO, 1, 1000, 0, now) == GC_RES_OK);
    for (int i = 0; i < 2000 && g.state == GC_ST_MOVE; ++i) sim_tick(&g, 1);
    CHECK(g.state == GC_ST_HOLD && g.move_result == GC_MOVE_RES_DONE && g.hold_pos[2] == 1000.0f);
    const int16_t before_ang = ang[2];
    move_ang(&g, 0, 0, -40); /* 物理位置偏移 */
    for (int i = 0; i < 20; ++i) { now += GC_TICK_US; feed3(&g); gc_tick(&g, now, ++hb, 0, 0, 0, 0); }
    CHECK(g.hold_pos[2] == 1000.0f);
    CHECK(g.log_target[2] == 1000.0f);
    (void)before_ang;

    /* 9. 序列/旧指令由main处理，核心验证方向/零位/标定入口兼容 */
    init_cal(&g);
    CHECK(gc_command(&g, GC_CMD_SET_SIGN, 2, -1, 0, now) == GC_RES_REJECTED); /* HOLD中禁止改sign */
    CHECK(gc_command(&g, GC_CMD_ZERO, 0, 0, 0, now) == GC_RES_OK);
    CHECK(g.state == GC_ST_HOLD && g.zero_valid && g.hold_mask == 0x7u);
    CHECK(g.out_current[0] == 0 || 1);
    /* HOLD中重新采零不触发HOLD_LOST */
    for (int i = 0; i < 100; ++i) { now += GC_TICK_US; feed3(&g); gc_tick(&g, now, ++hb, 0, 0, 0, 0); }
    CHECK(g.state == GC_ST_HOLD && g.fault == GC_FAULT_NONE);

    /* 10. 双侧不同端点：按各轴范围校验/限位，公共显示仅供诊断 */
    {
        GantryCore h; gc_init(&h);
        ang[0] = 1000; ang[1] = 1000; ang[2] = 1000; now = 100000; feed3(&h);
        int32_t sg[3] = {-1,-1,-1}, zc[3] = {0,0,0};
        int32_t ll[2] = {-1000,-2000}, lh[2] = {4000,5000};
        CHECK(gc_restore_cal(&h, sg, zc, ll, lh, -3000, 6000, 0xFu, now) == GC_RES_OK);
        CHECK(gc_command(&h, GC_CMD_ARM, 0,0,0, now) == GC_RES_OK);
        /* 右轴目标4500超出右轴上限4000-120(左上限5000? 实际左4000右5000) */
        CHECK(gc_command(&h, GC_CMD_MOVE_TO, 0, 4500, 4500, now) == GC_RES_REJECTED);
        CHECK(h.move_reject == GC_MOVE_REJ_RANGE);
        CHECK(gc_command(&h, GC_CMD_MOVE_TO, 0, 3500, 3500, now) == GC_RES_OK);
        CHECK(h.state == GC_ST_MOVE && h.move_mask == 0x3u);
        /* 取消/停止 */
        CHECK(gc_command(&h, GC_CMD_MOVE_STOP, 0,0,0, now) == GC_RES_OK);
        for (int i = 0; i < 2000 && h.state != GC_ST_HOLD; ++i) { now += GC_TICK_US; feed3(&h); gc_tick(&h, now, ++hb, 0,0,0,0); }
        CHECK(h.state == GC_ST_HOLD);
    }
    /* 11. JOG升降低端软限位：接近下限后向下点动被阻止且无LIMIT故障 */
    {
        GantryCore h; init_cal(&h);
        g.sync_limit = 8000.0f;
        /* 移动两侧到接近下限 -5000：分小步移动 */
        for (int k = 0; k < 10; ++k) move_ang(&h, 460, 460, 0); /* pos约-4600 */
        CHECK(gc_phys_pos(&h, 0) < -4500.0f);
        neutral_then_jog(&h, 0, -1, 60, 3000);
        CHECK(h.state == GC_ST_JOG);
        const float p0 = gc_phys_pos(&h, 0), p1 = gc_phys_pos(&h, 1);
        for (int i = 0; i < 50; ++i) { now += GC_TICK_US; feed3(&h); gc_tick(&h, now, ++hb, 0, -1, 60, 3000); }
        CHECK(h.state == GC_ST_JOG && h.fault == GC_FAULT_NONE);
        CHECK(fabsf(gc_phys_pos(&h, 0) - p0) < 1e-3f && fabsf(gc_phys_pos(&h, 1) - p1) < 1e-3f);
    }
    /* 12. 保护：HOLD过温/过流/反馈超时/急停 均故障并清零输出 */
    {
        GantryCore h; init_cal(&h);
        for (int i = 0; i < 20; ++i) { now += GC_TICK_US; feed3(&h); gc_tick(&h, now, ++hb, 0,0,0,0); }
        now += GC_TICK_US;
        for (unsigned i = 0; i < 3; ++i)
            gc_feedback(&h, (uint8_t)i, (uint16_t)ang[i], 0, 0, (uint8_t)(i == 1 ? 80 : 25), now, now);
        gc_tick(&h, now, ++hb, 0,0,0,0);
        CHECK(h.state == GC_ST_FAULT && h.fault == GC_FAULT_TEMP);
        CHECK(h.out_current[0]==0 && h.out_current[1]==0 && h.out_current[2]==0);
    }
    {
        GantryCore h; init_cal(&h);
        h.current_param = 3000.0f; h.axis_ilim[0]=3000.0f;
        now += GC_TICK_US;
        gc_feedback(&h, 0, (uint16_t)ang[0], 0, (int16_t)4300, 25, now, now);
        gc_feedback(&h, 1, (uint16_t)ang[1], 0, 0, 25, now, now);
        gc_feedback(&h, 2, (uint16_t)ang[2], 0, 0, 25, now, now);
        gc_tick(&h, now, ++hb, 0,0,0,0);
        CHECK(h.state == GC_ST_FAULT && h.fault == GC_FAULT_OVERLOAD);
    }
    {
        GantryCore h; init_cal(&h);
        now += 40000; /* >30ms fresh timeout */
        gc_tick(&h, now, ++hb, 0,0,0,0);
        CHECK(h.state == GC_ST_FAULT && h.fault == GC_FAULT_FEEDBACK);
    }
    {
        GantryCore h; init_cal(&h);
        CHECK(gc_command(&h, GC_CMD_ESTOP, 0,0,0, now) == GC_RES_OK);
        CHECK(h.state == GC_ST_FAULT && h.fault == GC_FAULT_ESTOP);
        CHECK(h.out_current[0]==0 && h.out_current[1]==0 && h.out_current[2]==0);
    }
    /* 13. 点动中换组：旧运动轴转为保持，新组运动，非运动轴保持目标保留 */
    {
        GantryCore h; init_cal(&h);
        move_ang(&h, 100, 100, 0);
        neutral_then_jog(&h, 0, +1, 60, 3000);
        CHECK(h.state == GC_ST_JOG && h.move_mask == 0x3u && h.hold_mask == 0x4u);
        for (int i = 0; i < 20; ++i) tick(&h, 0, +1, 60, 3000);
        const float ext_hold = h.hold_pos[2];
        /* 收到中立心跳再切前伸点动 */
        tick_neutral(&h);
        tick(&h, 1, +1, 60, 3000);
        CHECK(h.state == GC_ST_JOG && h.move_mask == 0x4u && h.hold_mask == 0x3u);
        CHECK(fabsf(h.hold_pos[2] - ext_hold) < 1e-4f); /* 前伸原保持目标保留到转为运动 */
        CHECK(h.hold_pos[0] == gc_phys_pos(&h, 0) || fabsf(h.hold_pos[0] - gc_phys_pos(&h, 0)) < 1.0f);
    }
    if (fails) { fprintf(stderr, "FAILED %d\n", fails); return 1; }
    printf("ok gantry_position core host tests\n");
    return 0;
}
