#include "cm_rc.h"
#include "cm_core.h"
#include <math.h>
#include <stdio.h>
#include <string.h>
static int fails = 0;
#define CHECK(c) do { if (!(c)) { printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #c); fails++; } } while (0)

static void make_frame(uint8_t f[25], const uint16_t raw[16], uint8_t flags)
{
    memset(f, 0, 25); f[0] = 0x0F; f[24] = 0x00;
    uint32_t bits = 0; unsigned count = 0, pos = 1;
    for (unsigned i = 0; i < 16; ++i) {
        bits |= (uint32_t)(raw[i] & 0x7FFu) << count;
        count += 11;
        while (count >= 8) { f[pos++] = (uint8_t)(bits & 0xFFu); bits >>= 8; count -= 8; }
    }
    if (count) f[pos] = (uint8_t)(bits & 0xFFu);
    f[23] = flags;
}
static void neutral_raw(uint16_t r[16])
{
    for (int i = 0; i < 16; ++i) r[i] = 1024;
    r[4] = 1896; /* A up, B up */
    r[5] = 1896; /* D up, C up */
}
static void feed_rc(CmRcState *rc, const uint16_t raw[16], uint8_t flags, uint32_t us)
{
    uint8_t f[25]; make_frame(f, raw, flags);
    CHECK(cm_rc_on_frame(rc, f, us));
    cm_rc_tick(rc, us);
}
int main(void)
{
    CmRcState rc; cm_rc_init(&rc, 0);
    uint16_t raw[16]; neutral_raw(raw);
    uint32_t us = 0;
    for (int i = 0; i < 16; ++i) { us += 10000; feed_rc(&rc, raw, 0, us); }
    CHECK(rc.online && rc.selected && rc.ready && rc.mode == 1 && rc.speed_scale == 1.0f && rc.leg == 0.0f);
    CHECK(rc.neutral && rc.forward == 0.0f && rc.left == 0.0f && rc.turn == 0.0f && rc.leg == 0.0f);
    /* C 中档切入产生一次确认；初始捕获不触发 */
    raw[5] = 1694; /* D up, C mid */
    bool edge_seen = false; int edges = 0;
    for (int i = 0; i < 10; ++i) { us += 10000; feed_rc(&rc, raw, 0, us); if (rc.confirm_edge) { edge_seen = true; edges++; } }
    CHECK(edge_seen && edges == 1 && rc.ready);
    /* B 换档：去抖后 ready 掉，要求回中后再 ready；模式更新 */
    raw[5] = 1896; /* C up */
    for (int i = 0; i < 10; ++i) { us += 10000; feed_rc(&rc, raw, 0, us); }
    raw[4] = 1694; /* A up, B mid => mode2 */
    for (int i = 0; i < 6; ++i) { us += 10000; feed_rc(&rc, raw, 0, us); }
    CHECK(rc.mode == 2 && !rc.ready);
    for (int i = 0; i < 8; ++i) { us += 10000; feed_rc(&rc, raw, 0, us); }
    CHECK(rc.ready && rc.mode == 2);
    /* D 上：右杆纵向不控制腿（云台预留） */
    raw[1] = 1024 + 360; /* RightY 上 */
    for (int i = 0; i < 8; ++i) { us += 10000; feed_rc(&rc, raw, 0, us); }
    CHECK(rc.leg == 0.0f && rc.leg_stick > 0.4f);
    /* D 下：右杆纵向控制蹬腿；D切换先释放ready需回中 */
    raw[5] = 554; /* D down, C up */
    for (int i = 0; i < 6; ++i) { us += 10000; feed_rc(&rc, raw, 0, us); }
    CHECK(!rc.ready && rc.leg > 0.4f);
    raw[1] = 1024; /* 回中 */
    for (int i = 0; i < 10; ++i) { us += 10000; feed_rc(&rc, raw, 0, us); }
    CHECK(rc.ready && rc.leg == 0.0f);
    raw[1] = 1024 - 360; /* RightY 下 = 收腿 */
    for (int i = 0; i < 8; ++i) { us += 10000; feed_rc(&rc, raw, 0, us); }
    CHECK(rc.leg < -0.4f && rc.turn == 0.0f); /* 右杆横向仍为转向轴，纵向不串 */
    raw[1] = 1024; raw[5] = 1896; /* 回中 & D up */
    for (int i = 0; i < 12; ++i) { us += 10000; feed_rc(&rc, raw, 0, us); }
    /* 直接测 SBUS 解码摇杆归一化与死区 */
    raw[2] = 1024 + 360; /* LeftY forward >0 */
    raw[0] = 1024 - 360; /* RightX turn <0 */
    raw[3] = 1024 + 30;  /* 死区内 left=0 */
    uint8_t f[25]; make_frame(f, raw, 0);
    CmRcFrame cf; CHECK(cm_rc_decode(f, &cf));
    CHECK(fabsf(cf.forward - 0.5f) < 0.01f && fabsf(cf.turn + 0.5f) < 0.01f && cf.left == 0.0f);
    /* A 下 => 遥控释放 */
    raw[4] = 554; /* A down, B up */
    us += 10000; feed_rc(&rc, raw, 0, us);
    CHECK(!rc.selected && !rc.ready);
    /* Failsafe 离线 */
    raw[4] = 1896;
    us += 10000; feed_rc(&rc, raw, 0, us);
    us += 10000; feed_rc(&rc, raw, 0, us);
    CHECK(rc.online);
    for (int i = 0; i < 6; ++i) { us += 10000; feed_rc(&rc, raw, 0, us); }
    us += 10000; feed_rc(&rc, raw, 0x08, us); /* failsafe */
    CHECK(!rc.online && !rc.selected);
    /* 超时 200ms */
    us += 10000; feed_rc(&rc, raw, 0, us); us += 10000; feed_rc(&rc, raw, 0, us);
    CHECK(rc.online);
    cm_rc_tick(&rc, us + 250000); CHECK(!rc.online && rc.timeouts > 0);

    /* 核心：遥控来源模式1轮速/转向（四麦轮），履带不参与 */
    CmCore c; cm_init(&c, 0); CmRcState rc2; cm_rc_init(&rc2, 0);
    neutral_raw(raw); us = 0;
    for (int i = 0; i < 16; ++i) {
        us += 10000; uint8_t fr[25]; make_frame(fr, raw, 0);
        cm_rc_on_frame(&rc2, fr, us); cm_rc_tick(&rc2, us); cm_rc_input(&c, &rc2, us); cm_tick(&c, us);
    }
    CHECK(c.mode == CM_MODE_RC && c.rc_selected && c.rc_armed && !c.leg_enable && !c.track_enable);
    CHECK(fabsf(c.wheel_rpm_cmd[0]) < 0.01f);
    raw[2] = 1024 + 360; /* forward */
    raw[0] = 1024 + 360; /* turn */
    us += 10000; uint8_t fr[25]; make_frame(fr, raw, 0);
    cm_rc_on_frame(&rc2, fr, us); cm_rc_tick(&rc2, us); cm_rc_input(&c, &rc2, us); cm_tick(&c, us);
    CHECK(c.wheel_rpm_cmd[0] > 8.0f && c.wheel_rpm_cmd[1] > 8.0f);
    CHECK(fabsf(c.wheel_rpm_cmd[0] - c.wheel_rpm_cmd[1]) > 0.5f); /* 转向由四麦轮合成 */
    /* 直行满杆基准：先中立解锁，再推左杆前满杆 */
    neutral_raw(raw); raw[0]=1024; cm_init(&c,0); cm_rc_init(&rc2,0); us=0;
    for (int i=0;i<16;++i){ us+=10000; uint8_t f2[25]; make_frame(f2,raw,0); cm_rc_on_frame(&rc2,f2,us); cm_rc_tick(&rc2,us); cm_rc_input(&c,&rc2,us); cm_tick(&c,us); }
    CHECK(c.rc_armed);
    raw[2]=1024+660;
    for (int i=0;i<3;++i){ us+=10000; uint8_t f2[25]; make_frame(f2,raw,0); cm_rc_on_frame(&rc2,f2,us); cm_rc_tick(&rc2,us); cm_rc_input(&c,&rc2,us); cm_tick(&c,us); }
    float straight_norm=0.0f; for (int i=0;i<4;++i) straight_norm+=c.wheel_rpm_cmd[i]*c.wheel_rpm_cmd[i];
    CHECK(straight_norm > 1.0f);
    /* 斜向(前+左)模长归一化：四轮命令矢量模长≈直行满杆，不放大√2 */
    raw[3]=1024+660;
    for (int i=0;i<3;++i){ us+=10000; uint8_t f2[25]; make_frame(f2,raw,0); cm_rc_on_frame(&rc2,f2,us); cm_rc_tick(&rc2,us); cm_rc_input(&c,&rc2,us); cm_tick(&c,us); }
    float diag_norm=0.0f; for (int i=0;i<4;++i) diag_norm+=c.wheel_rpm_cmd[i]*c.wheel_rpm_cmd[i];
    CHECK(fabsf(diag_norm - straight_norm) < 0.06f * straight_norm);
    /* 遥控失联 -> 支撑保持，不立即失能 */
    cm_rc_tick(&rc2, us + 250000); cm_rc_input(&c, &rc2, us + 250000); cm_tick(&c, us + 250000);
    CHECK(c.safe_hold && c.wheel_mode == CM_WHEEL_HOLD && c.mode == CM_MODE_RC);
    if (fails) { printf("FAILED %d\n", fails); return 1; }
    printf("ok sbus/rc host tests\n");
    return 0;
}
