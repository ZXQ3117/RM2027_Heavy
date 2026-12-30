/* TASK-030 MC02 单板 CAN2 拨盘 DM4310 ID5 独立测试
 * dial_ro: 仅 CAN2 ID5 只读寄存器查询/被动状态；禁止任何控制帧。
 * dial_jog: 额外允许 CAN2 ID5 使能/位置MIT单次点动/失能；上电不动作，单次触发。 */
#include "main.h"
#include "fdcan.h"
#include "gpio.h"
#include "Board/Mc02CanBus.h"
#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#define DIAL_DEV 5u
#define DIAL_MASTER_ID 0x000u
#define DIAL_REG_ID 0x7FFu
#define DIAL_BUS MC02_CAN_BUS2
#define DIAL_FB_TIMEOUT_US 60000u
#define DIAL_TEMP_FAULT_C 80u
#define DIAL_JOG_DELTA_RAD 0.05f
#define DIAL_JOG_SPEED_RADPS 0.05f
#define DIAL_TX_PERIOD_US 4000u
#define DIAL_ACK_TIMEOUT_US 600000u
#define DIAL_VEL_CMD_RADPS 4.0f
#define DIAL_VEL_KP 0.4f      /* 速度环P: Nm/(rad/s) */
#define DIAL_VEL_KI 6.0f      /* 速度环I: Nm/(rad/s)/s */
#define DIAL_VEL_KD 0.0f      /* 留给MIT内部，外环不使用 */
#define DIAL_VEL_TORQUE_LIMIT_NM 3.0f /* 速度闭环输出力矩限幅：用户要求加大拨弹力矩(1.5→3.0N·m) */
#define DIAL_VEL_STALL_TORQUE_FRAC 0.95f /* 堵转保护放宽：>=95%限幅(原80%) */
#define DIAL_VEL_STALL_TIME_US 1000000u /* 堵转保护放宽：持续1s(原300ms) */
#define DIAL_VEL_DT_S ((float)DIAL_TX_PERIOD_US * 1e-6f)
/* DIAL_VEL_MAX_US 已移除：1 连续运行直到 0/x 停止，保留堵转/超温/反馈失联保护 */
#define UART_BRR_115200 1042u
#define TX_RING 4096u

static uint8_t tx_ring[TX_RING]; static uint16_t tx_head, tx_tail;
static void uart_tx_poll(void) { while (tx_tail != tx_head && (USART1->ISR & USART_ISR_TXE_TXFNF)) { USART1->TDR = tx_ring[tx_tail]; tx_tail = (uint16_t)((tx_tail + 1u) % TX_RING); } }
static void uart_push(const char *s, size_t n) { const unsigned used = (unsigned)((tx_head + TX_RING - tx_tail) % TX_RING); if (n > TX_RING - 1u - used) return; for (size_t i = 0; i < n; ++i) { tx_ring[tx_head] = (uint8_t)s[i]; tx_head = (uint16_t)((tx_head + 1u) % TX_RING); } }
static void uprintf(const char *fmt, ...) { char b[512]; va_list ap; va_start(ap, fmt); int n = vsnprintf(b, sizeof b, fmt, ap); va_end(ap); if (n <= 0) return; if (n >= (int)sizeof b) n = (int)sizeof b - 1; uart_push(b, (size_t)n); }
static void uart1_init(void)
{
    RCC->AHB4ENR |= RCC_AHB4ENR_GPIOAEN; (void)RCC->AHB4ENR;
    GPIOA->MODER = (GPIOA->MODER & ~((3u << 18) | (3u << 20))) | (2u << 18) | (2u << 20);
    GPIOA->AFR[1] = (GPIOA->AFR[1] & ~((0xfu << 4) | (0xfu << 8))) | (7u << 4) | (7u << 8);
    RCC->APB2ENR |= RCC_APB2ENR_USART1EN; (void)RCC->APB2ENR;
    USART1->CR1 = 0; USART1->CR2 = 0; USART1->CR3 = 0; USART1->BRR = UART_BRR_115200;
    USART1->CR1 = USART_CR1_UE | USART_CR1_TE | USART_CR1_RE;
}

typedef struct {
    bool valid; uint16_t pos_raw, vel_raw, tq_raw; float pos, vel, torque;
    uint8_t status, tmos, trotor; uint32_t fb_us;
} DialFb;
static DialFb fb;
static uint32_t stats_upper_fb, stats_dial_fb, stats_mismatch, stats_tx_ok, stats_tx_fail;
static bool ident_valid, ident_compat;
static uint32_t reg_esc, reg_master, reg_mode, reg_ver, reg_timeout;
static float reg_pmax, reg_vmax, reg_tmax;

static void update_fb(const Mc02CanFrame *f)
{
    if (f->bus != DIAL_BUS || f->id != DIAL_MASTER_ID || f->dlc != 8u) return;
    if ((f->data[0] & 0x0fu) != DIAL_DEV) { stats_mismatch++; return; }
    if (f->data[1] == 0u && f->data[2] == 0x33u) return; /* 读参回复与被动状态分离 */
    Mc02DamiaoFeedback d;
    if (!Mc02Can_DecodeDamiaoFeedback(f->data, &d)) return;
    fb.valid = true; fb.pos_raw = d.pos_raw; fb.vel_raw = d.vel_raw; fb.tq_raw = d.torque_raw;
    fb.pos = d.position_rad; fb.vel = d.velocity_radps; fb.torque = d.torque_nm;
    fb.status = d.status; fb.tmos = d.mos_temp; fb.trotor = d.rotor_temp; fb.fb_us = (uint32_t)f->rx_us;
    stats_dial_fb++;
}

static bool wait_tx(Mc02CanTxRequest *req, uint32_t *tx_done_us)
{
    const uint64_t t0 = Mc02Can_TimeUs64();
    while (req->Pending) {
        Mc02Can_TxPoll();
        if (Mc02Can_TimeUs64() - t0 > 10000u) { Mc02Can_Abort(req); break; }
    }
    if (req->Pending || !(req->Flags & FDCAN_TX_EVENT)) { stats_tx_fail++; return false; }
    stats_tx_ok++; if (tx_done_us) *tx_done_us = (uint32_t)req->DoneUs;
    return true;
}
static bool dial_send(uint16_t id, uint8_t dlc, const uint8_t data[8], uint32_t *done_us)
{
    Mc02CanTxRequest req;
    if (Mc02Can_SendRequest(DIAL_BUS, id, dlc, data, &req) != HAL_OK) { stats_tx_fail++; return false; }
    return wait_tx(&req, done_us);
}
static void send_special(uint8_t code, uint32_t *done_us)
{
    uint8_t d[8] = {0xff,0xff,0xff,0xff,0xff,0xff,0xff,code};
    (void)dial_send(DIAL_DEV, 8u, d, done_us);
}

/* 只读寄存器：仅 CAN2 0x7FF/0x000 dev5；reply与状态分开 */
static bool read_reg(uint8_t rid, uint32_t *val)
{
#if defined(MC02_DIAL_JOG)
    /* read query permitted in both builds */
#endif
    uint8_t p[4] = {DIAL_DEV, 0u, 0x33u, rid};
    Mc02CanTxRequest req;
    if (Mc02Can_SendRequest(DIAL_BUS, DIAL_REG_ID, 4u, p, &req) != HAL_OK) { stats_tx_fail++; return false; }
    if (!wait_tx(&req, NULL)) return false;
    const uint64_t submit = req.SubmitUs ? req.SubmitUs : Mc02Can_TimeUs64();
    const uint64_t deadline = Mc02Can_TimeUs64() + 22000u;
    while (Mc02Can_TimeUs64() < deadline) {
        Mc02Can_Poll();
        Mc02CanFrame f;
        while (Mc02Can_TakeRx(&f)) {
            if (f.bus != DIAL_BUS || f.id != DIAL_MASTER_ID || f.dlc != 8u) continue;
            if (f.data[1] == 0u && f.data[2] == 0x33u) {
                if (f.data[0] == DIAL_DEV && f.data[3] == rid && f.rx_us >= submit) {
                    *val = (uint32_t)f.data[4] | ((uint32_t)f.data[5] << 8) |
                           ((uint32_t)f.data[6] << 16) | ((uint32_t)f.data[7] << 24);
                    return true;
                }
                stats_mismatch++;
            } else update_fb(&f);
        }
    }
    return false;
}
static bool read_float(uint8_t rid, float *v) { uint32_t raw; if (!read_reg(rid, &raw)) return false; memcpy(v, &raw, 4); return true; }

static void identify(void)
{
    uint32_t v = 0; ident_valid = false;
    const bool ok_ver = read_reg(14, &v); reg_ver = v; const bool ok_esc = read_reg(8, &reg_esc);
    const bool ok_master = read_reg(7, &reg_master); const bool ok_mode = read_reg(10, &reg_mode);
    const bool ok_p = read_float(21, &reg_pmax); const bool ok_v = read_float(22, &reg_vmax);
    const bool ok_t = read_float(23, &reg_tmax); const bool ok_to = read_reg(9, &reg_timeout);
    ident_valid = ok_ver; /* 版本可读视为存在 */
    ident_compat = ok_esc && reg_esc == DIAL_DEV && ok_master && reg_master == 0u && ok_mode && reg_mode == 1u &&
                   ok_p && ok_v && ok_t && ident_valid;
    uprintf("DIAL_REG,ver_ok=%u,ver=%lu,esc_ok=%u,esc=%lu,master_ok=%u,master=%lu,mode_ok=%u,mode=%lu,"
            "p_ok=%u,pmax=%.4f,v_ok=%u,vmax=%.4f,t_ok=%u,tmax=%.4f,timeout_ok=%u,timeout=%lu,ident=%u,compat=%u,"
            "fb=%u,upper_fb=%lu,dial_fb=%lu,mismatch=%lu\r\n",
            (unsigned)ok_ver,(unsigned long)reg_ver,(unsigned)ok_esc,(unsigned long)reg_esc,
            (unsigned)ok_master,(unsigned long)reg_master,(unsigned)ok_mode,(unsigned long)reg_mode,
            (unsigned)ok_p,(double)reg_pmax,(unsigned)ok_v,(double)reg_vmax,(unsigned)ok_t,(double)reg_tmax,
            (unsigned)ok_to,(unsigned long)reg_timeout,(unsigned)ident_valid,(unsigned)ident_compat,
            (unsigned)fb.valid,(unsigned long)stats_upper_fb,(unsigned long)stats_dial_fb,(unsigned long)stats_mismatch);
}

static const char *state_name(uint32_t s)
{
    static const char *const n[] = {"IDLE","ENABLE","RUN","HOLD","DISABLE","WAIT_OFF","FAULT","VEL_ENABLE","VEL"};
    return s < 9u ? n[s] : "?";
}
enum { ST_IDLE = 0, ST_ENABLE, ST_RUN, ST_HOLD, ST_DISABLE, ST_WAIT_OFF, ST_FAULT, ST_VEL_ENABLE, ST_VEL };
static uint32_t st;
static uint32_t st_us, run_us, hold_us, last_mit_us, enable_sent_us, disable_sent_us;
static float jog_start, jog_target, jog_ref;
static uint32_t jog_dir;
static bool vel_request;
static float vel_integral, vel_tau_cmd, vel_target_cmd = DIAL_VEL_CMD_RADPS;
static uint32_t vel_stall_us, vel_stall_start_us;
static uint32_t disable_ack_count;
static const char *last_reason = "NONE";
static void set_state(uint32_t ns, uint32_t now, const char *why)
{
    st = ns; st_us = now; if (why) last_reason = why;
    uprintf("# DIAL state=%s why=%s t=%lu\r\n", state_name(st), last_reason, (unsigned long)now);
}
static uint32_t last_tel_us;
static void print_telemetry(uint32_t now)
{
    if ((uint32_t)(now - last_tel_us) < 100000u) return;
    last_tel_us = now;
    uprintf("DIAL_TEL,%s,%d,%d,%d,%d,%d,%d,%.4f,%.3f,%.3f,%.4f,%.4f,%lu,%lu,%.3f\r\n",
            state_name(st), (int)st, (int)fb.valid, (int)(fb.valid && (uint32_t)(now - fb.fb_us) <= DIAL_FB_TIMEOUT_US),
            (int)fb.status, (int)fb.tmos, (int)fb.trotor,
            (double)fb.pos, (double)fb.vel, (double)fb.torque, (double)jog_ref, (double)jog_target,
            (unsigned long)stats_tx_ok, (unsigned long)stats_tx_fail, (double)vel_tau_cmd);
}
static void print_status(uint32_t now)
{
    const bool fresh = fb.valid && (uint32_t)(now - fb.fb_us) <= DIAL_FB_TIMEOUT_US;
    uprintf("DIAL,%s,%s,fb=%u,fresh=%u,pos=%.4f,vel=%.3f,tq=%.3f,status=%u,tmos=%u,trotor=%u,"
            "ref=%.4f,target=%.4f,jdir=%lu,ack=%lu,txok=%lu,txfail=%lu,upper=%lu\r\n",
            state_name(st), last_reason, (unsigned)fb.valid, (unsigned)fresh, (double)fb.pos,
            (double)fb.vel, (double)fb.torque, (unsigned)fb.status, (unsigned)fb.tmos, (unsigned)fb.trotor,
            (double)jog_ref, (double)jog_target, (unsigned long)jog_dir, (unsigned long)disable_ack_count,
            (unsigned long)stats_tx_ok, (unsigned long)stats_tx_fail, (unsigned long)stats_upper_fb);
}
static void begin_disable(uint32_t now, const char *why)
{
    send_special(0xfdu, &disable_sent_us);
    disable_sent_us = now ? now : 1u;
    set_state(ST_DISABLE, now, why);
}
static void start_jog(int dir, uint32_t now)
{
#if !defined(MC02_DIAL_JOG)
    (void)dir; (void)now; uprintf("# JOG rejected: dial_ro read-only build\r\n"); return;
#else
    if (st != ST_IDLE) { uprintf("# JOG rejected: state=%s\r\n", state_name(st)); return; }
    if (!ident_compat) { uprintf("# JOG auto-identify (read-only)...\r\n"); identify(); }
    const bool fresh = fb.valid && (uint32_t)(now - fb.fb_us) <= DIAL_FB_TIMEOUT_US;
    if (!fresh) { uprintf("# JOG rejected: stale/missing feedback\r\n"); return; }
    if (!ident_compat) { uprintf("# JOG rejected: identity/mode/range not confirmed\r\n"); return; }
    if (fb.tmos >= DIAL_TEMP_FAULT_C || fb.trotor >= DIAL_TEMP_FAULT_C) { uprintf("# JOG rejected: temp\r\n"); return; }
    jog_dir = (uint32_t)dir;
    jog_start = fb.pos;
    jog_target = jog_start + (float)dir * DIAL_JOG_DELTA_RAD;
    jog_ref = jog_start;
    send_special(0xfcu, &enable_sent_us);
    enable_sent_us = now ? now : 1u;
    set_state(ST_ENABLE, now, "jog_request");
#endif
}
static void start_vel_target(float target, uint32_t now)
{
#if !defined(MC02_DIAL_JOG)
    (void)now; uprintf("# VEL rejected: dial_ro read-only build\r\n"); return;
#else
    if (st != ST_IDLE) { uprintf("# VEL rejected: state=%s\r\n", state_name(st)); return; }
    if (!ident_compat) { uprintf("# VEL auto-identify (read-only)...\r\n"); identify(); }
    const bool fresh = fb.valid && (uint32_t)(now - fb.fb_us) <= DIAL_FB_TIMEOUT_US;
    if (!fresh) { uprintf("# VEL rejected: stale/missing feedback\r\n"); return; }
    if (!ident_compat) { uprintf("# VEL rejected: identity/mode/range not confirmed\r\n"); return; }
    if (fb.tmos >= DIAL_TEMP_FAULT_C || fb.trotor >= DIAL_TEMP_FAULT_C) { uprintf("# VEL rejected: temp\r\n"); return; }
    vel_request = true; vel_target_cmd = target; vel_integral = 0.0f; vel_tau_cmd = 0.0f; vel_stall_start_us = 0u;
    send_special(0xfcu, &enable_sent_us);
    enable_sent_us = now ? now : 1u;
    set_state(ST_VEL_ENABLE, now, "vofa_1_vel");
#endif
}

static uint32_t last_query_us;
static void poll_status_query(uint32_t now)
{
    /* 只读状态查询 0xCC：除 MIT 主动发送阶段外的使能/失能等待和空闲均保持反馈新鲜；无控制 */
    if (st == ST_RUN || st == ST_HOLD || st == ST_VEL) return;
    if ((uint32_t)(now - last_query_us) < 30000u) return;
    last_query_us = now;
    uint8_t q[8] = {DIAL_DEV, 0u, 0xCCu, 0u, 0u, 0u, 0u, 0u};
    (void)Mc02Can_Send(DIAL_BUS, DIAL_REG_ID, 8u, q);
}

static void active_loop(uint32_t now)
{
    if (st == ST_VEL_ENABLE) {
        if (!fb.valid || (uint32_t)(now - fb.fb_us) > DIAL_FB_TIMEOUT_US) {
            if ((uint32_t)(now - st_us) > 1000u) begin_disable(now, "vel_enable_fb_timeout");
            return;
        }
        if (fb.status == 1u) {
            run_us = now; last_mit_us = 0; vel_integral = 0.0f; vel_tau_cmd = 0.0f; vel_stall_start_us = 0u; set_state(ST_VEL, now, "vel_enabled");
        } else if ((uint32_t)(now - st_us) > 50000u) {
#if defined(MC02_DIAL_JOG)
            uint8_t code = (fb.status == 13u) ? 0xfbu : 0xfcu;
            uint8_t d[8] = {0xff,0xff,0xff,0xff,0xff,0xff,0xff,code};
            (void)dial_send(DIAL_DEV, 8u, d, NULL);
#endif
            st_us = now;
        }
        if ((uint32_t)(now - enable_sent_us) > DIAL_ACK_TIMEOUT_US) begin_disable(now, "vel_enable_timeout");
        return;
    }
    if (st == ST_VEL) {
        if (!fb.valid || (uint32_t)(now - fb.fb_us) > DIAL_FB_TIMEOUT_US) { begin_disable(now, "vel_fb_timeout"); return; }
        if (fb.tmos >= DIAL_TEMP_FAULT_C || fb.trotor >= DIAL_TEMP_FAULT_C) { begin_disable(now, "vel_temp_fault"); return; }
        if (fb.status != 1u) { begin_disable(now, "vel_status_lost"); return; }
        if (fabsf(fb.vel) < 0.05f && fabsf(vel_tau_cmd) >= DIAL_VEL_STALL_TORQUE_FRAC * DIAL_VEL_TORQUE_LIMIT_NM) {
            if (vel_stall_start_us == 0u) vel_stall_start_us = now ? now : 1u;
            else if ((uint32_t)(now - vel_stall_start_us) >= DIAL_VEL_STALL_TIME_US) { begin_disable(now, "vel_stall_no_progress"); return; }
        } else vel_stall_start_us = 0u;
#if defined(MC02_DIAL_JOG)
        if ((uint32_t)(now - last_mit_us) >= DIAL_TX_PERIOD_US) {
            last_mit_us = now;
            uint8_t d[8];
            const float pmax = reg_pmax > 0.1f ? reg_pmax : 12.5f;
            const float vmax = reg_vmax > 0.1f ? reg_vmax : 30.0f;
            const float tmax = reg_tmax > 0.1f ? reg_tmax : 10.0f;
            /* 速度闭环（MCU PI）：反馈速度->误差->力矩MIT t_ff（电机MIT kp=kd=0）；目标1.5rad/s */
            const float err_v = vel_target_cmd - fb.vel;
            vel_integral += DIAL_VEL_KI * err_v * DIAL_VEL_DT_S;
            if (vel_integral > DIAL_VEL_TORQUE_LIMIT_NM) vel_integral = DIAL_VEL_TORQUE_LIMIT_NM;
            else if (vel_integral < -DIAL_VEL_TORQUE_LIMIT_NM) vel_integral = -DIAL_VEL_TORQUE_LIMIT_NM;
            float tau = DIAL_VEL_KP * err_v + vel_integral;
            if (tau > DIAL_VEL_TORQUE_LIMIT_NM) tau = DIAL_VEL_TORQUE_LIMIT_NM;
            else if (tau < -DIAL_VEL_TORQUE_LIMIT_NM) tau = -DIAL_VEL_TORQUE_LIMIT_NM;
            vel_tau_cmd = tau;
            if (Mc02Can_EncodeDamiaoMIT(0.0f, 0.0f, 0.0f, 0.0f, tau, pmax, vmax, tmax, d))
                (void)dial_send(DIAL_DEV, 8u, d, NULL);
        }
#endif
        return;
    }
    if (st == ST_ENABLE) {
        if (!fb.valid || (uint32_t)(now - fb.fb_us) > DIAL_FB_TIMEOUT_US) {
            if ((uint32_t)(now - st_us) > 1000u) begin_disable(now, "enable_fb_timeout");
            return;
        }
        if (fb.status == 1u) {
            run_us = now; last_mit_us = 0; set_state(ST_RUN, now, "enabled");
        } else if ((uint32_t)(now - st_us) > 50000u) {
#if defined(MC02_DIAL_JOG)
            uint8_t code = (fb.status == 13u) ? 0xfbu : 0xfcu;
            uint8_t d[8] = {0xff,0xff,0xff,0xff,0xff,0xff,0xff,code};
            (void)dial_send(DIAL_DEV, 8u, d, NULL);
#endif
            st_us = now;
        }
        if ((uint32_t)(now - enable_sent_us) > DIAL_ACK_TIMEOUT_US) begin_disable(now, "enable_timeout");
        return;
    }
    if (st == ST_RUN || st == ST_HOLD) {
        if (!fb.valid || (uint32_t)(now - fb.fb_us) > DIAL_FB_TIMEOUT_US) { begin_disable(now, "fb_timeout"); return; }
        if (fb.tmos >= DIAL_TEMP_FAULT_C || fb.trotor >= DIAL_TEMP_FAULT_C) { begin_disable(now, "temp_fault"); return; }
        if (fb.status != 1u) { begin_disable(now, "status_lost"); return; }
#if defined(MC02_DIAL_JOG)
        if ((uint32_t)(now - last_mit_us) >= DIAL_TX_PERIOD_US) {
            last_mit_us = now;
            if (st == ST_RUN) {
                const float step = DIAL_JOG_SPEED_RADPS * ((float)DIAL_TX_PERIOD_US * 1e-6f);
                if (jog_ref < jog_target) { jog_ref += step; if (jog_ref > jog_target) jog_ref = jog_target; }
                else if (jog_ref > jog_target) { jog_ref -= step; if (jog_ref < jog_target) jog_ref = jog_target; }
                const float remain = fabsf(jog_target - jog_ref);
                if (remain < 1e-4f && fabsf(fb.pos - jog_target) < 0.015f) { hold_us = now; set_state(ST_HOLD, now, "hold"); }
                else if ((uint32_t)(now - run_us) > 3000000u) { begin_disable(now, "jog_timeout"); return; }
            } else if ((uint32_t)(now - hold_us) >= 200000u) {
                begin_disable(now, "jog_done"); return;
            }
            uint8_t d[8];
            const float pmax = reg_pmax > 0.1f ? reg_pmax : 12.5f;
            const float vmax = reg_vmax > 0.1f ? reg_vmax : 30.0f;
            const float tmax = reg_tmax > 0.1f ? reg_tmax : 10.0f;
            if (Mc02Can_EncodeDamiaoMIT(jog_ref, 0.0f, 10.0f, 0.5f, 0.0f, pmax, vmax, tmax, d))
                (void)dial_send(DIAL_DEV, 8u, d, NULL);
        }
#endif
        return;
    }
    if (st == ST_DISABLE) {
#if defined(MC02_DIAL_JOG)
        if ((uint32_t)(now - st_us) >= 30000u) {
            send_special(0xfdu, NULL);
            if (fb.valid && fb.status == 0u && fb.fb_us >= st_us) {
                disable_ack_count++;
                set_state(ST_WAIT_OFF, now, "disable_ack");
            } else if ((uint32_t)(now - st_us) > DIAL_ACK_TIMEOUT_US) {
                set_state(ST_FAULT, now, "disable_ack_timeout");
            }
            st_us = now;
        }
#else
        set_state(ST_IDLE, now, "read_only");
#endif
        return;
    }
    if (st == ST_WAIT_OFF) {
        if (fb.valid && fb.status == 0u && fb.fb_us >= st_us) set_state(ST_IDLE, now, "disabled");
        else if ((uint32_t)(now - st_us) > 2000u) set_state(ST_FAULT, now, "off_ack_lost");
        return;
    }
    if (st == ST_FAULT) {
        if (fb.valid && fb.status == 0u) set_state(ST_IDLE, now, "fault_seen_off");
    }
}

static void handle_console(uint8_t ch, uint32_t now)
{
    if (ch == 'i' || ch == 'I') identify();
    else if (ch == 'd' || ch == 'D' || ch == 's' || ch == 'S' || ch == '?') print_status(now);
    else if (ch == '1' || ch == 0x01u) start_vel_target(-DIAL_VEL_CMD_RADPS, now); /* 1=顺时针（物理允许方向）-1.5rad/s */
    else if (ch == '2' || ch == 0x02u) start_vel_target(DIAL_VEL_CMD_RADPS, now); /* 2=反向(逆时针)调试 - 机械不允许日常使用 */
    else if (ch == '0' || ch == 0x00u) { if (st != ST_IDLE && st != ST_FAULT) begin_disable(now, "user_stop_0"); else uprintf("# STOP idle\r\n"); }
    else if (ch == 'j' || ch == 'J') start_jog(+1, now);
    else if (ch == 'k' || ch == 'K') start_jog(-1, now);
    else if (ch == 'x' || ch == 'X') {
        if (st != ST_IDLE && st != ST_FAULT) begin_disable(now, "user_stop");
        else uprintf("# STOP idle\r\n");
    }
}

void SystemClock_Config(void); void MPU_Config(void);
int main(void)
{
    MPU_Config(); HAL_Init(); SystemClock_Config(); MX_GPIO_Init();
    MX_FDCAN1_Init(); MX_FDCAN2_Init(); MX_FDCAN3_Init();
    if (Mc02Can_Init(&hfdcan1, &hfdcan2, &hfdcan3) != HAL_OK) Error_Handler();
    uart1_init();
    uprintf("\r\nDIAL TEST READY (TASK-030): CAN2 DM4310 ID5; default " 
#if defined(MC02_DIAL_JOG)
            "dial_jog (no auto action on boot)\r\n"
#else
            "dial_ro read-only\r\n"
#endif
            );
    st = ST_IDLE; last_reason = "NONE";
    uint32_t last_status = 0;
    for (;;) {
        Mc02Can_Poll(); Mc02Can_TxPoll();
        Mc02CanFrame f;
        while (Mc02Can_TakeRx(&f)) {
            if (f.bus == DIAL_BUS && f.id >= 0x201u && f.id <= 0x208u) { stats_upper_fb++; continue; }
            if (f.bus == DIAL_BUS && f.id == DIAL_MASTER_ID && f.dlc == 8u) update_fb(&f);
        }
        /* 先收帧再取当前时标，避免帧到达时标晚于拍首now导致新鲜度无符号下溢误判超时 */
        const uint32_t now = (uint32_t)Mc02Can_TimeUs64();
        if (USART1->ISR & USART_ISR_RXNE_RXFNE) {
            const uint8_t ch = (uint8_t)(USART1->RDR & 0xffu);
            if (USART1->ISR & (USART_ISR_ORE | USART_ISR_FE | USART_ISR_NE | USART_ISR_PE)) USART1->ICR = 0xffffffffu;
            handle_console(ch, now);
        }
        poll_status_query(now);
        active_loop(now);
        print_telemetry(now);
        if ((uint32_t)(now - last_status) >= 500000u) { last_status = now; }
        uart_tx_poll();
    }
}
void Error_Handler(void) { __disable_irq(); for (;;) {} }
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef o = {0}; RCC_ClkInitTypeDef c = {0};
  HAL_PWREx_ConfigSupply(PWR_LDO_SUPPLY);
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE0);
  while(!__HAL_PWR_GET_FLAG(PWR_FLAG_VOSRDY)) {}
  o.OscillatorType = RCC_OSCILLATORTYPE_HSE; o.HSEState = RCC_HSE_ON;
  o.PLL.PLLState = RCC_PLL_ON; o.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  o.PLL.PLLM = 2; o.PLL.PLLN = 40; o.PLL.PLLP = 1; o.PLL.PLLQ = 6; o.PLL.PLLR = 2;
  o.PLL.PLLRGE = RCC_PLL1VCIRANGE_3; o.PLL.PLLVCOSEL = RCC_PLL1VCOWIDE; o.PLL.PLLFRACN = 0;
  if (HAL_RCC_OscConfig(&o) != HAL_OK) Error_Handler();
  c.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK|RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2
              |RCC_CLOCKTYPE_D3PCLK1|RCC_CLOCKTYPE_D1PCLK1;
  c.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK; c.SYSCLKDivider = RCC_SYSCLK_DIV1;
  c.AHBCLKDivider = RCC_HCLK_DIV2; c.APB3CLKDivider = RCC_APB3_DIV2; c.APB1CLKDivider = RCC_APB1_DIV2;
  c.APB2CLKDivider = RCC_APB2_DIV2; c.APB4CLKDivider = RCC_APB4_DIV2;
  if (HAL_RCC_ClockConfig(&c, FLASH_LATENCY_3) != HAL_OK) Error_Handler();
}
void MPU_Config(void)
{
  MPU_Region_InitTypeDef m = {0}; HAL_MPU_Disable();
  m.Enable = MPU_REGION_ENABLE; m.Number = MPU_REGION_NUMBER0; m.BaseAddress = 0x0;
  m.Size = MPU_REGION_SIZE_4GB; m.SubRegionDisable = 0x87; m.TypeExtField = MPU_TEX_LEVEL0;
  m.AccessPermission = MPU_REGION_NO_ACCESS; m.DisableExec = MPU_INSTRUCTION_ACCESS_DISABLE;
  m.IsShareable = MPU_ACCESS_SHAREABLE; m.IsCacheable = MPU_ACCESS_NOT_CACHEABLE;
  m.IsBufferable = MPU_ACCESS_NOT_BUFFERABLE;
  HAL_MPU_ConfigRegion(&m); HAL_MPU_Enable(MPU_PRIVILEGED_DEFAULT);
}
