/* TASK-023 MC02 四麦轮串级PID与驻车位置保持专项固件
 * CAN1 ID1 右前/ID2 左前/ID3 左后/ID4 右后（M3508+C620），仅发送 0x200 组指令；
 * 其余总线只收不发，CAN3 履带/后腿保持不控制。默认 DISABLED，需 ARM/HOLD 或 SPEED。 */
#include "main.h"
#include "fdcan.h"
#include "gpio.h"
#include "Board/Mc02CanBus.h"
#include "mh_core.h"
#include "mh_mailbox.h"
#include "mh_legs.h"
#include "mh_console.h"
#include <string.h>

void SystemClock_Config(void);
void MPU_Config(void);
volatile MhMailbox g_mh;
static MhCore core;
static MhConsole console;
static MhLegs legs;
static Mc02CanTxRequest leg_req;
static bool leg_tx_pending;
static bool leg_disable_pending;
static uint32_t leg_tx_frames, leg_tx_fail;
static bool leg_poll_active;
static uint32_t leg_poll_start_us;
static uint8_t leg_poll_next;
static uint8_t leg_poll_action; /* 0半收 1放腿 2使能保持当前位置 */
static Mc02CanTxRequest tx_req;
static bool tx_pending;
static uint32_t tx_frames, tx_done, tx_fail, rx_frames;
static uint32_t last_cmd_seq;
static uint8_t prev_state;
static uint8_t zero_flush, zero_flush_ticks;

void mh_mailbox_init(void)
{
    memset((void *)&g_mh, 0, sizeof g_mh);
    g_mh.magic = MH_MAILBOX_MAGIC;
    g_mh.leg_kp = 12.0f;
    g_mh.leg_kd = 1.5f;
    g_mh.leg_ramp_rate = 0.12f;
    g_mh.state = MH_ST_DISABLED;
}

void mh_mailbox_publish(const MhCore *c, const MhLegs *l, uint32_t now_us)
{
    volatile MhMailbox *m = &g_mh;
    m->state = c->state;
    m->fault = c->fault;
    m->fault_detail = c->fault_detail;
    m->status = c->last_status;
    m->ktheta = c->ktheta; m->omega_max = c->omega_max;
    m->kpv = c->kpv[0]; m->ki = c->ki[0];
    m->int_limit = c->int_limit; m->current_limit = c->current_limit;
    m->deadband_in = c->deadband_in; m->deadband_out = c->deadband_out;
    m->slew_limit = c->slew_limit; m->hold_offset = c->hold_offset;
    m->tick_ms = now_us / 1000u;
    m->fb_frames = c->fb_frames; m->fb_errors = c->fb_errors;
    m->tx_frames = tx_frames; m->tx_done = tx_done; m->tx_fail = tx_fail;
    m->rx_frames = rx_frames;
    for (unsigned i = 0; i < MH_WHEELS; ++i) {
        const MhWheel *w = &c->w[i];
        m->sign[i] = c->sign[i];
        m->angle[i] = w->raw_angle;
        m->rpm[i] = w->raw_rpm;
        m->current[i] = w->raw_current;
        m->temp[i] = w->temp_c;
        m->cum_counts[i] = w->cum_counts;
        m->theta[i] = w->theta_rad;
        m->theta_ref[i] = w->theta_ref;
        m->omega_ref[i] = w->omega_ref;
        m->rpm_ref[i] = w->rpm_ref;
        m->e_theta[i] = w->e_theta;
        m->e_rpm[i] = w->e_rpm;
        m->integral[i] = w->integral;
        m->u_phys[i] = w->u_phys;
        m->raw_cmd[i] = w->raw_cmd;
        m->out_current[i] = (int16_t)c->out_current[i];
        m->age_ms[i] = w->have_raw ? (uint32_t)(now_us - w->last_fb_us) / 1000u : 0xffffffffu;
    }
    m->leg_hold_active = l->active ? 1u : 0u;
    m->leg_fault = l->fault;
    for (unsigned i = 0; i < 2; ++i) {
        m->leg_target_raw[i] = l->target_raw[i];
        m->leg_raw[i] = l->cur_raw[i];
        m->leg_status[i] = l->status[i];
        m->leg_temp[i] = l->temp_mos[i];
        m->leg_rotor_temp[i] = l->temp_rotor[i];
        m->leg_age_ms[i] = l->fb_valid[i] ? (uint32_t)(now_us - l->last_fb_us[i]) / 1000u : 0xffffffffu;
        m->leg_torque_nm[i] = l->torque_nm[i];
    }
}

static void process_mailbox(uint32_t now_us)
{
    volatile MhMailbox *m = &g_mh;
    const uint32_t seq = m->cmd_seq;
    const uint32_t cmd = m->cmd;
    if (seq == last_cmd_seq || cmd == MH_CMD_NONE) return;
    const int32_t a0 = m->arg0, a1 = m->arg1, a2 = m->arg2, a3 = m->arg3;
    last_cmd_seq = seq;
    uint32_t res = 0;
    if (cmd == 9u) { /* LEGS_HOLD: 先只读轮询当前后腿位置，再半收保持 */
        if (m->leg_kp > 0.1f) legs.kp = m->leg_kp;
        if (m->leg_kd >= 0.0f) legs.kd = m->leg_kd;
        if (m->leg_ramp_rate > 0.01f) legs.ramp_rate = m->leg_ramp_rate;
        legs.fb_valid[0] = legs.fb_valid[1] = false;
        leg_poll_active = true;
        leg_poll_action = 0;
        leg_poll_start_us = now_us;
        leg_poll_next = 0;
        res = 0;
    } else if (cmd == 10u) { /* LEGS_RELEASE */
        leg_poll_active = false;
        mh_legs_release(&legs, now_us);
        leg_disable_pending = true;
    } else if (cmd == 11u || cmd == 12u || cmd == 13u) {
        /* 11=放腿回起始位, 12=使能保持当前位置, 13=仅轮询读位置 */
        if (m->leg_kp > 0.1f) legs.kp = m->leg_kp;
        if (m->leg_kd >= 0.0f) legs.kd = m->leg_kd;
        if (m->leg_ramp_rate > 0.01f) legs.ramp_rate = m->leg_ramp_rate;
        legs.fb_valid[0] = legs.fb_valid[1] = false;
        leg_poll_active = true;
        leg_poll_action = cmd == 11u ? 1u : (cmd == 12u ? 2u : 3u);
        leg_poll_start_us = now_us;
        leg_poll_next = 0;
        res = 0;
    } else {
        res = mh_command(&core, cmd, a0, a1, a2, a3, now_us);
        if (cmd == MH_CMD_DISARM || cmd == MH_CMD_ESTOP) {
            mh_legs_release(&legs, now_us);
            leg_disable_pending = true;
        }
    }
    m->cmd = MH_CMD_NONE;
    m->cmd_ack_seq = seq;
    m->status = res;
    if (core.state == MH_ST_DISABLED || core.state == MH_ST_FAULT) {
        zero_flush = 1; zero_flush_ticks = 4;
    }
    mh_mailbox_publish(&core, &legs, now_us);
}

static void service_rx(uint32_t now_us)
{
    Mc02CanFrame f;
    while (Mc02Can_TakeRx(&f)) {
        if (f.bus == MC02_CAN_BUS1) {
            if (f.id < 0x201u || f.id > 0x204u) continue;
            rx_frames++;
            Mc02C620Feedback fb;
            if (!Mc02Can_DecodeC620(f.id, f.data, &fb)) continue;
            uint32_t rx_us = (uint32_t)f.rx_us;
            if ((int32_t)(rx_us - now_us) > 0) rx_us = now_us;
            mh_feedback(&core, (uint8_t)(f.id - 0x201u), fb.angle_raw, fb.rpm,
                        fb.current_raw, fb.temp_c, rx_us, now_us);
        } else if (f.bus == MC02_CAN_BUS3 && f.id == MC02_CAN3_MASTER_ID && f.dlc == 8u) {
            const uint8_t dev = (uint8_t)(f.data[0] & 0x0fu);
            if (dev != MH_LEG_LEFT_ID && dev != MH_LEG_RIGHT_ID) continue;
            Mc02DamiaoFeedback dfb;
            if (!Mc02Can_DecodeDamiaoFeedback(f.data, &dfb)) continue;
            uint32_t rx_us = (uint32_t)f.rx_us;
            if ((int32_t)(rx_us - now_us) > 0) rx_us = now_us;
            mh_legs_feedback(&legs, dev, dfb.status, dfb.pos_raw, dfb.vel_raw,
                             dfb.torque_raw, dfb.mos_temp, dfb.rotor_temp, rx_us, now_us);
        }
    }
}

static void service_legs_tx(uint32_t now_us)
{
    Mc02Can_TxPoll();
    if (leg_tx_pending && !leg_req.Pending) {
        leg_tx_pending = false;
        if (!(leg_req.Flags & FDCAN_TX_EVENT)) leg_tx_fail++;
    }
    if (leg_req.Pending) return;
    uint8_t dev = 0, dlc = 0, data[8] = {0};
    uint16_t id = 0;
    int kind = 0;
    if (leg_poll_active) {
        if (legs.fb_valid[0] && legs.fb_valid[1]) {
            leg_poll_active = false;
            if (leg_poll_action == 0) mh_legs_hold(&legs, legs.cur_raw, now_us);
            else if (leg_poll_action == 1) mh_legs_lower(&legs, legs.cur_raw, now_us);
            else if (leg_poll_action == 2) mh_legs_enable_hold(&legs, legs.cur_raw, now_us);
            /* 3 = 仅轮询读位置，不使能 */
        } else if ((uint32_t)(now_us - leg_poll_start_us) > 400000u) {
            leg_poll_active = false; /* 超时无反馈：不使能 */
            legs.fault = 5;
        } else {
            const unsigned idx = leg_poll_next & 1u;
            leg_poll_next = (uint8_t)(idx ^ 1u);
            const uint8_t d = idx == 0 ? MH_LEG_LEFT_ID : MH_LEG_RIGHT_ID;
            data[0] = d; data[1] = 0; data[2] = 0xCCu;
            if (Mc02Can_SendRequest(MC02_CAN_BUS3, MC02_CAN3_REGISTER_ID, 8u, data, &leg_req) == HAL_OK) {
                leg_tx_pending = true; leg_tx_frames++;
            }
            return;
        }
    }
    if (leg_disable_pending) {
        kind = mh_legs_next_disable_frame(&legs, now_us, &dev, &id, &dlc, data);
        if (kind == 0) { leg_disable_pending = false; return; }
    } else if (legs.active) {
        kind = mh_legs_next_frame(&legs, now_us, &dev, &id, &dlc, data);
        if (kind == 0) return;
    } else return;
    if (Mc02Can_SendRequest(MC02_CAN_BUS3, id, dlc, data, &leg_req) == HAL_OK) {
        leg_tx_pending = true;
        leg_tx_frames++;
    }
}

static void service_tx(bool do_send)
{
    Mc02Can_TxPoll();
    if (tx_pending && !tx_req.Pending) {
        tx_pending = false;
        if (tx_req.Flags & FDCAN_TX_EVENT) tx_done++;
        else tx_fail++;
    }
    if (!do_send || tx_req.Pending) return;
    const bool active = (core.state == MH_ST_ARMED || core.state == MH_ST_SPEED || core.state == MH_ST_HOLD);
    if (!active && !zero_flush) return;
    int16_t wheels[4] = {0, 0, 0, 0};
    if (active) for (unsigned i = 0; i < 4; ++i) wheels[i] = (int16_t)core.out_current[i];
    uint8_t grp200[8], grp1ff[8];
    Mc02Can_BuildCan1Frames(wheels, NULL, grp200, grp1ff);
    if (Mc02Can_SendRequest(MC02_CAN_BUS1, 0x200u, 8u, grp200, &tx_req) == HAL_OK) {
        tx_pending = true;
        tx_frames++;
    }
    if (!active && zero_flush) {
        if (zero_flush_ticks) --zero_flush_ticks;
        if (zero_flush_ticks == 0) zero_flush = 0;
    }
}

int main(void)
{
    MPU_Config();
    HAL_Init();
    SystemClock_Config();
    MX_GPIO_Init();
    MX_FDCAN1_Init();
    MX_FDCAN2_Init();
    MX_FDCAN3_Init();
    if (Mc02Can_Init(&hfdcan1, &hfdcan2, &hfdcan3) != HAL_OK) Error_Handler();
    mh_init(&core);
    mh_legs_init(&legs);
    mh_mailbox_init();
    mh_console_init(&console, &core, &legs);
    prev_state = core.state;
    const uint32_t t0 = (uint32_t)Mc02Can_TimeUs64();
    console.rx_ignore_until_us = t0 + 500000u;
    uint32_t tick_next = t0 + MH_TICK_US;
    for (;;) {
        const uint32_t now = (uint32_t)Mc02Can_TimeUs64();
        Mc02Can_Poll();
        process_mailbox(now);
        mh_console_poll_rx(&console, now);
        if (console.leg_request) {
            const int8_t req = console.leg_request;
            console.leg_request = 0;
            if (req == 4) {
                leg_poll_active = false;
                mh_legs_release(&legs, now);
                leg_disable_pending = true;
            } else if (req >= 1 && req <= 3) {
                if (legs.active && legs.fb_valid[0] && legs.fb_valid[1]) {
                    int32_t tgt[2];
                    if (req == 2) {
                        if (legs.base_start_valid) { tgt[0] = legs.base_start_raw[0]; tgt[1] = legs.base_start_raw[1]; }
                        else { tgt[0] = MH_LEG_LEFT_START_RAW; tgt[1] = MH_LEG_RIGHT_START_RAW; }
                    } else if (req == 1) {
                        for (unsigned i = 0; i < 2; ++i) {
                            const int32_t cur = legs.cur_raw[i];
                            const int32_t retract = i == 0 ? MH_LEG_LEFT_RETRACT_RAW : MH_LEG_RIGHT_RETRACT_RAW;
                            const int32_t ext = i == 0 ? MH_LEG_LEFT_START_RAW : MH_LEG_RIGHT_START_RAW;
                            int32_t base = ext;
                            if (i == 0 && cur > ext) base = cur;
                            if (i == 1 && cur < ext) base = cur;
                            tgt[i] = base + (retract - base) / 2;
                            legs.base_start_raw[i] = base;
                        }
                        legs.base_start_valid = true;
                    } else {
                        tgt[0] = legs.cur_raw[0]; tgt[1] = legs.cur_raw[1];
                    }
                    mh_legs_retarget(&legs, tgt, now);
                } else {
                    legs.fb_valid[0] = legs.fb_valid[1] = false;
                    leg_poll_active = true;
                    leg_poll_action = (uint8_t)(req - 1);
                    leg_poll_start_us = now;
                    leg_poll_next = 0;
                }
            }
        }
        service_rx(now);
        service_legs_tx(now);
        mh_console_tx_poll(&console);
        bool tick_now = false;
        if ((int32_t)(now - tick_next) >= 0) {
            tick_next += MH_TICK_US;
            if ((int32_t)(now - tick_next) >= (int32_t)MH_TICK_US) tick_next = now + MH_TICK_US;
            uint32_t hb = g_mh.hb_seq;
            int32_t hm = g_mh.hb_mode;
            int32_t r0 = g_mh.hb_rpm[0], r1 = g_mh.hb_rpm[1], r2 = g_mh.hb_rpm[2], r3 = g_mh.hb_rpm[3];
            if (console.tune_active) {
                hb = ++console.tune_hb;
                hm = 1;
                const int32_t tr = console.tune_dir * console.tune_mag;
                r0 = r1 = r2 = r3 = tr;
            }
            mh_tick(&core, now, hb, hm, r0, r1, r2, r3);
            if (console.tune_active && core.state != MH_ST_SPEED) console.tune_active = 0;
            const bool leg_was_active = legs.active;
            mh_legs_tick(&legs, now);
            if (leg_was_active && !legs.active && legs.fault) {
                leg_disable_pending = true;
            }
            if (core.state != prev_state) {
                if (core.state == MH_ST_DISABLED || core.state == MH_ST_FAULT) {
                    zero_flush = 1; zero_flush_ticks = 4;
                }
                prev_state = core.state;
            }
            mh_mailbox_publish(&core, &legs, now);
            mh_console_periodic(&console, now);
            tick_now = true;
        }
        service_tx(tick_now);
    }
}

void Error_Handler(void) { __disable_irq(); for (;;) {} }
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};
  HAL_PWREx_ConfigSupply(PWR_LDO_SUPPLY);
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE0);
  while(!__HAL_PWR_GET_FLAG(PWR_FLAG_VOSRDY)) {}
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 2;
  RCC_OscInitStruct.PLL.PLLN = 40;
  RCC_OscInitStruct.PLL.PLLP = 1;
  RCC_OscInitStruct.PLL.PLLQ = 6;
  RCC_OscInitStruct.PLL.PLLR = 2;
  RCC_OscInitStruct.PLL.PLLRGE = RCC_PLL1VCIRANGE_3;
  RCC_OscInitStruct.PLL.PLLVCOSEL = RCC_PLL1VCOWIDE;
  RCC_OscInitStruct.PLL.PLLFRACN = 0;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK) Error_Handler();
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2
                              |RCC_CLOCKTYPE_D3PCLK1|RCC_CLOCKTYPE_D1PCLK1;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.SYSCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB3CLKDivider = RCC_APB3_DIV2;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_APB1_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_APB2_DIV2;
  RCC_ClkInitStruct.APB4CLKDivider = RCC_APB4_DIV2;
  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_3) != HAL_OK) Error_Handler();
}
void MPU_Config(void)
{
  MPU_Region_InitTypeDef MPU_InitStruct = {0};
  HAL_MPU_Disable();
  MPU_InitStruct.Enable = MPU_REGION_ENABLE;
  MPU_InitStruct.Number = MPU_REGION_NUMBER0;
  MPU_InitStruct.BaseAddress = 0x0;
  MPU_InitStruct.Size = MPU_REGION_SIZE_4GB;
  MPU_InitStruct.SubRegionDisable = 0x87;
  MPU_InitStruct.TypeExtField = MPU_TEX_LEVEL0;
  MPU_InitStruct.AccessPermission = MPU_REGION_NO_ACCESS;
  MPU_InitStruct.DisableExec = MPU_INSTRUCTION_ACCESS_DISABLE;
  MPU_InitStruct.IsShareable = MPU_ACCESS_SHAREABLE;
  MPU_InitStruct.IsCacheable = MPU_ACCESS_NOT_CACHEABLE;
  MPU_InitStruct.IsBufferable = MPU_ACCESS_NOT_BUFFERABLE;
  HAL_MPU_ConfigRegion(&MPU_InitStruct);
  HAL_MPU_Enable(MPU_PRIVILEGED_DEFAULT);
}
