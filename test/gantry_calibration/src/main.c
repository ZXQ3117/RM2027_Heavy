/* TASK-022 MC02 龙门架标定固件入口
 * CAN2 ID1 左链条升降、ID2 右链条升降、ID3 云台前伸/回退（M3508+C620）。
 * 仅发送 CAN2 0x200 前三槽电流指令，第四槽恒 0；CAN1/CAN3 只收不发、无动力输出。
 * 默认失能；经 DAP 邮箱命令 ARM 后才允许点动，心跳丢失自动减速停止并保持。 */
#include "main.h"
#include "fdcan.h"
#include "gpio.h"
#include "Board/Mc02CanBus.h"
#include "gantry_core.h"
#include "gantry_mailbox.h"
#include "gantry_iap_bridge.h"
#include <string.h>

void SystemClock_Config(void);
void MPU_Config(void);
volatile GantryMailbox g_gantry;
#if defined(GC_POSITION_POLICY)
volatile GantryExtMailbox g_gantry_ext;
volatile GantryLogHeader g_gantry_log_hdr;
volatile GantryLogRecord g_gantry_log[GC_LOG_CAPACITY];
#endif
static GantryCore core;
static Mc02CanTxRequest tx_req;
static bool tx_pending;
static uint32_t tx_frames, tx_done, tx_fail, rx_frames;
static bool zero_flush;
static uint8_t zero_flush_ticks;
static uint32_t last_cmd_seq;
static uint8_t prev_state = GC_ST_DISABLED;

void gantry_mailbox_init(void)
{
    memset((void *)&g_gantry, 0, sizeof g_gantry);
    g_gantry.magic = GC_MAILBOX_MAGIC;
    g_gantry.state = GC_ST_DISABLED;
#if defined(GC_POSITION_POLICY)
    memset((void *)&g_gantry_ext, 0, sizeof g_gantry_ext);
    g_gantry_ext.magic = GC_EXT_MAGIC;
    g_gantry_ext.version = GC_EXT_VERSION;
    g_gantry_ext.length = (uint32_t)sizeof(GantryExtMailbox);
    g_gantry_ext.caps = GC_EXT_CAP_POSITION | GC_EXT_CAP_LOG;
    g_gantry_ext.log_capacity = GC_LOG_CAPACITY;
    g_gantry_ext.log_record_size = (uint32_t)sizeof(GantryLogRecord);
    memset((void *)&g_gantry_log_hdr, 0, sizeof g_gantry_log_hdr);
    g_gantry_log_hdr.magic = GC_LOG_MAGIC;
    g_gantry_log_hdr.version = GC_LOG_VERSION;
    g_gantry_log_hdr.record_size = (uint32_t)sizeof(GantryLogRecord);
    g_gantry_log_hdr.capacity = GC_LOG_CAPACITY;
    g_gantry_log_hdr.tick_us = GC_TICK_US;
    memset((void *)g_gantry_log, 0, sizeof g_gantry_log);
#endif
}

static int32_t clamp_i32(float v)
{
    if (v > 2.0e9f) v = 2.0e9f;
    if (v < -2.0e9f) v = -2.0e9f;
    return (int32_t)(v >= 0.0f ? v + 0.5f : v - 0.5f);
}

void gantry_mailbox_publish(const GantryCore *gc, uint32_t now_us)
{
    volatile GantryMailbox *m = &g_gantry;
    m->state = gc->state;
    m->fault = gc->fault;
    m->fault_detail = gc->fault_detail;
    m->status = gc->last_status;
    m->zero_valid = gc->zero_valid ? 1u : 0u;
    m->endpoint_mask = gc->endpoint_mask;
    m->limit_mask = gc->limit_mask;
    m->lift_common_min = gc->lift_common_min;
    m->lift_common_max = gc->lift_common_max;
    m->ext_min = gc->ext_min;
    m->ext_max = gc->ext_max;
    m->lift_low[0] = gc->lift_low[0]; m->lift_low[1] = gc->lift_low[1];
    m->lift_high[0] = gc->lift_high[0]; m->lift_high[1] = gc->lift_high[1];
    m->ext_low = gc->ext_low; m->ext_high = gc->ext_high;
    m->rpm_param = (int32_t)(gc->rpm_param + 0.5f);
    m->current_param = (int32_t)(gc->current_param + 0.5f);
    m->sync_limit = (int32_t)(gc->sync_limit + 0.5f);
    m->fb_errors = gc->fb_errors;
    m->tx_frames = tx_frames; m->tx_done = tx_done; m->tx_fail = tx_fail;
    m->rx_frames = rx_frames;
    m->tick_ms = now_us / 1000u;
    for (unsigned i = 0; i < GC_AXES; ++i) {
        m->sign[i] = gc->sign[i];
        m->zero_counts[i] = gc->zero_counts[i];
        m->pos[i] = clamp_i32(gc_phys_pos(gc, (uint8_t)i));
        m->raw_counts[i] = gc->cum_counts[i];
        m->angle[i] = gc->angle[i];
        m->rpm[i] = gc->raw_rpm[i];
        m->current[i] = gc->raw_current[i];
        m->temp[i] = gc->temp[i];
        m->age_ms[i] = gc->have_angle[i] ? (now_us - gc->last_fb_us[i]) / 1000u : 0xffffffffu;
    }
    m->reserved[0] = gc->hold_input_lost ? 1u : 0u;
#if defined(GC_POSITION_POLICY)
    {
        volatile GantryExtMailbox *e = &g_gantry_ext;
        e->move_result = gc->move_result;
        e->move_reject = gc->move_reject;
        e->move_done_mask = gc->move_done_mask;
        e->move_group = gc->move_group;
        e->move_elapsed_ms = gc->move_elapsed_us / 1000u;
        for (unsigned i = 0; i < 3; ++i) {
            e->move_target[i] = clamp_i32(gc->move_target[i]);
            e->axis_ilim[i] = clamp_i32(gc->axis_ilim[i]);
        }
        e->lift_diff_base = clamp_i32(gc->lift_diff_base);
        e->lift_diff_now = clamp_i32(gc->lift_diff_now);
        e->rpm_param = clamp_i32(gc->rpm_param);
        e->current_param = clamp_i32(gc->current_param);
        e->sync_limit = clamp_i32(gc->sync_limit);
        e->move_reject_seq = gc->move_reject_seq;
        e->need_fresh_cmd = gc->need_fresh_cmd ? 1u : 0u;
        e->hold_mask = gc->hold_mask;
        e->move_mask = gc->move_mask;
        for (unsigned i = 0; i < 3; ++i) {
            e->move_req_target[i] = clamp_i32(gc->move_req_target[i]);
            e->move_ref[i] = clamp_i32(gc->move_ref[i]);
            e->pos_kp_m[i] = clamp_i32(gc->pos_kp[i] * 1000.0f);
            e->pos_kd_m[i] = clamp_i32(gc->pos_kd[i] * 1000.0f);
            e->vel_kff_m[i] = clamp_i32(gc->vel_kff[i] * 1000.0f);
            e->vel_kp_m[i] = clamp_i32(gc->vel_kp[i] * 1000.0f);
            e->vel_ki_m[i] = clamp_i32(gc->vel_ki[i] * 1000.0f);
            e->hold_kp_m[i] = clamp_i32(gc->hold_kp[i] * 1000.0f);
            e->hold_ki_m[i] = clamp_i32(gc->hold_ki[i] * 1000.0f);
            e->hold_kv_m[i] = clamp_i32(gc->hold_kv[i] * 1000.0f);
            e->ff_up[i] = clamp_i32(gc->ff_up[i]);
            e->ff_down[i] = clamp_i32(gc->ff_down[i]);
            e->hold_ff[i] = clamp_i32(gc->hold_ff[i]);
        }
        e->lift_sync_err = clamp_i32(gc->lift_sync_err);
        e->lift_arm_diff = clamp_i32(gc->lift_arm_diff);
        e->move_timeout_ms = gc->move_timeout_us / 1000u;
        e->lift_progress_m = clamp_i32(gc->lift_progress * 1000.0f);
    }
#endif
}

static void process_mailbox_commands(uint32_t now_us)
{
    volatile GantryMailbox *m = &g_gantry;
    const uint32_t seq = m->cmd_seq;
    const uint32_t cmd = m->cmd;
    if (cmd == GC_CMD_NONE) return;
#if defined(GC_POSITION_POLICY)
    /* 先写cmd_seq后写cmd时，cmd_new+seq_old可能被先看到：等于last时直接等待不处理 */
    if (seq == last_cmd_seq) return;
    if ((int32_t)(seq - last_cmd_seq) < 0) {
        m->cmd = GC_CMD_NONE;
        m->status = GC_RES_REJECTED;
        return; /* 拒绝旧序号 */
    }
#else
    if (seq == last_cmd_seq) return;
#endif
    const int32_t a0 = m->arg0, a1 = m->arg1, a2 = m->arg2;
    last_cmd_seq = seq;
    uint32_t res;
    if (cmd == GC_CMD_RESTORE_CAL) {
        int32_t sg[3] = {m->restore_sign[0], m->restore_sign[1], m->restore_sign[2]};
        int32_t zc[3] = {m->restore_zero[0], m->restore_zero[1], m->restore_zero[2]};
        int32_t ll[2] = {m->restore_lift_low[0], m->restore_lift_low[1]};
        int32_t lh[2] = {m->restore_lift_high[0], m->restore_lift_high[1]};
        res = gc_restore_cal(&core, sg, zc, ll, lh, m->restore_ext_low,
                             m->restore_ext_high, m->restore_endpoint_mask, now_us);
    } else {
        res = gc_command(&core, cmd, a0, a1, a2, now_us);
    }
    m->cmd = GC_CMD_NONE;
    m->cmd_ack_seq = seq;
    m->status = res;
    if (core.state == GC_ST_DISABLED || core.state == GC_ST_FAULT) {
        zero_flush = true; zero_flush_ticks = 4;
    }
    gantry_mailbox_publish(&core, now_us);
}

static void service_can_rx(uint32_t now_us)
{
    Mc02CanFrame f;
    while (Mc02Can_TakeRx(&f)) {
        if (f.bus == MC02_CAN_BUS3) { /* 单DAP桥ACK帧交给桥，不参与龙门架控制 */
            gantry_iap_bridge_handle_can(f.id, f.data);
            continue;
        }
        if (f.bus != MC02_CAN_BUS2) continue; /* CAN1/其它被动帧忽略 */
        if (f.id < 0x201u || f.id > 0x203u) continue;
        rx_frames++;
        Mc02C620Feedback fb;
        if (!Mc02Can_DecodeC620(f.id, f.data, &fb)) continue;
        /* ISR时标可能略晚于本拍now，无符号超时比较会回绕误判反馈超时/丢连续 */
        uint32_t rx_us = (uint32_t)f.rx_us;
        if ((int32_t)(rx_us - now_us) > 0) rx_us = now_us;
        gc_feedback(&core, (uint8_t)(f.id - 0x201u), fb.angle_raw, fb.rpm,
                    fb.current_raw, fb.temp_c, rx_us, now_us);
    }
}

static void service_can_tx(bool do_send)
{
    Mc02Can_TxPoll();
    if (tx_pending && !tx_req.Pending) {
        tx_pending = false;
        if (tx_req.Flags & FDCAN_TX_EVENT) tx_done++;
        else tx_fail++;
    }
    if (!do_send) return;
    const bool active = (core.state == GC_ST_ARMED || core.state == GC_ST_JOG ||
                         core.state == GC_ST_STOPPING || core.state == GC_ST_HOLD ||
                         core.state == GC_ST_MOVE ||
                         (core.state == GC_ST_FAULT && core.fault_descend));
    if (!active && !zero_flush) return;
    if (tx_req.Pending) return;
    int16_t gantry[3] = {0, 0, 0};
    if (active) {
        for (unsigned i = 0; i < 3; ++i) gantry[i] = (int16_t)core.out_current[i];
    }
    uint8_t grp200[8], grp1ff[8];
    Mc02Can_BuildCan2Frames(gantry, 0, 0, grp200, grp1ff);
    if (Mc02Can_SendRequest(MC02_CAN_BUS2, 0x200u, 8u, grp200, &tx_req) == HAL_OK) {
        tx_pending = true;
        tx_frames++;
    }
    if (!active && zero_flush) {
        if (zero_flush_ticks) --zero_flush_ticks;
        if (zero_flush_ticks == 0) zero_flush = false;
    }
}

#if defined(GC_POSITION_POLICY)
static void gantry_log_append(const GantryCore *gc, uint32_t now_us)
{
    volatile GantryLogHeader *h = &g_gantry_log_hdr;
    if (h->magic != GC_LOG_MAGIC || h->capacity == 0u) return;
    uint32_t idx = h->head;
    if (idx >= h->capacity) idx = 0u;
    volatile GantryLogRecord *r = &g_gantry_log[idx];
    r->time_ms = now_us / 1000u;
    r->flags = ((uint32_t)gc->state & 0xFFu) |
               (((uint32_t)gc->fault & 0xFFu) << 8) |
               (((uint32_t)gc->move_result & 0xFFu) << 16) |
               (((uint32_t)gc->move_reject & 0xFFu) << 24);
    r->tx_frames = tx_frames; r->tx_done = tx_done; r->tx_fail = tx_fail;
    for (unsigned i = 0; i < 3; ++i) {
        r->pos[i] = clamp_i32(gc_phys_pos(gc, (uint8_t)i));
        r->target[i] = clamp_i32(gc->log_target[i]);
        r->vref[i] = clamp_i32(gc->vref[i]);
        r->vphys[i] = clamp_i32(gc->v_phys[i]);
        r->kff[i] = clamp_i32(gc->log_kff[i]);
        r->pi[i] = clamp_i32(gc->log_pi[i]);
        r->sync[i] = clamp_i32(gc->log_sync[i]);
        r->u_before[i] = clamp_i32(gc->log_u_before[i]);
        r->u_after[i] = clamp_i32(gc->log_u_after[i]);
        r->fb_cur[i] = gc->raw_current[i];
        r->fb_rpm[i] = gc->raw_rpm[i];
        const uint32_t age = gc->have_angle[i] ? (now_us - gc->last_fb_us[i]) / 1000u : 0xFFFFFFu;
        r->aux[i] = (age & 0xFFFFFFu) | ((uint32_t)(gc->temp[i] & 0xFF) << 24);
    }
    r->lift_diff = clamp_i32(gc->lift_diff_now);
    idx = (idx + 1u) % h->capacity;
    h->head = idx;
    if (h->count < h->capacity) h->count++;
    h->total++;
}
#endif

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
    gc_init(&core);
    gantry_mailbox_init();
    gantry_iap_bridge_init();
    const uint32_t t0 = (uint32_t)Mc02Can_TimeUs64();
    uint32_t tick_next = t0 + GC_TICK_US;
    for (;;) {
        const uint32_t now = (uint32_t)Mc02Can_TimeUs64();
        Mc02Can_Poll();
        gantry_iap_bridge_poll(now);
        process_mailbox_commands(now);
        service_can_rx(now);
        bool tick_now = false;
        if ((int32_t)(now - tick_next) >= 0) {
            tick_next += GC_TICK_US;
            if ((int32_t)(now - tick_next) >= (int32_t)GC_TICK_US) tick_next = now + GC_TICK_US;
            const uint32_t hb = g_gantry.hb_seq;
            const int32_t ja = g_gantry.jog_axis, jd = g_gantry.jog_dir;
            const int32_t jr = g_gantry.jog_rpm, jc = g_gantry.jog_current;
            gc_tick(&core, now, hb, ja, jd, jr, jc);
#if defined(GC_POSITION_POLICY)
            gantry_log_append(&core, now);
#endif
            if (core.state != prev_state) {
                if (core.state == GC_ST_DISABLED || core.state == GC_ST_FAULT) {
                    zero_flush = true; zero_flush_ticks = 4;
                }
                prev_state = core.state;
            }
            gantry_mailbox_publish(&core, now);
            tick_now = true;
        }
        service_can_tx(tick_now);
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
