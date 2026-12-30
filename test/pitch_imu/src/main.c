/* TASK-036 MC02 板2 Pitch / BMI088 专项
 * pitch_readonly: CAN1/2 禁发，只读 CAN2 0x205 Pitch / 0x206 自锁，采集 BMI088，经SWD邮箱读状态/标定上下限位。
 * pitch_control: 在 readonly 基础上允许已确认模式的 Pitch 指令(0x1FE/0x1FF 槽1)与零帧；禁止发送 0x200，自锁槽2恒零。
 * 默认失能/UNKNOWN；急停/硬故障锁存并只发零帧；禁止自动慢降/自动重新使能。 */
#include "main.h"
#include "fdcan.h"
#include "gpio.h"
#include "Board/Mc02CanBus.h"
#include "pitch_core.h"
#include "pitch_mailbox.h"
#include "pitch_iap_bridge.h"
#include "bmi088.h"
#include <math.h>
#include <string.h>

void SystemClock_Config(void);
void MPU_Config(void);
volatile PitchMailbox g_pitch;
static PitchCore core;
static Bmi088Imu imu;
static uint32_t hb_last_seq;
static uint32_t cmd_last_seq;
static uint32_t cal_save_count, cal_save_ok, cal_load_ok;
#define PITCH_CAL_ADDR 0x08020000u
#define PITCH_CAL_MAGIC 0x5049434Cu
#define PITCH_CAL_VERSION 1u
#if !defined(PITCH_READONLY_BUILD)
static Mc02CanTxRequest tx_req;
static bool tx_pending;
#endif
static uint32_t tx_frames, tx_ok, tx_fail, tx_last_id, rx_frames;

static int32_t rad_to_mrad(float v)
{
    if (!isfinite(v)) return 0;
    float x = v * 1000.0f;
    if (x > 2.0e9f) x = 2.0e9f;
    if (x < -2.0e9f) x = -2.0e9f;
    return (int32_t)lroundf(x);
}

static uint32_t cal_crc32(const uint8_t *p, uint32_t n)
{
    uint32_t crc = 0xFFFFFFFFu;
    while (n--) { crc ^= *p++; for (int i = 0; i < 8; ++i) crc = (crc >> 1) ^ ((crc & 1u) ? 0xEDB88320u : 0u); }
    return ~crc;
}
static void put32(uint8_t *p, uint32_t v) { p[0]=(uint8_t)v; p[1]=(uint8_t)(v>>8); p[2]=(uint8_t)(v>>16); p[3]=(uint8_t)(v>>24); }
static uint32_t get32(const uint8_t *p) { return (uint32_t)p[0] | ((uint32_t)p[1]<<8) | ((uint32_t)p[2]<<16) | ((uint32_t)p[3]<<24); }
static bool pitch_cal_save(const PitchCore *c)
{
    PitchCal cal; pitch_core_export_cal(c, &cal);
    static __attribute__((aligned(32))) uint8_t rec[32];
    memset(rec, 0xFF, sizeof rec);
    uint32_t flags = (cal.zero_valid ? 1u : 0u) | (cal.zero_raw_valid ? 2u : 0u) |
                     (cal.low_recorded ? 4u : 0u) | (cal.high_recorded ? 8u : 0u) |
                     (cal.limits_valid ? 16u : 0u);
    put32(rec + 0, PITCH_CAL_MAGIC);
    put32(rec + 4, PITCH_CAL_VERSION);
    put32(rec + 8, flags);
    put32(rec + 12, (uint32_t)(int32_t)cal.direction);
    put32(rec + 16, cal.zero_raw);
    put32(rec + 20, (uint32_t)(int32_t)lroundf(cal.angle_min_rad * 1000.0f));
    put32(rec + 24, (uint32_t)(int32_t)lroundf(cal.angle_max_rad * 1000.0f));
    /* CRC over first 24 bytes stored at offset24? need 32 bytes: use separate layout */
    /* Re-layout: magic0 version4 flags8 dir12 zero_raw16 min20 max24 crc28 */
    put32(rec + 28, 0u);
    put32(rec + 28, cal_crc32(rec, 28u));
    FLASH_EraseInitTypeDef e = {0};
    e.TypeErase = FLASH_TYPEERASE_SECTORS; e.Banks = FLASH_BANK_1;
    e.Sector = FLASH_SECTOR_1; e.NbSectors = 1u; e.VoltageRange = FLASH_VOLTAGE_RANGE_3;
    uint32_t err = 0;
    if (HAL_FLASH_Unlock() != HAL_OK) return false;
    HAL_StatusTypeDef st = HAL_FLASHEx_Erase(&e, &err);
    if (st == HAL_OK && err == 0xFFFFFFFFu)
        st = HAL_FLASH_Program(FLASH_TYPEPROGRAM_FLASHWORD, PITCH_CAL_ADDR, (uint32_t)rec);
    HAL_FLASH_Lock();
    __DSB(); __ISB();
    bool ok = (st == HAL_OK) && (memcmp((const void *)PITCH_CAL_ADDR, rec, 32u) == 0);
    cal_save_count++; cal_save_ok = ok ? 1u : 0u;
    return ok;
}
static bool pitch_cal_load(PitchCore *c)
{
    const uint8_t *r = (const uint8_t *)PITCH_CAL_ADDR;
    if (get32(r) != PITCH_CAL_MAGIC || get32(r + 4) != PITCH_CAL_VERSION) return false;
    if (get32(r + 28) != cal_crc32(r, 28u)) return false;
    uint32_t flags = get32(r + 8);
    PitchCal cal;
    cal.zero_valid = (flags & 1u) ? 1u : 0u;
    cal.zero_raw_valid = (flags & 2u) ? 1u : 0u;
    cal.low_recorded = (flags & 4u) ? 1u : 0u;
    cal.high_recorded = (flags & 8u) ? 1u : 0u;
    cal.limits_valid = (flags & 16u) ? 1u : 0u;
    cal.direction = (int32_t)get32(r + 12);
    cal.zero_raw = (uint16_t)(get32(r + 16) & 8191u);
    cal.angle_min_rad = (float)(int32_t)get32(r + 20) / 1000.0f;
    cal.angle_max_rad = (float)(int32_t)get32(r + 24) / 1000.0f;
    pitch_core_restore_cal(c, &cal);
    cal_load_ok = 1u;
    return true;
}

static void publish(uint32_t now_us)
{
    volatile PitchMailbox *m = &g_pitch;
    m->magic = PITCH_MAILBOX_MAGIC; m->version = PITCH_MAILBOX_VERSION;
    m->readonly = core.readonly ? 1u : 0u;
    m->state = core.state; m->fault = core.fault;
    m->mode = (uint32_t)core.mode; m->mode_confirmed = core.mode_confirmed ? 1u : 0u;
    m->enabled = core.enabled ? 1u : 0u; m->hb_seq = hb_last_seq;
    m->cmd_ack_seq = cmd_last_seq; m->status = core.enabled ? 1u : 0u;
    m->pitch_angle_mrad = rad_to_mrad(core.pitch_angle_rad);
    m->pitch_vel_mradps = rad_to_mrad(core.pitch_vel_radps);
    m->pitch_raw = core.pitch_angle_raw; m->pitch_rpm = core.pitch_rpm_raw;
    m->pitch_current = core.pitch_current_raw; m->pitch_temp_c = core.pitch_temp_c;
    m->pitch_age_ms = core.have_pitch ? (int32_t)((now_us - core.pitch_last_us) / 1000u) : -1;
    m->pitch_frames = (int32_t)core.pitch_frames; m->pitch_bad = (int32_t)core.pitch_bad;
    m->pitch_zero_valid = core.pitch_zero_valid ? 1u : 0u;
    m->pitch_zero_counts = core.pitch_zero_counts;
    m->limits_valid = core.limits_valid ? 1u : 0u;
    m->low_recorded = core.low_recorded ? 1u : 0u;
    m->high_recorded = core.high_recorded ? 1u : 0u;
    m->angle_min_mrad = rad_to_mrad(core.angle_min_rad);
    m->angle_max_mrad = rad_to_mrad(core.angle_max_rad);
    m->target_mrad = rad_to_mrad(core.target_angle_rad);
    m->vel_ref_mradps = rad_to_mrad(core.vel_ref_radps);
    m->out_cmd = core.out_cmd;
    m->vel_kp_milli = rad_to_mrad(core.vel_kp); m->vel_ki_milli = rad_to_mrad(core.vel_ki);
    m->vel_kff_milli = rad_to_mrad(core.vel_kff); m->angle_kp_milli = rad_to_mrad(core.angle_kp);
    m->angle_kd_milli = rad_to_mrad(core.angle_kd); m->angle_ki_milli = rad_to_mrad(core.angle_ki);
    m->vel_limit_mrad = rad_to_mrad(core.vel_limit); m->out_limit_raw = (int32_t)lroundf(core.out_limit);
    m->velocity_open = core.velocity_open_mode ? 1 : 0; m->target_vel_mradps = rad_to_mrad(core.target_vel_radps);
    m->cal_save_count = (int32_t)cal_save_count; m->cal_save_ok = cal_save_ok; m->cal_load_ok = cal_load_ok;
    m->lock_raw = core.lock_angle_raw; m->lock_rpm = core.lock_rpm_raw;
    m->lock_current = core.lock_current_raw; m->lock_temp_c = core.lock_temp_c;
    m->lock_age_ms = core.have_lock ? (int32_t)((now_us - core.lock_last_us) / 1000u) : -1;
    m->lock_frames = (int32_t)core.lock_frames;
    m->imu_ready = imu.ready ? 1 : 0; m->imu_calibrated = imu.calibrated ? 1 : 0;
    m->imu_valid = imu.valid ? 1 : 0; m->imu_acc_id = imu.accel_id; m->imu_gyro_id = imu.gyro_id;
    m->imu_pitch_mrad = rad_to_mrad(imu.pitch); m->imu_roll_mrad = rad_to_mrad(imu.roll);
    m->imu_yaw_mrad = rad_to_mrad(imu.yaw);
    m->imu_pitch_rate_mradps = rad_to_mrad(imu.pitch_rate);
    m->imu_roll_rate_mradps = rad_to_mrad(imu.roll_rate);
    m->imu_yaw_rate_mradps = rad_to_mrad(imu.yaw_rate);
    m->imu_accel_z_mg = (int32_t)lroundf(imu.accel[2] * 1000.0f / 9.80665f);
    m->imu_samples = (int32_t)imu.samples; m->imu_errors = (int32_t)imu.errors;
    m->tx_frames = tx_frames; m->tx_ok = tx_ok; m->tx_fail = tx_fail; m->tx_last_id = tx_last_id;
    m->rx_frames = rx_frames;
}

static void service_can_rx(uint32_t now_us)
{
    Mc02CanFrame f;
    while (Mc02Can_TakeRx(&f)) {
        rx_frames++;
        if (f.bus == MC02_CAN_BUS3) { pitch_iap_bridge_handle_can(f.id, f.data); continue; }
        if (f.bus != MC02_CAN_BUS2) continue;
        Mc02C620Feedback fb;
        if (f.id == MC02_CAN2_FB_PITCH_GM6020_ID && Mc02Can_DecodeC620(f.id, f.data, &fb))
            pitch_core_on_gm6020(&core, fb.angle_raw, fb.rpm, fb.current_raw, fb.temp_c, now_us);
        else if (f.id == MC02_CAN2_FB_LOCK_M2006_ID && Mc02Can_DecodeC620(f.id, f.data, &fb))
            pitch_core_on_lock(&core, fb.angle_raw, fb.rpm, fb.current_raw, fb.temp_c, now_us);
    }
}

static void process_mailbox(uint32_t now_us)
{
    volatile PitchMailbox *m = &g_pitch;
    if (m->magic != PITCH_MAILBOX_MAGIC) return;
    if (m->hb_seq != hb_last_seq) {
        hb_last_seq = m->hb_seq;
        pitch_core_heartbeat(&core, hb_last_seq, now_us);
    }
    if (m->cmd_seq == cmd_last_seq) return;
    cmd_last_seq = m->cmd_seq;
    uint32_t cmd = m->cmd, a0 = m->arg0, a1 = m->arg1;
    bool ok = false;
    bool save_after = false;
    switch (cmd) {
    case PITCH_CMD_CAPTURE_ZERO: ok = pitch_core_capture_zero(&core, now_us); save_after = ok; break;
    case PITCH_CMD_RECORD_LOW: ok = pitch_core_record_limit(&core, false, now_us); save_after = ok; break;
    case PITCH_CMD_RECORD_HIGH: ok = pitch_core_record_limit(&core, true, now_us); save_after = ok; break;
    case PITCH_CMD_SET_MODE:
        ok = (a1 == PITCH_CMD_MAGIC) && pitch_core_set_mode(&core, (PitchCanMode)a0, true);
        if (ok) Mc02Can_SetCan2PitchMode((Mc02Can2PitchMode)core.mode);
        break;
    case PITCH_CMD_ENABLE: ok = pitch_core_enable(&core, now_us); break;
    case PITCH_CMD_DISABLE: pitch_core_disable(&core, now_us); ok = true; break;
    case PITCH_CMD_ESTOP: pitch_core_estop(&core, now_us); ok = true; break;
    case PITCH_CMD_RESET_FAULT: pitch_core_reset_fault(&core, now_us); ok = true; break;
    case PITCH_CMD_SET_TARGET:
        ok = pitch_core_set_target(&core, (float)(int32_t)a0 / 1000.0f); break;
    case PITCH_CMD_SET_DIR:
        ok = (a1 == PITCH_CMD_MAGIC) && pitch_core_set_direction(&core, (int8_t)(int32_t)a0);
        if (ok) (void)pitch_cal_save(&core);
        break;
    case PITCH_CMD_SET_GAIN: {
        float v = (float)(int32_t)a1 / 1000.0f;
        switch (a0) {
        case 0: core.vel_kp = v; ok = true; break;
        case 1: core.vel_ki = v; ok = true; break;
        case 2: core.vel_kff = v; ok = true; break;
        case 3: core.angle_kp = v; ok = true; break;
        case 4: core.angle_kd = v; ok = true; break;
        case 5: core.angle_ki = v; ok = true; break;
        case 6: core.vel_limit = v; ok = true; break;
        case 7: core.out_limit = (float)(int32_t)a1; ok = true; break;
        case 8: core.angle_i_limit = v; ok = true; break;
        default: break;
        }
        break;
    }
    case PITCH_CMD_SET_VEL_OPEN:
        ok = pitch_core_set_velocity_open(&core, a0 != 0u, (float)(int32_t)a1 / 1000.0f); break;
    case PITCH_CMD_SET_VEL_TARGET:
        ok = pitch_core_set_velocity_target(&core, (float)(int32_t)a0 / 1000.0f); break;
    case PITCH_CMD_SET_LIMITS_MRAD:
        ok = pitch_core_set_limits_rad(&core, (float)(int32_t)a0 / 1000.0f, (float)(int32_t)a1 / 1000.0f);
        save_after = ok; break;
    default: break;
    }
    if (save_after && ok) (void)pitch_cal_save(&core);
    m->cmd = PITCH_CMD_NONE;
    m->cmd_ack_seq = cmd_last_seq;
    m->status = ok ? 1u : 0u;
}

#if !defined(PITCH_READONLY_BUILD)
static void service_can_tx(bool do_send)
{
    Mc02Can_TxPoll();
    if (tx_pending && !tx_req.Pending) {
        tx_pending = false;
        if (tx_req.Flags & FDCAN_TX_EVENT) tx_ok++; else tx_fail++;
    }
    if (!do_send || tx_pending) return;
    const bool zero = pitch_core_should_send_zero(&core);
    if (!core.enabled && !zero) return;
    if (!core.mode_confirmed || core.mode == PITCH_MODE_UNKNOWN) return;
    /* 实测 GM6020 正电压指令使 Pitch 向下(编码器raw增大)；对输出取反使正速度目标→抬头(角度增大) */
    int16_t pitch = core.enabled ? (int16_t)(-core.out_cmd) : 0;
    int16_t gantry_zero[3] = {0, 0, 0};
    uint8_t grp200[8], grp1fe[8], grp1ff[8];
    if (!Mc02Can_BuildCan2UpperFrames(gantry_zero, 0, pitch, (Mc02Can2PitchMode)core.mode,
                                      grp200, grp1fe, grp1ff)) return;
    uint16_t id = (core.mode == PITCH_MODE_CURRENT) ? MC02_CAN2_GROUP_PITCH_CURRENT_ID
                                                    : MC02_CAN2_GROUP_5_8_ID;
    const uint8_t *data = (core.mode == PITCH_MODE_CURRENT) ? grp1fe : grp1ff;
    if (Mc02Can_SendRequest(MC02_CAN_BUS2, id, 8u, data, &tx_req) == HAL_OK) {
        tx_pending = true; tx_frames++; tx_last_id = id;
    }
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
    const uint32_t t0 = (uint32_t)Mc02Can_TimeUs64();
#if defined(PITCH_READONLY_BUILD)
    pitch_core_init(&core, true, t0);
#else
    pitch_core_init(&core, false, t0);
#endif
    pitch_imu_init(&imu, t0);
    pitch_cal_load(&core);
    pitch_iap_bridge_init();
    memset((void *)&g_pitch, 0, sizeof g_pitch);
    g_pitch.magic = PITCH_MAILBOX_MAGIC; g_pitch.version = PITCH_MAILBOX_VERSION; g_pitch.readonly = core.readonly ? 1u : 0u;
    uint32_t last_ctrl_us = t0;
    uint32_t last_imu_us = 0;
    for (;;) {
        const uint32_t now = (uint32_t)Mc02Can_TimeUs64();
        Mc02Can_Poll();
        pitch_iap_bridge_poll(now);
        process_mailbox(now);
        service_can_rx(now);
        if ((uint32_t)(now - last_imu_us) >= 10000u) {
            last_imu_us = now;
            pitch_imu_poll(&imu, now);
        }
        bool ctrl = false;
        if ((uint32_t)(now - last_ctrl_us) >= 1000u) {
            last_ctrl_us = now;
            pitch_core_tick(&core, now, 1000u);
            publish(now);
            ctrl = true;
        }
#if !defined(PITCH_READONLY_BUILD)
        service_can_tx(ctrl);
#else
        (void)ctrl;
#endif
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
