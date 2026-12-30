/* TASK-020 MC02 无气弹簧双后腿专项固件入口
 * CAN1: 四麦轮反馈被动监测；CAN2: 上装反馈仅消费忽略；CAN3: 右履带1/左履带2
 * + 右后腿3/左后腿4 达妙 (MIT1 Master0，控制/使能/失能仅 3/4；0x7FF/0x33 只读盘点)；
 * 拨弹 ID5 预留，不扫描/不控制。
 * DAP 键鼠邮箱 SWD 输入；日志在 SRAM lns_record 经 SWD 读取；不发送任何上装/行走动力帧。 */
#include "main.h"
#include "fdcan.h"
#include "gpio.h"
#include "Board/Mc02CanBus.h"
#include "lns_control.h"
#include "lns_keyboard.h"
#include "lns_link.h"
#include "lns_log.h"
#include "lns_power.h"
#include "lns_site.h"
#include <math.h>
#include <string.h>

#define MC02_VBAT_DIVIDER 10.090909f /* 候选：C 板 222/22；MC02 PC4 分压待现场核对 */
#define MC02_TX_LIMIT_US 3000u

LnsControl lns_ctrl;
LnsLink lns_link;
LnsFeedback lns_fb;
volatile LnsDapMailbox lns_dap;
volatile uint32_t lns_ticks, lns_tx_errors, lns_rx_errors, lns_other_frames;
volatile uint32_t lns_can2_frames, lns_friction_frames;
volatile uint32_t lns_dap_invalid, lns_dbg_link[8];
static LnsKeyboard kbd;
static LnsPowerModel lns_power_model = {
    .calibrated_chassis = false,
    .calibrated_joint = false,
    .work_w = LNS_POWER_WORK_W,
    .limit_w = LNS_POWER_HARD_W,
};
volatile LnsPowerDomainResult lns_power_chassis, lns_power_joint;

static bool adc_ready;
static float adc_voltage;
volatile uint32_t lns_adc_raw_dbg;
volatile float lns_adc_volt_dbg;
volatile uint32_t lns_adc_ready_dbg;

static void clock_us_init(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    __DSB(); __ISB();
}

/* H7 ADC1_INP4 / PC4 输入电压（裸寄存器，异步 per_ck/16 = 4 MHz） */
static void adc_init(void)
{
    RCC->AHB4ENR |= RCC_AHB4ENR_GPIOCEN;
    (void)RCC->AHB4ENR;
    GPIOC->MODER |= 3u << (4u * 2u);
    RCC->AHB1ENR |= RCC_AHB1ENR_ADC12EN;
    (void)RCC->AHB1ENR;
    RCC->D3CCIPR = (RCC->D3CCIPR & ~RCC_D3CCIPR_ADCSEL) |
                   (2u << RCC_D3CCIPR_ADCSEL_Pos); /* per_ck(HSI 64MHz) */
    ADC12_COMMON->CCR = (ADC12_COMMON->CCR & ~(ADC_CCR_CKMODE | ADC_CCR_PRESC)) |
                        (0u << ADC_CCR_CKMODE_Pos) | (7u << ADC_CCR_PRESC_Pos); /* async /16=4MHz */
    ADC1->CR &= ~ADC_CR_DEEPPWD;
    ADC1->CR |= ADC_CR_ADVREGEN;
    {
        const uint32_t tr = DWT->CYCCNT;
        while ((uint32_t)(DWT->CYCCNT - tr) < 48000u) {} /* ~100us 稳压启动 */
    }
    ADC1->CR |= ADC_CR_ADCAL;
    uint32_t t0 = DWT->CYCCNT;
    while ((ADC1->CR & ADC_CR_ADCAL) && (uint32_t)(DWT->CYCCNT - t0) < 48000000u) {}
    /* 配置必须在 ADEN=0 时写入；ADEN 后写 CFGR/SQR/SMPR 会被忽略 */
    ADC1->CFGR = 0u; /* 16-bit, 单次, 软件触发, 右对齐 */
    ADC1->CFGR2 = 0u;
    ADC1->SMPR1 = (ADC1->SMPR1 & ~ADC_SMPR1_SMP4) | (4u << ADC_SMPR1_SMP4_Pos);
    ADC1->PCSEL_RES0 |= (1u << 4u); /* H7 ADC1 预选通道4(PC4)，否则无模拟输入 */
    ADC1->SQR1 = (4u << ADC_SQR1_SQ1_Pos); /* 通道4/PC4 */
    ADC1->ISR = ADC_ISR_ADRDY;
    ADC1->CR |= ADC_CR_ADEN;
    t0 = DWT->CYCCNT;
    while (!(ADC1->ISR & ADC_ISR_ADRDY) && (uint32_t)(DWT->CYCCNT - t0) < 4800000u) {}
    if (!(ADC1->ISR & ADC_ISR_ADRDY)) return;
    ADC1->ISR = ADC_ISR_EOC | ADC_ISR_EOS;
    adc_ready = true;
    lns_adc_ready_dbg = 1u;
}

static void adc_read(void)
{
    if (!adc_ready) return;
    ADC1->ISR = ADC_ISR_EOC;
    ADC1->CR |= ADC_CR_ADSTART;
    uint32_t t0 = DWT->CYCCNT;
    while (!(ADC1->ISR & ADC_ISR_EOC)) {
        if ((uint32_t)(DWT->CYCCNT - t0) > 48000000u) { adc_ready = false; return; }
    }
    const uint32_t raw = ADC1->DR & 0xFFFFu;
    const float v = (float)raw * 3.3f / 65535.0f * MC02_VBAT_DIVIDER;
    lns_adc_raw_dbg = raw;
    lns_adc_volt_dbg = v;
    lns_adc_ready_dbg = adc_ready ? 2u : 0u;
    if (v > 5.0f && v < 40.0f) adc_voltage = v;
    else adc_ready = false;
}

static void iwdg_start(void)
{
    IWDG1->KR = 0xCCCCu;
    IWDG1->KR = 0xAAAAu;
    IWDG1->KR = 0x5555u;
    IWDG1->PR = 4u;
    while (IWDG1->SR & IWDG_SR_PVU) {}
    IWDG1->RLR = LNS_IWDG_RELOAD;
    while (IWDG1->SR & IWDG_SR_RVU) {}
    IWDG1->KR = 0xAAAAu;
}
static inline void iwdg_feed(void) { IWDG1->KR = 0xAAAAu; }

static uint32_t dap_status_word(const LnsControl *c, const LnsKeyboard *k)
{
    return ((uint32_t)c->stage & 0xffu) |
           (((uint32_t)c->d.first_fault & 0xffu) << 8) |
           (((uint32_t)c->d.fault_side & 0xffu) << 16) |
           ((c->paused ? 1u : 0u) << 24) |
           ((k->armed ? 1u : 0u) << 25) |
           ((k->valid ? 1u : 0u) << 26) |
           ((k->held ? 1u : 0u) << 27) |
           ((c->finalized ? 1u : 0u) << 28) |
           (((c->d.pass != 0) ? 1u : 0u) << 29);
}

static Mc02CanTxRequest tx_req;
static bool tx_pending;
static uint32_t tx_start_us;

static void can_service_tx(uint32_t now_us)
{
    Mc02Can_TxPoll();
    if (tx_pending) {
        if (!tx_req.Pending) {
            tx_pending = false;
            if (tx_req.Flags & FDCAN_TX_EVENT) {
                if (!lns_link_tx_ok(&lns_link, now_us)) {
                    const uint8_t dev = lns_link.index < lns_link.plan.count ?
                        lns_link.plan.frame[lns_link.index].device : 0;
                    lns_link_abort(&lns_link, LNS_RSN_LINK_TIMEOUT, dev, 0);
                    ++lns_tx_errors;
                }
            } else {
                const uint8_t dev = lns_link.index < lns_link.plan.count ?
                    lns_link.plan.frame[lns_link.index].device : 0;
                lns_link_abort(&lns_link, LNS_RSN_TX, dev, 0);
                ++lns_tx_errors;
            }
        } else if ((uint32_t)(now_us - tx_start_us) >= MC02_TX_LIMIT_US) {
            Mc02Can_Abort(&tx_req);
        }
        return;
    }
    if (lns_link.phase != LNS_LINK_NEXT) return;
    const LnsPlanFrame *f = lns_link_submit(&lns_link, now_us);
    if (!f) return;
    if (Mc02Can_SendRequest(LNS_BUS, f->id, f->dlc, f->data, &tx_req) != HAL_OK) {
        lns_link_abort(&lns_link, LNS_RSN_TX, f->device, 0);
        ++lns_tx_errors;
        return;
    }
    tx_pending = true;
    tx_start_us = now_us;
}

static void can_process_rx(uint32_t now_us)
{
    Mc02CanFrame f;
    while (Mc02Can_TakeRx(&f)) {
        /* ISR 时标可能晚于本拍主循环已取的 now_us（未来几微秒），直接用于
         * now_us - stamp_us 无符号比较会回绕误判过期；不得超过本拍控制时基。 */
        uint32_t arrival = (uint32_t)f.rx_us;
        if ((int32_t)(arrival - now_us) > 0) arrival = now_us;
        if (f.bus == MC02_CAN_BUS1) {
            if (f.id >= LNS_WHEEL_FEEDBACK_BASE &&
                f.id < LNS_WHEEL_FEEDBACK_BASE + LNS_WHEEL_COUNT) {
                LnsFrame lf = {.bus = LNS_BUS, .id = f.id, .dlc = f.dlc};
                memcpy(lf.data, f.data, 8);
                lns_decode_wheel(&lns_fb, &lf, arrival);
            } else if (f.id == 0x205u || f.id == 0x206u) {
                ++lns_friction_frames; /* 候选双摩擦轮反馈，仅忽略不影响关节 */
            } else {
                ++lns_other_frames;
                ++lns_rx_errors;
            }
        } else if (f.bus == MC02_CAN_BUS3) {
            if (f.id == LNS_MASTER_ID) {
                LnsFrame lf = {.bus = LNS_BUS, .id = f.id, .dlc = f.dlc};
                memcpy(lf.data, f.data, 8);
                const uint8_t ret = lns_link_reply(&lns_link, &lns_fb, &lf, arrival);
                lns_dbg_link[0] = ret;
                if (ret && lns_link.phase != LNS_LINK_IDLE &&
                    lns_link.plan.batch_kind != LNS_BK_DISABLE) {
                    lns_link_abort(&lns_link, ret, (uint8_t)(f.data[0] & 15u), 0);
                }
            } else {
                ++lns_other_frames;
                ++lns_rx_errors;
            }
        } else if (f.bus == MC02_CAN_BUS2) {
            ++lns_can2_frames; /* 上装被动反馈忽略，不作为关节总线故障 */
        }
    }
}

static void adc_update_voltage(LnsEnv *env)
{
    env->adc_valid = adc_ready;
    env->supply_v = adc_ready ? adc_voltage : 0.0f;
}

void SystemClock_Config(void);
void MPU_Config(void);

int main(void)
{
    MPU_Config();
    HAL_Init();
    SystemClock_Config();
    MX_GPIO_Init();
    MX_FDCAN1_Init();
    MX_FDCAN2_Init();
    MX_FDCAN3_Init();
    clock_us_init();
    const uint32_t reset_csr = RCC->RSR;
    RCC->RSR |= RCC_RSR_RMVF;
    iwdg_start();
    iwdg_feed();

    if (Mc02Can_Init(&hfdcan1, &hfdcan2, &hfdcan3) != HAL_OK) Error_Handler();
    adc_init();
    lns_keyboard_init(&kbd);
    lns_dap.magic = LNS_DAP_MAGIC;
    lns_dap.input = 0;
    lns_dap.status = 0;
    lns_dap.config = 0;
    lns_link_init(&lns_link);
    memset(&lns_fb, 0, sizeof lns_fb);
    lns_control_init(&lns_ctrl, (uint8_t)LNS_SITE_MASK);
    const uint32_t t0 = (uint32_t)Mc02Can_TimeUs64();
    lns_log_init(t0, reset_csr, (uint8_t)LNS_SITE_MASK);

    uint32_t tick_next = t0 + LNS_TICK_US;
    uint32_t reported_events = lns_rx_errors;
    uint32_t last_adc_tick = 0;
    uint32_t prev_bus1_err = 0, prev_bus3_err = 0;

    for (;;) {
        const uint32_t now = (uint32_t)Mc02Can_TimeUs64();
        can_service_tx(now);
        can_process_rx(now);
        lns_link_progress(&lns_link, now);

        if ((int32_t)(now - tick_next) >= 0) {
            tick_next += LNS_TICK_US;
            if ((int32_t)(now - tick_next) >= (int32_t)LNS_TICK_US) tick_next = now + LNS_TICK_US;

            if (last_adc_tick == 0 || (uint32_t)(now - last_adc_tick) >= 20000u) {
                last_adc_tick = now;
                adc_read();
            }
            const volatile Mc02CanStats *st = &g_mc02_can_stats;
            const uint32_t bus1_err = st->rx_rejected[0] + st->rx_queue_drops[0] +
                st->rx_fifo_lost[0] + st->bad_frames[0] + st->bus_offs[0];
            const uint32_t bus3_err = st->rx_rejected[2] + st->rx_queue_drops[2] +
                st->rx_fifo_lost[2] + st->bad_frames[2] + st->bus_offs[2];
            const bool new_can_err = (bus1_err != prev_bus1_err) || (bus3_err != prev_bus3_err);
            prev_bus1_err = bus1_err;
            prev_bus3_err = bus3_err;
            const bool bus_off = st->bus_off[0] || st->bus_off[2];
            const bool fifo_now = st->rx_fifo_lost[0] != 0u || st->rx_fifo_lost[2] != 0u;
            const uint32_t ev_now = lns_rx_errors;

            LnsEnv env = {
                .bus_ok = (ev_now == reported_events) && !new_can_err && !bus_off,
                .bus_off = bus_off,
                .fifo_overflow = fifo_now,
                .rx_errors = lns_rx_errors,
            };
            adc_update_voltage(&env);
            env.power.valid = false;
            env.attitude.valid = false;
            reported_events = ev_now;

            LnsRadioIn rin;
            lns_keyboard_sample(&kbd, lns_dap.input, lns_dap.config, now / 1000u, &rin);
            const uint32_t tick_cyc0 = DWT->CYCCNT;
            lns_control_tick(&lns_ctrl, now, &rin, &env, &lns_fb, &lns_link);
            lns_log_tick(&lns_ctrl, now, &lns_fb, &env);
            {
                LnsWheelPowerInput wp[4];
                for (unsigned wi = 0; wi < 4; ++wi) {
                    wp[wi].current_raw = (float)lns_fb.wheel[wi].current_raw;
                    wp[wi].rpm = lns_fb.wheel[wi].speed_rpm;
                    wp[wi].status_known = true;
                    wp[wi].valid = lns_fb.wheel[wi].valid;
                    wp[wi].fault = lns_fb.wheel[wi].fault;
                    wp[wi].enabled = true;
                    wp[wi].stamp_us = lns_fb.wheel[wi].stamp_us;
                }
                LnsDmPowerInput tr[2], jt[2];
                for (unsigned di = 0; di < 2; ++di) {
                    tr[di].torque_nm = lns_fb.track[di].torque_nm;
                    tr[di].speed_radps = lns_fb.track[di].speed_radps;
                    tr[di].status_known = true;
                    tr[di].valid = lns_fb.track[di].valid;
                    tr[di].fault = lns_fb.track[di].fault;
                    tr[di].enabled = lns_fb.track[di].enabled;
                    tr[di].stamp_us = lns_fb.track[di].stamp_us;
                    jt[di].torque_nm = lns_fb.leg[di].torque_nm;
                    jt[di].speed_radps = lns_fb.leg[di].speed_radps;
                    jt[di].status_known = true;
                    jt[di].valid = lns_fb.leg[di].valid;
                    jt[di].fault = lns_fb.leg[di].fault;
                    jt[di].enabled = lns_fb.leg[di].enabled;
                    jt[di].stamp_us = lns_fb.leg[di].stamp_us;
                }
                LnsPowerSample2 cm = {0}, jm = {0};
                lns_power_eval_chassis(&lns_power_model, wp, tr, jt, &cm, &jm, now,
                                       (LnsPowerDomainResult *)&lns_power_chassis,
                                       (LnsPowerDomainResult *)&lns_power_joint);
            }
            const uint32_t tick_us = (uint32_t)(DWT->CYCCNT - tick_cyc0) / 480u;
            if (!lns_log_is_frozen() && tick_us > lns_record.worst_tick_us)
                lns_record.worst_tick_us = tick_us;
            if (!lns_log_is_frozen() && st->rx_queue_peak[2] > lns_record.rxq_peak)
                lns_record.rxq_peak = st->rx_queue_peak[2];
            lns_dap.status = dap_status_word(&lns_ctrl, &kbd);
            ++lns_ticks;
            iwdg_feed();
        }
    }
}

void Error_Handler(void)
{
    __disable_irq();
    for (;;) {}
}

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
