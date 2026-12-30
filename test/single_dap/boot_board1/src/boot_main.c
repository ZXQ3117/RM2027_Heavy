/* TASK-029 单DAP：板1常驻引导（H723，CAN3标准帧IAP，双槽/状态记录/失败回滚） */
#include "main.h"
#include "fdcan.h"
#include "iap_core.h"
#include <string.h>


extern FDCAN_HandleTypeDef hfdcan3;
static const uint8_t *const g_flash = (const uint8_t *)IAP_FLASH_BASE;
static __attribute__((aligned(32))) uint8_t g_word[32];

void Error_Handler(void) { __disable_irq(); for (;;) {} }
void SysTick_Handler(void) { HAL_IncTick(); }

void SystemClock_Config(void)
{
    RCC_OscInitTypeDef o = {0};
    RCC_ClkInitTypeDef c = {0};
    HAL_PWREx_ConfigSupply(PWR_LDO_SUPPLY);
    __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE0);
    while (!__HAL_PWR_GET_FLAG(PWR_FLAG_VOSRDY)) {}
    o.OscillatorType = RCC_OSCILLATORTYPE_HSE; o.HSEState = RCC_HSE_ON;
    o.PLL.PLLState = RCC_PLL_ON; o.PLL.PLLSource = RCC_PLLSOURCE_HSE;
    o.PLL.PLLM = 2; o.PLL.PLLN = 40; o.PLL.PLLP = 1; o.PLL.PLLQ = 6; o.PLL.PLLR = 2;
    o.PLL.PLLRGE = RCC_PLL1VCIRANGE_3; o.PLL.PLLVCOSEL = RCC_PLL1VCOWIDE; o.PLL.PLLFRACN = 0;
    if (HAL_RCC_OscConfig(&o) != HAL_OK) Error_Handler();
    c.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2 |
                  RCC_CLOCKTYPE_D3PCLK1 | RCC_CLOCKTYPE_D1PCLK1;
    c.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK; c.SYSCLKDivider = RCC_SYSCLK_DIV1;
    c.AHBCLKDivider = RCC_HCLK_DIV2; c.APB3CLKDivider = RCC_APB3_DIV2; c.APB1CLKDivider = RCC_APB1_DIV2;
    c.APB2CLKDivider = RCC_APB2_DIV2; c.APB4CLKDivider = RCC_APB4_DIV2;
    if (HAL_RCC_ClockConfig(&c, FLASH_LATENCY_3) != HAL_OK) Error_Handler();
}

static bool flash_erase_slot(void *ctx, uint8_t slot)
{
    (void)ctx;
    if (slot > 1u) return false;
    FLASH_EraseInitTypeDef e = {0};
    e.TypeErase = FLASH_TYPEERASE_SECTORS;
    e.Banks = FLASH_BANK_1;
    e.Sector = (slot == 0u) ? FLASH_SECTOR_1 : FLASH_SECTOR_4;
    e.NbSectors = 3u;
    e.VoltageRange = FLASH_VOLTAGE_RANGE_3;
    uint32_t err = 0;
    if (HAL_FLASH_Unlock() != HAL_OK) return false;
    HAL_StatusTypeDef st = HAL_FLASHEx_Erase(&e, &err);
    HAL_FLASH_Lock();
    return st == HAL_OK && err == 0xFFFFFFFFu;
}

static bool flash_program32(void *ctx, uint32_t address, const uint8_t data[32])
{
    (void)ctx;
    if ((address & 31u) || address < IAP_FLASH_BASE + IAP_BOOT_SIZE ||
        address >= IAP_STATE_BASE + IAP_STATE_SIZE) return false;
    memcpy(g_word, data, 32u);
    if (HAL_FLASH_Unlock() != HAL_OK) return false;
    HAL_StatusTypeDef st = HAL_FLASH_Program(FLASH_TYPEPROGRAM_FLASHWORD, address, (uint32_t)g_word);
    HAL_FLASH_Lock();
    if (st != HAL_OK) return false;
    __DSB(); __ISB();
    return memcmp((const void *)address, g_word, 32u) == 0;
}

static bool flash_write_state(void *ctx, const IapState *st)
{
    (void)ctx;
    uint32_t idx = 0, seq = 0;
    if (!iap_state_next_record((const uint8_t *)(IAP_STATE_BASE), &idx, &seq)) return false;
    uint8_t rec[IAP_STATE_RECORD_SIZE];
    iap_state_encode(st, rec);
    return flash_program32(NULL, IAP_STATE_BASE + idx * IAP_STATE_RECORD_SIZE, rec);
}

static void can3_start(void)
{
    if (HAL_FDCAN_ConfigGlobalFilter(&hfdcan3, FDCAN_ACCEPT_IN_RX_FIFO0, FDCAN_REJECT,
                                     FDCAN_REJECT_REMOTE, FDCAN_REJECT_REMOTE) != HAL_OK) Error_Handler();
    if (HAL_FDCAN_Start(&hfdcan3) != HAL_OK) Error_Handler();
}

static bool can3_send_ack(uint8_t op, uint32_t arg, uint32_t status)
{
    uint8_t data[8];
    iap_can_encode(arg, status, data);
    FDCAN_TxHeaderTypeDef th = {0};
    th.Identifier = iap_can_ack_id(op);
    th.IdType = FDCAN_STANDARD_ID;
    th.TxFrameType = FDCAN_DATA_FRAME;
    th.DataLength = FDCAN_DLC_BYTES_8;
    th.FDFormat = FDCAN_CLASSIC_CAN;
    const uint32_t t0 = HAL_GetTick();
    while (HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan3) == 0u) {
        if ((uint32_t)(HAL_GetTick() - t0) > 20u) return false;
    }
    return HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan3, &th, data) == HAL_OK;
}

static void launch_slot(uint8_t slot)
{
    uint32_t sb, ab;
    if (iap_slot_base(slot, &sb, &ab) == 0xFFu) Error_Handler();
    (void)HAL_FDCAN_Stop(&hfdcan3);
    __disable_irq();
    SysTick->CTRL = 0; SysTick->VAL = 0; SysTick->LOAD = 0;
    SCB->ICSR = SCB_ICSR_PENDSTCLR_Msk | SCB_ICSR_PENDSVCLR_Msk;
    for (unsigned i = 0; i < 8u; ++i) { NVIC->ICER[i] = UINT32_MAX; NVIC->ICPR[i] = UINT32_MAX; }
    SCB->VTOR = ab;
    __DSB(); __ISB();
    const uint32_t *vec = (const uint32_t *)ab;
    __asm volatile("msr msp, %0\n cpsie i\n bx %1" :: "r"(vec[0]), "r"(vec[1]) : "memory");
    __builtin_unreachable();
}

int main(void)
{
    HAL_Init();
    SystemClock_Config();
    MX_FDCAN3_Init();
    can3_start();
    IapFlashOps ops = {.ctx = NULL, .erase_slot = flash_erase_slot, .program32 = flash_program32,
                       .write_state = flash_write_state};
    IapUpdate update;
    iap_update_init(&update, g_flash, &ops);
    IapBootPlan plan;
    iap_boot_plan(g_flash, IAP_ROLE_BOARD1, &plan);
    if (plan.write_state && !flash_write_state(NULL, &plan.next_state)) Error_Handler();
    const bool can_boot = plan.boot;
    const uint8_t boot_slot = plan.slot;
    const uint32_t window_ms = (plan.write_state && !plan.next_state.confirmed) ? 150u : 3000u;
    const uint32_t start = HAL_GetTick();
    bool locked = !can_boot;
    for (;;) {
        const uint32_t now = HAL_GetTick();
        if (can_boot && !locked && (uint32_t)(now - start) >= window_ms) launch_slot(boot_slot);
        FDCAN_RxHeaderTypeDef rh;
        while (HAL_FDCAN_GetRxFifoFillLevel(&hfdcan3, FDCAN_RX_FIFO0) > 0u) {
            uint8_t data[8] = {0};
            if (HAL_FDCAN_GetRxMessage(&hfdcan3, FDCAN_RX_FIFO0, &rh, data) != HAL_OK) break;
            if (rh.IdType != FDCAN_STANDARD_ID || rh.RxFrameType != FDCAN_DATA_FRAME ||
                rh.FDFormat != FDCAN_CLASSIC_CAN || rh.DataLength != FDCAN_DLC_BYTES_8) continue;
            if (rh.Identifier < iap_can_req_id(IAP_OP_HELLO) || rh.Identifier > iap_can_req_id(IAP_OP_FINISH))
                continue;
            const uint8_t op = (uint8_t)(rh.Identifier - IAP_CAN_REQ_BASE);
            uint32_t arg = 0, val = 0;
            iap_can_decode(data, &arg, &val);
            if (op == IAP_OP_HELLO) locked = true;
            const uint32_t status = iap_update_command(&update, op, arg, val);
            (void)can3_send_ack(op, arg, status);
            if (update.reset_after) {
                HAL_Delay(20);
                NVIC_SystemReset();
            }
        }
    }
}
