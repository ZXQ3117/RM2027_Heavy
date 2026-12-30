/* TASK-029 单DAP：板1槽应用启动确认（写入sector7状态记录） */
#include "Board_Config.h"
#include "main.h"
#if defined(MC02_SINGLE_DAP_APP)
#include "Common/iap_core.h"
#include "Two_Board_Service.h"
#include <string.h>

static __attribute__((aligned(32))) uint8_t s_word[32];

static bool app_program32(void *ctx, uint32_t address, const uint8_t data[32])
{
    (void)ctx;
    memcpy(s_word, data, 32u);
    if (HAL_FLASH_Unlock() != HAL_OK) return false;
    HAL_StatusTypeDef st = HAL_FLASH_Program(FLASH_TYPEPROGRAM_FLASHWORD, address, (uint32_t)s_word);
    HAL_FLASH_Lock();
    if (st != HAL_OK) return false;
    __DSB(); __ISB();
    return memcmp((const void *)address, s_word, 32u) == 0;
}

static bool app_write_state(void *ctx, const IapState *st)
{
    (void)ctx;
    uint32_t idx = 0, seq = 0;
    if (!iap_state_next_record((const uint8_t *)IAP_STATE_BASE, &idx, &seq)) return false;
    uint8_t rec[IAP_STATE_RECORD_SIZE];
    iap_state_encode(st, rec);
    return app_program32(NULL, IAP_STATE_BASE + idx * IAP_STATE_RECORD_SIZE, rec);
}

static void SingleDapApp_HandleCanFrame(uint16_t id, const uint8_t data[8])
{
    uint32_t arg = 0, value = 0;
    iap_can_decode(data, &arg, &value);
    if (id == iap_can_req_id(IAP_OP_HELLO) && arg == IAP_HELLO_AUTO_ENTER) {
        /* 单DAP升级入口：复位进入板1常驻引导（升级前应已由上层撤销动作许可） */
        NVIC_SystemReset();
    }
}

void SingleDapApp_Init(void)
{
    TwoBoardService_SetIapRxHandler(SingleDapApp_HandleCanFrame);
}

void SingleDapApp_Confirm(void)
{
    const uint8_t *flash = (const uint8_t *)IAP_FLASH_BASE;
    IapState st;
    uint32_t idx = 0;
    if (!iap_state_find_latest(flash + (IAP_STATE_BASE - IAP_FLASH_BASE), &st, &idx)) return;
    if (st.active_slot != (uint8_t)MC02_APP_SLOT || st.confirmed) return;
    if (!iap_slot_valid(flash, IAP_ROLE_BOARD1, st.active_slot)) return;
    (void)iap_confirm_active(flash, app_write_state, NULL);
}
#else
void SingleDapApp_Confirm(void) {}
void SingleDapApp_Init(void) {}
#endif
