/* TASK-029 板1（底盘）：CAN1 四麦轮（C620 0x200）、CAN2 五达妙（原CAN3迁移）、CAN3 板间链路
 * 首轮脚手架：仅板间心跳/请求与只读诊断，上电默认不发任何电机指令。 */
#include "dual_common.h"
#include "main.h"
#include "fdcan.h"
#include "gpio.h"
#include <stdio.h>
void SystemClock_Config(void); void MPU_Config(void);
int main(void)
{
    MPU_Config(); HAL_Init(); SystemClock_Config(); MX_GPIO_Init();
    dual_hw_init();
    MbLink link; uint32_t t0 = dual_now_us();
    mb_link_init(&link, MB_BOARD1, t0);
    mb_link_set_board1_request(&link, MB_REQ_STATUS);
    dual_uart_printf("\r\nMC02 BOARD1 READY (TASK-029 scaffold): CAN1 wheels, CAN2 Damiao, CAN3 link\r\n");
    uint32_t last_print = 0, last = 0;
    for (;;) {
        const uint32_t now = dual_now_us();
        if ((uint32_t)(now - last) >= 1000u) {
            last = now;
            (void)dual_link_service(&link, now);
        }
        if ((uint32_t)(now - last_print) >= 500000u) {
            last_print = now;
            dual_uart_printf("B1LINK,%u,flags=0x%02X,fault=%u,echo=%u,rx=%lu,dup=%lu,bad=%lu,to=%lu,tx=%lu\r\n",
                             (unsigned)link.peer_online, (unsigned)link.rx_flags, (unsigned)link.rx_fault,
                             (unsigned)link.rx_echo, (unsigned long)link.rx_frames,
                             (unsigned long)link.rx_duplicates, (unsigned long)link.rx_bad,
                             (unsigned long)link.rx_timeouts, (unsigned long)link.tx_frames);
        }
        dual_uart_poll();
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
