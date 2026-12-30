#ifndef HOST_USART_H
#define HOST_USART_H  /*!< 防止重复包含 usart.h。 */
#include "stm32h7xx_hal.h"
extern UART_HandleTypeDef huart5;
typedef struct { uint32_t ISR; uint32_t TDR; uint32_t CR1; uint32_t RDR; uint32_t ICR; uint32_t RQR; } HostUsart;
enum { USART1_IRQn = 37 };
#define USART_CR1_TXEIE_TXFNFIE (1U << 7) /*!< 主机模拟 USART1 发送寄存器空中断使能位。 */
#define USART_CR1_RXNEIE_RXFNEIE (1U << 5) /*!< 主机模拟 USART1 接收非空中断使能位。 */
#define USART_ISR_TXE_TXFNF 1U  /*!< 主机测试模拟的发送寄存器可写标志，置位时可写入下一字节。 */
#define USART_ISR_PE 0x01U
#define USART_ISR_FE 0x02U
#define USART_ISR_NE 0x04U
#define USART_ISR_ORE 0x08U
#define USART_ISR_RXNE_RXFNE 0x20U
#define USART_ICR_PECF 0x01U
#define USART_ICR_FECF 0x02U
#define USART_ICR_NECF 0x04U
#define USART_ICR_ORECF 0x08U
#define USART_RQR_RXFRQ 0x08U
/** @brief 验证串口中断号、抢占优先级及子优先级。 */
void HAL_NVIC_SetPriority(int irq, uint32_t priority, uint32_t sub);
/** @brief 记录启用的模拟中断号。 */
void HAL_NVIC_EnableIRQ(int irq);
extern HostUsart hostUsart1;
#define USART1 (&hostUsart1)  /*!< 主机测试使用的模拟 USART1 寄存器地址。 */
#endif
