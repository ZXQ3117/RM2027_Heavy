/**
  * @file    test_uart_rx_bridge.c
  * @brief   板2单DAP桥串口接收环(2048)与二进制响应写回主机回归。
  */
#include "Uart1_Buffer.h"
#include "usart.h"
#include "../Host_Trace/HostTrace.h"
#include <stdio.h>
#include <string.h>

HostUsart hostUsart1;
static int enabledIrq;

void HAL_NVIC_SetPriority(int irq, uint32_t priority, uint32_t sub)
{
    HOST_ASSERT(irq == USART1_IRQn && priority == 6U && sub == 0U);
}
void HAL_NVIC_EnableIRQ(int irq) { enabledIrq = irq; }

static void rx_byte(uint8_t b, uint32_t flags)
{
    hostUsart1.ISR = USART_ISR_RXNE_RXFNE | flags;
    hostUsart1.RDR = b;
    USART1_IRQHandler();
    hostUsart1.ISR = 0;
}

int main(void)
{
    memset(&hostUsart1, 0, sizeof hostUsart1);
    Uart1Buffer_Init();
    HOST_ASSERT(enabledIrq == USART1_IRQn);
    HOST_ASSERT((hostUsart1.CR1 & USART_CR1_RXNEIE_RXFNEIE) != 0U);
    HOST_ASSERT((hostUsart1.CR1 & USART_CR1_TXEIE_TXFNFIE) == 0U);

    HOST_STEP("接收2047字节环形缓冲顺序与容量");
    for (unsigned i = 0; i < 2047u; ++i) rx_byte((uint8_t)(i * 37u + 11u), 0U);
    for (unsigned i = 0; i < 2047u; ++i) {
        const int c = Uart1Buffer_ReadByte();
        HOST_ASSERT(c == (int)(uint8_t)(i * 37u + 11u));
    }
    HOST_ASSERT(Uart1Buffer_ReadByte() == -1);

    HOST_STEP("溢出丢字节并报-2，随后清空积压可恢复");
    for (unsigned i = 0; i < 2048u; ++i) rx_byte((uint8_t)i, 0U);
    HOST_ASSERT(Uart1Buffer_ReadByte() == -2);
    HOST_ASSERT(Uart1Buffer_ReadByte() == -1);
    rx_byte(0xE7u, 0U);
    HOST_ASSERT(Uart1Buffer_ReadByte() == 0xE7);
    HOST_ASSERT(Uart1Buffer_ReadByte() == -1);

    HOST_STEP("硬件错误标志清ICR并丢弃故障字节");
    rx_byte(0x55u, USART_ISR_ORE | USART_ISR_FE | USART_ISR_NE);
    HOST_ASSERT(hostUsart1.ICR == (USART_ICR_ORECF | USART_ICR_FECF | USART_ICR_NECF));
    HOST_ASSERT(Uart1Buffer_ReadByte() == -2);
    HOST_ASSERT(Uart1Buffer_ReadByte() == -1);

    HOST_STEP("二进制16字节响应整段入队并按TXE中断原样发送");
    const uint8_t resp[16] = {0xE7,0xB1,0x81,0x00,0x34,0x12,0x00,0x00,
                              0x00,0x00,0x00,0x00,0xAA,0xBB,0xCC,0xDD};
    Uart1Buffer_WriteBytes(resp, sizeof resp);
    Uart1Buffer_Poll();
    HOST_ASSERT((hostUsart1.CR1 & USART_CR1_TXEIE_TXFNFIE) != 0U);
    for (unsigned i = 0; i < 16u; ++i) {
        hostUsart1.ISR = USART_ISR_TXE_TXFNF;
        hostUsart1.TDR = 0xFFFFFFFFu;
        USART1_IRQHandler();
        HOST_ASSERT(hostUsart1.TDR == resp[i]);
    }
    HOST_ASSERT((hostUsart1.CR1 & USART_CR1_TXEIE_TXFNFIE) == 0U);

    puts("ok uart1 rx bridge buffer");
    return 0;
}
