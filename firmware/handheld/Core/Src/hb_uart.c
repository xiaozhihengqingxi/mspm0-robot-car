#include "hb_uart.h"
#include "usart.h"

/*===========================================================================
 * 手持端蓝牙发送
 *   usart.c 里 CubeMX 已经定义了 huart1（USART1，9600 8N1）
 *   直接用阻塞发送，一次几个字节，不用担心卡住
 *===========================================================================*/

void HB_SendChar(uint8_t c)
{
    HAL_UART_Transmit(&huart1, &c, 1, 20);
}

void HB_SendStr(const char *s)
{
    while (*s)
    {
        HAL_UART_Transmit(&huart1, (uint8_t *)s, 1, 20);
        s++;
    }
}

/*===========================================================================
 * 清空接收寄存器
 *   手持端不用收数据，但必须把收到的读掉，否则：
 *     1. RXNE 一直置位，后面的字节全部丢掉
 *     2. HC-05 的缓冲区越堆越满，最后整条透传通道卡死
 *===========================================================================*/
void HB_DrainRx(void)
{
    volatile uint32_t dummy;

    /* 每读一次 DR 就清一次 RXNE，读到没有为止 */
    while (__HAL_UART_GET_FLAG(&huart1, UART_FLAG_RXNE) != RESET)
    {
        dummy = huart1.Instance->DR;
        (void)dummy;
    }

    /* 万一已经溢出过，把溢出标志清掉，不然会一直卡在错误状态 */
    if (__HAL_UART_GET_FLAG(&huart1, UART_FLAG_ORE) != RESET)
    {
        __HAL_UART_CLEAR_OREFLAG(&huart1);
    }
}
