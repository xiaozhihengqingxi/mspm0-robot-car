#include "uart.h"

/*===========================================================================
 * 串口基础收发
 *   K230 那套帧解析已经跟着摄像头一起拆掉了，
 *   这里只留最底层的三个发送函数，后面接什么模块再单独写解析。
 *===========================================================================*/

void uart_sendchar(UART_Regs *uart, uint8_t text)
{
    DL_UART_transmitDataBlocking(uart, text);
}

void uart_sendstr(UART_Regs *uart, const char *str)
{
    while(*str)
    {
        uart_sendchar(uart, (uint8_t)*str);
        str++;
    }
}

void uart_sendbuffer(UART_Regs *uart, const uint8_t *buf, const uint8_t l)
{
    for(uint8_t i = 0; i < l; i++)
    {
        uart_sendchar(uart, buf[i]);
    }
}
