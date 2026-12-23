#ifndef __UART_H__
#define __UART_H__

#include "ti_msp_dl_config.h"

/*===========================================================================
 * 串口基础收发
 *   都是阻塞式，发调试信息够用；要收数据就在对应模块里开中断自己组帧
 *===========================================================================*/
void uart_sendchar(UART_Regs *uart, uint8_t text);
void uart_sendstr(UART_Regs *uart, const char *str);
void uart_sendbuffer(UART_Regs *uart, const uint8_t *buf, const uint8_t l);

#endif
