#ifndef __HB_UART_H__
#define __HB_UART_H__

#include "main.h"

/*===========================================================================
 * 手持端蓝牙发送（USART1，PA9 = TX，PA10 = RX）
 *   文件名故意没叫 uart.c，避免和 CubeMX 生成的 usart.c 撞名
 *===========================================================================*/

void HB_SendChar(uint8_t c);
void HB_SendStr(const char *s);

/* 把接收寄存器里的东西读掉丢掉
 *   手持端不需要接收蓝牙数据，但如果不读，字节会一直堆着，
 *   HC-05 的透传缓冲区迟早被塞满，然后整条链路卡死。
 *   主循环里每圈调一次。 */
void HB_DrainRx(void);

#endif
