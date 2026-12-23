#include "hc05.h"

#define HC05_UART_INST   UART_0_INST
#define RX_BUF_LEN 128

// 环形接收缓存
volatile uint8_t rxBuf[RX_BUF_LEN];
volatile uint16_t rxIn = 0;
volatile uint16_t rxOut = 0;

// 发送字符串（不变）
void HC05_SendString(char *Buf)
{
    while(*Buf != '\0')
    {
        DL_UART_transmitDataBlocking(HC05_UART_INST, (uint8_t)*Buf);
        Buf++;
    }
}

// 读取缓存里完整数据（非阻塞，主循环调用）
uint16_t HC05_ReadRecv(uint8_t *outBuf, uint16_t maxLen)
{
    uint16_t idx = 0;
    while(rxIn != rxOut && idx < maxLen - 1)
    {
        outBuf[idx++] = rxBuf[rxOut++];
        if(rxOut >= RX_BUF_LEN) rxOut = 0;
    }
    outBuf[idx] = '\0';
    return idx;
}

// UART0 中断回调函数（SysCfg自动生成中断入口）
void UART_0_IRQHandler(void)
{
    uint32_t intStat = DL_UART_getPendingInterrupt(UART_0_INST);
    if(intStat == DL_UART_IIDX_RX)
    {
        uint8_t dat = DL_UART_receiveData(UART_0_INST);
        uint16_t nextIn = rxIn + 1;
        if(nextIn >= RX_BUF_LEN) nextIn = 0;
        if(nextIn != rxOut)
        {
            rxBuf[rxIn] = dat;
            rxIn = nextIn;
        }
    }
    // 不写 DL_UART_clearInterruptStatus，还原旧逻辑
}


//主函数的参考调用格式

        // char recvBuf[128] = {0}; // 每次循环全部置0，无数据时为空串
        // uint16_t len = HC05_ReadRecv((uint8_t *)recvBuf, 128);
    
        // if(len > 0)
        // {
        //     HC05_SendString("receive:");
        //     HC05_SendString(recvBuf);
        //     sprintf(text,"len:%u recv:%s", len, recvBuf);
        // }
        // /* else: 无新数据时不更新 text，保持上次接收内容的显示 */
        // OLED_ShowString(0, 0, (u8 *)text, 16);
        // OLED_Refresh();
        