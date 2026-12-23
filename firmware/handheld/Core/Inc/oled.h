#ifndef __OLED_H__
#define __OLED_H__

#include "main.h"

/*===========================================================================
 * 0.96 寸 OLED (SSD1306, 128x64, I2C)
 *   接线：PB6 = SCL，PB7 = SDA，3.3V 供电
 *   7 位地址 0x3C
 *
 * 用法：
 *   OLED_Init();
 *   OLED_Clear();
 *   OLED_ShowString(0, 0, "PITCH -12.3");     // x 是像素(0~127)，row 是行(0~3)
 *   OLED_Refresh();                            // 最后统一刷屏
 *===========================================================================*/

void OLED_Init(void);
void OLED_Clear(void);
void OLED_Refresh(void);

/* x: 像素坐标 0~127（8x16 字体下，一行最多 16 个字符） */
/* row: 行号 0~3                                                  */
void OLED_ShowString(uint8_t x, uint8_t row, char *str);

#endif
