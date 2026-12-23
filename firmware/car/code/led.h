#ifndef __LED_H__
#define __LED_H__

#include "headfile.h"

/*===========================================================================
 * RGB 颜色（共阳接 +5V，所以是低电平点亮）
 *===========================================================================*/
#define BLACK     0b000   // 全灭
#define RED       0b100   // 红亮
#define GREEN     0b010   // 绿亮
#define BLUE      0b001   // 蓝亮
#define YELLOW    0b110   // 红+绿 黄
#define MAGENTA   0b101   // 红+蓝 品红
#define CYAN      0b011   // 绿+蓝 青色
#define WHITE     0b111   // 三色全亮 白

/*===========================================================================
 * 对外接口
 *   led_show(1~3, 1=亮 0=灭)
 *   rgb_show(BLACK / RED / ...)
 *===========================================================================*/
void rgb_show(uint8_t color);
void led_show(uint8_t led, uint8_t mode);

/* 七色轮转：每隔 period_ms 换一个颜色
 *   左右转的时候用它做"七彩闪烁" */
void rgb_rainbow(uint32_t period_ms);

#endif
