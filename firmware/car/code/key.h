#ifndef __KEY_H__
#define __KEY_H__

#include "headfile.h"

/*===========================================================================
 * 按键编号（跟原理图 SW1~SW4 对应）
 *   SW1 = PB4    SW2 = PB5    SW3 = PA10    SW4 = PA11
 *   按下为低电平，板上已经有 100nF 电容，这里再软件消抖 10ms
 *===========================================================================*/
#define KEY_NONE        0
#define KEY_SW1         1
#define KEY_SW2         2
#define KEY_SW3         3
#define KEY_SW4         4

#define KEY_LONG_MS     1000    /* 按住超过 1s 算长按 */

uint8_t key_scan(void);         /* 返回 0~4，0 = 没按键 */
void    key_proc(void);         /* 主循环里调用，内部调 app_key_short / app_key_long */

/* 当前按住的键（0 = 没按键）。主循环里想"按住才干活"直接读这个就行 */
extern uint8_t key_val;

#endif
