#include "led.h"

/*===========================================================================
 * 三颗普通 LED（低电平点亮）
 *   LED1 = PA24   LED2 = PA22   LED3 = PA15
 *===========================================================================*/
void led_show(uint8_t led, uint8_t mode)
{
    if(led == 1)
    {
        if(mode == 1) DL_GPIO_clearPins(LED_LED1_PORT, LED_LED1_PIN);
        else          DL_GPIO_setPins(LED_LED1_PORT, LED_LED1_PIN);
    }
    else if(led == 2)
    {
        if(mode == 1) DL_GPIO_clearPins(LED_LED2_PORT, LED_LED2_PIN);
        else          DL_GPIO_setPins(LED_LED2_PORT, LED_LED2_PIN);
    }
    else if(led == 3)
    {
        if(mode == 1) DL_GPIO_clearPins(LED_LED3_PORT, LED_LED3_PIN);
        else          DL_GPIO_setPins(LED_LED3_PORT, LED_LED3_PIN);
    }
}

/*===========================================================================
 * RGB（共阳接 +5V，低电平点亮）
 *   R = PB25   G = PB20   B = PA23
 *===========================================================================*/
void rgb_show(uint8_t color)
{
    if(color & 0x04) DL_GPIO_clearPins(LED_RGB_R_PORT, LED_RGB_R_PIN);
    else             DL_GPIO_setPins(LED_RGB_R_PORT, LED_RGB_R_PIN);

    if(color & 0x02) DL_GPIO_clearPins(LED_RGB_G_PORT, LED_RGB_G_PIN);
    else             DL_GPIO_setPins(LED_RGB_G_PORT, LED_RGB_G_PIN);

    if(color & 0x01) DL_GPIO_clearPins(LED_RGB_B_PORT, LED_RGB_B_PIN);
    else             DL_GPIO_setPins(LED_RGB_B_PORT, LED_RGB_B_PIN);
}

/*===========================================================================
 * 七色轮转
 *   每 period_ms 换一个颜色，循环 红→黄→绿→青→蓝→品红→白
 *   左右转的时候调用，做出"七彩闪烁"的效果
 *===========================================================================*/
void rgb_rainbow(uint32_t period_ms)
{
    static const uint8_t seq[7] = { RED, YELLOW, GREEN, CYAN, BLUE, MAGENTA, WHITE };
    static uint8_t  idx;
    static uint32_t t_last;

    if((timer - t_last) >= period_ms)
    {
        t_last = timer;

        rgb_show(seq[idx]);
        idx++;
        if(idx >= 7) idx = 0;
    }
}
