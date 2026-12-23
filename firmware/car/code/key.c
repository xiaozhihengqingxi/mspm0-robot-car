#include "key.h"

/*===========================================================================
 * 按键状态
 *   key_val   当前扫描值
 *   key_down  刚按下的键（上升沿）
 *   key_up    刚松开的键（下降沿）
 *   key_old   上一轮的扫描值
 *   key_time  按下时刻，用来区分长短按
 *===========================================================================*/
uint8_t  key_val;
uint8_t  key_down;
uint8_t  key_up;
uint8_t  key_old;
uint32_t key_time;
uint8_t  key_long_fired;    /* 本次按下已经触发过长按，松手时不再补一次短按 */

/*===========================================================================
 * 扫描：返回按下的键号 1~4，没按键返回 0
 *===========================================================================*/
uint8_t key_scan(void)
{
    if (GPIO_getvalue(KEY_SW1_PORT, KEY_SW1_PIN) == 0)
    {
        delay_ms(10);
        if (GPIO_getvalue(KEY_SW1_PORT, KEY_SW1_PIN) == 0)
            return KEY_SW1;
    }

    if (GPIO_getvalue(KEY_SW2_PORT, KEY_SW2_PIN) == 0)
    {
        delay_ms(10);
        if (GPIO_getvalue(KEY_SW2_PORT, KEY_SW2_PIN) == 0)
            return KEY_SW2;
    }

    if (GPIO_getvalue(KEY_SW3_PORT, KEY_SW3_PIN) == 0)
    {
        delay_ms(10);
        if (GPIO_getvalue(KEY_SW3_PORT, KEY_SW3_PIN) == 0)
            return KEY_SW3;
    }

    if (GPIO_getvalue(KEY_SW4_PORT, KEY_SW4_PIN) == 0)
    {
        delay_ms(10);
        if (GPIO_getvalue(KEY_SW4_PORT, KEY_SW4_PIN) == 0)
            return KEY_SW4;
    }

    return KEY_NONE;
}

/*===========================================================================
 * 按键处理
 *   三行代码算边沿，再看按下时长分长短按：
 *     松手时还没到 KEY_LONG_MS  → 短按，松开这一下触发一次
 *     按住超过 KEY_LONG_MS      → 长按，按住期间每 KEY_LONG_MS 触发一次
 *   长按触发过之后，松手不再补一次短按（key_long_fired 标记）
 *===========================================================================*/
void key_proc(void)
{
    key_val  = key_scan();
    key_down = key_val & (key_val ^ key_old);
    key_up   = ~key_val & (key_val ^ key_old);
    key_old  = key_val;

    if (key_down)
    {
        key_time      = timer;
        key_long_fired = 0;
    }

    if ((timer - key_time) <= KEY_LONG_MS)
    {
        /*-----------------------------------------------------------
         * 短按：松开瞬间执行，长按过的这次不算
         *-----------------------------------------------------------*/
        if (key_up == KEY_SW1 && key_long_fired == 0) app_key_short(KEY_SW1);
        if (key_up == KEY_SW2 && key_long_fired == 0) app_key_short(KEY_SW2);
        if (key_up == KEY_SW3 && key_long_fired == 0) app_key_short(KEY_SW3);
        if (key_up == KEY_SW4 && key_long_fired == 0) app_key_short(KEY_SW4);
    }
    else
    {
        /*-----------------------------------------------------------
         * 长按：执行完把 key_time 顶到当前时刻，等于每 KEY_LONG_MS
         * 触发一次，一直按住就一直触发
         *-----------------------------------------------------------*/
        if (key_val == KEY_SW1)
        {
            key_time = timer;
            key_long_fired = 1;
            app_key_long(KEY_SW1);
        }
        if (key_val == KEY_SW2)
        {
            key_time = timer;
            key_long_fired = 1;
            app_key_long(KEY_SW2);
        }
        if (key_val == KEY_SW3)
        {
            key_time = timer;
            key_long_fired = 1;
            app_key_long(KEY_SW3);
        }
        if (key_val == KEY_SW4)
        {
            key_time = timer;
            key_long_fired = 1;
            app_key_long(KEY_SW4);
        }
    }
}
