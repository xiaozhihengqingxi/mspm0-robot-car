/*
 * 无人小车主程序（MSPM0G3507 + 天猛星拓展板 V1.0）
 *
 * 硬件：TB6612 双路直流电机 + 编码器、OLED、4 按键、LED/RGB、蜂鸣器、IMU601
 */

#include "ti_msp_dl_config.h"
#include "headfile.h"

int main(void)
{
    SYSCFG_DL_init();

    /*-----------------------------------------------------------------------
     * 外设初始化
     *-----------------------------------------------------------------------*/
    led_show(1, 0);
    led_show(2, 0);
    led_show(3, 0);
    rgb_show(BLACK);

    motor_init();
    OLED_Init();
    IMU601_Init();
    hc05_init();

    /*-----------------------------------------------------------------------
     * 定时器与中断
     *   TIMA1 1ms  系统节拍
     *   TIMA0 50ms 速度环
     *   GPIOA      编码器
     *   UART3      IMU601
     *   UART1      HC-05
     *-----------------------------------------------------------------------*/
    DL_Timer_startCounter(TIMER_INST);
    NVIC_EnableIRQ(TIMER_INST_INT_IRQN);
    NVIC_EnableIRQ(DC_MOTOR_INT_IRQN);
    NVIC_EnableIRQ(IMU601_INST_INT_IRQN);
    NVIC_EnableIRQ(HC05_INST_INT_IRQN);

    rgb_show(GREEN);

    while (1)
    {
        key_proc();             /* 按键扫描，必须先于 work_proc，key_val 才是新的 */
        work_proc();            /* 任务调度 */
        oled_show();            /* 显示，内部限速 5Hz */
        IMU601_Poll();          /* 姿态掉线检测 */
    }
}
