#ifndef __MOTOR_H__
#define __MOTOR_H__

#include "headfile.h"

/*===========================================================================
 * 电机编号
 *===========================================================================*/
#define MOTOR_L         1       /* 左轮：PWMA + AIN1/AIN2 + EA1 */
#define MOTOR_R         2       /* 右轮：PWMB + BIN1/BIN2 + EA2 */

/*===========================================================================
 * 方向
 *===========================================================================*/
#define MOTOR_STOP      0
#define MOTOR_FORWARD   1
#define MOTOR_BACK      2

/*===========================================================================
 * 机械参数
 *   编码器 13 线 × 减速比 28 = 364 脉冲 / 轮子一圈
 *   轮径 65mm（原来 motor.c 里写死的 65，motor.h 里写 45，以 65 为准）
 *===========================================================================*/
#define ENCODER_LINE    13
#define GEAR_RATIO      28
#define ENCODER_PPR     (ENCODER_LINE * GEAR_RATIO)     /* 364 */
#define WHEEL_D_MM      65
#define PI_F            3.1415926f

/*===========================================================================
 * 速度环参数
 *   PID 周期 50ms（20Hz），所以脉冲数 × 20 换算成每秒
 *===========================================================================*/
#define PID_PERIOD_MS   50
#define PID_PERIOD_HZ   (1000 / PID_PERIOD_MS)          /* 20 */

#define MOTOR_DUTY_MAX  800     /* PWM 占空比上限，满量程 1000
                                 * 原来是 500（只有 50%）。
                                 * 实测右侧电机在 50% 占空比下根本达不到
                                 * 目标速度，一直卡在上限 → 速度环失效
                                 * → 左右轮速不相等 → 车往右偏，
                                 * 而且航向修正再怎么加大目标也推不动。
                                 * 放到 800（80%），给速度环留出余量。 */
#define MOTOR_SPEED_MAX 600.0f  /* 目标速度上限 mm/s，防止给太离谱的数 */

/*===========================================================================
 * 对外接口
 *===========================================================================*/
void    motor_init(void);
void    motor_set_pid(float kp, float ki);
float   motor_get_kp(void);
float   motor_get_ki(void);

void    motor_setspeed(uint8_t motor_id, uint32_t speed);
void    motor_setdirection(uint8_t motor_id, uint8_t direction);
void    motor_set_target(uint8_t motor_id, float speed);
void    motor_stop(void);

/*===========================================================================
 * 直接占空比输出（绕过速度环）
 *
 *   转向的时候用这个，不用 motor_set_target。
 *
 *   为什么：
 *     速度环靠编码器反馈，而编码器 50ms 才采一次，
 *     单脉冲 = 11.22 mm/s，分辨率太粗。
 *     转向需要很慢很稳（30 mm/s 级别），速度环根本分辨不出来，
 *     而且速度环的响应延迟会让转向冲过头。
 *
 *     直接给占空比，响应是即时的，配合 1ms 的控制周期，
 *     可以把转向做得又慢又稳。
 *
 *   duty 范围 0 ~ MOTOR_DUTY_MAX，符号决定方向：
 *     正数 = 正转，负数 = 反转，0 = 刹车
 *===========================================================================*/
void    motor_set_duty(uint8_t motor_id, int32_t duty);

int16_t motor_get_duty(uint8_t motor_id);

void    calculate_speed(uint8_t motor_id);
void    MOTOR_PID(uint8_t motor_id);

/*===========================================================================
 * 中断里用到的全局量
 *
 *   counter_EA1/EA2 在 GPIO 中断里 ++，在 50ms 中断里读并清零，
 *   必须 volatile，否则编译器会把读取优化掉。
 *===========================================================================*/
extern volatile uint32_t counter_EA1;
extern volatile uint32_t counter_EA2;

extern double   speed_1;
extern double   speed_2;
extern double   target_speed_1;
extern double   target_speed_2;

#endif
