#include "motor.h"

/*===========================================================================
 * 速度环状态
 *   speed_x        当前实测速度 mm/s（编码器折算，只有大小没有方向）
 *   target_speed_x 目标速度 mm/s（同样只有大小，方向由 AIN/BIN 决定）
 *   s_duty_x       积分累加出来的占空比，用 int32_t 存，
 *                  原来用 uint16_t 做负修正会回绕成大数，电机瞬间满速
 *===========================================================================*/
double speed_1;
double speed_2;

double target_speed_1;
double target_speed_2;

static int32_t s_duty_l;
static int32_t s_duty_r;

static double  s_last_error_1;
static double  s_last_error_2;

static double  s_kp = 1.65;
static double  s_ki = 0.038;

/*===========================================================================
 * 初始化
 *===========================================================================*/
void motor_init(void)
{
    /* PWM 定时器已经在 SYSCFG 里 startTimer 了，这里再拉一次没坏处 */
    DL_Timer_startCounter(PWMAB_INST);
    DL_Timer_setCaptureCompareValue(PWMAB_INST, 0, GPIO_PWMAB_C0_IDX);
    DL_Timer_setCaptureCompareValue(PWMAB_INST, 0, GPIO_PWMAB_C1_IDX);

    /* 速度环定时器 TIMA0 50ms */
    DL_Timer_startCounter(MOTOR_PID_INST);
    NVIC_EnableIRQ(MOTOR_PID_INST_INT_IRQN);

    motor_stop();
}

/*===========================================================================
 * 参数设置 / 读取
 *===========================================================================*/
void motor_set_pid(float kp, float ki)
{
    s_kp = (double)kp;
    s_ki = (double)ki;
}

float motor_get_kp(void)
{
    return (float)s_kp;
}

float motor_get_ki(void)
{
    return (float)s_ki;
}

int16_t motor_get_duty(uint8_t motor_id)
{
    if(motor_id == MOTOR_L) return (int16_t)s_duty_l;
    if(motor_id == MOTOR_R) return (int16_t)s_duty_r;
    return 0;
}

/*===========================================================================
 * 测速
 *   50ms 采一次脉冲数，换算成 mm/s：
 *   脉冲数 × 周长 / 每圈脉冲数 × 20
 *===========================================================================*/
void calculate_speed(uint8_t motor_id)
{
    if(motor_id == MOTOR_L)
    {
        speed_1 = (double)counter_EA1 * PI_F * WHEEL_D_MM * PID_PERIOD_HZ / ENCODER_PPR;
        counter_EA1 = 0;
    }
    else if(motor_id == MOTOR_R)
    {
        speed_2 = (double)counter_EA2 * PI_F * WHEEL_D_MM * PID_PERIOD_HZ / ENCODER_PPR;
        counter_EA2 = 0;
    }
}

/*===========================================================================
 * 增量式 PI（只在 50ms 中断里调用）
 *===========================================================================*/
void MOTOR_PID(uint8_t motor_id)
{
    double  error;
    int32_t duty;

    if(motor_id == MOTOR_L)
    {
        error = target_speed_1 - speed_1;
        duty  = s_duty_l + (int32_t)(s_kp * (error - s_last_error_1) + s_ki * error);
        s_last_error_1 = error;

        if(duty > MOTOR_DUTY_MAX) duty = MOTOR_DUTY_MAX;
        if(duty < 0)              duty = 0;

        s_duty_l = duty;
        motor_setspeed(MOTOR_L, (uint32_t)duty);
    }
    else if(motor_id == MOTOR_R)
    {
        error = target_speed_2 - speed_2;
        duty  = s_duty_r + (int32_t)(s_kp * (error - s_last_error_2) + s_ki * error);
        s_last_error_2 = error;

        if(duty > MOTOR_DUTY_MAX) duty = MOTOR_DUTY_MAX;
        if(duty < 0)              duty = 0;

        s_duty_r = duty;
        motor_setspeed(MOTOR_R, (uint32_t)duty);
    }
}

/*===========================================================================
 * 占空比输出
 *===========================================================================*/
void motor_setspeed(uint8_t motor_id, uint32_t speed)
{
    if(speed > MOTOR_DUTY_MAX) speed = MOTOR_DUTY_MAX;

    if(motor_id == MOTOR_L)
    {
        DL_Timer_setCaptureCompareValue(PWMAB_INST, speed, GPIO_PWMAB_C0_IDX);
    }
    else if(motor_id == MOTOR_R)
    {
        DL_Timer_setCaptureCompareValue(PWMAB_INST, speed, GPIO_PWMAB_C1_IDX);
    }
}

/*===========================================================================
 * 方向控制
 *   0 停（IN1=IN2=1 刹车）  1 正转  2 反转
 *===========================================================================*/
void motor_setdirection(uint8_t motor_id, uint8_t direction)
{
    if(direction > 2) return;

    if(motor_id == MOTOR_L)
    {
        if(direction == MOTOR_STOP)
        {
            DL_GPIO_setPins(DC_MOTOR_AIN1_PORT, DC_MOTOR_AIN1_PIN);
            DL_GPIO_setPins(DC_MOTOR_AIN2_PORT, DC_MOTOR_AIN2_PIN);
        }
        else if(direction == MOTOR_FORWARD)
        {
            DL_GPIO_clearPins(DC_MOTOR_AIN1_PORT, DC_MOTOR_AIN1_PIN);
            DL_GPIO_setPins(DC_MOTOR_AIN2_PORT, DC_MOTOR_AIN2_PIN);
        }
        else
        {
            DL_GPIO_setPins(DC_MOTOR_AIN1_PORT, DC_MOTOR_AIN1_PIN);
            DL_GPIO_clearPins(DC_MOTOR_AIN2_PORT, DC_MOTOR_AIN2_PIN);
        }
    }
    else if(motor_id == MOTOR_R)
    {
        if(direction == MOTOR_STOP)
        {
            DL_GPIO_setPins(DC_MOTOR_BIN1_PORT, DC_MOTOR_BIN1_PIN);
            DL_GPIO_setPins(DC_MOTOR_BIN2_PORT, DC_MOTOR_BIN2_PIN);
        }
        else if(direction == MOTOR_FORWARD)
        {
            DL_GPIO_clearPins(DC_MOTOR_BIN1_PORT, DC_MOTOR_BIN1_PIN);
            DL_GPIO_setPins(DC_MOTOR_BIN2_PORT, DC_MOTOR_BIN2_PIN);
        }
        else
        {
            DL_GPIO_setPins(DC_MOTOR_BIN1_PORT, DC_MOTOR_BIN1_PIN);
            DL_GPIO_clearPins(DC_MOTOR_BIN2_PORT, DC_MOTOR_BIN2_PIN);
        }
    }
}

/*===========================================================================
 * 设定目标速度
 *   传有符号数：正数前进，负数后退，0 刹车
 *   编码器只数了单相，测出来只有大小，所以 target 里也只存大小，
 *   方向交给 AIN/BIN 两个脚。
 *===========================================================================*/
void motor_set_target(uint8_t motor_id, float speed)
{
    uint8_t dir;

    if(speed >  MOTOR_SPEED_MAX) speed =  MOTOR_SPEED_MAX;
    if(speed < -MOTOR_SPEED_MAX) speed = -MOTOR_SPEED_MAX;

    if(speed > 0.0f)      dir = MOTOR_FORWARD;
    else if(speed < 0.0f) dir = MOTOR_BACK;
    else                  dir = MOTOR_STOP;

    if(motor_id == MOTOR_L)
    {
        target_speed_1 = (speed >= 0.0f) ? (double)speed : -(double)speed;
        motor_setdirection(MOTOR_L, dir);
    }
    else if(motor_id == MOTOR_R)
    {
        target_speed_2 = (speed >= 0.0f) ? (double)speed : -(double)speed;
        motor_setdirection(MOTOR_R, dir);
    }
}

/*===========================================================================
 * 停车：目标、积分、占空比一起清，再刹车
 *===========================================================================*/
void motor_stop(void)
{
    target_speed_1 = 0;
    target_speed_2 = 0;

    s_duty_l = 0;
    s_duty_r = 0;

    s_last_error_1 = 0;
    s_last_error_2 = 0;

    motor_setspeed(MOTOR_L, 0);
    motor_setspeed(MOTOR_R, 0);

    motor_setdirection(MOTOR_L, MOTOR_STOP);
    motor_setdirection(MOTOR_R, MOTOR_STOP);
}

/*===========================================================================
 * 直接占空比输出（绕过速度环）
 *
 *   转向专用。duty 正数正转，负数反转，0 刹车。
 *
 *   注意：这里同时把速度环的目标和积分清掉，
 *   否则转向结束后速度环会带着旧积分突然发力。
 *===========================================================================*/
void motor_set_duty(uint8_t motor_id, int32_t duty)
{
    uint8_t  dir;
    uint32_t mag;

    /* 限幅 */
    if(duty >  MOTOR_DUTY_MAX) duty =  MOTOR_DUTY_MAX;
    if(duty < -MOTOR_DUTY_MAX) duty = -MOTOR_DUTY_MAX;

    if(duty > 0)
    {
        dir = MOTOR_FORWARD;
        mag = (uint32_t)duty;
    }
    else if(duty < 0)
    {
        dir = MOTOR_BACK;
        mag = (uint32_t)(-duty);
    }
    else
    {
        dir = MOTOR_STOP;
        mag = 0;
    }

    if(motor_id == MOTOR_L)
    {
        target_speed_1 = 0;
        s_last_error_1 = 0;
        s_duty_l       = (int32_t)duty;
        motor_setdirection(MOTOR_L, dir);
        motor_setspeed(MOTOR_L, mag);
    }
    else if(motor_id == MOTOR_R)
    {
        target_speed_2 = 0;
        s_last_error_2 = 0;
        s_duty_r       = (int32_t)duty;
        motor_setdirection(MOTOR_R, dir);
        motor_setspeed(MOTOR_R, mag);
    }
}
