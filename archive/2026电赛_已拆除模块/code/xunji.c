#include "xunji.h"

uint8_t xunji_value[] = {0,0,0,0,0,0,0,0};
int8_t xunji_error;

/*
uint8_t GPIO_getvalue(GPIO_Regs *gpio_port,uint32_t gpio)
{
    uint32_t high_bits = DL_GPIO_readPins(gpio_port,gpio);
    if((high_bits & gpio) != 0) return 1;
    else return 0;
}*/

//LED灯亮 = 0 = 白线  LED灯灭 = 1 = 黑线
void xunji_getvalue()
{
    xunji_value[0] = GPIO_getvalue(GPIOB, HUIDU_O3_PIN);
    xunji_value[1] = GPIO_getvalue(GPIOB, HUIDU_O4_PIN);
    xunji_value[2] = GPIO_getvalue(GPIOB, HUIDU_O5_PIN);
    xunji_value[3] = GPIO_getvalue(GPIOB, HUIDU_O6_PIN);
}

void xunji_fun_high()
{
    motor_set_pid(PID_HIGH_KP, PID_HIGH_KI);  /* 快速循迹 */
    //==============================================直行=============================================
    if(xunji_value[0]==0 && xunji_value[1]==1 && xunji_value[2]==1 && xunji_value[3]==0)
    {
        straight_2();
    }
    //==============================================左转=============================================
    else if ( xunji_value[2]==0 && xunji_value[3]==0) {
        if (xunji_value[0]==0 && xunji_value[1]==1) {
            left_1_high();
        }
        else if (xunji_value[0]==1 && xunji_value[1]==1) {
            left_2_high();
        }
        else if (xunji_value[0]==1 && xunji_value[1]==0) {
            left_3_high();
        }
    }
    else if (xunji_value[0]==0 && xunji_value[1]==0) {
        if (xunji_value[2]==1 && xunji_value[3]==0) {
            right_1_high();
        }
        else if (xunji_value[2]==1 && xunji_value[3]==1) {
            right_2_high();
        }
        else if (xunji_value[2]==0 && xunji_value[3]==1) {
            right_3_high();
        }
    }
}

void xunji_fun_30s()
{
    motor_set_pid(PID_30S_KP, PID_30S_KI);  /* 30s走圈 */
    //==============================================直行=============================================
    if(xunji_value[0]==0 && xunji_value[1]==1 && xunji_value[2]==1 && xunji_value[3]==0)
    {
        motor_setdirection(1,1);
        motor_setdirection(2,1);
        target_speed_1 = 190;
        target_speed_2 = 190;
    }
    //==============================================左转=============================================
    else if ( xunji_value[2]==0 && xunji_value[3]==0) {
        if (xunji_value[0]==0 && xunji_value[1]==1) {
            motor_setdirection(1,1);
            motor_setdirection(2,1);
            target_speed_1 = 190;
            target_speed_2 = 240;
        }
        else if (xunji_value[0]==1 && xunji_value[1]==1) {
            motor_setdirection(1,1);
            motor_setdirection(2,1);
            target_speed_1 = 190;
            target_speed_2 = 280;
        }
        else if (xunji_value[0]==1 && xunji_value[1]==0) {
            motor_setdirection(1,1);
            motor_setdirection(2,1);
            target_speed_1 = 190;
            target_speed_2 = 340;
        }
    }
    else if (xunji_value[0]==0 && xunji_value[1]==0) {
        if (xunji_value[2]==1 && xunji_value[3]==0) {
            motor_setdirection(1,1);
            motor_setdirection(2,1);
            target_speed_1 = 240;
            target_speed_2 = 190;
        }
        else if (xunji_value[2]==1 && xunji_value[3]==1) {
            motor_setdirection(1,1);
            motor_setdirection(2,1);
            target_speed_1 = 280;
            target_speed_2 = 190;
        }
        else if (xunji_value[2]==0 && xunji_value[3]==1) {
            motor_setdirection(1,1);
            motor_setdirection(2,1);
            target_speed_1 = 340;
            target_speed_2 = 190;
        }
    }

}

void xunji_fun_low()
{
    motor_set_pid(PID_LOW_KP, PID_LOW_KI);  /* 慢速循迹 */
    //==============================================直行=============================================
    if(xunji_value[0]==0 && xunji_value[1]==1 && xunji_value[2]==1 && xunji_value[3]==0)
    {
        straight_1();
    }
    //==============================================左转=============================================
    else if ( xunji_value[2]==0 && xunji_value[3]==0) {
        if (xunji_value[0]==0 && xunji_value[1]==1) {
            left_1_low();
        }
        else if (xunji_value[0]==1 && xunji_value[1]==1) {
            left_2_low();
        }
        else if (xunji_value[0]==1 && xunji_value[1]==0) {
            left_3_low();
        }
    }
    else if (xunji_value[0]==0 && xunji_value[1]==0) {
        if (xunji_value[2]==1 && xunji_value[3]==0) {
            right_1_low();
        }
        else if (xunji_value[2]==1 && xunji_value[3]==1) {
            right_2_low();
        }
        else if (xunji_value[2]==0 && xunji_value[3]==1) {
            right_3_low();
        }
    }
}

//直行
void straight_1()
{
    motor_setdirection(1,1);
    motor_setdirection(2,1);
    target_speed_1 = 270;
    target_speed_2 = 270;
}
void straight_2()
{
    motor_setdirection(1,1);
    motor_setdirection(2,1);
    target_speed_1 = 300;
    target_speed_2 = 300;
}


//慢速循迹
//左转：1慢 2快
void left_1_low()
{
    motor_setdirection(1,1);
    motor_setdirection(2,1);
    target_speed_1 = 270;
    target_speed_2 = 320;
}
void left_2_low()
{
    motor_setdirection(1,1);
    motor_setdirection(2,1);
    target_speed_1 = 270;
    target_speed_2 = 360;
}
void left_3_low()
{
    motor_setdirection(1,1);
    motor_setdirection(2,1);
    target_speed_1 = 270;
    target_speed_2 = 430;
}

//右转：1快 2慢
void right_1_low()
{
    motor_setdirection(1,1);
    motor_setdirection(2,1);
    target_speed_1 = 320;
    target_speed_2 = 270;
}
void right_2_low()
{
    motor_setdirection(1,1);
    motor_setdirection(2,1);
    target_speed_1 = 360;
    target_speed_2 = 270;
}
void right_3_low()
{
    motor_setdirection(1,1);
    motor_setdirection(2,1);
    target_speed_1 = 430;
    target_speed_2 = 270;
}





//快速循迹
//左转：1慢 2快
void left_1_high()
{
    motor_setdirection(1,1);
    motor_setdirection(2,1);
    target_speed_1 = 300;
    target_speed_2 = 350;
}
void left_2_high()
{
    motor_setdirection(1,1);
    motor_setdirection(2,1);
    target_speed_1 = 300;
    target_speed_2 = 390;
}
void left_3_high()
{
    motor_setdirection(1,1);
    motor_setdirection(2,1);
    target_speed_1 = 300;
    target_speed_2 = 550;
}

//右转：1快 2慢
void right_1_high()
{
    motor_setdirection(1,1);
    motor_setdirection(2,1);
    target_speed_1 = 350;
    target_speed_2 = 300;
}
void right_2_high()
{
    motor_setdirection(1,1);
    motor_setdirection(2,1);
    target_speed_1 = 390;
    target_speed_2 = 300;
}
void right_3_high()
{
    motor_setdirection(1,1);
    motor_setdirection(2,1);
    target_speed_1 = 550;
    target_speed_2 = 300;
}

//低速直行循迹 (work3专用: 150cm直线 → 速度越慢球越好控制)
void xunji_fun_straight()
{
    motor_set_pid(PID_STRAIGHT_KP, PID_STRAIGHT_KI);  /* 直行 */
    xunji_getvalue();

    // 四路全白 = 脱离黑线, 保持直走不慌
    // 正常在黑线上: value[1]=1 value[2]=1

   //==============================================直行=============================================
    if(xunji_value[0]==0 && xunji_value[1]==1 && xunji_value[2]==1 && xunji_value[3]==0)
    {
        motor_setdirection(1,1);
        motor_setdirection(2,1);
        target_speed_1 = 180;
        target_speed_2 = 180;
    }
    //==============================================左转=============================================
    else if ( xunji_value[2]==0 && xunji_value[3]==0) {
        if (xunji_value[0]==0 && xunji_value[1]==1) {
            motor_setdirection(1,1);
            motor_setdirection(2,1);
            target_speed_1 = 180;
            target_speed_2 = 220;
        }
        else if (xunji_value[0]==1 && xunji_value[1]==1) {
            motor_setdirection(1,1);
            motor_setdirection(2,1);
            target_speed_1 = 180;
            target_speed_2 = 250;
        }
        else if (xunji_value[0]==1 && xunji_value[1]==0) {
            motor_setdirection(1,1);
            motor_setdirection(2,1);
            target_speed_1 = 180;
            target_speed_2 = 280;
        }
    }
    else if (xunji_value[0]==0 && xunji_value[1]==0) {
        if (xunji_value[2]==1 && xunji_value[3]==0) {
            motor_setdirection(1,1);
            motor_setdirection(2,1);
            target_speed_1 = 220;
            target_speed_2 = 180;
        }
        else if (xunji_value[2]==1 && xunji_value[3]==1) {
            motor_setdirection(1,1);
            motor_setdirection(2,1);
            target_speed_1 = 250;
            target_speed_2 = 180;
        }
        else if (xunji_value[2]==0 && xunji_value[3]==1) {
            motor_setdirection(1,1);
            motor_setdirection(2,1);
            target_speed_1 = 280;
            target_speed_2 = 180;
        }
    }
}

//死到普
void stop()
{
    motor_setdirection(1,0);
    motor_setdirection(2,0);
}
