#ifndef __XUNJI_H__
#define __XUNJI_H__

#include "headfile.h"

void xunji_getvalue();
void xunji_fun_high();
void xunji_fun_low();
void xunji_fun_straight();
void straight_1();
void straight_2();
void left_1_low();
void left_2_low();
void left_3_low();
void right_1_low();
void right_2_low();
void right_3_low();
void left_1_high();
void left_2_high();
void left_3_high();
void right_1_high();
void right_2_high();
void right_3_high();
void stop();

extern uint8_t GPIO_getvalue(GPIO_Regs *gpio_port,uint32_t gpio);

extern double target_speed_1;
extern double target_speed_2;
extern uint8_t xunji_value[];

#endif 
