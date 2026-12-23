#ifndef __HEADFILE_H__
#define __HEADFILE_H__

#include "ti_msp_dl_config.h"

#include <stdio.h>
#include <stdint.h>
#include <string.h>
#include <math.h>

/*===========================================================================
 * 模块头文件（顺序不要太乱，后面加的模块往最后排）
 *   fun     系统节拍 / 延时 / 蜂鸣器 / 按键回调 / OLED 页面
 *   key     4 个按键扫描
 *   led     LED 与 RGB
 *   motor   直流电机 + 编码器 + 速度环
 *   oled    SSD1306 显示屏
 *   uart    串口收发基础函数
 *   imu601  串口姿态传感器
 *   hc05    蓝牙遥控接收
 *===========================================================================*/
#include "fun.h"
#include "key.h"
#include "led.h"
#include "motor.h"
#include "oled.h"
#include "uart.h"
#include "imu601.h"
#include "hc05.h"

/* 1ms 系统节拍，TIMER 中断里 ++，主循环里读，必须 volatile */
extern volatile uint32_t timer;
extern volatile uint8_t  timer_flag;

#endif
