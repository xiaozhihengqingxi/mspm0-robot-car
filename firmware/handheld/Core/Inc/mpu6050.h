#ifndef __MPU6050_H__
#define __MPU6050_H__

#include "main.h"

/*===========================================================================
 * MPU6050 六轴姿态传感器（I2C，和 OLED 共用 I2C1）
 *   AD0 接 GND → 7 位地址 0x68
 *   量程：加速度 ±2g（16384 LSB/g），陀螺 ±250°/s（131 LSB/°/s）
 *
 * 用法：
 *   if (MPU6050_Init() == 0) { ... }     // 返回 0 表示检测到了
 *   MPU6050_Update();                     // 主循环里周期性调用
 *   g_pitch / g_roll / g_yaw              // 单位：度
 *===========================================================================*/

/* 姿态角，单位度 */
extern float g_pitch;
extern float g_roll;
extern float g_yaw;

/* 原始值，调试用 */
extern int16_t g_ax, g_ay, g_az;
extern int16_t g_gx, g_gy, g_gz;

/* WHO_AM_I 读到的值
 *   正品 MPU6050 = 0x68
 *   兼容片可能是 0x70 / 0x72 / 0x98 / 0x34，都能用 */
extern uint8_t g_mpu_whoami;

/* 连续读取失败次数
 *   正常时一直是 0；如果一直涨，说明 I2C 线松了或被干扰，
 *   此时姿态角会冻结在最后一次成功的值 */
extern uint32_t g_mpu_errcnt;

/* 返回 0 = 成功，1 = 没检测到模块 */
uint8_t MPU6050_Init(void);

/* 读一次数据并更新姿态角 */
void MPU6050_Update(void);

/* 把当前姿态当作零位（按 KEY1 调用） */
void MPU6050_SetZero(void);

#endif
