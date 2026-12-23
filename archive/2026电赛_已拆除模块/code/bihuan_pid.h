#ifndef __BIHUAN_PID_H__
#define __BIHUAN_PID_H__

#include "headfile.h"

/* _control 用 */
#define DEADBAND     2.0f
#define KP_PUSH     15.0f
#define KP_MAX      40.0f
#define KP_COAST     0.0f
#define KV_GAIN     18.0f
#define KA_GAIN      6.0f
#define VEL_DZ       8.0f
#define ACC_DZ      30.0f
#define IMPROVE_VEL 10.0f
#define KP_NEAR     10.0f
#define FLT_ALPHA    0.60f
#define MAX_RPM     1500
#define LEVEL_ZONE  10.0f
#define LEVEL_SPEED 150.0f

/* _slam 用: 稳准狠 */
#define BANG_RPM     3500    /* 全速推拉 */
#define WAKE_MM        4.0f  /* 唤醒阈值 mm */
#define LOCK_MM        2.5f  /* 锁定阈值 mm */
#define LOCK_VEL_S     8.0f  /* 锁定速度 mm/s */
#define LOCK_FRAMES     8    /* 锁定连续帧 */
#define MAX_PUSH_MS   250    /* 单次最长推拉时间, 防止冲顶 */

void bihuan_pid_control(float error_mm, uint8_t valid);
void bihuan_pid_control_track(float error_mm, uint8_t valid);
void bihuan_pid_control_slam(float error_mm, uint8_t valid);
void bihuan_pid_reset(void);
float bihuan_pid_get_vel(void);

#endif
