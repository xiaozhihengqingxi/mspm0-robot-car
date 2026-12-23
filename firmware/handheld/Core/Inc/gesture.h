#ifndef __GESTURE_H__
#define __GESTURE_H__

#include "main.h"

/*===========================================================================
 * 手势判定
 *
 *   注意：这个模块只认"倾斜量"，不直接认 pitch/roll。
 *   因为 MPU6050 怎么绑在手指上，决定了哪个轴对应哪个方向。
 *   轴映射放在 main.c 里，按实际佩戴方向配。
 *
 *   传入约定：
 *     fwd_ang   > 0 = 手指前倾（下压）    < 0 = 后仰
 *     left_ang  > 0 = 手指左偏            < 0 = 右偏
 *
 *   判定用"死区 + 触发 + 回差"三段式，避免在临界角度来回抖：
 *     |角度| < 死区(10°)   → 停车
 *     |角度| > 触发(22°)   → 触发动作
 *     触发后要回到 12° 以内才取消
 *
 *   两个轴同时倾斜时，取角度大的那个轴做主判据。
 *===========================================================================*/

/* 发给车端的指令，直接用 ASCII，和车端协议一致 */
#define GEST_NONE   ((uint8_t)0)
#define GEST_STOP   ((uint8_t)'S')
#define GEST_FWD    ((uint8_t)'F')
#define GEST_BACK   ((uint8_t)'B')
#define GEST_LEFT   ((uint8_t)'L')
#define GEST_RIGHT  ((uint8_t)'R')

#define GEST_DEADZONE   10.0f       /* 死区，小于这个角度当没动 */
#define GEST_TRIGGER    22.0f       /* 触发阈值 */
#define GEST_RELEASE    12.0f       /* 回差，回到这个角度以内才取消 */

/* fwd_ang  : 前倾为正
 * left_ang : 左偏为正
 * 返回指令 */
uint8_t Gesture_Update(float fwd_ang, float left_ang);

/* 把指令转成可显示的字符串 */
const char *Gesture_Name(uint8_t cmd);

#endif
