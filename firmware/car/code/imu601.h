#ifndef IMU601_H
#define IMU601_H

#include "headfile.h"

/*===========================================================================
 * 串口姿态传感器 IMU601（UART3，115200 8N1）
 *   帧长 12 字节：AA 55 | 2 3 4 | yaw(5,6) pitch(7,8) roll(9,10) | 校验(11)
 *   yaw / pitch / roll 各 2 字节，小端有符号，单位 0.01°
 *   校验 = 第 2~10 字节累加和
 *===========================================================================*/
#define IMU601_FRAME_LEN    12
#define IMU601_TIMEOUT_MS   500     /* 超过这么久没收到帧就认为掉线 */

typedef struct {
    float yaw;
    float pitch;
    float roll;
} Attitude_t;

extern Attitude_t current_attitude;
extern uint8_t    imu601_online;    /* 1 = 数据新鲜，0 = 掉线 */

void IMU601_Init(void);
void IMU601_Poll(void);             /* 主循环里调用，判掉线 */

#endif
