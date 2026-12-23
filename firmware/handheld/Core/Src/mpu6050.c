#include "mpu6050.h"
#include "i2c.h"
#include <math.h>

/*===========================================================================
 * MPU6050 寄存器
 *===========================================================================*/
#define MPU_ADDR            (0x68 << 1)     /* 7 位地址 0x68 左移一位 */

#define MPU_REG_SMPLRT_DIV  0x19
#define MPU_REG_CONFIG      0x1A
#define MPU_REG_GYRO_CFG    0x1B
#define MPU_REG_ACCEL_CFG   0x1C
#define MPU_REG_ACCEL_XOUT  0x3B
#define MPU_REG_PWR_MGMT_1  0x6B
#define MPU_REG_WHO_AM_I    0x75

/* 换算系数 */
#define ACCEL_SCALE         16384.0f        /* ±2g   → 16384 LSB/g      */
#define GYRO_SCALE          131.0f          /* ±250°/s → 131 LSB/(°/s)  */
#define RAD_TO_DEG          57.29578f

/*===========================================================================
 * 对外变量
 *===========================================================================*/
float g_pitch;
float g_roll;
float g_yaw;

int16_t g_ax, g_ay, g_az;
int16_t g_gx, g_gy, g_gz;

uint8_t g_mpu_whoami;           /* WHO_AM_I 读到的值，调试看用 */
uint32_t g_mpu_errcnt;          /* 连续读取失败次数，正常应该一直是 0 */

/*===========================================================================
 * 内部状态
 *===========================================================================*/
static float    s_pitch;                /* 滤波后的姿态角（未减零位） */
static float    s_roll;
static float    s_yaw;

static float    s_pitch_off;            /* 零位偏移 */
static float    s_roll_off;
static float    s_yaw_off;

static uint32_t s_last_tick;
static uint8_t  s_first = 1;

/*===========================================================================
 * 底层读写
 *===========================================================================*/
static uint8_t MPU_WriteReg(uint8_t reg, uint8_t val)
{
    if (HAL_I2C_Mem_Write(&hi2c1, MPU_ADDR, reg, I2C_MEMADD_SIZE_8BIT,
                          &val, 1, 50) == HAL_OK)
    {
        return 0;
    }
    return 1;
}

static uint8_t MPU_ReadRegs(uint8_t reg, uint8_t *buf, uint16_t len)
{
    if (HAL_I2C_Mem_Read(&hi2c1, MPU_ADDR, reg, I2C_MEMADD_SIZE_8BIT,
                         buf, len, 50) == HAL_OK)
    {
        return 0;
    }
    return 1;
}

/*===========================================================================
 * 初始化
 *   返回 0 = 成功，1 = 没找到模块
 *===========================================================================*/
uint8_t MPU6050_Init(void)
{
    uint8_t who = 0;
    uint8_t i;

    HAL_Delay(10);

    /* 1. 读 WHO_AM_I，最多试 5 次（刚上电有时第一次读不到） */
    for (i = 0; i < 5; i++)
    {
        if (MPU_ReadRegs(MPU_REG_WHO_AM_I, &who, 1) == 0)
        {
            break;
        }
        HAL_Delay(5);
    }

    g_mpu_whoami = who;

    if (i >= 5)
    {
        return 1;           /* 连寄存器都读不到，肯定没接上 */
    }

    /* 2. 注意：不强制要求 WHO_AM_I == 0x68
     *    市面上很多"MPU6050"其实是兼容片，ID 是 0x70 / 0x72 / 0x98 / 0x34
     *    只要能读到非 0x00 非 0xFF 的值，就认为芯片在，照常配置寄存器
     *    地址能应答（扫描已经确认过）+ 寄存器可读，就足够了 */
    if (who == 0x00 || who == 0xFF)
    {
        return 1;
    }

    /* 3. 复位 */
    MPU_WriteReg(MPU_REG_PWR_MGMT_1, 0x80);
    HAL_Delay(100);

    /* 4. 唤醒，时钟源选 X 轴陀螺 PLL（比内部 RC 稳） */
    MPU_WriteReg(MPU_REG_PWR_MGMT_1, 0x01);
    HAL_Delay(10);

    /* 5. 采样率 1kHz / (1+4) = 200Hz */
    MPU_WriteReg(MPU_REG_SMPLRT_DIV, 0x04);

    /* 6. 数字低通滤波 44Hz，去掉电机和手抖的高频噪声 */
    MPU_WriteReg(MPU_REG_CONFIG, 0x03);

    /* 7. 陀螺 ±250°/s，加速度 ±2g */
    MPU_WriteReg(MPU_REG_GYRO_CFG, 0x00);
    MPU_WriteReg(MPU_REG_ACCEL_CFG, 0x00);

    s_pitch = 0;
    s_roll  = 0;
    s_yaw   = 0;
    s_pitch_off = 0;
    s_roll_off  = 0;
    s_yaw_off   = 0;
    s_first     = 1;
    s_last_tick = HAL_GetTick();

    return 0;
}

/*===========================================================================
 * 把当前姿态记成零位
 *===========================================================================*/
void MPU6050_SetZero(void)
{
    s_pitch_off = s_pitch;
    s_roll_off  = s_roll;
    s_yaw_off   = s_yaw;
}

/*===========================================================================
 * 读一次数据 + 互补滤波
 *   加速度：长时间准，但抖得厉害
 *   陀螺仪：短时间准，但积分会漂
 *   互补滤波 = 陀螺积分打底，加速度慢慢往回拉
 *===========================================================================*/
void MPU6050_Update(void)
{
    uint8_t buf[14];
    float   dt;
    float   ax, ay, az;
    float   gx, gy, gz;
    float   pitch_acc;
    float   roll_acc;

    if (MPU_ReadRegs(MPU_REG_ACCEL_XOUT, buf, 14) != 0)
    {
        g_mpu_errcnt++;         /* 读失败：角度保持上次的值，计数涨上去 */
        return;
    }

    g_mpu_errcnt = 0;

    /* 大端拼接 */
    g_ax = (int16_t)((buf[0]  << 8) | buf[1]);
    g_ay = (int16_t)((buf[2]  << 8) | buf[3]);
    g_az = (int16_t)((buf[4]  << 8) | buf[5]);
    g_gx = (int16_t)((buf[8]  << 8) | buf[9]);
    g_gy = (int16_t)((buf[10] << 8) | buf[11]);
    g_gz = (int16_t)((buf[12] << 8) | buf[13]);

    /* 换算成物理量 */
    ax = g_ax / ACCEL_SCALE;
    ay = g_ay / ACCEL_SCALE;
    az = g_az / ACCEL_SCALE;

    gx = g_gx / GYRO_SCALE;
    gy = g_gy / GYRO_SCALE;
    gz = g_gz / GYRO_SCALE;

    /* 加速度算角度 */
    roll_acc  = atan2f(ay, az) * RAD_TO_DEG;
    pitch_acc = atan2f(-ax, sqrtf(ay * ay + az * az)) * RAD_TO_DEG;

    /* 算积分时间 */
    if (s_first == 1)
    {
        dt = 0.005f;
        s_first = 0;
    }
    else
    {
        dt = (HAL_GetTick() - s_last_tick) / 1000.0f;
        if (dt < 0.001f) dt = 0.001f;
        if (dt > 0.100f) dt = 0.100f;
    }
    s_last_tick = HAL_GetTick();

    /* 互补滤波：0.98 信陀螺，0.02 信加速度 */
    s_roll  = 0.98f * (s_roll  + gx * dt) + 0.02f * roll_acc;
    s_pitch = 0.98f * (s_pitch + gy * dt) + 0.02f * pitch_acc;
    s_yaw  += gz * dt;

    /* 角度归到 -180 ~ +180 */
    while (s_yaw >  180.0f) s_yaw -= 360.0f;
    while (s_yaw < -180.0f) s_yaw += 360.0f;

    /* 减掉零位，输出给外面用 */
    g_pitch = s_pitch - s_pitch_off;
    g_roll  = s_roll  - s_roll_off;
    g_yaw   = s_yaw   - s_yaw_off;
}
