#include "imu601.h"

/*===========================================================================
 * 接收缓冲
 *   原来 IMU_RX_indx 在中断里先 ++ 再判断 >= 12，最后一帧会写到
 *   IMU_RX_buffer[12]，越界一个字节。这里改成先判后写。
 *===========================================================================*/
static uint8_t IMU_RX_buffer[IMU601_FRAME_LEN];
static uint8_t IMU_RX_indx;
static uint8_t IMU_last_byte;

Attitude_t current_attitude;
uint8_t    imu601_online = 0;

static uint32_t s_imu_last_tick;    /* 最后一帧到达时刻 */

/*===========================================================================
 * 初始化
 *   发两次复位/校准指令，等它自己稳下来
 *===========================================================================*/
void IMU601_Init(void)
{
    const uint8_t IMU_reset[] = {0xAA, 0x55, 0x60, 0x12, 0x00, 0x72};
    const uint8_t IMU_cali[]  = {0xAA, 0x55, 0x60, 0x12, 0x00, 0x72};

    uart_sendbuffer(IMU601_INST, IMU_reset, sizeof(IMU_reset));
    delay_ms(300);

    uart_sendbuffer(IMU601_INST, IMU_cali, sizeof(IMU_cali));
    delay_ms(300);

    IMU_RX_indx   = 0;
    IMU_last_byte = 0;
    s_imu_last_tick = timer;

    NVIC_EnableIRQ(IMU601_INST_INT_IRQN);
}

/*===========================================================================
 * 解析一帧
 *   payload 从 buffer[5] 开始，依次是 yaw / pitch / roll
 *===========================================================================*/
static void parse_attitude_only(const uint8_t *payload, Attitude_t *out_attitude)
{
    int16_t yaw_raw   = (int16_t)((payload[1] << 8) | payload[0]);
    int16_t pitch_raw = (int16_t)((payload[3] << 8) | payload[2]);
    int16_t roll_raw  = (int16_t)((payload[5] << 8) | payload[4]);

    out_attitude->yaw   = yaw_raw   / 100.0f;
    out_attitude->pitch = pitch_raw / 100.0f;
    out_attitude->roll  = roll_raw  / 100.0f;
}

/*===========================================================================
 * 校验 + 解析
 *===========================================================================*/
static void parse_imu601_date(void)
{
    uint8_t checksum = 0;

    for (uint8_t i = 2; i < 11; i++)
    {
        checksum += IMU_RX_buffer[i];
    }

    if (checksum == IMU_RX_buffer[11])
    {
        parse_attitude_only(&IMU_RX_buffer[5], &current_attitude);
        imu601_online   = 1;
        s_imu_last_tick = timer;
    }
}

/*===========================================================================
 * 掉线检测，主循环里调用
 *===========================================================================*/
void IMU601_Poll(void)
{
    if (imu601_online && (timer - s_imu_last_tick) > IMU601_TIMEOUT_MS)
    {
        imu601_online = 0;
    }
}

/*===========================================================================
 * UART3 接收中断
 *   找 AA 55 帧头，凑满 12 字节就解析
 *===========================================================================*/
void IMU601_INST_IRQHandler(void)
{
    switch (DL_UART_getPendingInterrupt(IMU601_INST))
    {
        case DL_UART_IIDX_RX:
        {
            uint8_t dat = DL_UART_receiveData(IMU601_INST);

            /* 上一字节是 AA、这一字节是 55 → 帧头，重新对齐 */
            if (dat == 0x55 && IMU_last_byte == 0xAA)
            {
                IMU_RX_buffer[0] = 0xAA;
                IMU_RX_buffer[1] = 0x55;
                IMU_RX_indx      = 2;
            }
            else
            {
                if (IMU_RX_indx < IMU601_FRAME_LEN)
                {
                    IMU_RX_buffer[IMU_RX_indx] = dat;
                    IMU_RX_indx++;
                }
                else
                {
                    IMU_RX_indx = 0;    /* 溢出就丢掉重来 */
                }
            }

            IMU_last_byte = dat;

            if (IMU_RX_indx >= IMU601_FRAME_LEN)
            {
                IMU_RX_indx = 0;
                parse_imu601_date();
            }
            break;
        }
        default:
            break;
    }
}
