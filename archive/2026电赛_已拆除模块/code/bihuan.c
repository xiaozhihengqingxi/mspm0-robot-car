/**
 * @file    bihuan.c
 * @brief   42闭环步进电机 UART 串口控制模块实现 (MSPM0G3507)
 *
 * 适用驱动: Emm_V5.0 闭环步进驱动器
 * 硬件平台: MSPM0G3507 (TI DriverLib)
 * 编译环境: Code Composer Studio (CCS)
 *
 * 通讯格式 (简化 Modbus-RTU 风格):
 *   [地址 1B] [命令 1B] [数据 N 字节] [校验 1B]
 *
 * 校验方式 (通过驱动器菜单设置):
 *   - 固定 0x6B (出厂默认)
 *   - XOR 异或
 *   - CRC-8
 *
 * 命令字速查:
 *   0xFD = 位置指令（载荷区分相对 / 绝对）
 *   0xFE = 急停指令
 *   0xF6 — 速度模式控制
 *   0xF3 — 使能 / 失能
 *   0xF7 — 紧急停止
 *   0x36 — 读取编码器位置
 *   0x37 — 读取实时转速
 *   0x3A — 触发回零
 *   0x3E — 设置当前位置为零点
 *   0x51 — 切换开闭环模式
 *   0x80 — 保存参数到 ROM
 *   0x48 — 读取温度 / 电压
 */

#include "bihuan.h"

/*===========================================================================
 * 全局变量
 *===========================================================================*/

/** @brief 当前校验模式，默认固定 0x6B (与驱动器出厂设置一致) */
static BihuanChecksumMode _checksum_mode = BIHUAN_CHECKSUM_FIXED;

/*===========================================================================
 * CRC-8 查找表 (多项式: 0x5E, 与驱动说明书一致)
 *===========================================================================*/

static const uint8_t crc8_table[256] = {
    0x00, 0x5E, 0xBC, 0xE2, 0x61, 0x3F, 0xDD, 0x83,
    0xC2, 0x9C, 0x7E, 0x20, 0xA3, 0xFD, 0x1F, 0x41,
    0x9D, 0xC3, 0x21, 0x7F, 0xFC, 0xA2, 0x40, 0x1E,
    0x5F, 0x01, 0xE3, 0xBD, 0x3E, 0x60, 0x82, 0xDC,
    0x23, 0x7D, 0x9F, 0xC1, 0x42, 0x1C, 0xFE, 0xA0,
    0xE1, 0xBF, 0x5D, 0x03, 0x80, 0xDE, 0x3C, 0x62,
    0xBE, 0xE0, 0x02, 0x5C, 0xDF, 0x81, 0x63, 0x3D,
    0x7C, 0x22, 0xC0, 0x9E, 0x1D, 0x43, 0xA1, 0xFF,
    0x46, 0x18, 0xFA, 0xA4, 0x27, 0x79, 0x9B, 0xC5,
    0x84, 0xDA, 0x38, 0x66, 0xE5, 0xBB, 0x59, 0x07,
    0xDB, 0x85, 0x67, 0x39, 0xBA, 0xE4, 0x06, 0x58,
    0x19, 0x47, 0xA5, 0xFB, 0x78, 0x26, 0xC4, 0x9A,
    0x65, 0x3B, 0xD9, 0x87, 0x04, 0x5A, 0xB8, 0xE6,
    0xA7, 0xF9, 0x1B, 0x45, 0xC6, 0x98, 0x7A, 0x24,
    0xF8, 0xA6, 0x44, 0x1A, 0x99, 0xC7, 0x25, 0x7B,
    0x3A, 0x64, 0x86, 0xD8, 0x5B, 0x05, 0xE7, 0xB9,
    0x8C, 0xD2, 0x30, 0x6E, 0xED, 0xB3, 0x51, 0x0F,
    0x4E, 0x10, 0xF2, 0xAC, 0x2F, 0x71, 0x93, 0xCD,
    0x11, 0x4F, 0xAD, 0xF3, 0x70, 0x2E, 0xCC, 0x92,
    0xD3, 0x8D, 0x6F, 0x31, 0xB2, 0xEC, 0x0E, 0x50,
    0xAF, 0xF1, 0x13, 0x4D, 0xCE, 0x90, 0x72, 0x2C,
    0x6D, 0x33, 0xD1, 0x8F, 0x0C, 0x52, 0xB0, 0xEE,
    0x32, 0x6C, 0x8E, 0xD0, 0x53, 0x0D, 0xEF, 0xB1,
    0xF0, 0xAE, 0x4C, 0x12, 0x91, 0xCF, 0x2D, 0x73,
    0xCA, 0x94, 0x76, 0x28, 0xAB, 0xF5, 0x17, 0x49,
    0x08, 0x56, 0xB4, 0xEA, 0x69, 0x37, 0xD5, 0x8B,
    0x57, 0x09, 0xEB, 0xB5, 0x36, 0x68, 0x8A, 0xD4,
    0x95, 0xCB, 0x29, 0x77, 0xF4, 0xAA, 0x48, 0x16,
    0xE9, 0xB7, 0x55, 0x0B, 0x88, 0xD6, 0x34, 0x6A,
    0x2B, 0x75, 0x97, 0xC9, 0x4A, 0x14, 0xF6, 0xA8,
    0x74, 0x2A, 0xC8, 0x96, 0x15, 0x4B, 0xA9, 0xF7,
    0xB6, 0xE8, 0x0A, 0x54, 0xD7, 0x89, 0x6B, 0x35
};

/*===========================================================================
 * 校验模式设置
 *===========================================================================*/

/**
 * @brief   设置全局校验模式
 * @param   mode  校验模式枚举
 */
void bihuan_set_checksum_mode(BihuanChecksumMode mode)
{
    if (mode <= BIHUAN_CHECKSUM_CRC8)
    {
        _checksum_mode = mode;
    }
}

/**
 * @brief   获取当前校验模式
 * @retval  当前校验模式
 */
BihuanChecksumMode bihuan_get_checksum_mode(void)
{
    return _checksum_mode;
}

/*===========================================================================
 * 校验计算 — XOR
 *===========================================================================*/

/**
 * @brief   XOR 异或校验
 * @param   data  数据缓冲区
 * @param   len   数据字节数
 * @retval  所有字节异或结果
 */
uint8_t bihuan_calc_xor(const uint8_t *data, uint8_t len)
{
    uint8_t i;
    uint8_t xor_val;

    if (data == NULL || len == 0)
    {
        return 0;
    }

    xor_val = data[0];
    for (i = 1; i < len; i++)
    {
        xor_val ^= data[i];
    }

    return xor_val;
}

/*===========================================================================
 * 校验计算 — CRC-8 (多项式 0x5E)
 *===========================================================================*/

/**
 * @brief   CRC-8 校验
 * @param   data  数据缓冲区
 * @param   len   数据字节数
 * @retval  CRC-8 校验结果
 */
uint8_t bihuan_calc_crc8(const uint8_t *data, uint8_t len)
{
    uint8_t i;
    uint8_t crc8;

    if (data == NULL || len == 0)
    {
        return 0;
    }

    crc8 = data[0];
    for (i = 1; i < len; i++)
    {
        crc8 = crc8_table[crc8 ^ data[i]];
    }

    return crc8;
}

/*===========================================================================
 * 校验计算 — 统一入口
 *===========================================================================*/

/**
 * @brief   根据当前校验模式自动选择算法计算校验和
 * @param   data  数据缓冲区
 * @param   len   数据字节数
 * @retval  校验和
 */
uint8_t bihuan_calc_checksum(const uint8_t *data, uint8_t len)
{
    switch (_checksum_mode)
    {
        case BIHUAN_CHECKSUM_XOR:
            return bihuan_calc_xor(data, len);

        case BIHUAN_CHECKSUM_CRC8:
            return bihuan_calc_crc8(data, len);

        case BIHUAN_CHECKSUM_FIXED:
        default:
            return 0x6B;  /* 固定校验字节 */
    }
}


/**
 * @brief 校验接收帧的校验字节是否正确
 * @param buf 接收完整缓冲区（地址+命令+数据+校验）
 */
static bool bihuan_check_rx_frame(const uint8_t *buf, uint8_t total_len)
{
    if(total_len < 2) return false;
    uint8_t data_len = total_len - 1; // 除去最后校验字节
    uint8_t recv_cs = buf[total_len - 1];
    // 修复传参语法错误
    uint8_t calc_cs = bihuan_calc_checksum(buf, data_len);
    return (recv_cs == calc_cs);
}
/*===========================================================================
 * UART 底层通讯
 *===========================================================================*/

/**
 * @brief   发送一帧完整指令
 * @param   uart  UART 外设基地址
 * @param   data  数据缓冲区
 * @param   len   发送字节数
 */
void bihuan_send_frame(UART_Regs *uart, const uint8_t *data, uint8_t len)
{
    uint8_t i;

    if (uart == NULL || data == NULL || len == 0)
    {
        return;
    }

    for (i = 0; i < len; i++)
    {
        DL_UART_transmitDataBlocking(uart, data[i]);
    }
}

/**
 * @brief   带超时的阻塞式读取
 * @param   uart       UART 外设基地址
 * @param   buffer     接收缓冲区
 * @param   len        期望读取字节数
 * @param   timeout_ms 超时时间 (毫秒), 0 = 不限时
 * @retval  实际读取字节数
 *
 * @note    使用毫秒级轮询实现超时:
 *          每 1ms 检查一次 RX FIFO，有数据就读一字节，超时则退出。
 *          这样既避免了纯阻塞导致死等，也不需要依赖定时器中断。
 */
uint8_t bihuan_read_bytes(UART_Regs *uart, uint8_t *buffer, uint8_t len,
                           uint32_t timeout_ms)
{
    uint8_t  count   = 0;
    uint32_t elapsed = 0;

    if (uart == NULL || buffer == NULL || len == 0)
    {
        return 0;
    }

    while (count < len)
    {
        /* 检查 RX FIFO 是否有数据 */
        if (!DL_UART_isRXFIFOEmpty(uart))
        {
            buffer[count] = (uint8_t)DL_UART_receiveDataBlocking(uart);
            count++;
        }
        else
        {
            /* 每次轮询延时 1ms */
            delay_ms(1);
            elapsed++;
        }

        /* 超时检查 */
        if (timeout_ms > 0 && elapsed >= timeout_ms)
        {
            break;
        }
    }

    return count;
}

/*===========================================================================
 * 内部辅助函数
 *===========================================================================*/

/**
 * @brief   构建并发送一条指令 (内部使用)
 * @param   uart     UART 外设基地址
 * @param   addr     电机地址
 * @param   cmd      命令字
 * @param   payload  载荷数据 (可为 NULL)
 * @param   pay_len  载荷字节数
 */
static void _bihuan_send_command(UART_Regs *uart, uint8_t addr, uint8_t cmd,
                                  const uint8_t *payload, uint8_t pay_len)
{
    uint8_t frame[32];
    uint8_t data_len = 0;
    uint8_t i;

    // 1. 只组装【地址+命令+载荷】，不包含校验
    frame[data_len++] = addr;
    frame[data_len++] = cmd;
    if (payload != NULL && pay_len > 0)
    {
        for (i = 0; i < pay_len; i++)
        {
            frame[data_len++] = payload[i];
        }
    }
    // 2. 计算校验（只算前面data_len个字节）
    uint8_t cs = bihuan_calc_checksum(frame, data_len);
    frame[data_len++] = cs;
    // 3. 发送整帧
    bihuan_send_frame(uart, frame, data_len);
    delay_ms(80); // 关键：每条指令间隔80ms，驱动器处理时间
}
/*===========================================================================
 * 使能 / 失能控制
 *===========================================================================*/

/**
 * @brief   电机使能 / 失能
 * @param   uart   UART 外设基地址
 * @param   addr   电机地址
 * @param   state  使能状态 1使能 0失能
 */
void bihuan_enable(UART_Regs *uart, uint8_t addr, BihuanEnableState state)
{
    uint8_t payload[3];
    payload[0] = 0xAB;    // 驱动器协议固定字节
    payload[1] = (uint8_t)state; // 修复uint8→uint8_t
    payload[2] = 0x00;    // 同步标志位：0=不启用多机同步
    // 载荷长度改为3
    _bihuan_send_command(uart, addr, 0xF3, payload, 3);
}
/*===========================================================================
 * 紧急停止
 *===========================================================================*/

/**
 * @brief   紧急停止
 * @param   uart  UART 外设基地址
 * @param   addr  电机地址
 */
// 正确停止函数
void bihuan_stop(UART_Regs *uart, uint8_t addr)
{
    uint8_t payload[2] = {0x98, 0x00};
    _bihuan_send_command(uart, addr, 0xFE, payload, 2);
}

/*===========================================================================
 * 同步停止所有电机 (广播地址 0x00)
 *===========================================================================*/

/**
 * @brief   广播停止总线上所有电机
 * @param   uart  UART 外设基地址
 */
/*===========================================================================
 * 同步停止所有电机 (广播地址 0x00)
 *===========================================================================*/
/*
 * @brief   广播停止总线上所有电机
 * @param   uart  UART 外设基地址
 */
void bihuan_stop_all(UART_Regs *uart)
{
    // 急停固定载荷 0x98 0x00
    uint8_t payload_stop[2] = {0x98, 0x00};
    // 5个参数完整顺序：uart,广播地址0x00,命令0xFE,载荷指针,载荷长度2
    _bihuan_send_command(uart, 0x00, 0xFE, payload_stop, 2);
}
/*===========================================================================
 * 触发回零
 *===========================================================================*/

/**
 * @brief   触发回零动作
 * @param   uart  UART 外设基地址
 * @param   addr  电机地址
 */
void bihuan_homing(UART_Regs *uart, uint8_t addr)
{
    uint8_t payload[1] = {0x00};
    _bihuan_send_command(uart, addr, 0x3A, payload, 1);
}

/*===========================================================================
 * 设置当前位置为零点
 *===========================================================================*/

/**
 * @brief   将当前位置设为单圈零点
 * @param   uart  UART 外设基地址
 * @param   addr  电机地址
 */
void bihuan_set_zero(UART_Regs *uart, uint8_t addr)
{
    uint8_t payload[1] = {0x00};
    _bihuan_send_command(uart, addr, 0x3E, payload, 1);
}

/*===========================================================================
 * 绝对位置控制
 * 命令字：0xFD
 * 载荷固定10字节顺序：
 * dir(1) + speedH(1) + speedL(1) + accel(1) + P3 P2 P1 P0(4) + mode(1) + sync(1)
 * mode=0x01 代表绝对位置，sync=0关闭多机同步
 *===========================================================================*/
/**
 * @brief   绝对位置控制
 * @param   uart       UART 外设基地址
 * @param   addr       电机地址
 * @param   dir        方向
 * @param   speed_rpm  转速 (RPM)
 * @param   accel      加速度
 * @param   pulses     绝对位置 (脉冲数)
 */
void bihuan_pos_absolute(UART_Regs *uart, uint8_t addr,
                          BihuanDirection dir, uint16_t speed_rpm,
                          uint8_t accel, int32_t pulses)
{
    uint8_t payload[10];
    if (speed_rpm > 5000) speed_rpm = 5000;
    // if (accel == 0) accel = 1;
    payload[0] = (uint8_t)dir;
    payload[1] = (speed_rpm >> 8) & 0xFF;
    payload[2] = speed_rpm & 0xFF;
    payload[3] = accel;
    payload[4] = (pulses >> 24) & 0xFF;
    payload[5] = (pulses >> 16) & 0xFF;
    payload[6] = (pulses >> 8)  & 0xFF;
    payload[7] = pulses & 0xFF;
    payload[8] = 0x01; // 1=绝对位置
    payload[9] = 0x00; // 不同步
    _bihuan_send_command(uart, addr, 0xFD, payload, 10);
}

/*===========================================================================
 * 相对位置控制
 *
 * 帧格式: 与绝对位置相同, 命令字为 0xFE
 *===========================================================================*/

/**
 * @brief   相对位置控制 (增量)
 * @param   uart       UART 外设基地址
 * @param   addr       电机地址
 * @param   dir        方向
 * @param   speed_rpm  转速 (RPM)
 * @param   accel      加速度
 * @param   pulses     相对位移脉冲数 (>0)
 */
void bihuan_pos_relative(UART_Regs *uart, uint8_t addr,
                          BihuanDirection dir, uint16_t speed_rpm,
                          uint8_t accel, int32_t pulses)
{
    uint8_t payload[10]; // dir + 速度2 + 加速度1 + 脉冲4 + 模式1 + 同步1 = 10字节
    if (speed_rpm > 5000) speed_rpm = 5000;
    // if (accel == 0) accel = 1;
    // 1. 方向（手册第一个载荷字节）
    payload[0] = (uint8_t)dir;
    // 2. 速度大端
    payload[1] = (speed_rpm >> 8) & 0xFF;
    payload[2] = speed_rpm & 0xFF;
    // 3. 加速度
    payload[3] = accel;
    // 4. 4字节脉冲（大端）
    payload[4] = (pulses >> 24) & 0xFF;
    payload[5] = (pulses >> 16) & 0xFF;
    payload[6] = (pulses >> 8)  & 0xFF;
    payload[7] = pulses & 0xFF;
    // 5. 0=相对位置模式
    payload[8] = 0x00;
    // 6. 多机同步关闭
    payload[9] = 0x00;

    _bihuan_send_command(uart, addr, 0xFD, payload, 10);
}
/*===========================================================================
 * 速度模式控制
 *
 * 帧格式:
 *   [Addr] [0xF6] [Dir] [SpeedH] [SpeedL] [Accel] [CS]
 *===========================================================================*/

/**
 * @brief   速度模式控制
 * @param   uart       UART 外设基地址
 * @param   addr       电机地址
 * @param   dir        方向
 * @param   speed_rpm  转速 (0~5000 RPM)
 * @param   accel      加速度 (1~255)
 */
void bihuan_speed_control(UART_Regs *uart, uint8_t addr,
                           BihuanDirection dir, uint16_t speed_rpm,
                           uint8_t accel)
{
    uint8_t payload[5]; // 增加同步字节
    if (speed_rpm > 5000) speed_rpm = 5000;
    // if (accel == 0)       accel = 1;
    payload[0] = (uint8_t)dir;
    payload[1] = (speed_rpm >> 8) & 0xFF;
    payload[2] = speed_rpm & 0xFF;
    payload[3] = accel;
    payload[4] = 0x00; // 多机同步关闭
    _bihuan_send_command(uart, addr, 0xF6, payload, 5);
}

/*===========================================================================
 * 读取编码器位置
 *
 * 发送: [Addr] [0x36] [CS]
 * 应答: [Addr] [0x36] [P3] [P2] [P1] [P0] [CS]
 *===========================================================================*/

/**
 * @brief   读取编码器实时位置
 * @param   uart  UART 外设基地址
 * @param   addr  电机地址
 * @retval  编码器位置 (脉冲数, 有符号 32 位)
 */
int32_t bihuan_read_position(UART_Regs *uart, uint8_t addr)
{
    uint8_t rx_buf[8];
    uint8_t rx_len;
    int32_t pos = 0;
    uint8_t send_payload[1] = {0x00};

    _bihuan_send_command(uart, addr, 0x36, send_payload, 1);
    rx_len = bihuan_read_bytes(uart, rx_buf, 7, 100);

    // 新增校验判断，帧长度7，最后1字节是校验
    if (rx_len == 7 && bihuan_check_rx_frame(rx_buf, 7))
    {
        pos  = ((int32_t)rx_buf[2] << 24) & 0xFF000000;
        pos |= ((int32_t)rx_buf[3] << 16) & 0x00FF0000;
        pos |= ((int32_t)rx_buf[4] << 8)  & 0x0000FF00;
        pos |= ((int32_t)rx_buf[5])        & 0x000000FF;
    }
    // 校验失败直接返回0
    return pos;
}

/*===========================================================================
 * 读取实时转速
 *
 * 发送: [Addr] [0x37] [CS]
 * 应答: [Addr] [0x37] [SpeedH] [SpeedL] [Dir] [CS]
 *       方向: 0=CW(正), 1=CCW(负)
 *===========================================================================*/

/**
 * @brief   读取电机实时转速
 * @param   uart  UART 外设基地址
 * @param   addr  电机地址
 * @retval  转速 (RPM), 正值为 CW, 负值为 CCW
 */
int16_t bihuan_read_speed_rpm(UART_Regs *uart, uint8_t addr)
{
    uint8_t rx_buf[8];
    uint8_t rx_len;
    int16_t speed = 0;
    uint8_t send_payload[1] = {0x00};

    _bihuan_send_command(uart, addr, 0x37, send_payload, 1);

    rx_len = bihuan_read_bytes(uart, rx_buf, 6, 100);
    if (rx_len >= 5)
    {
        speed  = ((int16_t)rx_buf[2] << 8) & 0xFF00;
        speed |= ((int16_t)rx_buf[3])      & 0x00FF;
        if (rx_buf[4] == (uint8_t)BIHUAN_DIR_CCW)
        {
            speed = (int16_t)(-(int32_t)speed);
        }
    }
    return speed;
}
/*===========================================================================
 * 读取电机综合状态
 *
 * 分两次读取:
 *   1. 位置 (0x36)
 *   2. 转速 (0x37)
 * 其他信息 (电压 / 电流 / 温度) 通过 0x48 读取
 *
 * 0x48 应答格式:
 *   [Addr] [0x48] [V_H] [V_L] [C_H] [C_L] [T_H] [T_L] [CS]
 *   电压: uint16, mV
 *   电流: uint16, mA
 *   温度: uint16, 0.1°C
 *===========================================================================*/

/**
 * @brief   读取电机综合状态
 * @param   uart    UART 外设基地址
 * @param   addr    电机地址
 * @param   status  状态结构体指针 (输出)
 */
void bihuan_read_status(UART_Regs *uart, uint8_t addr,
                        BihuanMotorStatus *status)
{
    uint8_t rx_buf[10];
    uint8_t rx_len;
    uint8_t send_payload[1] = {0x00};
    if (status == NULL) return;

    status->address = addr;
    status->position = bihuan_read_position(uart, addr);
    // 修复：补充addr第二个参数
    status->speed_rpm = bihuan_read_speed_rpm(uart, addr);

    /* 读取0x48补齐载荷 */
    _bihuan_send_command(uart, addr, 0x48, send_payload, 1);
    rx_len = bihuan_read_bytes(uart, rx_buf, 9, 100);
    if (rx_len >= 8)
    {
        status->voltage_mv  = ((uint16_t)rx_buf[2] << 8) | rx_buf[3];
        status->current_ma  = ((uint16_t)rx_buf[4] << 8) | rx_buf[5];
        status->temperature_c = ((uint16_t)rx_buf[6] << 8) | rx_buf[7];
        status->temperature_c = status->temperature_c / 10;
    }
    status->fault_code = 0;
    status->is_enabled = true;
    status->is_closed_loop = true;
}
/*===========================================================================
 * 切换开环 / 闭环模式
 *
 * 发送: [Addr] [0x51] [Mode] [CS]
 *       Mode: 0 = 开环, 1 = 闭环
 *===========================================================================*/

/**
 * @brief   切换开环 / 闭环控制模式
 * @param   uart  UART 外设基地址
 * @param   addr  电机地址
 * @param   mode  目标模式
 */
void bihuan_set_loop_mode(UART_Regs *uart, uint8_t addr,
                           BihuanLoopMode mode)
{
    uint8_t payload[1];

    payload[0] = (uint8_t)mode;

    _bihuan_send_command(uart, addr, 0x51, payload, 1);
}

/*===========================================================================
 * 设置电机通讯地址
 *
 * 发送: [Addr] [0x83] [NewAddr] [CS]
 *===========================================================================*/

/**
 * @brief   修改电机通讯地址
 * @param   uart      UART 外设基地址
 * @param   old_addr  当前地址
 * @param   new_addr  新地址 (1~255)
 */
void bihuan_set_address(UART_Regs *uart, uint8_t old_addr, uint8_t new_addr)
{
    uint8_t payload[1];

    if (new_addr == 0 || new_addr == old_addr)
    {
        return;
    }

    payload[0] = new_addr;

    _bihuan_send_command(uart, old_addr, 0x83, payload, 1);
}

/*===========================================================================
 * 保存参数到 ROM
 *
 * 发送: [Addr] [0x80] [CS]
 *===========================================================================*/

/**
 * @brief   将当前参数写入 ROM (掉电保存)
 * @param   uart  UART 外设基地址
 * @param   addr  电机地址
 */
void bihuan_save_to_rom(UART_Regs *uart, uint8_t addr)
{
    uint8_t payload[1] = {0x00};
    _bihuan_send_command(uart, addr, 0x80, payload, 1);
}

void bihuan_init()
{
     // 步骤1：设置校验模式（固定0x6B，和驱动器匹配）
    bihuan_set_checksum_mode(BIHUAN_CHECKSUM_FIXED);
    delay_ms(50);

    // 步骤2：电机使能，上锁输出扭矩
    bihuan_enable(UART_0_INST, 0x01, BIHUAN_ENABLE);
    delay_ms(50);
}
