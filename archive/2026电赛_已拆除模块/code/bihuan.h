/**
 * @file    bihuan.h
 * @brief   42闭环步进电机 UART 串口控制模块 (MSPM0G3507)
 *
 * 适用驱动: Emm_V5.0 闭环步进驱动器 (张大头闭环伺服)
 * 通讯方式: UART (TTL / RS232 / RS485 通用)
 * 协议:     简化 Modbus-RTU 风格二进制指令
 *
 * 功能:
 *   - 绝对 / 相对位置控制
 *   - 速度模式控制
 *   - 使能 / 失能控制
 *   - 紧急停止
 *   - 触发回零 (Homing)
 *   - 设置单圈零点位置
 *   - 读取编码器实时位置
 *   - 读取实时转速
 *   - 读取电机综合状态
 *   - 切换开环 / 闭环模式
 *   - 校验模式切换 (固定0x6B / XOR / CRC-8)
 *
 * 设计原则:
 *   - 所有函数的控制参数均为形式参数，无硬编码，方便后期修改
 *   - 遵循 TI MSPM0 DL 库标准函数命名（不带 Main 后缀）
 *   - 状态 / 中断宏名不带多余 MAIN
 */

#ifndef __BIHUAN_H__
#define __BIHUAN_H__

#include "headfile.h"

#ifdef __cplusplus
extern "C" {
#endif

/*===========================================================================
 * 类型定义
 *===========================================================================*/

/** @brief 校验模式 */
typedef enum {
    BIHUAN_CHECKSUM_FIXED = 0,  /**< 固定字节 0x6B */
    BIHUAN_CHECKSUM_XOR   = 1,  /**< XOR 异或校验 */
    BIHUAN_CHECKSUM_CRC8  = 2   /**< CRC-8 校验 */
} BihuanChecksumMode;

/** @brief 电机转动方向 */
typedef enum {
    BIHUAN_DIR_CW  = 0,        /**< 顺时针 (正转) */
    BIHUAN_DIR_CCW = 1         /**< 逆时针 (反转) */
} BihuanDirection;

/** @brief 使能状态 */
typedef enum {
    BIHUAN_DISABLE = 0,        /**< 失能 (脱机) */
    BIHUAN_ENABLE  = 1         /**< 使能 (锁轴) */
} BihuanEnableState;

/** @brief 闭环 / 开环模式 */
typedef enum {
    BIHUAN_OPEN_LOOP  = 0,     /**< 开环模式 */
    BIHUAN_CLOSED_LOOP = 1     /**< 闭环模式 */
} BihuanLoopMode;

/** @brief 位置控制模式 */
typedef enum {
    BIHUAN_POS_ABSOLUTE = 0,   /**< 绝对位置 (多圈) */
    BIHUAN_POS_RELATIVE = 1    /**< 相对位置 (增量) */
} BihuanPosMode;

/** @brief 电机综合状态信息 */
typedef struct {
    int32_t  position;         /**< 编码器实时位置 (脉冲数, 有符号) */
    int16_t  speed_rpm;        /**< 实时转速 (RPM) */
    uint16_t voltage_mv;       /**< 母线电压 (mV) */
    uint16_t current_ma;       /**< 相电流 (mA) */
    uint16_t temperature_c;    /**< 驱动器温度 (°C) */
    uint8_t  address;          /**< 当前通讯地址 */
    uint8_t  fault_code;       /**< 故障码 (0 = 正常) */
    bool     is_enabled;       /**< 是否处于使能状态 */
    bool     is_closed_loop;   /**< 是否处于闭环模式 */
    bool     is_homed;         /**< 是否已完成回零 */
} BihuanMotorStatus;

/*===========================================================================
 * 校验与工具函数
 *===========================================================================*/

/**
 * @brief   设置全局校验模式
 * @param   mode  校验模式: BIHUAN_CHECKSUM_FIXED / _XOR / _CRC8
 * @note    默认出厂为 BIHUAN_CHECKSUM_FIXED (0x6B)
 *          切换校验模式前，确保驱动器 Checksum 菜单已对应设置
 */
void bihuan_set_checksum_mode(BihuanChecksumMode mode);

/**
 * @brief   获取当前校验模式
 * @retval  当前校验模式枚举值
 */
BihuanChecksumMode bihuan_get_checksum_mode(void);

/**
 * @brief   计算指令校验和
 * @param   data  指令数据缓冲区首地址 (不含校验字节本身)
 * @param   len   数据字节数
 * @retval  校验和结果 (1字节)
 * @note    内部根据当前 bihuan_checksum_mode 自动选择算法
 */
uint8_t bihuan_calc_checksum(const uint8_t *data, uint8_t len);

/**
 * @brief   单独计算 XOR 校验
 * @param   data  数据缓冲区
 * @param   len   数据字节数
 * @retval  XOR 校验结果
 */
uint8_t bihuan_calc_xor(const uint8_t *data, uint8_t len);

/**
 * @brief   单独计算 CRC-8 校验
 * @param   data  数据缓冲区
 * @param   len   数据字节数
 * @retval  CRC-8 校验结果
 */
uint8_t bihuan_calc_crc8(const uint8_t *data, uint8_t len);

/*===========================================================================
 * 通讯底层函数 (UART)
 *===========================================================================*/

/**
 * @brief   通过 UART 向电机驱动发送一帧指令
 * @param   uart     UART 外设基地址 (如 UART_0_INST)
 * @param   data     指令数据缓冲区 (含地址、命令、数据、校验)
 * @param   len      发送字节总数
 * @note    阻塞式发送，每个字节等待 TX FIFO 完成
 */
void bihuan_send_frame(UART_Regs *uart, const uint8_t *data, uint8_t len);

/**
 * @brief   从 UART 读取指定字节数 (阻塞式)
 * @param   uart     UART 外设基地址
 * @param   buffer   接收缓冲区
 * @param   len      期望读取字节数
 * @param   timeout_ms 超时时间 (毫秒), 0 = 无超时
 * @retval  实际读取字节数 (小于 len 表示超时)
 */
uint8_t bihuan_read_bytes(UART_Regs *uart, uint8_t *buffer, uint8_t len,
                           uint32_t timeout_ms);

/*===========================================================================
 * 电机核心控制函数
 *===========================================================================*/

/**
 * @brief   电机使能 / 失能控制
 * @param   uart    UART 外设基地址
 * @param   addr    电机通讯地址 (1~255)
 * @param   state   目标状态: BIHUAN_ENABLE 或 BIHUAN_DISABLE
 */
void bihuan_enable(UART_Regs *uart, uint8_t addr, BihuanEnableState state);

/**
 * @brief   紧急停止电机 (立即停转，保持使能锁轴)
 * @param   uart    UART 外设基地址
 * @param   addr    电机通讯地址 (1~255)
 */
void bihuan_stop(UART_Regs *uart, uint8_t addr);

/**
 * @brief   触发回零 (Homing)
 * @param   uart    UART 外设基地址
 * @param   addr    电机通讯地址 (1~255)
 * @note    电机将按预设回零参数执行回零动作
 *          回零完成后，当前位置被设为 0
 */
void bihuan_homing(UART_Regs *uart, uint8_t addr);

/**
 * @brief   设置当前位置为单圈零点
 * @param   uart    UART 外设基地址
 * @param   addr    电机通讯地址 (1~255)
 * @note    将当前单圈位置设为逻辑零点，不改变多圈累加值
 */
void bihuan_set_zero(UART_Regs *uart, uint8_t addr);

/*===========================================================================
 * 位置控制函数
 *===========================================================================*/

/**
 * @brief   绝对位置控制 (多圈绝对定位)
 * @param   uart       UART 外设基地址
 * @param   addr       电机通讯地址 (1~255)
 * @param   dir        转动方向
 * @param   speed_rpm  目标转速 (0~5000 RPM)
 * @param   accel      加速度 (1~255, 数值越大越快)
 * @param   pulses     目标绝对位置 (脉冲数, 有符号)
 * @note    电机将按指定速度 / 加速度运行到绝对位置
 *          pulses = 0 对应零点位置
 */
void bihuan_pos_absolute(UART_Regs *uart, uint8_t addr,
                          BihuanDirection dir, uint16_t speed_rpm,
                          uint8_t accel, int32_t pulses);

/**
 * @brief   相对位置控制 (增量定位)
 * @param   uart       UART 外设基地址
 * @param   addr       电机通讯地址 (1~255)
 * @param   dir        转动方向
 * @param   speed_rpm  目标转速 (0~5000 RPM)
 * @param   accel      加速度 (1~255)
 * @param   pulses     相对位移脉冲数 (> 0)
 */
void bihuan_pos_relative(UART_Regs *uart, uint8_t addr,
                          BihuanDirection dir, uint16_t speed_rpm,
                          uint8_t accel, int32_t pulses);

/*===========================================================================
 * 速度控制函数
 *===========================================================================*/

/**
 * @brief   速度模式控制 (持续恒速运转)
 * @param   uart       UART 外设基地址
 * @param   addr       电机通讯地址 (1~255)
 * @param   dir        转动方向
 * @param   speed_rpm  目标转速 (0~5000 RPM)
 * @param   accel      加速度 (1~255)
 * @note    电机将持续在指定方向以目标转速运转
 *          发送 bihuan_stop() 或速度 0 可停止
 */
void bihuan_speed_control(UART_Regs *uart, uint8_t addr,
                           BihuanDirection dir, uint16_t speed_rpm,
                           uint8_t accel);

/*===========================================================================
 * 状态读取函数
 *===========================================================================*/

/**
 * @brief   读取编码器实时位置
 * @param   uart    UART 外设基地址
 * @param   addr    电机通讯地址 (1~255)
 * @retval  当前编码器位置 (脉冲数, 有符号 32 位)
 * @note    阻塞式读取，含 100ms 超时；超时返回 0
 */
int32_t bihuan_read_position(UART_Regs *uart, uint8_t addr);

/**
 * @brief   读取电机实时转速
 * @param   uart    UART 外设基地址
 * @param   addr    电机通讯地址 (1~255)
 * @retval  当前转速 (RPM, 有符号 16 位), 正值为 CW, 负值为 CCW
 * @note    阻塞式读取，含 100ms 超时；超时返回 0
 */
int16_t bihuan_read_speed_rpm(UART_Regs *uart, uint8_t addr);

/**
 * @brief   读取电机综合状态
 * @param   uart    UART 外设基地址
 * @param   addr    电机通讯地址 (1~255)
 * @param   status  BihuanMotorStatus 结构体指针 (输出参数)
 * @note    一次性读取位置、转速、电压、电流、温度、故障码等信息
 *          阻塞式读取，超时后 status 字段保持原值不变
 */
void bihuan_read_status(UART_Regs *uart, uint8_t addr,
                         BihuanMotorStatus *status);

/*===========================================================================
 * 模式切换函数
 *===========================================================================*/

/**
 * @brief   切换开环 / 闭环控制模式
 * @param   uart    UART 外设基地址
 * @param   addr    电机通讯地址 (1~255)
 * @param   mode    目标模式: BIHUAN_OPEN_LOOP 或 BIHUAN_CLOSED_LOOP
 */
void bihuan_set_loop_mode(UART_Regs *uart, uint8_t addr,
                           BihuanLoopMode mode);

/*===========================================================================
 * 高级控制函数
 *===========================================================================*/

/**
 * @brief   同步停止多个电机 (广播)
 * @param   uart    UART 外设基地址
 * @note    使用广播地址 0x00 同时停止总线上所有电机
 */
void bihuan_stop_all(UART_Regs *uart);

/**
 * @brief   设置电机通讯地址 (修改从机地址)
 * @param   uart        UART 外设基地址
 * @param   old_addr    当前通讯地址
 * @param   new_addr    新通讯地址 (1~255)
 * @note    慎用：修改后需用新地址通讯
 */
void bihuan_set_address(UART_Regs *uart, uint8_t old_addr, uint8_t new_addr);

/**
 * @brief   将当前参数写入 ROM (掉电保存)
 * @param   uart    UART 外设基地址
 * @param   addr    电机通讯地址 (1~255)
 * @note    写入 ROM 需要一定时间 (约 20ms)，频繁写入会缩短 ROM 寿命
 */
void bihuan_save_to_rom(UART_Regs *uart, uint8_t addr);

void bihuan_init();

#ifdef __cplusplus
}
#endif

#endif /* __BIHUAN_H__ */

