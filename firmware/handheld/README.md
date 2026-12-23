# 手持端固件（STM32F103C8T6）

基于 STM32F103C8T6 的手势遥控器固件，负责 MPU6050 姿态解算、手势识别与蓝牙指令发送。

## 开发环境

| 项目 | 版本 |
|---|---|
| 配置工具 | STM32CubeMX 6.18.1 |
| IDE | Keil MDK |
| HAL 库 | STM32F1xx HAL |

## 目录结构

```
handheld/
├── Core/
│   ├── Inc/
│   │   ├── main.h
│   │   ├── gesture.h        手势判定接口与阈值
│   │   ├── mpu6050.h        MPU6050 接口
│   │   ├── oled.h           OLED 接口
│   │   ├── oledfont.h       8×16 ASCII 字库
│   │   ├── hb_uart.h        蓝牙发送接口
│   │   ├── i2c.h / gpio.h / usart.h
│   │   └── stm32f1xx_hal_conf.h
│   └── Src/
│       ├── main.c           主程序：姿态读取、手势判定、蓝牙发送、OLED
│       ├── gesture.c        手势状态机
│       ├── mpu6050.c        MPU6050 驱动 + 互补滤波
│       ├── oled.c           OLED 驱动
│       ├── hb_uart.c        蓝牙发送 + 接收清空
│       ├── i2c.c            I2C1 初始化（MPU6050 + OLED 共用）
│       ├── usart.c          USART1 初始化
│       ├── gpio.c           GPIO 初始化
│       └── stm32f1xx_it.c   中断服务函数
├── Drivers/                 STM32F1xx HAL 库
├── MDK-ARM/
│   ├── shoushikongzhi.uvprojx   Keil 工程文件
│   ├── shoushikongzhi.uvoptx
│   ├── startup_stm32f103xb.s
│   ├── RTE/
│   └── DebugConfig/
├── shoushikongzhi.ioc       CubeMX 配置
└── .mxproject
```

## 编译与烧录

1. 用 Keil MDK 打开 `MDK-ARM/shoushikongzhi.uvprojx`
2. 编译（`Project → Build`）
3. 用 ST-Link 或串口 ISP 烧录到 STM32F103C8T6

> ⚠ `.uvprojx` 必须是 UTF-8 **无 BOM**，且 CubeMX 6.18 生成的文件用 LF 换行。用 PowerShell 写文件时要用 `UTF8Encoding($false)`。

## 引脚分配

| 功能 | 引脚 | 说明 |
|---|---|---|
| I2C1 SCL | PB6 | MPU6050 + OLED 共用 |
| I2C1 SDA | PB7 | MPU6050 + OLED 共用 |
| USART1 TX | PA9 | → HC-05 RXD |
| USART1 RX | PA10 | ← HC-05 TXD |
| KEY1 | PB10 | 校准姿态零位 |
| KEY2 | PB0 | 切换发送开关 |
| LED | PC13 | 运行心跳指示 |

## 关键参数

### 手势判定（`Core/Inc/gesture.h`）

| 宏 | 值 | 说明 |
|---|---|---|
| `GEST_DEADZONE` | 10.0f | 死区 ° |
| `GEST_TRIGGER` | 22.0f | 触发阈值 ° |
| `GEST_RELEASE` | 12.0f | 回差 ° |
| `HB_KEEPALIVE_MS` | 200 | 保活重发间隔 ms |

### 轴映射（`Core/Src/main.c`）

```c
#define ANG_FWD     (-g_roll)     // 前倾为正
#define ANG_LEFT    (-g_pitch)    // 左偏为正
```

MPU6050 旋转 90° 绑在手指上，所以轴映射与芯片默认方向不同。换一种佩戴方式需要重新标定。

## 工作流程

1. 上电，MPU6050 初始化，OLED 显示姿态角
2. 手平放，按 KEY1 校准零位（扣掉初始偏差）
3. 按 KEY2 解锁发送（OLED 显示 `TXON`）
4. 做手势：下压前进、上扬后退、左偏左转、右偏右转
5. 手势指令变化时立即发送，不变时每 200 ms 重发一次保活

## 注意事项

- 上电后 TX 默认关闭，必须按 KEY2 才发送（安全锁）
- 手势状态机是「先算最想要的动作，再决定要不要切」，避免两轴耦合导致状态卡死
- 手持端不读自己的串口接收，但必须每圈调用 `HB_DrainRx()` 清空接收寄存器，否则 HC-05 缓冲区会被塞满
- 更多细节见仓库根目录 `docs/无人车项目交接书.docx` 第四章
