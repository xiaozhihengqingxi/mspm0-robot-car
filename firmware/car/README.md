# 车端固件（MSPM0G3507）

基于 TI MSPM0G3507 的无人车执行端固件，负责电机速度闭环、IMU 航向保持、转向闭环、灯光与提示音。

## 开发环境

| 项目 | 版本 |
|---|---|
| IDE | CCS 20.5.0 |
| 配置工具 | SysConfig 1.26.2 |
| SDK | MSPM0 SDK 2.11.00.07 |
| 编译器 | tiarmclang 4.0.4.LTS |

> ⚠ 工程路径不能包含中文。CCS 的 makefile 是 UTF-8，而 `cmd.exe` 使用 GBK，中文路径会导致 SysConfig 报「文件不存在」。

## 目录结构

```
car/
├── main.c              主程序：初始化 + 主循环
├── empty.syscfg        SysConfig 图形化配置（引脚、外设、定时器）
├── code/
│   ├── fun.c / fun.h   核心逻辑：任务调度、方向环、转向闭环、OLED
│   ├── motor.c / .h    电机驱动、编码器测速、速度环 PID
│   ├── hc05.c / .h     蓝牙通信、指令解析、差速补偿
│   ├── imu601.c / .h   IMU601 串口姿态模块驱动
│   ├── oled.c / .h     OLED SSD1306 驱动
│   ├── oledfont.h      8×16 ASCII 字库
│   ├── key.c / .h      按键扫描（含消抖）
│   ├── led.c / .h      LED / RGB 控制、七色轮转
│   ├── uart.c / .h     串口辅助函数
│   └── headfile.h      统一头文件包含
├── targetConfigs/      链接脚本与设备配置
└── .settings/          CCS 工程设置
```

## 编译与烧录

1. 用 CCS 20.5.0 打开本目录（`File → Import → CCS Projects`）
2. 确认 SysConfig 版本为 1.26.2、SDK 为 2.11.00.07
3. 编译（`Project → Build`）
4. 用 XDS-110 或 MSPM0 LaunchPad 的调试器烧录

## 引脚配置

所有引脚分配在 `empty.syscfg` 中通过 SysConfig 图形化配置生成，**修改引脚必须改 syscfg 文件**，不要直接改生成的 `ti_msp_dl_config.c`。

| 功能 | 引脚 |
|---|---|
| 电机 PWM | PA12 / PA13（TIMG0，1 kHz） |
| 左轮方向 | PB17 / PB19 |
| 右轮方向 | PA16 / PB24 |
| 左轮编码器 | PA26（上升沿中断） |
| 右轮编码器 | PA25（上升沿中断） |
| 按键 | PB4 / PB5 / PA10 / PA11 |
| RGB | PB25 / PB20 / PA23 |
| 普通 LED | PA24 / PA22 / PA15 |
| 蜂鸣器 | PA2 |
| OLED | PA28 / PA31（I2C0） |
| IMU601 | PB12 / PB13（UART3，115200） |
| HC-05 | PA21 / PB18（UART2，9600） |

## 关键参数

### 速度环（`code/motor.h`）

| 宏 | 值 | 说明 |
|---|---|---|
| `ENCODER_PPR` | 364 | 每转脉冲数（13 线 × 28 减速比） |
| `WHEEL_D_MM` | 65 | 轮径 mm |
| `PID_PERIOD_MS` | 50 | 速度环周期 |
| `MOTOR_DUTY_MAX` | 800 | 占空比上限（满量程 1000） |
| `MOTOR_SPEED_MAX` | 600 | 目标速度上限 mm/s |

### 方向环与转向（`code/fun.c`）

| 宏 | 值 | 说明 |
|---|---|---|
| `TEST_SPEED` | 150 | 直行速度 mm/s |
| `YAW_KP` | 1.6 | 方向环比例 |
| `YAW_KI` | 0.9 | 方向环积分 |
| `YAW_MAX_CORR` | 70 | 差速修正上限 mm/s |
| `YAW_DEADBAND` | 0.8 | 死区 ° |
| `YAW_SIGN` | -1 | 修正方向（实测标定） |
| `YAW_SMOOTH` | 0.20 | 一阶低通 |
| `YAW_JUMP_MAX` | 15 | yaw 跳变阈值 ° |
| `TURN_DUTY_D1~D5` | 200/130/80/50/32 | 转向五档占空比 |
| `TURN_TOL` | 1.5 | 到位容差 ° |
| `TURN_TOL_LOOSE` | 4.0 | 重试用完后的容差 ° |
| `TURN_SETTLE_MS` | 400 | 到位后等待 ms |
| `TURN_RETRY_MAX` | 3 | 最多重试次数 |
| `TURN_TIMEOUT` | 30000 | 转向超时 ms |

## 通信协议

串口参数：9600 bps，8N1。

| 指令 | 含义 |
|---|---|
| `F` / `B` / `L` / `R` / `S` | 前进 / 后退 / 左转 / 右转 / 停车 |
| `1` / `2` | 出发 / 到达提示音 |
| `A` / `Z` / `C` | 差速补偿 −4 / +4 / 清零 |
| `T` + 高字节 + 低字节 | 转向帧（int16，单位 0.1°，正 = 右转） |
| `K` / `X` | 转向完成 / 失败回执 |

车端 500 ms 收不到任何字节即判定失联并自动停车。

## 注意事项

- 跨中断共享的变量必须加 `volatile`（`s_turn_state`、`s_turn_result`、`timer`、`counter_EA1/EA2` 等）
- 转向闭环的「算」在 50 ms 中断、「出」在 1 ms 中断，两者分离
- 方向环必须有积分项，否则修正量会被编码器 11.22 mm/s 的量化台阶吃掉
- 更多细节见仓库根目录 `docs/无人车项目交接书.docx` 第三章
