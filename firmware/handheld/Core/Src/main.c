/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "i2c.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "oled.h"
#include "mpu6050.h"
#include "gesture.h"
#include "hb_uart.h"
#include <stdio.h>
#include <string.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/*---------------------------------------------------------------------
 * 轴映射 —— 按实际佩戴方向定，改这两行就能换方向
 *
 *   实测（MPU6050 绑在手指上）：
 *     手指前倾/下压 → ROLL 减小
 *     手指后仰/上扬 → ROLL 增大
 *     手指左偏      → PITCH 减小
 *     手指右偏      → PITCH 增大
 *
 *   所以：
 *     ANG_FWD  = -g_roll    前倾时变成正
 *     ANG_LEFT = -g_pitch   左偏时变成正
 *
 *   如果哪天换了绑法导致方向反了，把减号去掉即可
 *---------------------------------------------------------------------*/
#define ANG_FWD     (-g_roll)
#define ANG_LEFT    (-g_pitch)

/*---------------------------------------------------------------------
 * 蓝牙发送策略
 *
 *   原来每 20ms 无脑发一帧（50Hz），实际测下来 HC-05 扛不住这么密的
 *   连续小包，会丢数据甚至卡死。现在改成：
 *
 *     指令一变      → 立刻发（响应快，不迟钝）
 *     指令没变      → 每 HB_KEEPALIVE_MS 发一次保活（喂车端的 500ms 超时）
 *
 *   平时只有 5Hz，比原来少 90% 的流量，车端超时还有 2.5 倍余量。
 *   如果还是丢，把 HB_KEEPALIVE_MS 往大调（300、400）。
 *---------------------------------------------------------------------*/
#define HB_KEEPALIVE_MS   200

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
char     text[20];              /* OLED 格式化缓冲 */
uint32_t last_show;             /* 上次刷屏时刻 */
uint32_t last_try;              /* 上次尝试初始化 MPU6050 的时刻 */
uint32_t last_ctrl;             /* 上次姿态采样 + 发送的时刻 */
uint32_t last_key;              /* 上次按键的时刻 */
uint32_t tx_cnt;                /* 累计发送次数 */
uint8_t  mpu_ok;                /* 1 = 检测到 MPU6050 */
uint8_t  tx_en;                 /* 1 = 允许发送手势 */
uint8_t  cur_cmd;               /* 当前手势指令 */
uint8_t  sent_cmd;              /* 上一次发出去的指令 */
uint32_t last_tx;               /* 上次发送时刻 */
float    g_fwd_ang;             /* 映射后的前倾量，显示用 */
float    g_left_ang;            /* 映射后的左倾量，显示用 */
uint8_t  scan_buf[8];           /* I2C 扫描到的地址 */
uint8_t  scan_n;                /* 扫到几个设备 */
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* 扫描 I2C 总线，把应答的地址填进 buf，返回找到的个数 */
static uint8_t I2C_Scan(uint8_t *buf, uint8_t max)
{
  uint8_t addr;
  uint8_t n = 0;

  /* HAL 的 I2C 出错后有时会卡在 BUSY，先复位一下外设再扫 */
  if (HAL_I2C_GetState(&hi2c1) != HAL_I2C_STATE_READY)
  {
    HAL_I2C_DeInit(&hi2c1);
    MX_I2C1_Init();
  }

  for (addr = 0x08; addr < 0x78; addr++)
  {
    if (HAL_I2C_IsDeviceReady(&hi2c1, (uint16_t)(addr << 1), 2, 5) == HAL_OK)
    {
      if (n < max)
      {
        buf[n] = addr;
      }
      n++;
    }
  }

  return n;
}

/* 把扫描到的地址拼成 "3C 68" 这种字符串 */
static void ScanToString(char *out)
{
  uint8_t i;

  out[0] = '\0';

  if (scan_n == 0)
  {
    sprintf(out, "NONE");
    return;
  }

  for (i = 0; i < scan_n && i < 4; i++)
  {
    sprintf(out + strlen(out), "%02X ", scan_buf[i]);
  }
}

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_I2C1_Init();
  MX_USART1_UART_Init();
  /* USER CODE BEGIN 2 */

  /*---------------------------------------------------------------------
   * OLED 先点亮，这样后面哪一步卡住都能看出来
   *---------------------------------------------------------------------*/
  OLED_Init();
  OLED_Clear();
  OLED_ShowString(0, 0, "  HANDHELD   ");
  OLED_ShowString(0, 1, "  MPU6050    ");
  OLED_ShowString(0, 2, "  TEST       ");
  OLED_ShowString(0, 3, "  STARTING   ");
  OLED_Refresh();

  /*---------------------------------------------------------------------
   * MPU6050 初始化，返回 0 表示找到了
   *---------------------------------------------------------------------*/
  mpu_ok = (MPU6050_Init() == 0) ? 1 : 0;

  /*---------------------------------------------------------------------
   * 没找到就扫一遍 I2C 总线，看看上面到底挂了哪些设备
   *   OLED 在 0x3C，MPU6050 应该出现在 0x68（AD0 接地）
   *   如果扫出来是 0x69，说明 AD0 没接地
   *   如果只扫到 0x3C，说明 MPU6050 根本没上电或没接上
   *---------------------------------------------------------------------*/
  scan_n = I2C_Scan(scan_buf, sizeof(scan_buf));

  OLED_Clear();

  if (mpu_ok == 1)
  {
    OLED_ShowString(0, 0, "  MPU6050    ");
    OLED_ShowString(0, 1, "  INIT  OK   ");
    OLED_ShowString(0, 2, "  SCAN:      ");
    ScanToString(text);
    OLED_ShowString(48, 2, text);
  }
  else
  {
    OLED_ShowString(0, 0, "  MPU6050    ");
    OLED_ShowString(0, 1, "  NOT FOUND  ");
    OLED_ShowString(0, 2, "BUS:");
    ScanToString(text);
    OLED_ShowString(32, 2, text);
    OLED_ShowString(0, 3, " 0x68 MISSING");
  }
  OLED_Refresh();
  HAL_Delay(1500);

  OLED_Clear();
  last_show = HAL_GetTick();
  last_try  = HAL_GetTick();
  last_ctrl = HAL_GetTick();

  /*---------------------------------------------------------------------
   * 开机把当前姿态记成零位
   *   手平放通电就行，这样 -2.1° / -0.5° 的初始偏差自动扣掉
   *
   * 发送默认关闭（tx_en = 0）
   *   上电后必须按一下 KEY2 才会开始往车端发指令，
   *   避免刚上电手还没摆好就把车带跑
   *---------------------------------------------------------------------*/
  if (mpu_ok == 1)
  {
    MPU6050_SetZero();
    cur_cmd  = GEST_STOP;
    sent_cmd = GEST_NONE;
  }
  tx_en   = 0;                    /* 默认 TX OFF */
  last_tx = HAL_GetTick();

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */

    /*---------------------------------------------------------------------
     * 20ms 一次：读姿态 → 判手势 → 发蓝牙
     *   手持端每 20ms 发一帧，车端 500ms 收不到才停，余量很大
     *---------------------------------------------------------------------*/
    if ((HAL_GetTick() - last_ctrl) >= 20)
    {
      last_ctrl = HAL_GetTick();

      if (mpu_ok == 1)
      {
        MPU6050_Update();

        if (g_mpu_errcnt > 5)
        {
          /*-------------------------------------------------------
           * 连续 5 次读不到（约 100ms），传感器可能松了
           * 这时候角度是冻结的，手势判定不可信，直接发停车保平安
           *-------------------------------------------------------*/
          cur_cmd = GEST_STOP;
        }
        else
        {
          /* 把 pitch/roll 换算成"前倾量 / 左倾量"，再交给手势判定 */
          g_fwd_ang  = ANG_FWD;
          g_left_ang = ANG_LEFT;

          cur_cmd = Gesture_Update(g_fwd_ang, g_left_ang);
        }

        /*---------------------------------------------------------------
         * 发送策略：变了立刻发，没变就每隔 HB_KEEPALIVE_MS 喂一次
         *---------------------------------------------------------------*/
        if (tx_en == 1)
        {
          if (cur_cmd != sent_cmd || (HAL_GetTick() - last_tx) >= HB_KEEPALIVE_MS)
          {
            HB_SendChar(cur_cmd);
            HB_SendChar('\n');

            sent_cmd = cur_cmd;
            last_tx  = HAL_GetTick();
            tx_cnt++;
          }
        }
      }
    }

    /*---------------------------------------------------------------------
     * 按键（低电平有效，内部上拉）
     *   KEY1 = PB10 ：校准零位（把当前姿态当成平放）
     *   KEY2 = PB0  ：暂停 / 恢复 手势发送
     *---------------------------------------------------------------------*/
    if ((HAL_GetTick() - last_key) >= 300)
    {
      if (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_10) == GPIO_PIN_RESET)
      {
        last_key = HAL_GetTick();
        if (mpu_ok == 1)
        {
          MPU6050_SetZero();
        }
        HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13);
      }

      if (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_0) == GPIO_PIN_RESET)
      {
        last_key = HAL_GetTick();
        tx_en = (tx_en == 1) ? 0 : 1;

        if (tx_en == 0)
        {
          /* 暂停的时候补发一个停车，别让车一直冲 */
          HB_SendChar(GEST_STOP);
          HB_SendChar('\n');
        }
        else
        {
          sent_cmd = GEST_NONE;     /* 恢复时强制重发一次当前状态 */
          last_tx  = HAL_GetTick();
        }
      }
    }

    /*---------------------------------------------------------------------
     * 没找到模块就每 2 秒重试一次
     *   这样接好线不用重新上电，插上就自动认出来
     *---------------------------------------------------------------------*/
    if (mpu_ok == 0 && (HAL_GetTick() - last_try) >= 2000)
    {
      last_try = HAL_GetTick();

      scan_n = I2C_Scan(scan_buf, sizeof(scan_buf));

      if (MPU6050_Init() == 0)
      {
        mpu_ok = 1;
        MPU6050_SetZero();
        sent_cmd = GEST_NONE;
        last_tx  = HAL_GetTick();
        /* 注意：这里不自动打开 tx_en，仍然要按 KEY2 才发 */
      }
    }

    /*---------------------------------------------------------------------
     * 每圈都清一下串口接收寄存器
     *   不回读的话 HC-05 缓冲区会被塞满，跑一会儿就整条链路卡死
     *---------------------------------------------------------------------*/
    HB_DrainRx();

    /*---------------------------------------------------------------------
     * 200ms 刷一次屏
     *   I2C 100kHz 刷满 1KB 大概要 100ms，不能每圈都刷
     *---------------------------------------------------------------------*/
    if ((HAL_GetTick() - last_show) >= 200)
    {
      last_show = HAL_GetTick();

      HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13);       /* 板载 LED 心跳 */

      if (mpu_ok == 1)
      {
        sprintf(text, "FWD %+6.1f", g_fwd_ang);
        OLED_ShowString(0, 0, text);

        sprintf(text, "LFT %+6.1f", g_left_ang);
        OLED_ShowString(0, 1, text);

        sprintf(text, "CMD %s %s", Gesture_Name(cur_cmd),
                (tx_en == 1) ? "TXON " : "TXOFF");
        OLED_ShowString(0, 2, text);

        sprintf(text, "TX%6lu E%3lu", (unsigned long)tx_cnt,
                (unsigned long)g_mpu_errcnt);
        OLED_ShowString(0, 3, text);
      }
      else
      {
        OLED_ShowString(0, 0, "  MPU6050    ");
        OLED_ShowString(0, 1, "  NOT FOUND  ");

        sprintf(text, "BUS:");
        ScanToString(text + 4);
        OLED_ShowString(0, 2, text);

        OLED_ShowString(0, 3, " 0x68 MISSING");
      }

      OLED_Refresh();
    }
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
