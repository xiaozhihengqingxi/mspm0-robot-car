#include "oled.h"
#include "i2c.h"
#include "oledfont.h"
#include <string.h>

/*===========================================================================
 * SSD1306 驱动
 *   I2C 地址 0x3C（7 位），HAL 里要左移一位变成 0x78
 *   显存 8 页 x 128 列，每页 8 个像素高
 *===========================================================================*/
#define OLED_ADDR   (0x3C << 1)

static uint8_t OLED_GRAM[8][128];       /* 显存缓冲，1KB */
static uint8_t s_txbuf[129];            /* 发送缓冲：1 字节控制字 + 128 字节数据 */

/*===========================================================================
 * 底层：写命令 / 写数据
 *===========================================================================*/
static void OLED_WriteCmd(uint8_t cmd)
{
    uint8_t b[2];

    b[0] = 0x00;        /* 控制字节：0x00 = 后面是命令 */
    b[1] = cmd;

    HAL_I2C_Master_Transmit(&hi2c1, OLED_ADDR, b, 2, 50);
}

/*===========================================================================
 * 初始化
 *===========================================================================*/
void OLED_Init(void)
{
    static const uint8_t init_cmds[] = {
        0xAE,           /* 关显示 */
        0xD5, 0x80,     /* 时钟分频 */
        0xA8, 0x3F,     /* 复用率 1/64 */
        0xD3, 0x00,     /* 显示偏移 0 */
        0x40,           /* 起始行 0 */
        0x8D, 0x14,     /* 电荷泵开 */
        0x20, 0x00,     /* 水平寻址模式 */
        0xA1,           /* 段重映射，左右方向 */
        0xC8,           /* COM 扫描方向，上下方向 */
        0xDA, 0x12,     /* COM 引脚配置 */
        0x81, 0xCF,     /* 对比度 */
        0xD9, 0xF1,     /* 预充电周期 */
        0xDB, 0x40,     /* VCOMH */
        0xA4,           /* 显示跟随显存 */
        0xA6,           /* 正常显示，不反色 */
        0xAF            /* 开显示 */
    };

    uint8_t i;

    HAL_Delay(50);

    for (i = 0; i < sizeof(init_cmds); i++)
    {
        OLED_WriteCmd(init_cmds[i]);
    }

    OLED_Clear();
    OLED_Refresh();
}

/*===========================================================================
 * 清显存
 *===========================================================================*/
void OLED_Clear(void)
{
    memset(OLED_GRAM, 0, sizeof(OLED_GRAM));
}

/*===========================================================================
 * 刷屏：把 8 页数据整块推给屏
 *===========================================================================*/
void OLED_Refresh(void)
{
    uint8_t page;
    uint8_t col;

    s_txbuf[0] = 0x40;      /* 控制字节：0x40 = 后面是数据 */

    for (page = 0; page < 8; page++)
    {
        OLED_WriteCmd(0xB0 + page);     /* 选中页 */
        OLED_WriteCmd(0x00);            /* 列地址低 4 位 */
        OLED_WriteCmd(0x10);            /* 列地址高 4 位 */

        for (col = 0; col < 128; col++)
        {
            s_txbuf[col + 1] = OLED_GRAM[page][col];
        }

        HAL_I2C_Master_Transmit(&hi2c1, OLED_ADDR, s_txbuf, 129, 100);
    }
}

/*===========================================================================
 * 显示一个字符串（8x16 字体）
 *   x   : 起始像素列 0~127
 *   row : 行号 0~3，每行占两页
 *   写不满一行的部分补空格，免得上一帧的长字符残留在屏幕上
 *===========================================================================*/
void OLED_ShowString(uint8_t x, uint8_t row, char *str)
{
    uint8_t  page;
    uint8_t  i = 0;
    uint8_t  c;
    uint8_t  col;
    uint8_t  px;
    uint8_t  ended = 0;

    page = row * 2;
    if (page > 6) return;

    /* 一直填到这一行末尾，字符串后面补空格，防止上一次的长字符残留 */
    while ((x + i * 8) < 128)
    {
        if (ended == 0 && str[i] == '\0')
        {
            ended = 1;
        }

        if (ended == 0)
        {
            c = (uint8_t)str[i];
            if (c < 0x20 || c > 0x7E) c = 0x20;     /* 非 ASCII 一律显示成空格 */
        }
        else
        {
            c = 0x20;
        }

        for (col = 0; col < 8; col++)
        {
            px = (uint8_t)(x + i * 8 + col);
            if (px < 128)
            {
                OLED_GRAM[page][px]     = F8X16[(c - 0x20) * 16 + col];
                OLED_GRAM[page + 1][px] = F8X16[(c - 0x20) * 16 + 8 + col];
            }
        }

        i++;
    }
}
