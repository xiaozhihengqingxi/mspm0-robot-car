#include "hc05.h"

/*===========================================================================
 * 接收状态
 *   s_cmd      当前有效指令
 *   s_tick     最后一帧到达的时刻（ms），用来判超时
 *   s_online   1 = 还在收，0 = 超时掉线
 *   s_last     最近一次收到的原始字节（诊断看用）
 *   s_rx_count 累计收到多少字节（诊断看用，一直涨说明物理链路通了）
 *===========================================================================*/
static volatile uint8_t  s_cmd    = HC05_CMD_NONE;
static volatile uint32_t s_tick;
static volatile uint8_t  s_online;
static volatile uint8_t  s_last;
static volatile uint32_t s_rx_count;
static volatile uint32_t s_tx_count;

/*===========================================================================
 * 差速补偿
 *   s_trim 单独存，不放在 fun.c 里，
 *   这样中断里改了以后主循环立刻能读到，不用加锁。
 *===========================================================================*/
#define HC05_TRIM_STEP   4.0f
#define HC05_TRIM_MAX    60.0f

static volatile float s_trim;

/* 提示音请求：0 = 无，1 = 出发，2 = 到达 */
static volatile uint8_t s_beep_req;

/*===========================================================================
 * 转向请求（3 字节帧：'T' + 角度高 + 角度低）
 *   s_turn_state  0 = 空闲，1 = 正在收角度（已收到 'T'，等 2 个字节）
 *   s_turn_hi     角度高字节
 *   s_turn_req    1 = 有新的转向请求待处理
 *   s_turn_deg    请求的角度（度，正=右转，负=左转）
 *===========================================================================*/
static volatile uint8_t s_turn_state;
static volatile uint8_t s_turn_hi;
static volatile uint8_t s_turn_req;
static volatile float   s_turn_deg;

float hc05_get_trim(void)
{
    return s_trim;
}

void hc05_set_trim(float v)
{
    if(v >  HC05_TRIM_MAX) v =  HC05_TRIM_MAX;
    if(v < -HC05_TRIM_MAX) v = -HC05_TRIM_MAX;
    s_trim = v;
}

/* 取一次提示音请求，取完自动清零（主循环每圈调一次） */
uint8_t hc05_take_beep(void)
{
    uint8_t r = s_beep_req;

    s_beep_req = 0;

    return r;
}

/*---------------------------------------------------------------------------
 * 取一次转向请求
 *   返回 1 表示有请求，角度写到 *deg（正=右转，负=左转）
 *---------------------------------------------------------------------------*/
uint8_t hc05_take_turn(float *deg)
{
    if(s_turn_req == 0) return 0;

    s_turn_req = 0;
    *deg = s_turn_deg;

    return 1;
}

/*---------------------------------------------------------------------------
 * 回执：转向完成（'K'）或失败（'X'）
 *   上位机收到 'K' 才会发直行指令
 *---------------------------------------------------------------------------*/
void hc05_send_turn_result(uint8_t ok)
{
    hc05_send_char(ok ? HC05_CMD_TURN_OK : HC05_CMD_TURN_FAIL);
}

/*===========================================================================
 * 发送（阻塞）
 *===========================================================================*/
void hc05_send_char(uint8_t c)
{
    DL_UART_transmitDataBlocking(HC05_INST, c);
    s_tx_count++;
}

void hc05_send_str(const char *s)
{
    while(*s)
    {
        DL_UART_transmitDataBlocking(HC05_INST, (uint8_t)(*s));
        s_tx_count++;
        s++;
    }
}

/*===========================================================================
 * 初始化
 *===========================================================================*/
void hc05_init(void)
{
    s_cmd      = HC05_CMD_NONE;
    s_tick     = timer;
    s_online   = 0;
    s_last     = 0;
    s_rx_count = 0;
    s_trim     = 0.0f;
    s_beep_req = 0;

    s_turn_state = 0;
    s_turn_hi    = 0;
    s_turn_req   = 0;
    s_turn_deg   = 0.0f;

    NVIC_EnableIRQ(HC05_INST_INT_IRQN);
}

/*===========================================================================
 * UART0 接收中断
 *
 *   关键：收到一个字节就立刻判断，不等换行符！
 *   串口助手默认发 F 只有一个字节，没有 \r\n，
 *   要是等换行就永远收不到指令。
 *
 *   同时把收到的字节原样回发（echo），
 *   这样在电脑串口助手里发 F 能看到 F 回来，立刻确认 MCU 收到了。
 *===========================================================================*/
void HC05_INST_IRQHandler(void)
{
    uint8_t c;
    uint8_t u;

    switch (DL_UART_getPendingInterrupt(HC05_INST))
    {
        case DL_UART_IIDX_RX:
        {
            c = DL_UART_receiveData(HC05_INST);

            s_rx_count++;
            s_last = c;

            /* 转大写，大小写都认 */
            u = c;
            if(u >= 'a' && u <= 'z') u = (uint8_t)(u - 32);

            /*-----------------------------------------------------------
             * 转向帧解析（3 字节：'T' + 高 + 低）
             *   必须放在单字符判断之前，
             *   否则角度字节里的 'F' 'B' 之类会被当成运动指令
             *-----------------------------------------------------------*/
            if(s_turn_state == 1)
            {
                /* 正在收角度高字节 */
                s_turn_hi    = c;
                s_turn_state = 2;
                s_tick       = timer;
                s_online     = 1;
                break;
            }
            else if(s_turn_state == 2)
            {
                /* 收到低字节，拼成 int16（单位 0.1 度） */
                int16_t raw = (int16_t)(((uint16_t)s_turn_hi << 8) | (uint16_t)c);

                s_turn_deg   = (float)raw / 10.0f;   /* 0.1 度 → 度 */
                s_turn_req   = 1;
                s_turn_state = 0;
                s_tick       = timer;
                s_online     = 1;
                break;
            }

            /*-----------------------------------------------------------
             * 收到就立刻生效，不等换行
             *-----------------------------------------------------------*/
            if(u == 'F')
            {
                s_cmd    = HC05_CMD_FWD;
                s_tick   = timer;
                s_online = 1;
            }
            else if(u == 'B')
            {
                s_cmd    = HC05_CMD_BACK;
                s_tick   = timer;
                s_online = 1;
            }
            else if(u == 'L')
            {
                s_cmd    = HC05_CMD_LEFT;
                s_tick   = timer;
                s_online = 1;
            }
            else if(u == 'R')
            {
                s_cmd    = HC05_CMD_RIGHT;
                s_tick   = timer;
                s_online = 1;
            }
            else if(u == 'S')
            {
                s_cmd    = HC05_CMD_STOP;
                s_tick   = timer;
                s_online = 1;
            }
            /*-----------------------------------------------------------
             * 差速补偿按键：只改补偿量，不改当前动作，
             * 所以可以一边直行一边微调，看着车走直了就停
             *
             *   A → 车往左修（左轮慢一点）
             *   Z → 车往右修（左轮快一点）
             *   C → 补偿清零
             *-----------------------------------------------------------*/
            else if(u == 'A')
            {
                hc05_set_trim(s_trim - HC05_TRIM_STEP);
                s_tick   = timer;       /* 也算保活，别让车停下 */
                s_online = 1;
            }
            else if(u == 'Z')
            {
                hc05_set_trim(s_trim + HC05_TRIM_STEP);
                s_tick   = timer;
                s_online = 1;
            }
            else if(u == 'C')
            {
                hc05_set_trim(0.0f);
                s_tick   = timer;
                s_online = 1;
            }
            /*-----------------------------------------------------------
             * 提示音：中断里只置标志，真正的响交给主循环
             *   1 = 出发（短响）  2 = 到达（长响）
             *-----------------------------------------------------------*/
            else if(u == '1')
            {
                s_beep_req = 1;
                s_tick     = timer;
                s_online   = 1;
            }
            else if(u == '2')
            {
                s_beep_req = 2;
                s_tick     = timer;
                s_online   = 1;
            }
            /*-----------------------------------------------------------
             * 转向帧起始：'T' 后面跟 2 个字节的角度
             *   这里只置状态，等后面两个字节到齐再拼
             *-----------------------------------------------------------*/
            else if(u == 'T')
            {
                s_turn_state = 1;
                s_tick       = timer;
                s_online     = 1;
            }
            /*-----------------------------------------------------------
             * 其他字符（\r \n 之类）直接忽略，也不刷新计时
             *-----------------------------------------------------------*/

            /*-----------------------------------------------------------
             * 回声：调试的时候打开，平时关掉（见 hc05.h 里的说明）
             *-----------------------------------------------------------*/
#if HC05_ECHO
            hc05_send_char(c);
#else
            (void)c;
#endif

            break;
        }
        default:
            break;
    }
}

/*===========================================================================
 * 取当前指令
 *   超过 HC05_TIMEOUT_MS 没收到新帧 → 认为掉线，返回"无指令"
 *   这样蓝牙断了、手持端没电了，车会自动停下
 *===========================================================================*/
uint8_t hc05_get_cmd(void)
{
    if((timer - s_tick) > HC05_TIMEOUT_MS)
    {
        s_online = 0;
        s_cmd    = HC05_CMD_NONE;
    }

    return s_cmd;
}

uint8_t hc05_online(void)
{
    return s_online;
}

uint8_t hc05_last_char(void)
{
    return s_last;
}

uint32_t hc05_rx_count(void)
{
    return s_rx_count;
}

uint32_t hc05_tx_count(void)
{
    return s_tx_count;
}
