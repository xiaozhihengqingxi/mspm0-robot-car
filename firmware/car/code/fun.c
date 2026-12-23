#include "fun.h"

/*===========================================================================
 * 全局变量
 *===========================================================================*/
char     text[30];                  /* OLED 格式化缓冲，够长就行 */

/*===========================================================================
 * 跨中断共享的全局变量 —— 必须加 volatile
 *
 *   这些变量在中断里被修改、在主循环里被读取。
 *   不加 volatile 的话，-O2 会把主循环里的读取缓存到寄存器，
 *   永远看不到中断里的修改。
 *===========================================================================*/
volatile uint8_t  oled_flag  = 0;   /* 0 = 主界面  1 = 数据页  2 = 参数页 */
volatile uint8_t  work_flag  = 0;   /* 0 = 待机，后面加任务就往后排       */
volatile uint8_t  run_flag   = 0;   /* 0 = 没在跑，1 = 正在跑             */

volatile uint32_t counter_EA1;      /* 左轮编码器脉冲，GPIO 中断里 ++     */
volatile uint32_t counter_EA2;      /* 右轮编码器脉冲                     */

volatile uint32_t timer;            /* 1ms 系统节拍                       */
volatile uint8_t  timer_flag;

volatile uint32_t beep_timer;       /* 蜂鸣器剩余时间                     */
volatile uint8_t  beep_flag;

/*===========================================================================
 * OLED 刷新节流
 *   OLED_Refresh() 一次要刷 1024 字节，I2C 100kHz 下差不多要 100ms，
 *   主循环里每圈都刷的话直接把 CPU 拖死，所以这里限制成 5Hz。
 *===========================================================================*/
#define OLED_REFRESH_MS     200

static uint8_t  s_oled_ready = 0;
static uint32_t s_oled_t;

/*===========================================================================
 * 【遥控 / 测试】参数
 *
 *   控制来源的优先级：
 *     1. 蓝牙（HC-05 收到有效指令）—— 优先，手持端说了算
 *     2. 按键（SW1/SW2/SW3 按住）  —— 蓝牙没数据时用来手动试车
 *     3. 都没有                     —— 停车
 *
 *   按键：
 *     SW1 → 前进     SW2 → 原地左转     SW3 → 原地右转     SW4 → 急停
 *   蓝牙：
 *     F → 前进       B → 后退
 *     L → 原地左转   R → 原地右转       S → 停车
 *
 *   TEST_SPEED        太小轮子不转就往上加（150 → 200 → 250）
 *                     直行方向反了改成负数，例如 -150
 *   TEST_TURN_SPEED   原地转的速度，原来 150 太快不好控，改成 75
 * ===========================================================================*/
#define TEST_SPEED          150.0f      /* mm/s  直行 */
#define TEST_TURN_SPEED     75.0f       /* mm/s  原地转（原来 150 的一半） */

/*===========================================================================
 * 航向保持（方向环）—— 用 IMU601 的 yaw 把行驶方向锁死
 *
 *   【实测方向，以这个为准】
 *     车头左偏 → yaw 减小        车头右偏 → yaw 增大
 *     （顺时针为正，和常见的地磁罗盘一致）
 *
 *   车往右偏 → yaw 增大 → err = 目标 − 当前 = 负数
 *   要往左拉回来 → 需要左轮慢、右轮快 → 即 L = 基础 − corr，R = 基础 + corr
 *   要求 corr > 0，而 err < 0，所以 YAW_SIGN 必须是 -1
 *
 *   【角度回绕】
 *     IMU601 的 yaw 会在某处回绕（实测出现过 270 → -271），
 *     直接用原始值做差会得到 541° 的假跳变，控制器就疯狂翻符号 → 走 S 线。
 *     所以这里先把原始 yaw 展开成"连续值" s_yaw_cont，
 *     只累加合理的增量（|d| < 60°），跳变直接丢掉。
 *
 *   【编码器量化 —— 这是方向环能不能生效的关键】
 *     MG513 编码器 364 线，只数单相上升沿，50ms 采一次：
 *       单个脉冲 = π×65/364 × 20 = 11.22 mm/s
 *     也就是说速度环能分辨的最小速度差就是 11.22 mm/s。
 *
 *     如果方向环算出来的 corr 小于 11.22，左右轮的目标速度
 *     四舍五入后可能落在【同一个脉冲数】上 → 差速为 0 → 车根本不转回来。
 *     这就是之前怎么调都走不直的根本原因。
 *
 *     解决办法：给方向环加【积分项】，让 corr 慢慢累积，
 *     跨过 11.22 这个台阶，差速才真正产生。
 *     积分饱和后限幅，防止越积越大。
 *
 *   YAW_KP       比例项，每 1° 偏差给多少 mm/s 差速
 *   YAW_KI       积分项，每 1°·s 累积多少 mm/s（跨量化台阶靠它）
 *   YAW_MAX_CORR 差速上限
 *   YAW_DEADBAND 死区，小于这个角度不修
 *   YAW_SMOOTH   修正量一阶低通系数（0~1，越小越柔）
 *===========================================================================*/
#define YAW_KP          1.6f
#define YAW_KI          0.9f
#define YAW_MAX_CORR    70.0f
#define YAW_DEADBAND    0.8f
#define YAW_SIGN        (-1.0f)
#define YAW_SMOOTH      0.20f

/* 方向环的调用周期（ms）
 *   放在 TIMA0 的 50ms 中断里跑，所以是 50 */
#define YAW_DT_MS       50.0f

/*===========================================================================
 * 转向闭环（定点导航的第一步：先把车头对准）
 *
 *   上位机发 'T' + 角度（0.1 度为单位），车端用 yaw 闭环转到位，
 *   转完回 'K'，上位机收到才发直行。
 *
 *   【为什么用占空比而不是速度环】
 *     速度环靠编码器反馈，50ms 采一次，单脉冲 = 11.22 mm/s。
 *     转向需要很慢的速度，速度环分辨不出来，
 *     而且速度环的响应延迟会让转向冲过头、来回摆。
 *
 *   【控制周期和反馈周期的关系 —— 这是之前摆头的原因】
 *     yaw 是 50ms 更新一次（IMU601 数据 + 50ms 中断）。
 *     如果控制也 50ms 跑一次，占空比 35 时一次就转 1.26°，
 *     超过容差 1°，必然冲过头 → 反向修正 → 再冲过头 → 摆头。
 *
 *     如果控制 1ms 跑一次但用 50ms 前的旧 yaw，
 *     等于用过期数据反复算，输出会抖 → 也摆头。
 *
 *     正确做法：
 *       yaw 更新时（50ms）算一次占空比，存到 s_turn_duty；
 *       1ms 中断只负责把 s_turn_duty 输出到电机。
 *     这样占空比每 50ms 才变一次，但输出是连续的，
 *     而且不会用过期数据反复计算。
 *
 *   【占空比怎么给 —— 分段】
 *     偏差 > 30°  → 200
 *     偏差 15~30° → 130
 *     偏差 6~15°  →  80
 *     偏差 2~6°   →  50
 *     偏差 < 2°   →  32（最慢，一次只转 1.15°）
 *
 *   【到位确认 —— 不能无限重试】
 *     进入容差后停车，等 400ms 让车体惯性停下来，再测一次：
 *       还在容差内 → 成功
 *       又跑出去了 → 回精调继续修，但最多重试 3 次
 *
 *     为什么限制重试次数：
 *       车停下后车体有惯性回弹，角度会漂 2~3°，经常超出 1.5° 容差。
 *       如果无限重试，就会"转→停→漂→再转→再停→再漂"死循环，
 *       直到 30 秒超时才报失败。实测就是这个现象。
 *
 *     重试 3 次后如果还在容差附近（放宽到 4°），就判定成功。
 *     转向精度差 2~3° 对后续直行影响很小，
 *     方向环会在直行时把它拉回来。
 *===========================================================================*/
#define TURN_DUTY_D1       200      /* 偏差 > 30° */
#define TURN_DUTY_D2       130      /* 偏差 15~30° */
#define TURN_DUTY_D3        80      /* 偏差 6~15° */
#define TURN_DUTY_D4        50      /* 偏差 2~6° */
#define TURN_DUTY_D5        32      /* 偏差 < 2°，最慢 */

#define TURN_ANG_1         30.0f
#define TURN_ANG_2         15.0f
#define TURN_ANG_3          6.0f
#define TURN_ANG_4          2.0f

#define TURN_TOL            1.5f    /* 到位容差（度） */
#define TURN_TOL_LOOSE      4.0f    /* 重试用完后的放宽容差 */
#define TURN_SETTLE_MS      400     /* 到位后等这么久再确认 */
#define TURN_RETRY_MAX      3       /* 最多重试几次 */
#define TURN_TIMEOUT        30000   /* 总超时（ms） */

/* 转向状态 */
#define TURN_IDLE        0
#define TURN_RUN         1          /* 正在转 */
#define TURN_SETTLE      2          /* 已进容差，停车等稳定 */
#define TURN_DONE        3          /* 完成，等主循环回执 */

/*===========================================================================
 * 转向状态变量
 *
 *   ⚠ 必须加 volatile！
 *
 *   s_turn_state / s_turn_result 在 50ms 中断里被修改，
 *   在 work_proc()（主循环）里被读取。
 *
 *   编译器 -O2 优化时，会把主循环里的读取缓存到寄存器，
 *   导致主循环永远看不到中断里的修改：
 *     - s_turn_state 永远读到 TURN_RUN，检测不到 TURN_DONE
 *     - 'K' 回执永远发不出去
 *     - 上位机等 35 秒超时，报"转向失败"
 *
 *   实测现象：转向动作完全正常，但最后判定失败、不直行。
 *   就是这个原因。
 *===========================================================================*/
static volatile uint8_t  s_turn_state = TURN_IDLE;
static volatile uint8_t  s_turn_result;  /* 1 = 成功，0 = 失败，等主循环回执 */
static volatile uint8_t  s_turn_retry;   /* 已经重试了几次 */

static float    s_turn_target;          /* 目标 yaw（连续值） */
static uint32_t s_turn_start;           /* 开始时刻，用来判超时 */
static uint32_t s_turn_settle_t;        /* 进入 settle 的时刻 */

/* 当前转向占空比（50ms 算一次，1ms 输出） */
static volatile int32_t  s_turn_duty;

/* 调试用：当前输出的占空比，OLED 上能看 */
volatile int32_t g_turn_duty;

/* 当前动作 */
#define TEST_STOP           0
#define TEST_FORWARD        1
#define TEST_BACK           2
#define TEST_LEFT           3
#define TEST_RIGHT          4

/* 指令来源 */
#define CTRL_NONE           0
#define CTRL_BT             1
#define CTRL_KEY            2

static uint8_t s_test_mode = TEST_STOP;
static uint8_t s_ctrl_src  = CTRL_NONE;

/* 航向保持状态 */
static float   s_yaw_target;            /* 目标航向（连续值） */
static uint8_t s_yaw_hold;              /* 1 = 正在保持航向 */
static uint8_t s_last_mode = TEST_STOP; /* 上一圈的动作，用来判断"刚进入直行" */

/* yaw 展开 */
static float   s_yaw_cont;              /* 连续 yaw，不会跳变 */
static float   s_yaw_raw_last;          /* 上一帧原始 yaw */
static uint8_t s_yaw_init;

/* 修正量平滑 */
static float   s_corr_out;

/* 方向环积分项（跨编码器量化台阶靠它） */
static float   s_yaw_integ;

/* 调试用：把最近一次的偏差和修正量暴露出去，OLED 上能看 */
float g_yaw_err;
float g_yaw_corr;

/*---------------------------------------------------------------------------
 * 把原始 yaw 展开成连续值
 *
 *   IMU601 的 yaw 会在 ±180 或 ±360 处回绕（实测出现过 270 → -271）。
 *   直接做差会得到 541° 的假跳变，必须规整到 ±180 再累加。
 *
 *   【关键：必须过滤异常跳变】
 *     规整到 ±180 之后，真正的回绕（270 → -271）会变成 -1°，这是对的。
 *     但如果 IMU 本身输出异常（比如 270 → -271 这种跨 360 的跳变，
 *     规整后是 +179°），直接累加会把 s_yaw_cont 污染掉。
 *
 *     角度一旦被污染，方向环会以为车偏了 179°，疯狂输出最大修正，
 *     表现就是"直行 25cm 就往右转 180°"。
 *
 *     所以这里必须过滤：只接受合理的增量。
 *
 *   【阈值怎么定】
 *     50ms 调用一次，正常转向最快 90°/s，增量 = 4.5°。
 *     给 3 倍余量，阈值定 15°。
 *     超过 15° 的增量一定是 IMU 异常或数据延迟，直接丢弃。
 *
 *     注意：丢弃后 s_yaw_raw_last 仍然更新，
 *     这样下一帧的增量就是正常的，不会连续丢。
 *---------------------------------------------------------------------------*/
#define YAW_JUMP_MAX    15.0f       /* 单次增量上限（度） */

static void yaw_unwrap(void)
{
    float d;

    if(s_yaw_init == 0)
    {
        s_yaw_cont     = current_attitude.yaw;
        s_yaw_raw_last = current_attitude.yaw;
        s_yaw_init     = 1;
        return;
    }

    d = current_attitude.yaw - s_yaw_raw_last;

    /* 规整到 -180 ~ +180，这样回绕就变成小增量 */
    while(d >  180.0f) d -= 360.0f;
    while(d < -180.0f) d += 360.0f;

    /* 只接受合理增量，异常跳变丢弃 */
    if(d > -YAW_JUMP_MAX && d < YAW_JUMP_MAX)
    {
        s_yaw_cont += d;
    }

    s_yaw_raw_last = current_attitude.yaw;
}

/*---------------------------------------------------------------------------
 * 角度差，把结果规整到 -180 ~ +180
 *---------------------------------------------------------------------------*/
static float yaw_diff(float target, float now)
{
    float e = target - now;

    while(e >  180.0f) e -= 360.0f;
    while(e < -180.0f) e += 360.0f;

    return e;
}

/*---------------------------------------------------------------------------
 * 转向闭环：在 1ms 中断里调用（TIMA1）
 *
 *   用 yaw 连续值做反馈，直接输出占空比，不走速度环。
 *   到位后置 s_turn_result，主循环负责回执 'K' 给上位机。
 *---------------------------------------------------------------------------*/
static void turn_loop(void)
{
    float   e;
    int32_t duty;

    if(s_turn_state == TURN_IDLE || s_turn_state == TURN_DONE) return;

    /*-------------------------------------------------------------------
     * 超时保护
     *-------------------------------------------------------------------*/
    if((timer - s_turn_start) > TURN_TIMEOUT)
    {
        s_turn_state  = TURN_DONE;
        s_turn_result = 0;              /* 失败 */
        s_turn_duty   = 0;
        g_turn_duty   = 0;
        motor_set_duty(MOTOR_L, 0);
        motor_set_duty(MOTOR_R, 0);
        return;
    }

    /*-------------------------------------------------------------------
     * IMU 掉线也算失败
     *-------------------------------------------------------------------*/
    if(imu601_online == 0)
    {
        s_turn_state  = TURN_DONE;
        s_turn_result = 0;
        s_turn_duty   = 0;
        g_turn_duty   = 0;
        motor_set_duty(MOTOR_L, 0);
        motor_set_duty(MOTOR_R, 0);
        return;
    }

    e = yaw_diff(s_turn_target, s_yaw_cont);

    /*===================================================================
     * 状态 1：正在转
     *===================================================================*/
    if(s_turn_state == TURN_RUN)
    {
        /* 进容差了 → 停车，进入 settle 等稳定 */
        if(e > -TURN_TOL && e < TURN_TOL)
        {
            s_turn_state    = TURN_SETTLE;
            s_turn_settle_t = timer;
            s_turn_duty     = 0;
            g_turn_duty     = 0;
            motor_set_duty(MOTOR_L, 0);
            motor_set_duty(MOTOR_R, 0);
            return;
        }

        /*-------------------------------------------------------------------
         * 按偏差分段给占空比
         *-------------------------------------------------------------------*/
        {
            float ae = (e > 0) ? e : -e;

            if(ae > TURN_ANG_1)      duty = TURN_DUTY_D1;
            else if(ae > TURN_ANG_2) duty = TURN_DUTY_D2;
            else if(ae > TURN_ANG_3) duty = TURN_DUTY_D3;
            else if(ae > TURN_ANG_4) duty = TURN_DUTY_D4;
            else                     duty = TURN_DUTY_D5;
        }

        /* 保留符号：e > 0 右转，e < 0 左转
         * 冲过头时 e 变号，duty 也跟着变号，电机自然反转修正 */
        if(e < 0) duty = -duty;

        s_turn_duty = duty;
        g_turn_duty = duty;

        /* e > 0 表示要往右转（yaw 增大），
         * 右转 = 左轮正转 + 右轮倒转 */
        motor_set_duty(MOTOR_L,  duty);
        motor_set_duty(MOTOR_R, -duty);
        return;
    }

    /*===================================================================
     * 状态 2：已进容差，停车等车体稳定
     *===================================================================*/
    if(s_turn_state == TURN_SETTLE)
    {
        /* 保持停车 */
        s_turn_duty = 0;
        g_turn_duty = 0;
        motor_set_duty(MOTOR_L, 0);
        motor_set_duty(MOTOR_R, 0);

        if((timer - s_turn_settle_t) < TURN_SETTLE_MS) return;

        /* 等够了，再测一次 */
        e = yaw_diff(s_turn_target, s_yaw_cont);

        if(e > -TURN_TOL && e < TURN_TOL)
        {
            /* 真的到位了 */
            s_turn_state  = TURN_DONE;
            s_turn_result = 1;
            return;
        }

        /*-------------------------------------------------------------------
         * 又跑出去了（车体惯性回弹）
         *   重试次数还没用完 → 回精调继续修
         *   重试用完 → 放宽到 4° 判定，还不行才算失败
         *
         *   为什么不能无限重试：
         *     车停下后角度会漂 2~3°，经常超出 1.5° 容差。
         *     无限重试会变成"转→停→漂→再转"死循环，
         *     直到 30 秒超时才报失败。实测就是这个现象。
         *-------------------------------------------------------------------*/
        s_turn_retry++;

        if(s_turn_retry > TURN_RETRY_MAX)
        {
            /* 重试用完，放宽判定 */
            if(e > -TURN_TOL_LOOSE && e < TURN_TOL_LOOSE)
            {
                s_turn_state  = TURN_DONE;
                s_turn_result = 1;      /* 差 2~4°，可以接受 */
            }
            else
            {
                s_turn_state  = TURN_DONE;
                s_turn_result = 0;      /* 差太多，真失败 */
            }
            return;
        }

        /* 还有重试机会，回精调继续修 */
        s_turn_state = TURN_RUN;
        return;
    }
}

/*---------------------------------------------------------------------------
 * 转向输出：在 1ms 中断里调用
 *
 *   只负责把 s_turn_duty 输出到电机，不做任何计算。
 *   占空比每 50ms 才更新一次（turn_loop 里算），
 *   这样既不会用过期数据反复算，输出又是连续的。
 *---------------------------------------------------------------------------*/
static void turn_output(void)
{
    if(s_turn_state != TURN_RUN) return;

    motor_set_duty(MOTOR_L,  s_turn_duty);
    motor_set_duty(MOTOR_R, -s_turn_duty);
}

/*---------------------------------------------------------------------------
 * 启动一次转向
 *   deg > 0 右转，deg < 0 左转
 *---------------------------------------------------------------------------*/
static void turn_start(float deg)
{
    s_turn_target = s_yaw_cont + deg;
    s_turn_start  = timer;
    s_turn_state  = TURN_RUN;
    s_turn_result = 0;
    s_turn_retry  = 0;              /* 重试计数清零 */
    s_turn_duty   = 0;
    g_turn_duty   = 0;
}

/*---------------------------------------------------------------------------
 * 方向环：算航向修正量，结果存在 s_corr_out
 *
 *   在 TIMA0 的 50ms 中断里调用，周期固定，积分才准。
 *   主循环的 work_proc 读 s_corr_out 应用到电机。
 *
 *   PI 控制：
 *     比例项  → 快速响应，偏差大时立刻给差速
 *     积分项  → 慢慢累积，跨过编码器 11.22 mm/s 的量化台阶
 *
 *   为什么必须有积分：
 *     编码器 50ms 采一次，单脉冲 = 11.22 mm/s。
 *     如果只有比例项，偏差 3° 时 corr = 1.6×3 = 4.8 mm/s，
 *     这个值加到左右轮目标上，四舍五入后两边还是同一个脉冲数，
 *     差速为 0，车根本不会转回来。
 *     积分项会一直累积，直到 corr 超过 11.22，差速才真正产生。
 *---------------------------------------------------------------------------*/
static void yaw_correct(void)
{
    float e;
    float c;

    g_yaw_err  = 0.0f;
    g_yaw_corr = 0.0f;

    if(s_yaw_hold == 0)
    {
        s_corr_out  = 0.0f;
        s_yaw_integ = 0.0f;
        return;
    }
    if(imu601_online == 0)
    {
        s_corr_out  = 0.0f;
        s_yaw_integ = 0.0f;
        return;                 /* 陀螺仪掉线就不修，保持纯直行 */
    }

    /* 用展开后的连续 yaw 做差，避免回绕造成假跳变 */
    e = yaw_diff(s_yaw_target, s_yaw_cont);
    g_yaw_err = e;

    /*-------------------------------------------------------------------
     * 异常保护：偏差超过 90° 说明 yaw 被污染了
     *
     *   正常直行偏差不会超过几度，转向时也不会超过 180°。
     *   如果偏差突然变成 90° 以上，说明 s_yaw_cont 被 IMU 异常数据污染了，
     *   这时候如果继续按偏差输出修正，车会疯狂打方向。
     *
     *   处理：把当前角度当成新的基准，重新开始保持。
     *   宁可丢一次修正，也不能让车失控。
     *-------------------------------------------------------------------*/
    if(e > 90.0f || e < -90.0f)
    {
        s_yaw_target = s_yaw_cont;
        s_corr_out   = 0.0f;
        s_yaw_integ  = 0.0f;
        g_yaw_err    = 0.0f;
        g_yaw_corr   = 0.0f;
        return;
    }

    if(e > -YAW_DEADBAND && e < YAW_DEADBAND)
    {
        /* 在死区内：比例项归零，但积分项保留（已经累积的差速别丢掉） */
        c = s_yaw_integ;
    }
    else
    {
        /* 积分累积：偏差越大积得越快，跨过量化台阶 */
        s_yaw_integ += YAW_SIGN * YAW_KI * e * (YAW_DT_MS / 1000.0f);

        /* 积分限幅，防止越积越大 */
        if(s_yaw_integ >  YAW_MAX_CORR) s_yaw_integ =  YAW_MAX_CORR;
        if(s_yaw_integ < -YAW_MAX_CORR) s_yaw_integ = -YAW_MAX_CORR;

        /* 比例 + 积分 */
        c = YAW_SIGN * YAW_KP * e + s_yaw_integ;

        if(c >  YAW_MAX_CORR) c =  YAW_MAX_CORR;
        if(c < -YAW_MAX_CORR) c = -YAW_MAX_CORR;
    }

    /* 一阶低通，修正量慢慢变，防止来回摆 */
    s_corr_out += (c - s_corr_out) * YAW_SMOOTH;

    g_yaw_corr = s_corr_out;
}

/*===========================================================================
 * 通用函数
 *===========================================================================*/

/* 阻塞延时 */
void delay_ms(uint32_t ms)
{
    uint32_t cycles = (CPUCLK_FREQ / 1000) * ms;
    delay_cycles(cycles);
}

/* 读一个 GPIO 电平，返回 0 / 1 */
uint8_t GPIO_getvalue(GPIO_Regs *gpio_port, uint32_t gpio)
{
    uint32_t high_bits = DL_GPIO_readPins(gpio_port, gpio);
    if((high_bits & gpio) != 0) return 1;
    else return 0;
}

/* 蜂鸣器：state = 0 立即停，其他 = 响 ms 毫秒（靠 1ms 节拍自己关） */
void beep(uint8_t state, uint32_t ms)
{
    if(state == 0)
    {
        beep_timer = 0;
        beep_flag  = 0;
        DL_GPIO_clearPins(BEEP_PORT, BEEP_beep_PIN);
    }
    else
    {
        beep_flag  = 1;
        beep_timer = ms;
        DL_GPIO_setPins(BEEP_PORT, BEEP_beep_PIN);
    }
}

/*===========================================================================
 * 中断服务函数
 *===========================================================================*/

/* TIMA0 —— 50ms 一次，速度环在这里跑（20Hz）
 *
 *   方向环也放这里，原因：
 *     1. 周期固定 50ms，积分项才能算准
 *     2. 和速度环同步，修正量立刻作用到下一拍的目标速度
 *     3. 主循环里 work_proc 的周期受 OLED 刷新影响，不固定，不能用来做积分
 *
 *   中断里只算修正量存到 s_corr_out，不直接调 motor_set_target，
 *   因为那个函数会改方向引脚，和主循环抢容易出问题。
 *   主循环的 work_proc 每圈读 s_corr_out 应用到电机。
 */
void MOTOR_PID_INST_IRQHandler(void)
{
    if(DL_Timer_getPendingInterrupt(MOTOR_PID_INST) == DL_TIMER_IIDX_LOAD)
    {
        calculate_speed(MOTOR_L);
        calculate_speed(MOTOR_R);

        /*-------------------------------------------------------------------
         * yaw 展开必须在这里做！
         *
         *   原来放在 work_proc() 里，但转向时 work_proc() 会提前 return，
         *   s_yaw_cont 根本不更新，turn_loop() 看到的永远是旧角度，
         *   于是车一直转，转到 6 秒超时才停（约 516°，正好一圈多）。
         *
         *   放到 50ms 中断里，不管主循环在干什么，yaw 都在更新。
         *-------------------------------------------------------------------*/
        yaw_unwrap();

        /* 方向环：算完存起来，主循环去用 */
        yaw_correct();

        /*-------------------------------------------------------------------
         * 转向闭环也放这里，和 yaw_unwrap 同一个中断
         *
         *   之前放在 1ms 中断里，但 yaw 是 50ms 才更新一次，
         *   控制每 1ms 跑一次却用 50ms 前的旧角度，
         *   相当于用过期数据反复计算 → 来回摆头。
         *
         *   现在控制和反馈同周期（都是 50ms），不会摆。
         *   50ms 周期下占空比 55 时一次转 0.3°，容差 1° 够用。
         *-------------------------------------------------------------------*/
        turn_loop();

        /*-------------------------------------------------------------------
         * 转向期间不要跑速度环
         *
         *   转向用 motor_set_duty() 直接给占空比，
         *   如果速度环还在跑，它会用 PID 覆盖掉占空比，转向就失控了。
         *-------------------------------------------------------------------*/
        if(s_turn_state == TURN_RUN || s_turn_state == TURN_SETTLE)
        {
            return;
        }

        MOTOR_PID(MOTOR_L);
        MOTOR_PID(MOTOR_R);
    }
}

/* TIMA1 —— 1ms 一次，系统节拍
 *
 *   转向输出放这里：只把 50ms 算好的占空比输出到电机，不做计算。
 *   这样占空比每 50ms 才变一次，但输出是连续的，不会抖。
 */
void TIMER_INST_IRQHandler(void)
{
    if(DL_Timer_getPendingInterrupt(TIMER_INST) == DL_TIMER_IIDX_LOAD)
    {
        timer++;

        if(beep_flag == 1)
        {
            beep_timer--;
            if(beep_timer <= 1)
            {
                beep_flag  = 0;
                beep_timer = 0;
                DL_GPIO_clearPins(BEEP_PORT, BEEP_beep_PIN);
            }
        }

        /* 转向输出：1ms 一次，保持占空比连续 */
        turn_output();
    }
}

/* GPIOA —— 编码器上升沿计数 */
void GROUP1_IRQHandler(void)
{
    switch (DL_GPIO_getPendingInterrupt(GPIOA))
    {
        case DC_MOTOR_EA1_IIDX:
        {
            counter_EA1++;
            break;
        }
        case DC_MOTOR_EA2_IIDX:
        {
            counter_EA2++;
            break;
        }
        default:
            break;
    }
}

/*===========================================================================
 * OLED 显示
 *   一行 16 个字符（8x16 字体，128/8 = 16），不够补空格，
 *   不然上一次的长字符串尾巴会留在屏幕上。
 *===========================================================================*/
static void oled_pad(void)
{
    uint8_t n = (uint8_t)strlen(text);
    while(n < 16)
    {
        text[n++] = ' ';
    }
    text[n] = '\0';
}

void oled_show(void)
{
    const char *src;
    uint8_t     cmd;

    /* 限速 5Hz */
    if(s_oled_ready && (timer - s_oled_t) < OLED_REFRESH_MS) return;
    s_oled_ready = 1;
    s_oled_t     = timer;

    if(s_ctrl_src == CTRL_BT)       src = "BT ";
    else if(s_ctrl_src == CTRL_KEY) src = "KEY";
    else                            src = "-- ";

    /*===================================================================
     * 页面 0：主界面
     *===================================================================*/
    if(oled_flag == 0)
    {
        /*-------------------------------------------------------------------
         * 转向中：单独一套显示，方便看闭环有没有在动
         *   第 1 行  TURN 表示正在转向
         *   第 2 行  当前 yaw / 目标 yaw
         *   第 3 行  剩余角度 / 输出速度
         *   第 4 行  两轮速度
         *-------------------------------------------------------------------*/
        if(s_turn_state == TURN_RUN || s_turn_state == TURN_SETTLE)
        {
            sprintf(text, "TURN  %s", (s_turn_state == TURN_SETTLE) ? "SET" :
                                      ((imu601_online == 1) ? "OK " : "NOI"));
            oled_pad();
            OLED_ShowString(0, 0, (u8 *)text, 16);

            sprintf(text, "Y%6.1f T%6.1f", s_yaw_cont, s_turn_target);
            oled_pad();
            OLED_ShowString(0, 16, (u8 *)text, 16);

            /* 第 3 行：剩余角度 + 当前输出的占空比
             *   D 就是实际给电机的占空比，看它有没有按分段变化 */
            sprintf(text, "E%+6.1f D%4d",
                    yaw_diff(s_turn_target, s_yaw_cont),
                    (int)g_turn_duty);
            oled_pad();
            OLED_ShowString(0, 32, (u8 *)text, 16);

            sprintf(text, "V1%4.0f  V2%4.0f", speed_1, speed_2);
            oled_pad();
            OLED_ShowString(0, 48, (u8 *)text, 16);

            OLED_Refresh();
            return;
        }

        /* 第 1 行：来源 + 动作 + 差速补偿 */
        if(s_test_mode == TEST_FORWARD)      sprintf(text, "%s FWD  T%+d", src, (int)hc05_get_trim());
        else if(s_test_mode == TEST_BACK)    sprintf(text, "%s BACK T%+d", src, (int)hc05_get_trim());
        else if(s_test_mode == TEST_LEFT)    sprintf(text, "%s LEFT T%+d", src, (int)hc05_get_trim());
        else if(s_test_mode == TEST_RIGHT)   sprintf(text, "%s RGHT T%+d", src, (int)hc05_get_trim());
        else                                 sprintf(text, "%s STOP T%+d", src, (int)hc05_get_trim());
        oled_pad();
        OLED_ShowString(0, 0, (u8 *)text, 16);

        /* 第 2 行：两轮实测速度 */
        sprintf(text, "V1%4.0f  V2%4.0f", speed_1, speed_2);
        oled_pad();
        OLED_ShowString(0, 16, (u8 *)text, 16);

        /* 第 3 行：两轮 PWM 占空比
         *   满量程 1000，上限 MOTOR_DUTY_MAX（现在 800）
         *   如果 D2 一直是 800 不动，说明右轮已经饱和，
         *   速度环再也推不动了，这时候改航向修正也没用，
         *   得从机械（阻力/皮带/轮胎）上找原因 */
        sprintf(text, "D1%4d  D2%4d",
                (int)motor_get_duty(MOTOR_L),
                (int)motor_get_duty(MOTOR_R));
        oled_pad();
        OLED_ShowString(0, 32, (u8 *)text, 16);

        /* 第 4 行：直行时显示 偏差 + 修正量
         *   E = 目标 − 当前（度）
         *   C = 实际加到右轮、减到左轮的差速（mm/s）
         *   正常时 E 会被拉回 0 附近，C 跟着变小 */
        if(s_yaw_hold == 1)
        {
            if(imu601_online == 1)
            {
                sprintf(text, "E%+5.1f C%+5.0f", g_yaw_err, g_yaw_corr);
            }
            else
            {
                sprintf(text, "  IMU OFFLINE   ");
            }
        }
        else
        {
            cmd = hc05_last_char();
            if(cmd < 0x20) cmd = '.';
            sprintf(text, "LST:%c LINK:%s", (char)cmd,
                    (hc05_online() == 1) ? "OK" : "--");
        }
        oled_pad();
        OLED_ShowString(0, 48, (u8 *)text, 16);

        OLED_Refresh();
    }

    /*===================================================================
     * 页面 1：电机 / 姿态数据
     *===================================================================*/
    if(oled_flag == 1)
    {
        sprintf(text, "  MOTOR / IMU   ");
        OLED_ShowString(0, 0, (u8 *)text, 16);

        sprintf(text, "V1%5.0f  V2%5.0f", speed_1, speed_2);
        oled_pad();
        OLED_ShowString(0, 16, (u8 *)text, 16);

        sprintf(text, "D1%4d  D2%4d", motor_get_duty(MOTOR_L), motor_get_duty(MOTOR_R));
        oled_pad();
        OLED_ShowString(0, 32, (u8 *)text, 16);

        sprintf(text, "P %5.1f R %5.1f", current_attitude.pitch, current_attitude.roll);
        oled_pad();
        OLED_ShowString(0, 48, (u8 *)text, 16);

        OLED_Refresh();
    }

    /*===================================================================
     * 页面 2：参数页
     *===================================================================*/
    if(oled_flag == 2)
    {
        sprintf(text, "   PARAMETER    ");
        OLED_ShowString(0, 0, (u8 *)text, 16);

        sprintf(text, "KP%5.3f KI%5.3f", motor_get_kp(), motor_get_ki());
        oled_pad();
        OLED_ShowString(0, 16, (u8 *)text, 16);

        sprintf(text, "TGT L%5.0f", target_speed_1);
        oled_pad();
        OLED_ShowString(0, 32, (u8 *)text, 16);

        sprintf(text, "TGT R%5.0f", target_speed_2);
        oled_pad();
        OLED_ShowString(0, 48, (u8 *)text, 16);

        OLED_Refresh();
    }
}

/*===========================================================================
 * 按键回调
 *   key.c 只管扫描，按哪个键干什么活全在这里决定
 *===========================================================================*/
void app_key_short(uint8_t key)
{
    switch (key)
    {
        case 1:     /* SW1 是"按住才走"，松开时不用做事 */
        {
            break;
        }
        case 2:     /* SW2 是"按住才走"，松开时不用做事 */
        {
            break;
        }
        case 3:     /* SW3 是"按住才走"，松开时不用做事 */
        {
            break;
        }
        case 4:     /* 短按 SW4：急停 */
        {
            run_flag    = 0;
            work_flag   = 0;
            s_test_mode = TEST_STOP;
            motor_stop();
            rgb_show(RED);
            beep(1, 200);
            break;
        }
        default:
            break;
    }
}

void app_key_long(uint8_t key)
{
    switch (key)
    {
        case 1:     /* 长按 SW1：占位 */
        {
            break;
        }
        case 2:
        {
            break;
        }
        case 3:
        {
            break;
        }
        case 4:     /* 长按 SW4：全部复位 —— 停电机 / 回主界面 / 灯全灭 */
        {
            run_flag  = 0;
            work_flag = 0;
            oled_flag = 0;
            motor_stop();
            led_show(1, 0);
            led_show(2, 0);
            led_show(3, 0);
            rgb_show(BLACK);
            beep(1, 300);
            break;
        }
        default:
            break;
    }
}

/*===========================================================================
 * 任务调度
 *-------------------------------------------------------------------
 * 控制来源优先级：
 *   1. 蓝牙 HC-05 收到有效指令  → 听手持端的
 *   2. 按键 SW1/SW2/SW3 按住    → 手动试车
 *   3. 都没有                   → 停车
 *
 * 蓝牙优先是为了联调方便：手持端一挥手，车就动，
 * 不用先松手再去按按键。蓝牙断了（500ms 没数据）自动退回按键模式。
 *
 * 以后加真正的无人车任务，就在下面 "任务 1/2/3" 里填，
 * 写法跟原来电赛的 work1~work4 一模一样。
 *===========================================================================*/
void work_proc(void)
{
    uint8_t mode = TEST_STOP;
    uint8_t cmd;
    float   corr;
    float   trim;

    /*-------------------------------------------------------------------
     * 1. 先看蓝牙有没有指令
     *-------------------------------------------------------------------*/
    cmd = hc05_get_cmd();

    /* 差速补偿（可被蓝牙 A / Z / C 在线修改） */
    trim = hc05_get_trim();

    /*-------------------------------------------------------------------
     * 1.5 提示音
     *   上位机按"开始前往"发 '1'，到达发 '2'
     *   这里取一次就清零，所以不会重复响
     *-------------------------------------------------------------------*/
    {
        uint8_t b = hc05_take_beep();

        if(b == 1)      beep(1, 120);       /* 出发：短促一声 */
        else if(b == 2) beep(1, 500);       /* 到达：长响一声 */
    }

    /*-------------------------------------------------------------------
     * 1.6 转向闭环
     *   上位机发 'T' + 角度，这里启动闭环转向，
     *   转完回 'K'（成功）或 'X'（失败），上位机收到才发直行
     *-------------------------------------------------------------------*/
    {
        float deg;

        /* 有新的转向请求就启动 */
        if(hc05_take_turn(&deg) == 1)
        {
            turn_start(deg);
            s_ctrl_src = CTRL_BT;
        }

        /* 转向进行中（含 settle 稳定期）：电机由 turn_loop() 在中断里接管，
         * 这里直接返回，别让下面的动作逻辑覆盖掉 */
        if(s_turn_state == TURN_RUN || s_turn_state == TURN_SETTLE)
        {
            s_test_mode = TEST_STOP;
            s_yaw_hold  = 0;
            s_corr_out  = 0.0f;
            s_yaw_integ = 0.0f;
            s_last_mode = TEST_STOP;
            run_flag    = 1;
            work_flag   = 9;            /* 9 = 转向中，OLED 用 */
            return;
        }

        /* 转向刚完成：回执给上位机，然后清状态 */
        if(s_turn_state == TURN_DONE)
        {
            hc05_send_turn_result(s_turn_result);
            s_turn_state = TURN_IDLE;

            /*-------------------------------------------------------------------
             * 转完把目标航向锁死，直行时直接用这个基准
             *
             *   注意：这里锁的是 s_turn_target（转向的目标角度），
             *   不是 s_yaw_cont（当前实际角度）。
             *
             *   为什么：
             *     转向到位时实际角度可能还差 1~1.5°（容差内），
             *     而且车体有惯性，刚停下还在轻微摆动。
             *     如果锁当前角度，就把这点误差固化成了直行基准，
             *     直行时会带着这个偏差走。
             *     锁目标角度，直行时方向环会主动把车拉回正角度。
             *-------------------------------------------------------------------*/
            s_yaw_target = s_turn_target;
            s_yaw_hold   = 1;           /* 直接进入保持状态 */
            s_corr_out   = 0.0f;
            s_yaw_integ  = 0.0f;

            /* 让下面的动作逻辑知道"航向已经锁好了"，
             * 不要再重新锁存（否则会锁到摆动的当前值） */
            s_last_mode = TEST_FORWARD;
        }
    }

    if(cmd == HC05_CMD_FWD)
    {
        mode       = TEST_FORWARD;
        s_ctrl_src = CTRL_BT;
    }
    else if(cmd == HC05_CMD_BACK)
    {
        mode       = TEST_BACK;
        s_ctrl_src = CTRL_BT;
    }
    else if(cmd == HC05_CMD_LEFT)
    {
        mode       = TEST_LEFT;
        s_ctrl_src = CTRL_BT;
    }
    else if(cmd == HC05_CMD_RIGHT)
    {
        mode       = TEST_RIGHT;
        s_ctrl_src = CTRL_BT;
    }
    else if(cmd == HC05_CMD_STOP)
    {
        mode       = TEST_STOP;
        s_ctrl_src = CTRL_BT;
    }
    else
    {
        /*---------------------------------------------------------------
         * 2. 蓝牙没数据，退回按键
         *---------------------------------------------------------------*/
        if     (key_val == KEY_SW1) { mode = TEST_FORWARD; s_ctrl_src = CTRL_KEY; }
        else if(key_val == KEY_SW2) { mode = TEST_LEFT;    s_ctrl_src = CTRL_KEY; }
        else if(key_val == KEY_SW3) { mode = TEST_RIGHT;   s_ctrl_src = CTRL_KEY; }
        else                        { mode = TEST_STOP;    s_ctrl_src = CTRL_NONE; }
    }

    s_test_mode = mode;

    /*-------------------------------------------------------------------
     * 2.5 航向保持
     *   进入直行/后退的瞬间锁存目标
     *   （yaw_unwrap() 已经在 50ms 中断里做了，这里不用再调）
     *-------------------------------------------------------------------*/
    if((mode == TEST_FORWARD || mode == TEST_BACK) &&
       (s_last_mode != TEST_FORWARD && s_last_mode != TEST_BACK))
    {
        s_yaw_target = s_yaw_cont;      /* 用连续值做目标 */
        s_yaw_hold   = 1;
        s_corr_out   = 0.0f;            /* 每次重新开始时修正量从 0 起 */
        s_yaw_integ  = 0.0f;            /* 积分也清零，别带上次的残留 */
    }
    if(mode != TEST_FORWARD && mode != TEST_BACK)
    {
        s_yaw_hold  = 0;
        s_corr_out  = 0.0f;
        s_yaw_integ = 0.0f;
    }
    s_last_mode = mode;

    /*-------------------------------------------------------------------
     * 3. 按动作输出
     *    正数 = 前进，负数 = 后退，0 = 刹车
     *
     *    灯光约定：
     *      前进 / 后退  → 绿灯常亮
     *      左转 / 右转  → RGB 七色轮转闪烁
     *      停止         → 红灯常亮
     *
     *    corr 是方向环在 50ms 中断里算好的，这里直接读，
     *    不要在这里再调 yaw_correct()，否则周期不固定积分会乱。
     *-------------------------------------------------------------------*/
    if(mode == TEST_FORWARD)
    {
        /* trim = 固定差速补偿（在线可调，解决机械不对称）
         * corr = 陀螺仪方向环修正（解决随机扰动） */
        corr = s_corr_out;

        motor_set_target(MOTOR_L,  TEST_SPEED + trim - corr);
        motor_set_target(MOTOR_R,  TEST_SPEED - trim + corr);

        led_show(1, 1);
        led_show(2, 0);
        led_show(3, 0);
        rgb_show(GREEN);
    }
    else if(mode == TEST_BACK)
    {
        /* 后退时车体转向和前进相反，trim 符号要翻；
         * 但 corr 不用翻（vR − vL 决定转向，前后一致） */
        corr = s_corr_out;

        motor_set_target(MOTOR_L, -TEST_SPEED + trim - corr);
        motor_set_target(MOTOR_R, -TEST_SPEED - trim + corr);

        led_show(1, 1);
        led_show(2, 0);
        led_show(3, 0);
        rgb_show(GREEN);
    }
    else if(mode == TEST_LEFT)
    {
        /* 左轮倒转 + 右轮正转 = 车体向左（逆时针）转 */
        motor_set_target(MOTOR_L, -TEST_TURN_SPEED);
        motor_set_target(MOTOR_R,  TEST_TURN_SPEED);

        led_show(1, 0);
        led_show(2, 1);
        led_show(3, 0);
        rgb_rainbow(80);            /* 七色闪烁 */
    }
    else if(mode == TEST_RIGHT)
    {
        /* 左轮正转 + 右轮倒转 = 车体向右（顺时针）转 */
        motor_set_target(MOTOR_L,  TEST_TURN_SPEED);
        motor_set_target(MOTOR_R, -TEST_TURN_SPEED);

        led_show(1, 0);
        led_show(2, 0);
        led_show(3, 1);
        rgb_rainbow(80);            /* 七色闪烁 */
    }
    else
    {
        motor_set_target(MOTOR_L, 0);
        motor_set_target(MOTOR_R, 0);

        led_show(1, 0);
        led_show(2, 0);
        led_show(3, 0);
        rgb_show(RED);              /* 停止 = 红灯 */
    }

    /*-------------------------------------------------------------------
     * 4. 记录状态，给 OLED 用
     *-------------------------------------------------------------------*/
    if(mode == TEST_STOP)
    {
        run_flag  = 0;
        work_flag = 0;
    }
    else
    {
        run_flag  = 1;
        work_flag = mode;
    }
}

/*-----------------------------------------------------------------------
 * 下面是正式任务的占位，等路线定了往这里填
 *-----------------------------------------------------------------------
 * void work_proc(void)
 * {
 *     if(work_flag == 1) { ... 循迹 ... }
 *     if(work_flag == 2) { ... 避障 ... }
 *     if(work_flag == 3) { ... 航迹推算 ... }
 * }
 *-----------------------------------------------------------------------*/

