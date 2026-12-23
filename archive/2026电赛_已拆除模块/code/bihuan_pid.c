/**
 * @brief   摆杆 PD v10 — 前馈 + 噪声抑制 + 远距微推
 */

#include "bihuan_pid.h"
#include "bihuan.h"

static float   s_err_flt      = 0.0f;
static float   s_err_raw_prev = 0.0f;
static float   s_pos[3];
static uint32_t s_t[3];
static float   s_vel_raw     = 0.0f;
static float   s_vel_raw_prev = 0.0f;
static float   s_acc_raw     = 0.0f;
static float   s_adapt_kp     = KP_PUSH;
static float   s_err_sign_old = 0.0f;

static void motor_raw(BihuanDirection dir, uint16_t rpm)
{
    uint8_t f[8];
    uint8_t n = 0;
    f[n++]=0x01; f[n++]=0xF6; f[n++]=(uint8_t)dir;
    f[n++]=(rpm>>8)&0xFF; f[n++]=rpm&0xFF;
    f[n++]=0; f[n++]=0x00;
    f[n]=bihuan_calc_checksum(f,n); n++;
    bihuan_send_frame(UART_0_INST, f, n);
}

void bihuan_pid_reset(void)
{
    s_err_flt=0; s_err_raw_prev=0;
    s_pos[0]=s_pos[1]=s_pos[2]=0;
    s_t[0]=s_t[1]=s_t[2]=0;
    s_vel_raw=0; s_vel_raw_prev=0; s_acc_raw=0;
    s_adapt_kp=KP_PUSH; s_err_sign_old=0;
}

float bihuan_pid_get_vel(void) { return s_vel_raw; }

/* Task3 专用: 纯 P+KV+KA 跟踪, 无 Slam/Lock */
void bihuan_pid_control_track(float error_mm, uint8_t valid)
{
    float dt, vel, acc, out;
    uint8_t new_frame=0;
    static float   s_out = 0.0f;
    static uint8_t s_cnt = 0;

    if(valid==0){s_cnt++;if(s_cnt>20){s_cnt=0;motor_raw(BIHUAN_DIR_CCW,0);s_out=0;}return;}
    s_cnt=0;

    if(error_mm!=s_err_raw_prev){
        new_frame=1; s_err_raw_prev=error_mm;
        s_err_flt=s_err_flt*(1.0f-FLT_ALPHA)+error_mm*FLT_ALPHA;
        s_pos[2]=s_pos[1];s_t[2]=s_t[1];s_pos[1]=s_pos[0];s_t[1]=s_t[0];
        s_pos[0]=error_mm;s_t[0]=timer;
        if(s_t[1]>0){dt=(float)(s_t[0]-s_t[1])/1000.0f;if(dt<0.001f)dt=0.001f;if(dt>0.500f)dt=0.050f;
            s_vel_raw=(s_pos[0]-s_pos[1])/dt;
            if(s_t[2]>0){float dt1=(float)(s_t[1]-s_t[2])/1000.0f;if(dt1>0.001f&&dt1<0.500f){
                float v2=(s_pos[1]-s_pos[2])/dt1;s_acc_raw=(s_vel_raw-v2)/((dt+dt1)/2.0f);}}
        }
    }

    vel=s_vel_raw;acc=s_acc_raw;
    if(vel>-VEL_DZ&&vel<VEL_DZ)vel=0;if(acc>-ACC_DZ&&acc<ACC_DZ)acc=0;

    if(s_err_flt>-DEADBAND&&s_err_flt<DEADBAND&&vel>-3&&vel<3){
        if(s_out!=0){motor_raw(BIHUAN_DIR_CCW,0);s_out=0;}return;}

    out=KP_PUSH*s_err_flt+KV_GAIN*vel+KA_GAIN*acc;
    if(out>MAX_RPM)out=MAX_RPM;if(out<-MAX_RPM)out=-MAX_RPM;

    if(out!=s_out||new_frame){s_out=out;
        if(out>0)motor_raw(BIHUAN_DIR_CCW,(uint16_t)out);
        else if(out<0)motor_raw(BIHUAN_DIR_CW,(uint16_t)(-out));
        else motor_raw(BIHUAN_DIR_CCW,0);}
}

/* Work3/4/5: 稳准狠 — 全速推拉 + 预判刹车 + 锁死 */
void bihuan_pid_control_slam(float error_mm, uint8_t valid)
{
    /* ---- 完全独立的数据状态, 不跟 _track/_control 共享 ---- */
    static float    s_s_flt       = 0.0f;
    static float    s_s_raw_prev  = 0.0f;
    static float    s_s_pos[3];
    static uint32_t s_s_t[3];
    static float    s_s_vel       = 0.0f;
    static float    s_s_acc       = 0.0f;
    /* ---- 独立控制状态 ---- */
    static uint8_t  s_state    = 0;
    static uint8_t  s_lock_cnt = 0;
    static uint32_t s_phase_t0 = 0;
    static float    s_out      = 0.0f;
    static uint8_t  s_cnt      = 0;

    float dt, ae, av, vel, acc;
    int16_t rpm;

    if(valid==0){s_cnt++;
        if(s_cnt>3){motor_raw(BIHUAN_DIR_CCW,0);s_out=0;s_state=0;s_cnt=0;}
        return;}
    s_cnt=0;

    /* 新帧检测: 用自己的 prev */
    if(error_mm!=s_s_raw_prev){
        s_s_raw_prev=error_mm;
        s_s_flt=s_s_flt*(1.0f-FLT_ALPHA)+error_mm*FLT_ALPHA;
        s_s_pos[2]=s_s_pos[1];s_s_t[2]=s_s_t[1];s_s_pos[1]=s_s_pos[0];s_s_t[1]=s_s_t[0];
        s_s_pos[0]=error_mm;s_s_t[0]=timer;
        if(s_s_t[1]>0){dt=(float)(s_s_t[0]-s_s_t[1])/1000.0f;if(dt<0.001f)dt=0.001f;if(dt>0.500f)dt=0.050f;
            s_s_vel=(s_s_pos[0]-s_s_pos[1])/dt;
            if(s_s_t[2]>0){float dt1=(float)(s_s_t[1]-s_s_t[2])/1000.0f;if(dt1>0.001f&&dt1<0.500f){
                float v2=(s_s_pos[1]-s_s_pos[2])/dt1;s_s_acc=(s_s_vel-v2)/((dt+dt1)/2.0f);}}
        }
    }

    vel=s_s_vel;acc=s_s_acc;
    if(vel>-VEL_DZ&&vel<VEL_DZ)vel=0;if(acc>-ACC_DZ&&acc<ACC_DZ)acc=0;
    ae=(s_s_flt>0)?s_s_flt:-s_s_flt;
    av=(vel>0)?vel:-vel;

    switch(s_state){

    case 0: /* LOCKED */
        if(s_out!=0){motor_raw(BIHUAN_DIR_CCW,0);s_out=0;}
        if(ae > WAKE_MM){s_state=1; s_phase_t0=timer;}
        return;

    case 1: /* PUSH */
        rpm = (int16_t)((s_s_flt>0)?BANG_RPM:-BANG_RPM);
        if(s_s_flt * vel < 0.0f && av > 5.0f){s_state=2; s_phase_t0=timer; rpm=0;}
        if(timer-s_phase_t0 > MAX_PUSH_MS){s_state=2; s_phase_t0=timer; rpm=0;}
        if(rpm>0)motor_raw(BIHUAN_DIR_CCW,(uint16_t)rpm);
        else if(rpm<0)motor_raw(BIHUAN_DIR_CW,(uint16_t)(-rpm));
        else motor_raw(BIHUAN_DIR_CCW,0);
        s_out=(float)rpm;
        s_lock_cnt=0;
        break;

    case 2: /* BRAKE */
        if(av < 3.0f || timer-s_phase_t0 > MAX_PUSH_MS){
            s_state=3; s_lock_cnt=0; s_phase_t0=timer;
            motor_raw(BIHUAN_DIR_CCW,0); s_out=0;
        }else{
            rpm = (int16_t)((vel>0)?-BANG_RPM:BANG_RPM);
            if(rpm>0)motor_raw(BIHUAN_DIR_CCW,(uint16_t)rpm);
            else if(rpm<0)motor_raw(BIHUAN_DIR_CW,(uint16_t)(-rpm));
            s_out=(float)rpm;
        }
        break;

    case 3: /* 等锁 */
        if(s_out!=0){motor_raw(BIHUAN_DIR_CCW,0);s_out=0;}
        if(ae<LOCK_MM && av<LOCK_VEL_S){
            s_lock_cnt++;
            if(s_lock_cnt>=LOCK_FRAMES){s_state=0; s_lock_cnt=0;}
        }else if(ae > WAKE_MM){
            s_state=1; s_phase_t0=timer;
        }else{
            s_lock_cnt=0;
        }
        break;
    }
}

void bihuan_pid_control(float error_mm, uint8_t valid)
{
    float dt, ae, kp, out, level_bias, abs_v, abs_vp;
    float vel, acc;
    uint8_t new_frame=0, improving=0, worsening=0;
    uint8_t true_improving=0;
    static float   s_c_out = 0.0f;
    static uint8_t s_c_cnt = 0;

    if (valid == 0) {
        s_c_cnt++;
        if (s_c_cnt>20) { s_c_cnt=0; motor_raw(BIHUAN_DIR_CCW,0); s_c_out=0; }
        return;
    }
    s_c_cnt=0;

    /* 新帧 */
    if (error_mm != s_err_raw_prev) {
        new_frame=1;
        s_err_raw_prev = error_mm;

        s_err_flt = s_err_flt * (1.0f - FLT_ALPHA) + error_mm * FLT_ALPHA;

        s_pos[2] = s_pos[1]; s_t[2] = s_t[1];
        s_pos[1] = s_pos[0]; s_t[1] = s_t[0];
        s_pos[0] = error_mm; s_t[0] = timer;

        if (s_t[1] > 0) {
            dt = (float)(s_t[0] - s_t[1]) / 1000.0f;
            if (dt < 0.001f) dt = 0.001f;
            if (dt > 0.500f) dt = 0.050f;

            s_vel_raw_prev = s_vel_raw;
            s_vel_raw = (s_pos[0] - s_pos[1]) / dt;

            if (s_t[2] > 0) {
                float dt1 = (float)(s_t[1] - s_t[2]) / 1000.0f;
                if (dt1 > 0.001f && dt1 < 0.500f) {
                    float v2 = (s_pos[1] - s_pos[2]) / dt1;
                    s_acc_raw = (s_vel_raw - v2) / ((dt + dt1) / 2.0f);
                }
            }
        }
    }

    /* 死区滤波: 抑制噪声引起的震动 */
    vel = s_vel_raw;
    acc = s_acc_raw;
    if (vel > -VEL_DZ && vel < VEL_DZ) vel = 0.0f;
    if (acc > -ACC_DZ && acc < ACC_DZ) acc = 0.0f;

    /* 死区 */
    if (s_err_flt > -DEADBAND && s_err_flt < DEADBAND
        && vel > -5.0f && vel < 5.0f) {
        if (s_c_out != 0) { motor_raw(BIHUAN_DIR_CCW,0); s_c_out=0; }
        s_err_flt=error_mm; s_vel_raw=0; s_acc_raw=0;
        s_adapt_kp=KP_PUSH; s_err_sign_old=0;
        return;
    }

    /* 改善/恶化 (用死区后的 vel) */
    if (s_err_flt * vel < 0.0f) {
        improving = 1;
        abs_v = (vel>0)?vel:-vel;
        if (abs_v > IMPROVE_VEL) true_improving = 1;
    } else if (s_err_flt * vel > 0.0f) {
        abs_v  = (vel>0)?vel:-vel;
        abs_vp = (s_vel_raw_prev>0)?s_vel_raw_prev:-s_vel_raw_prev;
        if (abs_v < abs_vp) improving = 1;
        else                worsening = 1;
    } else {
        worsening = 1;
    }

    ae = (s_err_flt>0)?s_err_flt:-s_err_flt;

    /* 自适应 */
    if (worsening) {
        float sign_now = (s_err_flt>0)?1.0f:-1.0f;
        if (sign_now == s_err_sign_old) s_adapt_kp += 0.3f;
        else                            s_adapt_kp  = KP_PUSH;
        s_err_sign_old = sign_now;
        if (s_adapt_kp > KP_MAX) s_adapt_kp = KP_MAX;
    } else {
        s_err_sign_old = 0;
    }

    /* 分区 */
    if (ae <= 8.0f) {
        /* ---- 近区: 不手软, 直接用 P+KV+KA 快速收敛 ---- */
        kp = (worsening) ? s_adapt_kp : KP_NEAR;
        out = kp * s_err_flt + KV_GAIN * vel + KA_GAIN * acc;
    }
    else if (improving && !true_improving) {
        /* 远/中 + 名义改善但速度不够 → 轻推 */
        out = (KP_PUSH * 0.5f) * s_err_flt;
    }
    else if (improving && true_improving) {
        /* 远/中 + 真改善 → 收手 */
        float limit = (ae > 12.0f) ? 40.0f : 25.0f;
        if (abs_v > limit)
            out = KV_GAIN * vel + KA_GAIN * acc;
        else
            out = 0.0f;
    }
    else /* worsening + 远/中 */ {
        float scale = (ae > 12.0f) ? 0.35f : 0.60f;
        kp = s_adapt_kp * scale;
        out = kp * s_err_flt
            + KV_GAIN * vel * 0.5f
            + KA_GAIN * acc;
    }

    /* 归中回平 */
    level_bias = 0.0f;
    if (ae < LEVEL_ZONE && ae > DEADBAND
        && (vel>0?vel:-vel) < 15.0f)
        level_bias = -s_err_flt * (LEVEL_SPEED / LEVEL_ZONE);

    out += level_bias;

    if (out >  MAX_RPM) out =  MAX_RPM;
    if (out < -MAX_RPM) out = -MAX_RPM;

    if (out != s_c_out || new_frame) {
        s_c_out = out;
        if (out > 0.0f)
            motor_raw(BIHUAN_DIR_CCW, (uint16_t)out);
        else if (out < 0.0f)
            motor_raw(BIHUAN_DIR_CW,  (uint16_t)(-out));
        else
            motor_raw(BIHUAN_DIR_CCW, 0);
    }
}
