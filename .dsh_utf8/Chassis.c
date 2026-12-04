#include <math.h>
#include "Chassis.h"
#include "DM_BLDC_Motor.h"

Chassis_t g_chassis;
/* 加减速度限值: 默认 = CH_ACC_V; <<D a>> 现场改, 不发命令则行为与改前完全一致 */
float g_ch_acc_v = 0.45f;
/* 2026-12-01: 加速度变化率上限。起步/收尾靠它变柔和, 中段仍用 g_ch_acc_v。 */
float g_ch_acc_jerk = 4.0f;    /* 2026-12-01: 1.0 -> 0.8, 起步更柔 */     /* 2026-11-21 实测 <<D 1.0>> 终点误差最小, 设成默认值 */

/* 轮序 0/1/2/3 与电机数据块的对应关系 */
static DM_Motor_Data *const s_mot[4] =
{
    &DM_Motor_4310P_Next_StructData,    /* 0x01 左前 A */
    &DM_Motor_4310P_StructData,         /* 0x02 右前 B */
    &DM_Motor_4310_StructData,          /* 0x03 左后 B */
    &DM_Motor_4310_Next_StructData,     /* 0x04 右后 A */
};

static float s_lim(float x, float lim)
{
    if (x >  lim) return  lim;
    if (x < -lim) return -lim;
    return x;
}

static float s_ramp(float cur, float tgt, float step)
{
    float d = tgt - cur;
    if (d >  step) d =  step;
    if (d < -step) d = -step;
    return cur + d;
}

/**
  * @brief  底盘初始化
  */
void Chassis_Init(void)
{
    uint8_t i;
    /* 实测: 右前/右后两轮安装镜像, 默认反向 (2026-11-16 实车标定) */
    static const float s_dir0[4] = { 1.0f, -1.0f, 1.0f, -1.0f };
    for (i = 0; i < 4; i++)
    {
        g_chassis.dir[i]    = s_dir0[i];
        g_chassis.w_rad[i]  = 0.0f;
        g_chassis.fb_rad[i] = 0.0f;
    }
    g_chassis.vx  = 0.0f;  g_chassis.vy  = 0.0f;  g_chassis.wz  = 0.0f;
    g_chassis.cvx = 0.0f;  g_chassis.cvy = 0.0f;  g_chassis.cwz = 0.0f;
    g_chassis.fb_vx = 0.0f; g_chassis.fb_vy = 0.0f; g_chassis.fb_wz = 0.0f;
    g_chassis.single_mode = 0;
    g_chassis.single_idx  = 0;
    g_chassis.single_rad  = 0.0f;
}

/**
  * @brief  设定目标车体速度 (m/s, m/s, rad/s)
  * @note   直接覆盖目标值, 斜坡在下发时做
  */
void Chassis_SetBodyVel(float vx, float vy, float wz)
{
    g_chassis.vx = s_lim(vx, CH_VXY_MAX);
    g_chassis.vy = s_lim(vy, CH_VXY_MAX);
    g_chassis.wz = s_lim(wz, CH_WZ_MAX);
}

/**
  * @brief  目标速度清零
  */
void Chassis_Hold(void)
{
    g_chassis.vx = 0.0f;
    g_chassis.vy = 0.0f;
    g_chassis.wz = 0.0f;
    /* G4 2026-11-30: clear the ramp state too, so a stop is IMMEDIATE.
       Previously cwz decayed by CH_ACC_W*0.005 = 0.04 per 5ms tick: from
       wz=0.5 that is ~65ms of continued spin after <<v 0 0 0>>. */
    g_chassis.cvx = 0.0f;
    g_chassis.cvy = 0.0f;
    g_chassis.cwz = 0.0f;
}

/**
  * @brief  方向标定
  * @param  idx 0=左前 1=右前 2=左后 3=右后, d=+1/-1
  */
void Chassis_SetDir(uint8_t idx, float d)
{
    if (idx < 4) g_chassis.dir[idx] = (d >= 0.0f) ? 1.0f : -1.0f;
}

/**
  * @brief  单轮标定: 只让一个轮子按指定 rad/s 转, 其余三轮为 0
  */
void Chassis_Single(uint8_t idx, float rad)
{
    if (idx > 3) return;
    g_chassis.single_mode = 1;
    g_chassis.single_idx  = idx;
    g_chassis.single_rad  = s_lim(rad, CH_RAD_USE);
}

void Chassis_SetAccV(float a)
{
    if (a > 0.10f && a < 8.0f) g_ch_acc_v = a;
}
float Chassis_GetAccV(void) { return g_ch_acc_v; }
void  Chassis_SetAccJerk(float j) { if (j > 0.2f && j < 30.0f) g_ch_acc_jerk = j; }
float Chassis_GetAccJerk(void) { return g_ch_acc_jerk; }

void Chassis_SingleExit(void)
{
    g_chassis.single_mode = 0;
    g_chassis.single_rad  = 0.0f;
}

/**
  * @brief  反馈正解: 四轮角速度 -> 车体速度
  */
void Chassis_GetBodyVel(float *vx, float *vy, float *wz)
{
    float a = g_chassis.fb_rad[0];
    float b = g_chassis.fb_rad[1];
    float c = g_chassis.fb_rad[2];
    float d = g_chassis.fb_rad[3];

    *vx =  CH_WHEEL_R * 0.25f * (  a + b + c + d );
    *vy =  CH_WHEEL_R * 0.25f * ( -a + b + c - d );
    *wz =  CH_WHEEL_R * 0.25f / CH_K * ( -a + b - c + d );
}

/**
  * @brief  底盘周期任务 (5 ms)
  * @note   斜坡 -> 逆解 -> 等比限幅 -> 四帧下发; 同时做反馈正解
  */
/* 2026-12-01: 带 jerk 限制的二阶斜坡。
   sth: 当前加速度(m/s^2), 每拍允许变化 djerk; 速度每拍最多变 sth*0.005。 */
static float s_avx = 0.0f;
static float s_avy = 0.0f;
static float s_ramp2(float *acc, float cur, float tgt, float amax, float jerk)
{
    float need, da, dj;
    if (cur == tgt) { *acc = 0.0f; return tgt; }
    need = (tgt - cur) / 0.005f;              /* 需要的加速度 (m/s^2) */
    if (need >  amax) need =  amax;
    if (need < -amax) need = -amax;
    dj = jerk * 0.005f;                       /* 每拍允许的加速度变化 (m/s^2) */
    da = *acc;                                /* 当前加速度 */
    if (need > da + dj)      da += dj;        /* 加速度本身限斜率 = jerk */
    else if (need < da - dj) da -= dj;
    else                     da  = need;
    *acc = da;
    {
        float nv = cur + da * 0.005f;
        /* 2026-12-01: 只有"越过目标"才钳位(带方向), 否则加速过程会被压成低速 */
        if ((tgt - nv) * (tgt - cur) <= 0.0f) { nv = tgt; *acc = 0.0f; }
        return nv;
    }
}

void Chassis_Update(void)
{
    uint8_t i;
    float w[4];
    float mx = 0.0f, sc;
    const float dtv = g_ch_acc_v * 0.005f;
    const float dtw = CH_ACC_W * 0.005f;

    /* ---- 反馈正解 ---- */
    for (i = 0; i < 4; i++)
        g_chassis.fb_rad[i] = s_mot[i]->VEL * g_chassis.dir[i];
    Chassis_GetBodyVel(&g_chassis.fb_vx, &g_chassis.fb_vy, &g_chassis.fb_wz);

    /* ---- 斜坡 ----
       2026-12-01: vx/vy 改成二阶(带 jerk)斜坡: 加速度按 g_ch_acc_jerk 爬升,
       到达 g_ch_acc_v 后维持。起步/收尾因此是平滑的, 不会瞬间给扭矩让轮子空转,
       而中段仍能用较大的加速度跑起来。wz 保持一阶。 */
    g_chassis.cvx = s_ramp2(&s_avx, g_chassis.cvx, g_chassis.vx,
                            g_ch_acc_v, g_ch_acc_jerk);
    g_chassis.cvy = s_ramp2(&s_avy, g_chassis.cvy, g_chassis.vy,
                            g_ch_acc_v, g_ch_acc_jerk);
    g_chassis.cwz = s_ramp(g_chassis.cwz, g_chassis.wz, dtw);

    /* ---- 单轮标定模式 ---- */
    if (g_chassis.single_mode)
    {
        for (i = 0; i < 4; i++)
        {
            g_chassis.w_rad[i] = 0.0f;
            DM_CAN_Motor_Velocity_Rad(s_mot[i], 0.0f);
        }
        g_chassis.w_rad[g_chassis.single_idx] = g_chassis.single_rad * g_chassis.dir[g_chassis.single_idx];
        DM_CAN_Motor_Velocity_Rad(s_mot[g_chassis.single_idx], g_chassis.w_rad[g_chassis.single_idx]);
        return;
    }

    /* ---- 逆解 ----
       v_FL = +vx - vy - k*wz
       v_FR = +vx + vy + k*wz
       v_RL = +vx + vy - k*wz
       v_RR = +vx - vy + k*wz                            */
    w[CH_FL] = ( g_chassis.cvx - g_chassis.cvy - CH_K * g_chassis.cwz ) / CH_WHEEL_R;
    w[CH_FR] = ( g_chassis.cvx + g_chassis.cvy + CH_K * g_chassis.cwz ) / CH_WHEEL_R;
    w[CH_RL] = ( g_chassis.cvx + g_chassis.cvy - CH_K * g_chassis.cwz ) / CH_WHEEL_R;
    w[CH_RR] = ( g_chassis.cvx - g_chassis.cvy + CH_K * g_chassis.cwz ) / CH_WHEEL_R;

    /* ---- 等比限幅 (保持方向) ---- */
    for (i = 0; i < 4; i++)
    {
        if (fabsf(w[i]) > mx) mx = fabsf(w[i]);
    }
    if (mx > CH_RAD_USE)
    {
        sc = CH_RAD_USE / mx;
        for (i = 0; i < 4; i++) w[i] *= sc;
    }

    /* ---- 下发 ---- */
    for (i = 0; i < 4; i++)
    {
        g_chassis.w_rad[i] = w[i] * g_chassis.dir[i];
        DM_CAN_Motor_Velocity_Rad(s_mot[i], g_chassis.w_rad[i]);
    }
}
