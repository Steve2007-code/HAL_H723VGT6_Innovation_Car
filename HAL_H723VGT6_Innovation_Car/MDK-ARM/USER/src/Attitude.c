#include <stdio.h>
#include <math.h>
#include "Attitude.h"
#include "DM_IMU_L1_V1.0.h"
#include "Nav.h"

Attitude_t g_att;


/**
  * @brief  角度归一化到 [-pi, pi]
  */
float Attitude_WrapPi(float a)
{
    uint8_t n = 0;
    /* 2026-12-01: 加上限 + NaN 保护(ISR 里每拍调用几十次, 异常值会冻死 TIM4 中断) */
    if (!(a > -1000.0f && a < 1000.0f)) return 0.0f;
    while (a >   ATT_PI && n < 200u) { a -= ATT_2PI; n++; }
    while (a <  -ATT_PI && n < 200u) { a += ATT_2PI; n++; }
    return a;
}

void Attitude_Init(void)
{
    g_att.yaw      = 0.0f;
    g_att.yaw_rate = 0.0f;
    g_att.gz_bias  = 0.0f;
    g_att.euler[0] = 0.0f;  g_att.euler[1] = 0.0f;  g_att.euler[2] = 0.0f;
    g_att.gyro[0]  = 0.0f;  g_att.gyro[1]  = 0.0f;  g_att.gyro[2]  = 0.0f;
    g_att.acc[0]   = 0.0f;  g_att.acc[1]   = 0.0f;  g_att.acc[2]   = 0.0f;
    g_att.online   = 0;
}

/**
  * @brief  静止标定陀螺 z 轴零偏 (调用期间车必须完全静止)
  * @param  ms 采样时长 ms
  */
void Attitude_Calibrate(uint16_t ms)
{
    float sum = 0.0f;
    uint16_t n, i;

    if (ms < 50) ms = 50;
    n = (uint16_t)(ms / 5);

    for (i = 0; i < n; i++)
    {
        Red_DM_IMU_GyroData();
        HAL_Delay(5);
        sum += DM_Motor_IMU_StructData.Gyro_f_raw[2];
    }
    g_att.gz_bias = sum / (float)n;

    printf("# gyro z bias = %.6f rad/s (%d samples)\r\n", g_att.gz_bias, n);
    /* 静止时零偏应在 0.005 以内; 超过 0.02 说明标定那 400ms 车被碰/在晃.
       该值会让 yaw 每秒漂 gz_bias 弧度, 是「有时好有时差」的元凶. */
    if (fabsf(g_att.gz_bias) > 0.02f)
    {
        printf("# !!! 标定期间车在动: 该零偏会让 yaw 每秒漂 %.1f 度 !!!\r\n",
               g_att.gz_bias * 57.29578f);
        printf("# !!! 请让车完全静止后重新上电 !!!\r\n");
    }
}

/**
  * @brief  把当前朝向置为 0
  */
void Attitude_ZeroYaw(void)
{
    g_att.yaw = 0.0f;
}

/**
  * @brief  姿态周期任务 (5 ms)
  * @note   每 10 ms 请求一次欧拉角与角速度, 每 5 ms 用最新角速度积分 yaw
  */
volatile uint32_t g_att_calls = 0;   /* Attitude_Update 被调用次数 */
volatile uint32_t g_imu_rej   = 0;   /* 被判为坏帧而丢弃的角速度采样数 */
volatile uint8_t  g_imu_dead  = 0;   /* 1 = IMU 已失效, yaw 不可信 */
/* 陀螺刻度修正: 转 360 度实际只转了 (360+E) 度时, 本值 = (360+E)/360.
   例: 转一圈少 6 度 -> 354/360 = 0.983 */
float g_gyro_scale = 0.9975f;   /* 实测: 转 8 次 90 度(720) 偏 1.8 度 -> 718.2/720 */
static uint16_t   s_zero_cnt  = 0;   /* 三轴原始值全等于中点的连续次数 */
static uint16_t   s_norx_cnt  = 0;   /* 角速度帧不更新的连续次数 */
static uint32_t   s_rx_snap   = 0;
volatile uint32_t g_imu_restart_cnt = 0;  /* 自动软复位累计次数(诊断用) */
static uint32_t   s_restart_tick = 0;    /* 上次发软复位的 HAL_GetTick() */

/**
  * @brief  强制恢复 IMU: 清失效标志与计数, 并立即发一次软复位帧
  * @note   由 <<I>> 在主循环调用(不在中断里)。若 FDCAN3 确实断了,
  *         0.5s 后会重新置位 g_imu_dead, 不会让车带着不可信 yaw 跑。
  */
void Attitude_ForceRecover(void)
{
    s_zero_cnt     = 0;
    s_norx_cnt     = 0;
    s_rx_snap      = g_imu_rx_gyro;
    s_restart_tick = HAL_GetTick();
    g_imu_dead     = 0;
    Restart_IMU_Data_Quaternion();
    g_imu_restart_cnt++;
}


void Attitude_Update(void)
{
    float gz;

    g_att_calls++;

    /* ---- 每 5ms 请求一帧欧拉角 + 一帧角速度 ----
       原为隔一次请求(10ms=100Hz), 航向反馈延迟 = 采样 10ms + 低通 ~10ms;
       改成每拍请求(5ms=200Hz)可把延迟减半, 航向环能跟得更紧、转向后回正更快。
       FDCAN3 1Mbps 下两帧只占约 0.2ms, 负载无忧。 */
    Red_DM_IMU_EulerData();
    Red_DM_IMU_GyroData();
    Red_DM_IMU_accData();          /* G35: 请求加速度帧(±235.2 m/s^2)，先只观测 */
    g_att.online = 1;

    /* ---- 采样 ---- */
    g_att.euler[0] = DM_Motor_IMU_StructData.Euler_f_pitch;
    g_att.euler[1] = DM_Motor_IMU_StructData.Euler_f_yaw;
    g_att.euler[2] = DM_Motor_IMU_StructData.Euler_f_roll;
    g_att.gyro[0]  = DM_Motor_IMU_StructData.Gyro_f_raw[0];
    g_att.gyro[1]  = DM_Motor_IMU_StructData.Gyro_f_raw[1];
    g_att.gyro[2]  = DM_Motor_IMU_StructData.Gyro_f_raw[2];
    g_att.acc[0]   = DM_Motor_IMU_StructData.acc_f_raw[0];
    g_att.acc[1]   = DM_Motor_IMU_StructData.acc_f_raw[1];
    g_att.acc[2]   = DM_Motor_IMU_StructData.acc_f_raw[2];

    /* ---- IMU 健康检查 (2026-11-29 修正) ----
        重大修正: Gyro 三轴原始值 0x7FFF (FF 7F FF 7F FF 7F) 是【双极性
        编码的中点 = 0】, 车静止时陀螺本来就该输出 0 (见 Attitude_Calibrate
        注释: 静止零偏应在 0.005 以内)。达妙 IMU 上电也会把加速度/欧拉归零。
        原实现把「连续 1s 三轴恒 0x7FFF」当成 IMU 卡死, 于是车只要静止
        1 秒就置 g_imu_dead=1, 且「一旦置位不再自动清除」-> 永久锁死,
        表现为 IMU 一切正常却报 IMU DEAD, 断电重启也一样(重启后仍静止)。
        现在只保留能可靠判定的故障: 【FDCAN3 完全收不到角速度帧】。
        数据卡零与静止零值在数值上不可区分, 不在静止时判失效;
        真卡死时车一动 yaw 不跟随, 由航向环超时/打滑保护兜底。
        另外: 一旦重新收到帧就自愈清零, 不再需要断电; 断帧期间每 2s
        发一次驱动自带的 Restart_IMU(0x00) 软复位帧尝试救活。
        本函数在 5ms 中断里, 一律不 printf, 诊断交给 <<i>>。 */
    {
        const uint8_t *g = DM_Motor_IMU_StructData.Gyro_raw;
        uint8_t fresh = (uint8_t)(g_imu_rx_gyro != s_rx_snap);

        /* zero_cnt 仅作诊断: 连续多少拍三轴是编码中点(静止零值, 不是故障) */
        if (g[2] == 0xFF && g[3] == 0x7F && g[4] == 0xFF &&
            g[5] == 0x7F && g[6] == 0xFF && g[7] == 0x7F)
            s_zero_cnt++;
        else
            s_zero_cnt = 0;

        if (!fresh) s_norx_cnt++;
        else
        {
            s_norx_cnt = 0;
            s_rx_snap  = g_imu_rx_gyro;
        }

        /* 0.5s 完全没有新角速度帧 -> 链路故障; 有新帧立即自愈 */
        if (s_norx_cnt > 100u)
            g_imu_dead = 1;
        else
            g_imu_dead = 0;

        if (g_imu_dead)
        {
            uint32_t now = HAL_GetTick();
            if ((uint32_t)(now - s_restart_tick) >= 2000u)
            {
                s_restart_tick = now;
                Restart_IMU_Data_Quaternion();
                g_imu_restart_cnt++;
            }
        }
        else s_restart_tick = HAL_GetTick();
    }

    /* ---- 角速度低通 ---- */
    gz = g_att.gyro[2] - g_att.gz_bias;
    /* 坏帧防护: 整车不可能转这么快(12 rad/s = 688 deg/s), 超限判为坏帧丢弃.
       实测出现过 payload 全 0 的帧 -> 解码成 -34.88 rad/s(编码下限),
       仅 17ms 就能让 yaw 崩掉 33 度, 跑图时遇到一次就全废. */
    if (gz > 12.0f || gz < -12.0f)
    {
        g_imu_rej++;
        gz = 0.0f;
    }
    gz *= g_gyro_scale;            /* 刻度修正 */
    g_att.yaw_rate += ATT_LPF * (gz - g_att.yaw_rate);

    /* ---- 积分 ---- */
#if ATT_DIRECT_EULER
    g_att.yaw = Attitude_WrapPi(g_att.euler[ATT_EULER_FIELD] * ATT_PI / 180.0f);
#else
    g_att.yaw = Attitude_WrapPi(g_att.yaw + g_att.yaw_rate * 0.005f);
#endif

    /* ---- 在线修正零偏: 只要角速度接近零就学, 不再要求 NAV_IDLE ----
       原条件带 g_nav_state == NAV_IDLE, 导致行驶中零偏无法收敛 ->
       实测 500mm 直行期间 yaw 以 0.078 deg/s 漂移(70 秒 5.5 度).
       幅度门 0.03 rad/s(1.7 deg/s) 已足以排除真实转向, 故去掉状态限制. ---- */
    if (fabsf(g_att.gyro[2] - g_att.gz_bias) < 0.03f)
        g_att.gz_bias += 0.005f * (g_att.gyro[2] - g_att.gz_bias);

#if ATT_USE_EULER
    /* 慢速修正: 仅在几乎静止时拉向欧拉角, 避免积分长期漂移 */
#if !ATT_DIRECT_EULER
    if (fabsf(g_att.yaw_rate) < 0.05f)
    {
        g_att.yaw = Attitude_WrapPi(g_att.yaw + 0.02f * Attitude_WrapPi(g_att.euler[ATT_EULER_FIELD] * ATT_PI / 180.0f - g_att.yaw));
    }
#endif
#endif
}

/**
  * @brief  打印 IMU 诊断值, 用于确认哪个欧拉字段是绕 z 轴的 yaw
  * @note   把车绕竖直轴逆转 90 度, 看哪个字段变化 +90
  */
void Attitude_PrintDiag(void)
{
    printf("# IMU euler[0]/[1]/[2] = %.2f / %.2f / %.2f deg  (pitch/yaw/roll)\r\n",
           g_att.euler[0], g_att.euler[1], g_att.euler[2]);
    printf("# gyro x/y/z = %.4f / %.4f / %.4f rad/s   bias z = %.5f\r\n",
           g_att.gyro[0], g_att.gyro[1], g_att.gyro[2], g_att.gz_bias);
    printf("# acc  x/y/z = %.3f / %.3f / %.3f m/s2\r\n",
           g_att.acc[0], g_att.acc[1], g_att.acc[2]);
    printf("# yaw = %.3f deg  yawrate = %.4f rad/s  gyro_scale = %.4f\r\n",
           g_att.yaw * 57.29578f, g_att.yaw_rate, g_gyro_scale);
    /*---- 链路诊断: 判断 yaw 冻结的根因 ----*/
    printf("# att_upd=%lu  imu rx total=%lu  gyro=%lu  tx_err=%lu  rej=%lu\r\n",
           (unsigned long)g_att_calls, (unsigned long)g_imu_rx_total,
           (unsigned long)g_imu_rx_gyro, (unsigned long)g_imu_tx_err,
           (unsigned long)g_imu_rej);
    printf("# last gyro frame: %02X %02X %02X %02X %02X %02X %02X %02X\r\n",
           g_imu_last_g[0], g_imu_last_g[1], g_imu_last_g[2], g_imu_last_g[3],
           g_imu_last_g[4], g_imu_last_g[5], g_imu_last_g[6], g_imu_last_g[7]);
    printf("# fdcan3 PSR=0x%08lX ECR=0x%08lX\r\n",
           (unsigned long)DM_Motor_IMU_StructData.hcan->Instance->PSR,
           (unsigned long)DM_Motor_IMU_StructData.hcan->Instance->ECR);
    printf("# imu_dead=%d  zero_cnt(静止零值,非故障)=%u  norx_cnt=%u  restart=%lu\r\n",
           (int)g_imu_dead, (unsigned)s_zero_cnt, (unsigned)s_norx_cnt,
           (unsigned long)g_imu_restart_cnt);
}
