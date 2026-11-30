/* 临时探针: 用一个理想底盘模型跑导航状态机, 复现"<<p>> 反向 180 度"的过程 */
#include <stdio.h>
#include <math.h>

#include "main.h"
#include "Chassis.h"
#include "Attitude.h"
#include "Nav.h"
#include "AStar.h"

#include "../../HAL_H723VGT6_Innovation_Car/MDK-ARM/USER/src/Nav.c"

int main(void)
{
    int t, last_state = -1;
    float yaw;

    Nav_Init();
    Nav_SetPoseMm(2075.0f, 2050.0f, 90.0f);
    g_att.yaw = 0.0f;
    g_imu_dead = 0;
    Tick = 0;

    if (!Nav_PlanToMm(2075.0f, 400.0f))
    {
        printf("plan failed why=%d\n", g_nav_fail_why);
        return 1;
    }
    printf("plan ok: wp=%d state=%d s_wpi=%d s_yaw_t=%.1f s_turn_ahead=%.1f\n",
           (int)s_wpn, (int)g_nav_state, (int)s_wpi, s_yaw_t * 57.29578f, s_turn_ahead * 57.29578f);

    for (t = 0; t < 2000; t++)          /* 10 s */
    {
        float vx = g_chassis.vx, vy = g_chassis.vy, wz = g_chassis.wz;
        float c = cosf(g_pose.yaw), s = sinf(g_pose.yaw);

        Tick++;
        g_nav_main_beat = Tick;   /* 假装主循环活着 */
        /* 理想底盘: 命令就是实际速度 */
        g_chassis.fb_vx = vx;  g_chassis.fb_vy = vy;  g_chassis.fb_wz = wz;
        g_att.yaw_rate = wz;
        g_pose.x += (vx * c - vy * s) * 5.0f;
        g_pose.y += (vx * s + vy * c) * 5.0f;
        g_pose.yaw = Attitude_WrapPi(g_pose.yaw + wz * 0.005f);
        g_att.yaw = Attitude_WrapPi(g_pose.yaw - s_yaw_off);

        Nav_Update();

        if (t % 100 == 0 || g_nav_state != last_state)
        {
            printf("t=%4dms state=%d wpi=%d/%d ph=%d pose=(%.0f,%.0f) yaw=%6.1f tgt=%6.1f wz_cmd=%+.2f\n",
                   t * 5, (int)g_nav_state, (int)s_wpi, (int)s_wpn, (int)s_turn_phase,
                   g_pose.x, g_pose.y, g_pose.yaw * 57.29578f,
                   s_yaw_t * 57.29578f, g_chassis.wz);
        }
        last_state = g_nav_state;
        if (g_nav_state == NAV_DONE || g_nav_state == NAV_FAIL) break;
    }
    printf("end: state=%d why=%d pose=(%.0f,%.0f) yaw=%.1f\n",
           (int)g_nav_state, (int)g_nav_fail_why, g_pose.x, g_pose.y, g_pose.yaw * 57.29578f);
    (void)yaw;
    return 0;
}
