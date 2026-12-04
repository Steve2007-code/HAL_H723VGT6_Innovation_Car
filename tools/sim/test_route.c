/* 主机侧 R1 整圈联调(不是单元测试, 是"照固件主循环跑一遍")
 *
 * 目的: 把 <<q 2250 150 90>> + <<R 1>> 之后的完整链路真正跑一遍 ——
 *   Nav_RoutePoll() -> Task_Poll()  (主循环顺序, 和 main.c 一致)
 *   Nav_Update()                    (5ms 中断)
 *   机械臂用"立刻成功"的桩, 只验证导航/任务状态机本身:
 *     1) 9 个站是不是都停到了(顺序对不对)
 *     2) 每站停车点离标称坐标差多少(这就是"往前飘"的量化)
 *     3) 整圈会不会卡死 / 会不会 why=2/why=8
 *     4) 航线是否能在合理时间内跑完
 *
 * build: 见 tools/sim/run_sim.sh
 */
#include "main.h"
#include "Chassis.h"
#include "Attitude.h"
#include "Nav.h"
#include "Task.h"
#include "Arm.h"
#include "Link.h"
#include "Time.h"

/* ================= 机械臂/链路桩: 立刻成功 ================= */
ArmErr Arm_MoveA(uint32_t a, uint16_t pps, uint16_t to) { (void)a; (void)pps; (void)to; return ARM_OK; }
ArmErr Arm_MoveB(uint32_t b, uint16_t pps, uint16_t to) { (void)b; (void)pps; (void)to; return ARM_OK; }
ArmErr Arm_MoveA_NQ(uint32_t a, uint16_t pps, uint16_t to) { (void)a; (void)pps; (void)to; return ARM_OK; }
ArmErr Arm_MoveB_NQ(uint32_t b, uint16_t pps, uint16_t to) { (void)b; (void)pps; (void)to; return ARM_OK; }
ArmErr Arm_MoveYaw(float y, float dps, uint16_t to) { (void)y; (void)dps; (void)to; return ARM_OK; }
ArmErr Arm_MoveTo(uint32_t a, uint32_t b, float y, uint16_t to)
{ (void)a; (void)b; (void)y; (void)to; return ARM_OK; }
ArmErr Arm_Grip(uint8_t lv, uint16_t to) { (void)lv; (void)to; return ARM_OK; }
ArmErr Arm_Home(uint16_t to) { (void)to; return ARM_OK; }
ArmErr Arm_WaitIdle(uint16_t to) { (void)to; return ARM_OK; }
ArmErr Arm_GetPos(ArmPos_t *p, uint16_t to)
{
    (void)to;
    if (p)
    {
        p->a = 4000u; p->b = 22000u;
        p->yaw_tgt = -115.0f; p->yaw_act = -115.0f;
        p->dx = 0; p->dy = 0;
        p->trun = 0; p->yman = 1; p->step = 0;
        p->code[0] = p->code[1] = p->code[2] = p->code[3] = 0;
    }
    return ARM_OK;
}
Came Arm_TrackUntilStable(uint16_t stable_ms, uint16_t to) { (void)stable_ms; (void)to; return CAME_OK; }
uint8_t Arm_VisionSelect(uint8_t c) { (void)c; return 1; }
uint8_t Arm_VisionRing(uint8_t r) { (void)r; return 1; }
uint8_t Arm_TrackStop(void) { return 1; }
void    Arm_Init(void) {}
void    Arm_SetCamDz(int16_t px) { (void)px; }
int16_t Arm_GetCamDz(void) { return 2; }
ArmErr  Arm_RingAlign(uint8_t r, uint16_t to) { (void)r; (void)to; return ARM_OK; }
ArmErr  Arm_RingPlace(uint8_t r, uint16_t to) { (void)r; (void)to; return ARM_OK; }
ArmErr  Arm_RingPick(uint8_t r, uint16_t to) { (void)r; (void)to; return ARM_OK; }
ArmErr  Arm_RingClear(uint16_t to) { (void)to; return ARM_OK; }
ArmErr  Arm_PickupAll(uint8_t b, uint32_t to) { (void)b; (void)to; return ARM_OK; }
ArmErr  Arm_PlaceAll(uint32_t to) { (void)to; return ARM_OK; }
ArmErr  Arm_UnloadAll(uint32_t to) { (void)to; return ARM_OK; }
uint8_t Arm_GetMissionCode(int32_t out[4], uint16_t to)
{
    (void)to;
    if (!out) return 0;
    out[0] = 123; out[1] = 123; out[2] = 456; out[3] = 456;
    return 1;
}
void Link_SendM(int32_t sub, int32_t v1, int32_t v2, uint8_t nv)
{ (void)sub; (void)v1; (void)v2; (void)nv; }

/* ================= 整圈统计 ================= */
#define MAXSTOP 16
static int   g_dbg = 1;
static float s_stop_x[MAXSTOP], s_stop_y[MAXSTOP];
static int   s_stop_idx[MAXSTOP];
static int   s_stop_n = 0;

/* 标称 9 个站(顺序: 2,3,4,5,6,7,8,9) */
static const float ST_X[9] = { 0.0f, 2075.0f, 1200.0f, 1200.0f, 375.0f, 1200.0f, 1200.0f, 375.0f, 2250.0f };
static const float ST_Y[9] = { 0.0f, 1225.0f, 2050.0f,  375.0f, 1225.0f, 2050.0f,  375.0f, 1225.0f,  150.0f };

int main(void)
{
    long t;
    int  i, k;
    int  last_wp = -1;
    int  fail = 0;

    g_sim_tick = 0;
    Tick = 0;
    g_imu_dead = 0;
    g_att.yaw = 0.0f;
    g_att.acc[0] = 0.0f;

    Nav_Init();
    Nav_SetPoseMm(2250.0f, 150.0f, 90.0f);   /* == <<q 2250 150 90>> */
    Task_Init();
    Task_ResetStations();                    /* 新的 <<R 1>> 会调它 */

    Nav_RouteStart(1);                       /* == <<R 1>> */
    Task_TravelAsync();

    printf("start: state=%u wp_total=%u pose=(%.0f,%.0f) yaw=%.0f\n",
           (unsigned)g_nav_state, (unsigned)g_nav_wp_total,
           g_pose.x, g_pose.y, g_pose.yaw * 57.29578f);

    for (t = 0; t < 400000L; t += 5)         /* 400s 上限(纯跑图, 机械臂是桩) */
    {
        g_sim_tick += 5u;
        Tick       += 5u;

        /* ---- 主循环, 顺序与 Core/Src/main.c 完全一致 ---- */
        Nav_RoutePoll();
        Task_Poll();

        /* ---- 5ms 中断 ---- */
        Nav_Update();

        /* ---- 底盘: 指令即实际(完美跟踪), 反馈=指令 ---- */
        g_chassis.fb_vx = g_chassis.vx;
        g_chassis.fb_vy = g_chassis.vy;
        g_chassis.fb_wz = g_chassis.wz;
        g_att.yaw_rate  = g_chassis.wz;
        g_att.yaw      += g_chassis.wz * 0.005f;
        Odom_Update();

        /* ---- 记录"到航点那一刻"的位姿 = 停车点 ---- */
        if (g_nav_wp_index != last_wp)
        {
            last_wp = g_nav_wp_index;
            if (s_stop_n < MAXSTOP)
            {
                s_stop_x[s_stop_n] = g_pose.x;
                s_stop_y[s_stop_n] = g_pose.y;
                s_stop_idx[s_stop_n] = last_wp;
                s_stop_n++;
            }
        }

        if (g_dbg && (t % 500) == 0)
            printf("[%6ld] st=%u wp=%u dock=%u pose=(%.0f,%.0f) yaw=%.0f tgt=%.0f v=(%.2f,%.2f,%.2f)\n",
                   t, (unsigned)g_nav_state, (unsigned)g_nav_wp_index,
                   (unsigned)Nav_DockBusy(), g_pose.x, g_pose.y,
                   g_pose.yaw * 57.29578f, Nav_GetYawTarget() * 57.29578f,
                   g_chassis.vx, g_chassis.vy, g_chassis.wz);

        if (g_nav_fail_why) { printf("FAIL why=%d at t=%ldms\n", g_nav_fail_why, t); fail = 1; break; }

        /* ---- 全部跑完: 航线结束 + 没有待办航点 ---- */
        if (!Nav_RouteBusy() && !Nav_RouteLeft() && g_nav_wp_total > 0u &&
            g_nav_wp_index >= g_nav_wp_total && s_stop_n >= 9)
        {
            break;
        }
    }

    printf("end: t=%ldms state=%u why=%u pose=(%.0f,%.0f) yaw=%.0f  routeleft=%u\n",
           t, (unsigned)g_nav_state, (unsigned)g_nav_fail_why,
           g_pose.x, g_pose.y, g_pose.yaw * 57.29578f, (unsigned)Nav_RouteLeft());

    /* ---- 逐站检查停车精度: 航线里的任务航点是 [2]4 [4]3 [5]4 [7]5 [9]6 [10]7 [12]8 [15]9 ---- */
    printf("waypoint hits: %d\n", s_stop_n);
    for (i = 0; i < s_stop_n; i++)
        printf("  wp%-2d (%.0f,%.0f)\n", s_stop_idx[i], s_stop_x[i], s_stop_y[i]);

    {
        /* 记录的是 s_wp_next() 之后的 g_nav_wp_index = "到达的航点号 + 1" */
        static const int   wp_of_st[9] = { 3, 5, 6, 8, 10, 11, 13, 16, 16 };  /* index = station-2 */
        for (k = 2; k <= 9; k++)
        {
            int   hit = -1;
            float ex, ey, d;
            for (i = 0; i < s_stop_n; i++)
                if (s_stop_idx[i] == wp_of_st[k - 2]) { hit = i; break; }
            if (hit < 0)
            {
                printf("  FAIL station %d: waypoint %d never reached\n", k, wp_of_st[k - 2]);
                fail = 1;
                continue;
            }
            ex = s_stop_x[hit] - ST_X[k - 1];
            ey = s_stop_y[hit] - ST_Y[k - 1];
            d  = sqrtf(ex * ex + ey * ey);
            printf("  station %d (wp%d): 停车误差 = %.1f mm\n", k, wp_of_st[k - 2], d);
            if (d > 20.0f)
            {
                printf("  FAIL station %d 停车点偏 %.0fmm (>20mm)\n", k, d);
                fail = 1;
            }
        }
    }

    if (s_stop_n < 16) { printf("FAIL: only %d waypoints reached\n", s_stop_n); fail = 1; }
    if (t > 120000L)  { printf("FAIL: route took %ldms for navigation only\n", t); fail = 1; }
    if (g_nav_fail_why) fail = 1;

    printf("RESULT %s\n", fail ? "FAIL" : "PASS");
    return fail ? 1 : 0;
}
