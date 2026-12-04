#include <math.h>
#include <stdio.h>
#include "Arm.h"
#include "Nav.h"   /* g_nav_main_beat */
#include "Link.h"

/*==========================================================================
 * 机械臂封装实现
 *
 * 关键点(与 F103 固件对齐):
 *   - A/B 是步进, 没有编码器: S 帧里的 apos/bpos 是"控制器认为走了多少步",
 *     所以到位判定 = 软件位置 + 理论耗时(步数/pps + 加减速斜坡), 再做一次查询核对
 *   - Yaw 是 4340, S 帧的 yact 来自它的 A 帧反馈, 可以直接闭环
 *   - trun/yman/step 只反映 F103 的流程状态, 不能当"轴到位"用
 *==========================================================================*/

static int32_t s_st[16];
static int16_t s_dz = ARM_CAM_DZ_PX;

/*------------------------------------------------------------------*/
static uint16_t s_left(uint32_t t0, uint16_t total)
{
    uint32_t e = HAL_GetTick() - t0;
    if (e >= (uint32_t)total) return 0u;
    return (uint16_t)((uint32_t)total - e);
}

/* 等一帧新的 S 帧(内部泵 Link_Poll, 不能中断里用) */
static ArmErr s_wait_s(uint16_t timeout_ms)
{
    uint32_t t0 = HAL_GetTick();
    while ((uint32_t)(HAL_GetTick() - t0) < (uint32_t)timeout_ms)
    {
        Link_Poll();
        if (Link_GetArmStat(s_st, 16)) return ARM_OK;
        HAL_Delay(5);
    }
    return ARM_E_NOACK;
}

/* 查询一次完整状态(M,9 -> S 帧) */
static ArmErr s_query(ArmPos_t *p, uint16_t timeout_ms)
{
    if (p == NULL) return ARM_E_PARAM;
    Link_SendM(9, 0, 0, 1);
    if (s_wait_s(timeout_ms) != ARM_OK) return ARM_E_NOACK;

    p->a = (s_st[0] < 0) ? 0u : (uint32_t)s_st[0];
    p->b = (s_st[1] < 0) ? 0u : (uint32_t)s_st[1];
    p->yaw_tgt = (float)s_st[2] * 0.05729578f;      /* mrad -> deg */
    p->yaw_act = (float)s_st[3] * 0.05729578f;
    p->trun = (s_st[4] > 0) ? 1u : 0u;
    p->yman = (s_st[5] > 0) ? 1u : 0u;
    p->step = s_st[6];
    p->code[0] = s_st[11];
    p->code[1] = s_st[12];
    p->code[2] = s_st[13];
    p->code[3] = s_st[14];
    p->dx = (int16_t)((s_st[7] == -9999) ? -9999 : s_st[7]);
    p->dy = (int16_t)((s_st[8] == -9999) ? -9999 : s_st[8]);
    return ARM_OK;
}

static uint32_t s_absdiff(uint32_t x, uint32_t y)
{
    return (x > y) ? (x - y) : (y - x);
}

/*------------------------------------------------------------------*/
void Arm_Init(void)
{
    s_dz = ARM_CAM_DZ_PX;
}

ArmErr Arm_GetPos(ArmPos_t *p, uint16_t timeout_ms)
{
    return s_query(p, timeout_ms);
}

void Arm_SetCamDz(int16_t px)
{
    if (px >= 0) s_dz = px;
}

int16_t Arm_GetCamDz(void)
{
    return s_dz;
}

/*------------------------------------------------------------------*/
/* A 轴单动: 按"软件位置 + 理论耗时"等到位                              */
ArmErr Arm_MoveA(uint32_t a, uint16_t pps, uint16_t timeout_ms)
{
    ArmPos_t p;
    uint32_t d, t_est, t0;
    uint8_t clamped = 0, cnt = 0;
    ArmErr e;

    if (a > ARM_A_MAX) { a = ARM_A_MAX; clamped = 1; }
    if (pps == 0u || pps > ARM_PPS_MAX) pps = ARM_A_PPS_DEF;

    e = s_query(&p, 300u);
    if (e != ARM_OK) return e;

    d = s_absdiff(a, p.a);
    if (d <= ARM_TOL_STEP) return clamped ? ARM_E_CLAMP : ARM_OK;

    Link_SendM(1, (int32_t)a, (int32_t)pps, 3);        /* M,1,a,pps */
    t_est = (uint32_t)(((uint64_t)d * 1000u) / (uint64_t)pps) + ARM_ACCEL_MS + 80u;
    if (t_est > (uint32_t)timeout_ms) t_est = (uint32_t)timeout_ms;

    t0 = HAL_GetTick();
    while ((uint32_t)(HAL_GetTick() - t0) < t_est)
    {
        Link_Poll();
        if (Link_GetArmStat(s_st, 16))
        {
            uint32_t ap = (s_st[0] < 0) ? 0u : (uint32_t)s_st[0];
            if (s_absdiff(a, ap) <= ARM_TOL_STEP)
            {
                if (++cnt >= ARM_STABLE_CNT) break;
            }
            else cnt = 0;
        }
        HAL_Delay(10);
    }

    if (cnt < ARM_STABLE_CNT)                          /* 没稳定 -> 查一次核对 */
    {
        if (s_query(&p, 200u) != ARM_OK) return ARM_E_NOACK;
        if (s_absdiff(a, p.a) > ARM_TOL_STEP) return ARM_E_NOSYNC;
    }
    return clamped ? ARM_E_CLAMP : ARM_OK;
}

/* B 轴单动 */
ArmErr Arm_MoveB(uint32_t b, uint16_t pps, uint16_t timeout_ms)
{
    ArmPos_t p;
    uint32_t d, t_est, t0;
    uint8_t clamped = 0, cnt = 0;
    ArmErr e;

    if (b > ARM_B_MAX) { b = ARM_B_MAX; clamped = 1; }
    if (pps == 0u || pps > ARM_PPS_MAX) pps = ARM_B_PPS_DEF;

    e = s_query(&p, 300u);
    if (e != ARM_OK) return e;

    d = s_absdiff(b, p.b);
    if (d <= ARM_TOL_STEP) return clamped ? ARM_E_CLAMP : ARM_OK;

    Link_SendM(2, (int32_t)b, (int32_t)pps, 3);        /* M,2,b,pps */
    t_est = (uint32_t)(((uint64_t)d * 1000u) / (uint64_t)pps) + ARM_ACCEL_MS + 80u;
    if (t_est > (uint32_t)timeout_ms) t_est = (uint32_t)timeout_ms;

    t0 = HAL_GetTick();
    while ((uint32_t)(HAL_GetTick() - t0) < t_est)
    {
        Link_Poll();
        if (Link_GetArmStat(s_st, 16))
        {
            uint32_t bp = (s_st[1] < 0) ? 0u : (uint32_t)s_st[1];
            if (s_absdiff(b, bp) <= ARM_TOL_STEP)
            {
                if (++cnt >= ARM_STABLE_CNT) break;
            }
            else cnt = 0;
        }
        HAL_Delay(10);
    }

    if (cnt < ARM_STABLE_CNT)
    {
        if (s_query(&p, 200u) != ARM_OK) return ARM_E_NOACK;
        if (s_absdiff(b, p.b) > ARM_TOL_STEP) return ARM_E_NOSYNC;
    }
    return clamped ? ARM_E_CLAMP : ARM_OK;
}

/* 转台: 用 yact 真反馈闭环 */
ArmErr Arm_MoveYaw(float yaw_deg, float deg_per_s, uint16_t timeout_ms)
{
    ArmPos_t p;
    int32_t mrad, mrad_s;
    uint32_t t0, t_est;
    uint8_t clamped = 0, cnt = 0;
    float err;

    if (yaw_deg < ARM_YAW_MIN_DEG) { yaw_deg = ARM_YAW_MIN_DEG; clamped = 1; }
    if (yaw_deg > ARM_YAW_MAX_DEG) { yaw_deg = ARM_YAW_MAX_DEG; clamped = 1; }
    if (deg_per_s <= 0.0f) deg_per_s = ARM_YAW_DPS_DEF;
    if (deg_per_s > ARM_YAW_DPS_MAX) deg_per_s = ARM_YAW_DPS_MAX;

    if (s_query(&p, 300u) != ARM_OK) return ARM_E_NOACK;
    if (fabsf(p.yaw_act - yaw_deg) <= ARM_TOL_YAW_DEG) return clamped ? ARM_E_CLAMP : ARM_OK;

    mrad   = (int32_t)(yaw_deg * 17.4532925f + (yaw_deg >= 0.0f ? 0.5f : -0.5f));
    mrad_s = (int32_t)(deg_per_s * 17.4532925f + 0.5f);
    Link_SendM(3, mrad, mrad_s, 3);                    /* M,3,mrad,mrad_per_s */

    /* 等待窗口直接给满: 原来按 err/deg_per_s 估, 转台有斜坡/延迟, 必然误判超时 */
    err = fabsf(yaw_deg - p.yaw_act);
    (void)err; (void)t_est;
    t_est = (uint32_t)timeout_ms;

    t0 = HAL_GetTick();
    while ((uint32_t)(HAL_GetTick() - t0) < t_est)
    {
        Link_Poll();
        if (Link_GetArmStat(s_st, 16))
        {
            float ya = (float)s_st[3] * 0.05729578f;
            if (fabsf(ya - yaw_deg) <= ARM_TOL_YAW_DEG)
            {
                if (++cnt >= ARM_STABLE_CNT) break;
            }
            else cnt = 0;
        }
        HAL_Delay(10);
    }
    if (cnt < ARM_STABLE_CNT)
    {
        if (Link_GetArmStat(s_st, 16))
            printf("#   yaw 超时: yact=%.1f  目标=%.1f\r\n",
                   (double)s_st[3] * 0.05729578, (double)yaw_deg);
        return ARM_E_TIMEOUT;
    }
    return clamped ? ARM_E_CLAMP : ARM_OK;
}

/* ★ 三轴一次到位: 先限幅 -> 读当前 -> 转台 -> B -> A -> 全程限时 */
ArmErr Arm_MoveTo(uint32_t a, uint32_t b, float yaw_deg, uint16_t timeout_ms)
{
    ArmErr e;
    uint8_t clamped = 0;
    uint32_t t0 = HAL_GetTick();

    if (a > ARM_A_MAX) { a = ARM_A_MAX; clamped = 1; }
    if (b > ARM_B_MAX) { b = ARM_B_MAX; clamped = 1; }
    if (yaw_deg < ARM_YAW_MIN_DEG) { yaw_deg = ARM_YAW_MIN_DEG; clamped = 1; }
    if (yaw_deg > ARM_YAW_MAX_DEG) { yaw_deg = ARM_YAW_MAX_DEG; clamped = 1; }

    if (s_left(t0, timeout_ms) == 0u) return ARM_E_TIMEOUT;
    e = Arm_MoveYaw(yaw_deg, ARM_YAW_DPS_DEF, s_left(t0, timeout_ms));
    if (e != ARM_OK && e != ARM_E_CLAMP) return e;

    if (s_left(t0, timeout_ms) == 0u) return ARM_E_TIMEOUT;
    e = Arm_MoveB(b, ARM_B_PPS_DEF, s_left(t0, timeout_ms));
    if (e != ARM_OK && e != ARM_E_CLAMP) return e;

    if (s_left(t0, timeout_ms) == 0u) return ARM_E_TIMEOUT;
    e = Arm_MoveA(a, ARM_A_PPS_DEF, s_left(t0, timeout_ms));
    if (e != ARM_OK && e != ARM_E_CLAMP) return e;

    return clamped ? ARM_E_CLAMP : ARM_OK;
}

/* 夹爪: 舵机无反馈, 固定等一段时间 */
ArmErr Arm_Grip(uint8_t level, uint16_t timeout_ms)
{
    uint32_t t0;
    uint16_t w;

    if (level > 3u) return ARM_E_PARAM;
    Link_SendM(6, (int32_t)level, 0, 2);               /* M,6,level */
    w = (timeout_ms < 600u) ? timeout_ms : 600u;
    t0 = HAL_GetTick();
    while ((uint32_t)(HAL_GetTick() - t0) < (uint32_t)w)
    {
        Link_Poll();
        HAL_Delay(10);
    }
    return ARM_OK;
}

/* 回安全位 + 夹爪张开 */
ArmErr Arm_Home(uint16_t timeout_ms)
{
    ArmErr e;
    uint32_t t0 = HAL_GetTick();

    e = Arm_MoveTo(ARM_HOME_A, ARM_HOME_B, ARM_HOME_YAW_DEG,
                   (timeout_ms > 800u) ? (uint16_t)(timeout_ms - 600u) : timeout_ms);
    if (e != ARM_OK && e != ARM_E_CLAMP) return e;
    if (s_left(t0, timeout_ms) == 0u) return ARM_E_TIMEOUT;
    return Arm_Grip(ARM_GRIP_OPEN, s_left(t0, timeout_ms));
}

/* 等 F103 的流程空闲(step=0 且 A 轴不在跟随) */
ArmErr Arm_WaitIdle(uint16_t timeout_ms)
{
    ArmPos_t p;
    uint32_t t0 = HAL_GetTick();

    while ((uint32_t)(HAL_GetTick() - t0) < (uint32_t)timeout_ms)
    {
        if (s_query(&p, 200u) != ARM_OK) return ARM_E_NOACK;
        if (p.step == 0 && p.trun == 0u) return ARM_OK;
        HAL_Delay(30);
    }
    return ARM_E_TIMEOUT;
}

/*------------------------------------------------------------------*/
/* 视觉: 全部经 F103 转发(摄像头只认 <<color N>> / <<ring N>>)          */
uint8_t Arm_VisionSelect(uint8_t color)
{
    if (color > 6u) return 0;
    /* M,13,color -> F103: AutoPickup_VisionTest(color)
       color=1..6 选色+开灯+开启 A/Yaw 视觉跟随; color=0 停止 */
    Link_SendM(13, (int32_t)color, 0, 2);
    return 1;
}

uint8_t Arm_VisionRing(uint8_t ring)
{
    if (ring > 3u) return 0;
    /* 圆模式: F103 侧用 M,13 的颜色位不够时, 走 12/20 的环形参数;
       这里先按"选圆"发 sub=12(带参), 若你的 F103 只支持 M,13 请告诉我 */
    Link_SendM(19, (int32_t)ring, 0, 2);   /* M,19 = 只切相机模式, 不启动任何流程 */
    return 1;
}

uint8_t Arm_TrackStop(void)
{
    Link_SendM(13, 0, 0, 2);                           /* M,13,0 -> 停止并锁 yaw */
    return 1;
}

/* ★ 启动追踪后一直等: 直到 dx,dy 连续落在死区内 stable_ms 毫秒 */
Came Arm_TrackUntilStable(uint16_t stable_ms, uint16_t timeout_ms)
{
    uint32_t t0 = HAL_GetTick();
    uint32_t t_stable = 0;
    uint32_t t_found = HAL_GetTick();
    uint32_t t_run = HAL_GetTick();
    uint8_t  in_zone = 0;
    uint8_t  running = 0;

    while ((uint32_t)(HAL_GetTick() - t0) < (uint32_t)timeout_ms)
    {
        Link_Poll();
        if (Link_GetArmStat(s_st, 16))
        {
            int32_t dx = s_st[7];
            int32_t dy = s_st[8];

            /* 追踪是否真的启动(In A 跟随 / yaw 自动) */
            if ((s_st[4] > 0) && (s_st[5] == 0))
            {
                running = 1;
                t_run = HAL_GetTick();
            }

            if (dx == -9999 || dy == -9999)
            {
                in_zone = 0;
                if ((uint32_t)(HAL_GetTick() - t_found) > ARM_CAM_LOST_MS)
                    return CAME_LOST;
            }
            else
            {
                t_found = HAL_GetTick();
                if ((dx <= s_dz) && (dx >= -s_dz) && (dy <= s_dz) && (dy >= -s_dz))
                {
                    if (!in_zone)
                    {
                        in_zone = 1;
                        t_stable = HAL_GetTick();
                    }
                    else if ((uint32_t)(HAL_GetTick() - t_stable) >= (uint32_t)stable_ms)
                    {
                        return CAME_OK;
                    }
                }
                else in_zone = 0;
            }

            /* 已经给了 500ms 还没看到追踪启动 -> 认为 F103 没接受 */
            if (!running && ((uint32_t)(HAL_GetTick() - t_run) > 500u))
                return CAME_NOACK;
        }
        HAL_Delay(10);
    }
    return CAME_TIMEOUT;
}

/*==========================================================================
 * 地面霍夫圆
 *   F103 侧 auto_ring.c 负责: 对准(视觉) -> 记录该圆的 A/Yaw -> 放料/取料
 *   S 帧的 step 约定: >=100 表示 auto_ring 正在跑(100+内部步号), 0 表示空闲
 *==========================================================================*/
#define ARM_RING_STEP_BASE   100

/* 发一条圆指令并等它跑完(step 从 >=100 回到 0) */
static ArmErr s_ring_cmd(int32_t sub, uint8_t ring, uint16_t timeout_ms)
{
    uint32_t t0 = HAL_GetTick();
    uint8_t  seen = 0;

    if (ring < 1u || ring > 3u) return ARM_E_PARAM;
    Link_SendM(sub, (int32_t)ring, 0, 2);

    while ((uint32_t)(HAL_GetTick() - t0) < (uint32_t)timeout_ms)
    {
        Link_Poll();
        if (Link_GetArmStat(s_st, 16))
        {
            int32_t step = s_st[6];
            if (step >= ARM_RING_STEP_BASE) seen = 1;      /* 已经跑起来 */
            else if (seen) return ARM_OK;                  /* 又回到 0 -> 完成 */
        }
        /* 2.5s 内 F103 没报 step>=100: 它根本没跑圆流程(固件没烧/没连上) */
        if (!seen && (uint32_t)(HAL_GetTick() - t0) > 2500u)
        {
            printf("#   !! F103 没启动圆流程 <<M %ld %u>>\r\n", (long)sub, ring);
            printf("#      检查 F103 固件是否含 auto_ring(M,15/16/17) 并已重烧\r\n");
            return ARM_E_NOACK;
        }
        {
            static uint32_t s_dbg_ms = 0;
            if ((uint32_t)(HAL_GetTick() - s_dbg_ms) >= 1000u)
            {
                s_dbg_ms = HAL_GetTick();
                if (Link_GetArmStat(s_st, 16))
                    printf("#   ring%d step=%ld dx=%ld dy=%ld (seen=%u)\r\n",
                           ring, (long)s_st[6], (long)s_st[7], (long)s_st[8],
                           (unsigned)seen);
            }
        }
        HAL_Delay(10);
    }
    return seen ? ARM_E_TIMEOUT : ARM_E_NOACK;
}

ArmErr Arm_RingAlign(uint8_t ring, uint16_t timeout_ms)
{
    return s_ring_cmd(15, ring, timeout_ms);      /* M,15,ring */
}

ArmErr Arm_RingPlace(uint8_t ring, uint16_t timeout_ms)
{
    return s_ring_cmd(16, ring, timeout_ms);      /* M,16,ring */
}

ArmErr Arm_RingPick(uint8_t ring, uint16_t timeout_ms)
{
    return s_ring_cmd(17, ring, timeout_ms);      /* M,17,ring */
}

ArmErr Arm_RingClear(uint16_t timeout_ms)
{
    uint32_t t0 = HAL_GetTick();
    Link_SendM(18, 0, 0, 1);                      /* M,18 = 清位姿表 */
    while ((uint32_t)(HAL_GetTick() - t0) < (uint32_t)timeout_ms)
    {
        Link_Poll();
        if (Link_GetArmStat(s_st, 16)) return ARM_OK;
        HAL_Delay(10);
    }
    return ARM_E_NOACK;
}

/*==========================================================================
 * 整段流程: 触发 F103 现成的流程, 等 step 从 >0 回到 0
 *   M,12 = AutoPickup(抓 3 件上车)   M,8 = AutoPlace(放 3 件到圆)
 *   M,11 = AutoUnload(从圆取回 3 件)
 *==========================================================================*/
static ArmErr s_flow(int32_t sub, uint32_t timeout_ms)
{
    uint32_t t0 = HAL_GetTick();
    uint32_t t_wait = 0;
    uint8_t  seen = 0;

    Link_SendM(sub, 0, 0, 1);

    while ((uint32_t)(HAL_GetTick() - t0) < (uint32_t)timeout_ms)
    {
        Link_Poll();
        if (Link_GetArmStat(s_st, 16))
        {
            int32_t step = s_st[6];
            if (step > 0) { seen = 1; t_wait = HAL_GetTick(); }
            else if (seen) return ARM_OK;
        }
        /* 1.5s 内都没看到流程启动 -> F103 没接受这条指令 */
        if (!seen && (uint32_t)(HAL_GetTick() - t0) > 3000u) return ARM_E_NOACK;
        (void)t_wait;
        HAL_Delay(20);
    }
    return seen ? ARM_E_TIMEOUT : ARM_E_NOACK;
}

ArmErr Arm_PickupAll(uint8_t batch, uint32_t timeout_ms)
{
    /* 只有批次 2 才需要先告知 F103 用第 3 组颜色;
       批次 1 直接发 M,12(和验证可用的 <<M 12>> 完全一致) */
    if (batch == 2u)
    {
        Link_SendM(20, 2, 0, 2);
        HAL_Delay(30);
    }
    return s_flow(12, timeout_ms);                          /* M,12 */
}
ArmErr Arm_PlaceAll (uint32_t timeout_ms) { return s_flow(8,  timeout_ms); }
ArmErr Arm_UnloadAll(uint32_t timeout_ms) { return s_flow(11, timeout_ms); }

uint8_t Arm_GetMissionCode(int32_t out[4], uint16_t timeout_ms)
{
    ArmPos_t p;
    uint32_t t0 = HAL_GetTick();
    uint8_t  i;
    if (out == NULL) return 0;
    while ((uint32_t)(HAL_GetTick() - t0) < (uint32_t)timeout_ms)
    {
        if (s_query(&p, 300u) == ARM_OK)
        {
            if (p.code[0] > 0 && p.code[1] > 0 && p.code[2] > 0 && p.code[3] > 0)
            {
                for (i = 0; i < 4u; i++) out[i] = p.code[i];
                return 1;
            }
        }
        HAL_Delay(100);
    }
    return 0;
}

/*==========================================================================
 * 快速版: 不先查询, 直接下发再等到位 (省掉每次 M,9 的往返)
 * 前提: 调用者知道当前位置合理; 到位仍以 F103 回报的位置为准
 *==========================================================================*/
static ArmErr s_wait_axis(int which, uint32_t target, uint16_t timeout_ms)
{
    uint32_t t0 = HAL_GetTick();
    uint8_t  cnt = 0;

    while ((uint32_t)(HAL_GetTick() - t0) < (uint32_t)timeout_ms)
    {
        Link_Poll();
        if (Link_GetArmStat(s_st, 16))
        {
            uint32_t v = (which == 0)
                       ? ((s_st[0] < 0) ? 0u : (uint32_t)s_st[0])
                       : ((s_st[1] < 0) ? 0u : (uint32_t)s_st[1]);
            if (s_absdiff(target, v) <= ARM_TOL_STEP)
            {
                if (++cnt >= ARM_STABLE_CNT) return ARM_OK;
            }
            else cnt = 0;
        }
        HAL_Delay(10);
    }
    return ARM_E_NOSYNC;
}

ArmErr Arm_MoveA_NQ(uint32_t a, uint16_t pps, uint16_t timeout_ms)
{
    if (a > ARM_A_MAX) a = ARM_A_MAX;
    if (pps == 0u || pps > ARM_PPS_MAX) pps = ARM_A_PPS_DEF;
    Link_SendM(1, (int32_t)a, (int32_t)pps, 3);
    return s_wait_axis(0, a, timeout_ms);
}

ArmErr Arm_MoveB_NQ(uint32_t b, uint16_t pps, uint16_t timeout_ms)
{
    if (b > ARM_B_MAX) b = ARM_B_MAX;
    if (pps == 0u || pps > ARM_PPS_MAX) pps = ARM_B_PPS_DEF;
    Link_SendM(2, (int32_t)b, (int32_t)pps, 3);
    return s_wait_axis(1, b, timeout_ms);
}
