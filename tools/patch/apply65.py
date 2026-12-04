# -*- coding: utf-8 -*-
"""apply65:
   1) Arm: 加三个"整段流程"封装 Arm_PickupAll / Arm_PlaceAll / Arm_UnloadAll
      (对应 F103 现成的 M,12 / M,8 / M,11，等 step 从 >0 回到 0)
   2) Task.c 重写 9 个 case: 直接用 F103 现成流程，不再依赖未知位姿
   3) TASK_ENABLE_ARM_ACTIONS 默认 1 (<<R 1>> 直接干活)
"""
import os

SRC = os.path.join('HAL_H723VGT6_Innovation_Car', 'MDK-ARM', 'USER', 'src')
INC = os.path.join('HAL_H723VGT6_Innovation_Car', 'MDK-ARM', 'USER', 'inc')


def load(p):
    raw = open(p, 'rb').read()
    return raw, b'\r\n' in raw


def save(p, t, crlf):
    if crlf:
        t = t.replace('\r\n', '\n').replace('\n', '\r\n')
    open(p, 'wb').write(t.encode('gbk'))


def rep(t, old, new, tag):
    if t.count(old) != 1:
        raise SystemExit('%s anchor=%d' % (tag, t.count(old)))
    return t.replace(old, new, 1)


# ---------------- 1) Arm.h ----------------
p = os.path.join(INC, 'Arm.h')
raw, crlf = load(p)
t = raw.replace(b'\r\n', b'\n').decode('gbk')
t = rep(t,
        '/* ---------- 地面霍夫圆 (F103 记录位姿, H723 只发号) ---------- */',
        '/* ---------- 整段流程 (F103 现成的高层流程, 一次触发等它跑完) ---------- */\n'
        '/* 原料转盘抓 3 件上车(顺序/颜色由 F103 从二维码摄像头自己取) */\n'
        'ArmErr  Arm_PickupAll(uint16_t timeout_ms);\n'
        '/* 把车上 3 件依次放到 1/2/3 号圆 */\n'
        'ArmErr  Arm_PlaceAll(uint16_t timeout_ms);\n'
        '/* 依次从 3/2/1 号圆取回, 送到抓取位 */\n'
        'ArmErr  Arm_UnloadAll(uint16_t timeout_ms);\n\n'
        '/* ---------- 地面霍夫圆 (F103 记录位姿, H723 只发号) ---------- */',
        'h-flow')
save(p, t, crlf)
print('Arm.h: flow APIs')

# ---------------- 2) Arm.c ----------------
p = os.path.join(SRC, 'Arm.c')
raw, crlf = load(p)
t = raw.replace(b'\r\n', b'\n').decode('gbk')
add = '''
/*==========================================================================
 * 整段流程: 触发 F103 现成的流程, 等 step 从 >0 回到 0
 *   M,12 = AutoPickup(抓 3 件上车)   M,8 = AutoPlace(放 3 件到圆)
 *   M,11 = AutoUnload(从圆取回 3 件)
 *==========================================================================*/
static ArmErr s_flow(int32_t sub, uint16_t timeout_ms)
{
    uint32_t t0 = HAL_GetTick();
    uint32_t t_wait = 0;
    uint8_t  seen = 0;

    Link_SendM(sub, 0, 0, 1);

    while ((uint32_t)(HAL_GetTick() - t0) < (uint32_t)timeout_ms)
    {
        Link_Poll();
        if (Link_GetArmStat(s_st, 11))
        {
            int32_t step = s_st[6];
            if (step > 0) { seen = 1; t_wait = HAL_GetTick(); }
            else if (seen) return ARM_OK;
        }
        /* 1.5s 内都没看到流程启动 -> F103 没接受这条指令 */
        if (!seen && (uint32_t)(HAL_GetTick() - t0) > 1500u) return ARM_E_NOACK;
        (void)t_wait;
        HAL_Delay(20);
    }
    return seen ? ARM_E_TIMEOUT : ARM_E_NOACK;
}

ArmErr Arm_PickupAll(uint16_t timeout_ms) { return s_flow(12, timeout_ms); }
ArmErr Arm_PlaceAll (uint16_t timeout_ms) { return s_flow(8,  timeout_ms); }
ArmErr Arm_UnloadAll(uint16_t timeout_ms) { return s_flow(11, timeout_ms); }
'''
t = t.rstrip('\n') + '\n' + add
save(p, t, crlf)
print('Arm.c: flow impl')

# ---------------- 3) Task.h ----------------
p = os.path.join(INC, 'Task.h')
raw, crlf = load(p)
t = raw.replace(b'\r\n', b'\n').decode('gbk')
t = rep(t,
        '#define TASK_ENABLE_ARM_ACTIONS   0',
        '#define TASK_ENABLE_ARM_ACTIONS   1',
        'h-enable')
save(p, t, crlf)
print('Task.h: actions enabled')

# ---------------- 4) Task.c 重写流程部分 ----------------
TASK_C = r'''#include <stdio.h>
#include <string.h>
#include "Task.h"
#include "Nav.h"
#include "Arm.h"

/*==========================================================================
 * 到站任务 (H723 侧编排)
 *
 * 分工:
 *   F103 有现成的高层流程, 所有"位姿"都在它内部调好了, H723 只负责触发:
 *     M,12  AutoPickup  原料转盘抓 3 件上车(顺序/颜色 F103 自己从二维码摄像头取)
 *     M,8   AutoPlace   把车上 3 件依次放到 1/2/3 号圆
 *     M,11  AutoUnload  依次从 3/2/1 号圆取回, 送到抓取位
 *     M,13  选色+视觉跟随   M,6 夹爪   M,1/2/3 单轴   M,15/16/17 单圆(我加的扩展)
 *
 * 所以: <<R 1>> 之后车会自己跑、到站自己停、自己完成机械臂动作、再走下一段。
 *==========================================================================*/

/* 流程超时(ms) —— 抓/放 3 件比较久, 给足 */
#define T_FLOW_MS     90000u
#define T_MOVE_MS      8000u
#define T_GRIP_MS       800u

/* 位姿宏: 只在你需要"H723 自己动单轴"时才用, 现在流程走 F103, 一般用不到 */
typedef struct { const char *name; uint32_t a; uint32_t b; float yaw; } ArmPose_t;
static const ArmPose_t POSE_HOME = { "待机", 2500, 20000, -115.0f };   /* 已确认 */

/*==========================================================================
 * 安全开关: 0 = 只打印不动作(调试); 1 = 真的发指令
 *==========================================================================*/
static ArmErr s_pickup(void)
{
#if TASK_ENABLE_ARM_ACTIONS
    return Arm_PickupAll(T_FLOW_MS);
#else
    printf("#   dry: AutoPickup (M,12)\r\n"); HAL_Delay(50); return ARM_OK;
#endif
}

static ArmErr s_place(void)
{
#if TASK_ENABLE_ARM_ACTIONS
    return Arm_PlaceAll(T_FLOW_MS);
#else
    printf("#   dry: AutoPlace (M,8)\r\n"); HAL_Delay(50); return ARM_OK;
#endif
}

static ArmErr s_unload(void)
{
#if TASK_ENABLE_ARM_ACTIONS
    return Arm_UnloadAll(T_FLOW_MS);
#else
    printf("#   dry: AutoUnload (M,11)\r\n"); HAL_Delay(50); return ARM_OK;
#endif
}

static ArmErr s_home(void)
{
#if TASK_ENABLE_ARM_ACTIONS
    return Arm_MoveTo(POSE_HOME.a, POSE_HOME.b, POSE_HOME.yaw, T_MOVE_MS);
#else
    printf("#   dry: home (A2500 B20000 Y-115)\r\n"); HAL_Delay(50); return ARM_OK;
#endif
}

static void s_check(const char *what, ArmErr e)
{
    if (e == ARM_OK || e == ARM_E_CLAMP) return;
    printf("#   !! %s 失败 err=%d (1超时 3无应答 4未同步)\r\n", what, (int)e);
}

/*==========================================================================
 * 任务码: F103 自己会从二维码摄像头取第 1 组, 这里保留手动设置/查询能力
 *==========================================================================*/
static char    s_code[16] = "";
static uint8_t s_g[4][3];
static uint8_t s_ok = 0;

void Task_SetMissionCode(const char *s)
{
    uint8_t i, k, grp = 0;
    if (s == NULL) return;
    while (*s == ' ') s++;
    strncpy(s_code, s, 15); s_code[15] = 0;
    for (i = 0; i < 15u; i++) if (s_code[i] == '\r' || s_code[i] == '\n') s_code[i] = 0;
    s_ok = 0;
    for (k = 0; k < 4u; k++) for (i = 0; i < 3u; i++) s_g[k][i] = 0;
    i = 0;
    while (s_code[i] && grp < 4u)
    {
        uint8_t j;
        for (j = 0; j < 3u; j++)
        {
            if (s_code[i] < '0' || s_code[i] > '9') { return; }
            s_g[grp][j] = (uint8_t)(s_code[i] - '0'); i++;
        }
        grp++;
        if (grp < 4u)
        {
            if (s_code[i] != '+' && s_code[i] != '/' && s_code[i] != ',' && s_code[i] != '-') return;
            i++;
        }
    }
    s_ok = (grp == 4u) ? 1u : 0u;
    if (s_ok)
        printf("# 任务码 %s: 批1色%u%u%u 环%u%u%u | 批2色%u%u%u 环%u%u%u\r\n", s_code,
               s_g[0][0], s_g[0][1], s_g[0][2], s_g[1][0], s_g[1][1], s_g[1][2],
               s_g[2][0], s_g[2][1], s_g[2][2], s_g[3][0], s_g[3][1], s_g[3][2]);
    else
        printf("# 任务码解析失败: %s\r\n", s_code);
}

const char *Task_GetMissionCode(void) { return s_code; }
uint8_t     Task_MissionOK(void)      { return s_ok; }

uint8_t Task_Color(uint8_t batch, uint8_t i)
{
    if (i > 2u) return 0;
    if (batch == 1u) return s_g[0][i];
    if (batch == 2u) return s_g[2][i];
    return 0;
}

uint8_t Task_Ring(uint8_t batch, uint8_t i)
{
    if (i > 2u) return 0;
    if (batch == 1u) return s_g[1][i];
    if (batch == 2u) return s_g[3][i];
    return 0;
}

uint8_t Task_RingOfColor(uint8_t color)
{
    uint8_t i;
    for (i = 0; i < 3u; i++) if (s_g[0][i] == color) return s_g[1][i];
    return 0;
}

/*==========================================================================
 * ★ 你调整流程就改这里
 *==========================================================================*/
void Task_OnStop(uint8_t n)
{
    switch (n)
    {
    case 1:   /* 启停区: 出发, 读码由 K230d->F103 自己做 */
        printf("#   n=1 出发\r\n");
        break;

    case 2:   /* 扫码点: F103 已经拿到任务码(AutoPickup 内部用第1组) */
        printf("#   n=2 扫码点(F103 自己取码)%s%s\r\n",
               Task_MissionOK() ? ", 手动码=" : "", Task_GetMissionCode());
        break;

    case 3:   /* 夹取区 第1批: 抓 3 件上车 */
        s_check("pickup1", s_pickup());
        break;

    case 4:   /* 粗加工 第1批: 放 3 件到圆 -> 再全部取回 */
        s_check("place1", s_place());
        s_check("unload1", s_unload());
        break;

    case 5:   /* 暂存区 第1批: 只放, 不取回 */
        s_check("place1_stage", s_place());
        break;

    case 6:   /* 夹取区 第2批: 再抓 3 件 */
        s_check("pickup2", s_pickup());
        break;

    case 7:   /* 粗加工 第2批: 放 -> 取回 */
        s_check("place2", s_place());
        s_check("unload2", s_unload());
        break;

    case 8:   /* 暂存区 第2批: 叠放(只放不取回) */
        s_check("place2_stage", s_place());
        break;

    case 9:   /* 回启停区: 收臂 */
        s_check("home", s_home());
        break;

    default:
        break;
    }
}

/*==========================================================================
 * 调度 (不用改)
 *==========================================================================*/
void Task_Init(void)
{
    Arm_Init();
}

void Task_Poll(void)
{
    uint8_t n = 0, wp = 0;
    float   x = 0.0f, y = 0.0f;

    if (!Nav_TakeTaskEvent(&n, &wp, &x, &y)) return;

    printf("# TASK n=%u  wp=%u  (%.0f,%.0f)\r\n", n, wp, x, y);

    Nav_HoldPause(1);
    Nav_TaskBusy(1);

    Task_OnStop(n);

    Nav_TaskBusy(0);
    Nav_HoldPause(0);
    printf("# TASK n=%u done -> resume\r\n", n);
}
'''
save(os.path.join(SRC, 'Task.c'), TASK_C, True)
print('Task.c rewritten')
