# -*- coding: utf-8 -*-
"""apply66: Task 层改成"骨架 + 积木 + 占位数据"
   - Task_OnStop(n) 里面清空成骨架(9 个 case 只有注释和 TODO)
   - 提供现成积木: Task_LearnRings / Task_TakeFromCar / Task_PutOnRing /
                    Task_GetFromRing / Task_PutBackToCar / Task_Home
                    + 可选: Task_PickupAll / Task_PlaceAll / Task_UnloadAll (F103 固定位姿流程)
   - 顶部集中所有占位数据
"""
import os

SRC = os.path.join('HAL_H723VGT6_Innovation_Car', 'MDK-ARM', 'USER', 'src')
INC = os.path.join('HAL_H723VGT6_Innovation_Car', 'MDK-ARM', 'USER', 'inc')

TASK_H = r'''#ifndef __TASK_H__
#define __TASK_H__

#include "main.h"
#include "Arm.h"

/*==========================================================================
 * 到站任务层
 *   Nav 到任务点 -> Task_Poll() 暂停路线 -> Task_OnStop(n) -> 放行 -> 下一段
 *   n = 第几个任务点(1..9):
 *     1 启停区  2 扫码  3 夹取①  4 粗加工①  5 暂存①
 *     6 夹取②  7 粗加工②  8 暂存②  9 回启停区
 *==========================================================================*/

/* 安全开关: 0 = 只打印不动作; 1 = 真动作 */
#define TASK_ENABLE_ARM_ACTIONS   1

/* ===================== 占位数据(改这里) ===================== */
/* 轴范围: A 0~6500 步, B 0~20000 步, Yaw -130~+130 度 */

#define POS_HOME_A        2500          /* 已确认 待机位 A */
#define POS_HOME_B       20000          /* 已确认 待机位 B */
#define POS_HOME_YAW     (-115.0f)      /* 已确认 待机位 Yaw(度) */

#define POS_PICK_A        1200          /* 待填: 车上取料位 A */
#define POS_PICK_B        3000          /* 待填: 车上取料位 B */
#define POS_PICK_YAW       0.0f         /* 待填 */

#define POS_LIFT_A        1800          /* 待填: 抬起(避让)位 A */
#define POS_LIFT_B       12000          /* 待填: 抬起位 B */
#define POS_LIFT_YAW       0.0f

#define POS_TRAY_A        1000          /* 待填: 物料盘 A */
#define POS_TRAY_B        6000          /* 待填: 物料盘 B */
#define POS_TRAY_YAW      90.0f

#define POS_RING_B            0         /* 已确认 环面 B = 0 */
#define POS_STACK_B       17000         /* 待填 叠放高度(叠在第一层上) */

/* 视觉 */
#define CAM_DEADZONE_PX      12         /* 稳定死区(像素) */
#define CAM_STABLE_MS       300         /* 连续稳定时间(ms) */
#define CAM_TRACK_TO_MS    8000         /* 等稳定超时(ms) */

/* 时间 */
#define T_FLOW_MS         90000u        /* F103 整段流程超时 */
#define T_MOVE_MS          8000u        /* 单次三轴移动超时 */
#define T_RING_MS         25000u        /* 单圆对准/放料超时 */
#define T_GRIP_MS           800u        /* 夹爪动作等待 */

/* 夹爪档位(见 Arm.h): 0=50夹紧 1=65松开 2=100大打开 3=130让开摄像头 */

void Task_Init(void);
void Task_Poll(void);

/* ---- 你写的业务函数 ---- */
void Task_OnStop(uint8_t n);

/* ---- 现成积木(随便调) ---- */
void    Task_Home(void);                       /* 回待机位 */
void    Task_LearnRings(void);                  /* 记录 1/2/3 号圆位姿(每站都要重记) */
void    Task_TakeFromCar(uint8_t color);        /* 从车上取一件(颜色 color) */
void    Task_PutOnRing(uint8_t ring, uint8_t stack);  /* 放到 ring 号圆, stack=1 用叠放高度 */
void    Task_GetFromRing(uint8_t ring);         /* 从 ring 号圆取回一件 */
void    Task_PutBackToCar(void);                /* 把手里的放回物料盘 */
void    Task_Grip(uint8_t level);               /* 直接控制夹爪 */

/* ---- 可选: F103 现成的固定位姿整段流程(不用视觉) ---- */
void    Task_PickupAll(void);                   /* M,12 抓 3 件上车 */
void    Task_PlaceAll(void);                    /* M,8  放 3 件到圆 */
void    Task_UnloadAll(void);                   /* M,11 从圆取回 3 件 */

/* ---- 任务码(可选, F103 自己也会从二维码取) ---- */
void        Task_SetMissionCode(const char *s);
const char *Task_GetMissionCode(void);
uint8_t     Task_MissionOK(void);
uint8_t     Task_Color(uint8_t batch, uint8_t i);
uint8_t     Task_Ring (uint8_t batch, uint8_t i);
uint8_t     Task_RingOfColor(uint8_t color);

#endif
'''

TASK_C = r'''#include <stdio.h>
#include <string.h>
#include "Task.h"
#include "Nav.h"

/*==========================================================================
 * 说明:
 *   1) 占位数据都在 Task.h 顶部, 改那里
 *   2) Task_OnStop() 里是空的骨架, 你按注释写流程
 *   3) 下面"s_"开头的是内部积木, 对外用 Task_xxx()
 *
 * 为什么每个站都要 Task_LearnRings():
 *   A/Yaw 的位置是"相对车身"的, 而车每次停的位置都不一样,
 *   所以每个站放料之前都要用视觉重新对准 1/2/3 号圆并记录一次。
 *==========================================================================*/

/*==========================================================================
 * 一、底层封装(带 TASK_ENABLE_ARM_ACTIONS 开关)
 *==========================================================================*/
static ArmErr s_move(uint32_t a, uint32_t b, float yaw, uint16_t t)
{
#if TASK_ENABLE_ARM_ACTIONS
    return Arm_MoveTo(a, b, yaw, t);
#else
    printf("#   dry: move A=%lu B=%lu Yaw=%.0f\r\n",
           (unsigned long)a, (unsigned long)b, (double)yaw);
    HAL_Delay(30); (void)t;
    return ARM_OK;
#endif
}

static void s_grip(uint8_t level)
{
#if TASK_ENABLE_ARM_ACTIONS
    (void)Arm_Grip(level, T_GRIP_MS);
#else
    printf("#   dry: grip %u\r\n", level); HAL_Delay(20);
#endif
}

static uint8_t s_vsel(uint8_t color)
{
#if TASK_ENABLE_ARM_ACTIONS
    return Arm_VisionSelect(color);
#else
    printf("#   dry: vision color %u\r\n", color); HAL_Delay(20); return 1;
#endif
}

static Came s_track(void)
{
#if TASK_ENABLE_ARM_ACTIONS
    return Arm_TrackUntilStable(CAM_STABLE_MS, CAM_TRACK_TO_MS);
#else
    printf("#   dry: track stable\r\n"); HAL_Delay(20); return CAME_OK;
#endif
}

static void s_track_stop(void)
{
#if TASK_ENABLE_ARM_ACTIONS
    Arm_TrackStop();
#endif
}

static ArmErr s_ring_align(uint8_t ring)
{
#if TASK_ENABLE_ARM_ACTIONS
    return Arm_RingAlign(ring, T_RING_MS);
#else
    printf("#   dry: ring align %u\r\n", ring); HAL_Delay(20); return ARM_OK;
#endif
}

static ArmErr s_ring_place(uint8_t ring)
{
#if TASK_ENABLE_ARM_ACTIONS
    return Arm_RingPlace(ring, T_RING_MS);
#else
    printf("#   dry: ring place %u\r\n", ring); HAL_Delay(20); return ARM_OK;
#endif
}

static ArmErr s_ring_pick(uint8_t ring)
{
#if TASK_ENABLE_ARM_ACTIONS
    return Arm_RingPick(ring, T_RING_MS);
#else
    printf("#   dry: ring pick %u\r\n", ring); HAL_Delay(20); return ARM_OK;
#endif
}

static void s_flow_chk(const char *what, ArmErr e)
{
    if (e == ARM_OK || e == ARM_E_CLAMP) return;
    printf("#   !! %s 失败 err=%d (1超时 2钳位 3无应答 4未同步)\r\n", what, (int)e);
}

/*==========================================================================
 * 二、对外积木
 *==========================================================================*/
void Task_Home(void)
{
    s_flow_chk("home", s_move(POS_HOME_A, POS_HOME_B, POS_HOME_YAW, T_MOVE_MS));
}

void Task_Grip(uint8_t level)
{
    s_grip(level);
}

/* 记录 1/2/3 号圆: 每站放料前都要调用一次 */
void Task_LearnRings(void)
{
    uint8_t r;
    printf("#   记录 1/2/3 号圆位姿\r\n");
    for (r = 1; r <= 3u; r++) s_flow_chk("ring align", s_ring_align(r));
}

/* 从车上取一件: 选色 -> 视觉对准 -> 去取料位 -> 夹紧 -> 抬起 */
void Task_TakeFromCar(uint8_t color)
{
    if (color >= 1u && color <= 6u)
    {
        s_vsel(color);
        if (s_track() != CAME_OK) printf("#   !! 视觉未稳定(color=%u)\r\n", color);
        s_track_stop();
    }
    s_flow_chk("move pick", s_move(POS_PICK_A, POS_PICK_B, POS_PICK_YAW, T_MOVE_MS));
    s_grip(ARM_GRIP_CLAMPED);
    s_flow_chk("lift", s_move(POS_LIFT_A, POS_LIFT_B, POS_LIFT_YAW, T_MOVE_MS));
}

/* 放到 ring 号圆: F103 去记录的位姿 + B 降到环面 + 开爪 + 抬回
   stack=1 时用叠放高度(先按 POS_STACK_B 下去, 再开爪) */
void Task_PutOnRing(uint8_t ring, uint8_t stack)
{
    if (stack)
    {
        /* 叠放: 先到环的水平位, 再降到叠放高度 */
        s_flow_chk("ring goto", s_ring_align(ring));   /* 重新对准, 保证水平位置对 */
        s_flow_chk("stack down", s_move(0, POS_STACK_B, 0.0f, T_MOVE_MS)); /* A 保持? 见注意 */
        s_grip(ARM_GRIP_OPEN);
        s_flow_chk("lift", s_move(POS_LIFT_A, POS_LIFT_B, POS_LIFT_YAW, T_MOVE_MS));
    }
    else
    {
        s_flow_chk("ring place", s_ring_place(ring));
    }
}

/* 从 ring 号圆取回一件 */
void Task_GetFromRing(uint8_t ring)
{
    s_flow_chk("ring pick", s_ring_pick(ring));
}

/* 手里有件, 放回车上物料盘 */
void Task_PutBackToCar(void)
{
    s_flow_chk("tray", s_move(POS_TRAY_A, POS_TRAY_B, POS_TRAY_YAW, T_MOVE_MS));
    s_grip(ARM_GRIP_OPEN);
}

/* ---- 可选: F103 固定位姿整段流程 ---- */
void Task_PickupAll(void)
{
#if TASK_ENABLE_ARM_ACTIONS
    s_flow_chk("AutoPickup", Arm_PickupAll(T_FLOW_MS));
#else
    printf("#   dry: AutoPickup\r\n"); HAL_Delay(20);
#endif
}

void Task_PlaceAll(void)
{
#if TASK_ENABLE_ARM_ACTIONS
    s_flow_chk("AutoPlace", Arm_PlaceAll(T_FLOW_MS));
#else
    printf("#   dry: AutoPlace\r\n"); HAL_Delay(20);
#endif
}

void Task_UnloadAll(void)
{
#if TASK_ENABLE_ARM_ACTIONS
    s_flow_chk("AutoUnload", Arm_UnloadAll(T_FLOW_MS));
#else
    printf("#   dry: AutoUnload\r\n"); HAL_Delay(20);
#endif
}

/*==========================================================================
 * 三、任务码(可选)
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
            if (s_code[i] < '0' || s_code[i] > '9') return;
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
 * 四、★★★ 你写流程的地方 ★★★
 *
 * 可用积木:
 *   Task_Home()                    回待机位
 *   Task_LearnRings()              记录 1/2/3 号圆(每站放料前必须调)
 *   Task_TakeFromCar(color)        从车上取一件(1红2黄3蓝4绿5黑6浅蓝)
 *   Task_PutOnRing(ring, stack)    放到 ring 号圆, stack=1 表示叠放
 *   Task_GetFromRing(ring)         从 ring 号圆取回
 *   Task_PutBackToCar()            放回车上物料盘
 *   Task_Grip(level)               0=夹紧 1=松开 2=大打开 3=让开摄像头
 *   Task_PickupAll/PlaceAll/UnloadAll   F103 的固定位姿整段流程(不用视觉)
 *   Arm_MoveTo(a,b,yaw,ms)         想自己动轴时直接用
 *==========================================================================*/
void Task_OnStop(uint8_t n)
{
    switch (n)
    {
    /* ---- 1 启停区: 出发 ---- */
    case 1:
        break;

    /* ---- 2 扫码点: 码由 K230d -> F103 自己处理 ---- */
    case 2:
        break;

    /* ---- 3 夹取区 第1批 ----
       示例(取消注释即可用):
         Task_TakeFromCar(Task_Color(1,0));  Task_PutBackToCar();
         Task_TakeFromCar(Task_Color(1,1));  Task_PutBackToCar();
         Task_TakeFromCar(Task_Color(1,2));  Task_PutBackToCar();
       或者直接:  Task_PickupAll();                                        */
    case 3:
        /* TODO: 在这里写 */
        break;

    /* ---- 4 粗加工 第1批 ----
       建议流程:
         Task_LearnRings();                       // 记录 1/2/3 号圆
         for (i=0;i<3;i++) {
             Task_TakeFromCar(Task_Color(1,i));   // 从车上取第 i 件
             Task_PutOnRing(Task_Ring(1,i), 0);   // 放到任务码指定的环
         }
         for (i=0;i<3;i++) Task_GetFromRing(Task_Ring(1,i));   // 依次取回
         // 取回后如果要放回车上: Task_PutBackToCar();                         */
    case 4:
        /* TODO: 在这里写 */
        break;

    /* ---- 5 暂存区 第1批: 放 3 件, 不取回 ---- */
    case 5:
        /* TODO: 在这里写 */
        break;

    /* ---- 6 夹取区 第2批 ---- */
    case 6:
        /* TODO: 在这里写 */
        break;

    /* ---- 7 粗加工 第2批: 放 + 取回 ---- */
    case 7:
        /* TODO: 在这里写 */
        break;

    /* ---- 8 暂存区 第2批: 叠放 ---- */
    case 8:
        /* TODO: 在这里写(叠放用 Task_PutOnRing(ring, 1)) */
        break;

    /* ---- 9 回启停区: 收臂 ---- */
    case 9:
        /* TODO: 例如 Task_Home(); */
        break;

    default:
        break;
    }
}

/*==========================================================================
 * 五、调度(不用改)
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

for path, body in ((os.path.join(INC, 'Task.h'), TASK_H), (os.path.join(SRC, 'Task.c'), TASK_C)):
    txt = body.replace('\r\n', '\n').replace('\n', '\r\n')
    open(path, 'wb').write(txt.encode('gbk'))
    print('%s written' % os.path.basename(path))
