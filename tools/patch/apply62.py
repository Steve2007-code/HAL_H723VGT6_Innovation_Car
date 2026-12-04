# -*- coding: utf-8 -*-
"""apply62: 重写 Task.h / Task.c
   - 位姿宏(占位值, 你之后改)
   - 任务码解析 542+321+425+213 -> 4 组
   - 9 个任务点的流程
   - TASK_ENABLE_ARM_ACTIONS 安全开关: 0=只打印(dry run), 1=真动作
"""
import os

SRC = os.path.join('HAL_H723VGT6_Innovation_Car', 'MDK-ARM', 'USER', 'src')
INC = os.path.join('HAL_H723VGT6_Innovation_Car', 'MDK-ARM', 'USER', 'inc')

TASK_H = r'''#ifndef __TASK_H__
#define __TASK_H__

#include "main.h"

/*==========================================================================
 * 到站任务层 (H723 侧写流程)
 *
 * 工作方式:
 *   Nav 车到任务点 -> Task_Poll() 在主循环里消费事件:
 *       暂停路线 -> Nav_TaskBusy(1) -> Task_OnStop(n) -> 放行 -> 下一段
 *
 * n = 第几个任务点(1..9), 与路线任务表顺序一致, 不受 A* 绕行点影响:
 *   1 (2250,150) 启停区出发
 *   2 (2075,1225) 扫码点
 *   3 (1200,2050) 夹取区 第1批
 *   4 (350,1225) 粗加工区 第1批
 *   5 (1200,400) 暂存区 第1批
 *   6 (1200,2050) 夹取区 第2批
 *   7 (350,1225) 粗加工区 第2批
 *   8 (1200,400) 暂存区 第2批(叠放)
 *   9 (2250,150) 回启停区
 *==========================================================================*/

/* 安全开关: 0 = 只打印"本来要做什么"(dry run, 不动机械臂)
              1 = 真的发指令 */
#define TASK_ENABLE_ARM_ACTIONS   0

/* 任务码: 4 组 x 3 位, 例 "542+321+425+213"
 *   第1组 = 第1批颜色顺序, 第2组 = 第1批环号
 *   第3组 = 第2批颜色顺序, 第4组 = 第2批环号
 *   颜色码: 1红 2黄 3蓝 4绿 5黑 6浅蓝
 * 来源: 小车侧面 K230d 读码后送到 F103; 现在先用 <<W 542+321+425+213>> 手动设 */
#define TASK_CODE_LEN    15

void Task_Init(void);
void Task_Poll(void);                       /* 主循环调用 */

void Task_SetMissionCode(const char *s);    /* "542+321+425+213" */
const char *Task_GetMissionCode(void);
uint8_t Task_MissionOK(void);               /* 1 = 4 组都已解析 */
uint8_t Task_Color(uint8_t batch, uint8_t i);   /* batch=1/2, i=0..2 -> 1..6 */
uint8_t Task_Ring (uint8_t batch, uint8_t i);   /* 1..3 */
uint8_t Task_RingOfColor(uint8_t color);        /* 第1批里该颜色放的环号, 0=没有 */

void Task_OnStop(uint8_t n);                /* ★ 你写的地方 */

#endif
'''

TASK_C = r'''#include <stdio.h>
#include <string.h>
#include "Task.h"
#include "Nav.h"
#include "Arm.h"

/*==========================================================================
 * 一、位姿表  (A 轴 0~6500 步, B 轴 0~20000 步, Yaw -130~130 度)
 *      ★ 这里的数字是占位值, 你实测后改这一处就行
 *==========================================================================*/
typedef struct
{
    const char *name;
    uint32_t    a;
    uint32_t    b;
    float       yaw;
} ArmPose_t;

/* 待机位(已确认): A=2500 B=20000 Yaw=-115 */
static const ArmPose_t POSE_HOME   = { "待机",   2500, 20000, -115.0f };
/* 车上取料位(占位) */
static const ArmPose_t POSE_PICK   = { "车上取料", 1200,  3000,    0.0f };
/* 抬起位(占位) */
static const ArmPose_t POSE_LIFT   = { "抬起",   1800, 12000,    0.0f };
/* 物料盘(占位) */
static const ArmPose_t POSE_TRAY   = { "物料盘", 1000,  6000,   90.0f };
/* 放到环面(已确认 B=0) */
static const ArmPose_t POSE_RING   = { "环面",   1500,     0,    0.0f };
/* 叠放(占位, 等实测; 叠在第一层上) */
#define POSE_STACK_B        17000u

#define POSE_MOVE(p, t)  Arm_MoveTo((p)->a, (p)->b, (p)->yaw, (t))

/* 机械臂动作的超时(ms) */
#define T_MOVE_MS   6000u
#define T_GRIP_MS    700u
#define T_RING_MS  20000u

/*==========================================================================
 * 二、安全封装: TASK_ENABLE_ARM_ACTIONS=0 时只打印不动作
 *==========================================================================*/
static ArmErr s_move(const ArmPose_t *p, uint16_t t)
{
#if TASK_ENABLE_ARM_ACTIONS
    return POSE_MOVE(p, t);
#else
    printf("#   dry: move %s  A=%lu B=%lu Yaw=%.0f\r\n",
           p->name, (unsigned long)p->a, (unsigned long)p->b, (double)p->yaw);
    HAL_Delay(30);
    (void)t;
    return ARM_OK;
#endif
}

static ArmErr s_move_to(uint32_t a, uint32_t b, float yaw, uint16_t t)
{
#if TASK_ENABLE_ARM_ACTIONS
    return Arm_MoveTo(a, b, yaw, t);
#else
    printf("#   dry: move A=%lu B=%lu Yaw=%.0f\r\n",
           (unsigned long)a, (unsigned long)b, (double)yaw);
    HAL_Delay(30);
    (void)t;
    return ARM_OK;
#endif
}

static ArmErr s_grip(uint8_t level)
{
#if TASK_ENABLE_ARM_ACTIONS
    return Arm_Grip(level, T_GRIP_MS);
#else
    printf("#   dry: gripper level %u\r\n", level);
    HAL_Delay(20);
    return ARM_OK;
#endif
}

static uint8_t s_vsel(uint8_t color)
{
#if TASK_ENABLE_ARM_ACTIONS
    return Arm_VisionSelect(color);
#else
    printf("#   dry: vision select color %u\r\n", color);
    HAL_Delay(20);
    (void)color;
    return 1;
#endif
}

static Came s_track_stable(uint16_t stable_ms, uint16_t timeout_ms)
{
#if TASK_ENABLE_ARM_ACTIONS
    return Arm_TrackUntilStable(stable_ms, timeout_ms);
#else
    printf("#   dry: track until stable(%u/%u)\r\n", stable_ms, timeout_ms);
    HAL_Delay(20);
    return CAME_OK;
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
    printf("#   dry: ring align %u\r\n", ring);
    HAL_Delay(20);
    (void)ring;
    return ARM_OK;
#endif
}

static ArmErr s_ring_place(uint8_t ring, uint32_t b_height)
{
#if TASK_ENABLE_ARM_ACTIONS
    ArmErr e = Arm_RingPlace(ring, T_RING_MS);    /* F103: 去位姿后 B 降到 0 放料 */
    (void)b_height;
    return e;
#else
    printf("#   dry: ring place %u (B down to %lu)\r\n", ring, (unsigned long)b_height);
    HAL_Delay(20);
    return ARM_OK;
#endif
}

static ArmErr s_ring_pick(uint8_t ring)
{
#if TASK_ENABLE_ARM_ACTIONS
    return Arm_RingPick(ring, T_RING_MS);
#else
    printf("#   dry: ring pick %u\r\n", ring);
    HAL_Delay(20);
    (void)ring;
    return ARM_OK;
#endif
}

/*==========================================================================
 * 三、任务码
 *==========================================================================*/
static char    s_code[TASK_CODE_LEN + 1] = "";
static uint8_t s_g[4][3];          /* s_g[组][位] */
static uint8_t s_ok = 0;

void Task_SetMissionCode(const char *s)
{
    uint8_t i, k, grp = 0;

    if (s == NULL) return;
    while (*s == ' ') s++;
    strncpy(s_code, s, TASK_CODE_LEN);
    s_code[TASK_CODE_LEN] = 0;

    for (i = 0; i < TASK_CODE_LEN; i++)
        if (s_code[i] == '\r' || s_code[i] == '\n') s_code[i] = 0;

    s_ok = 0;
    for (k = 0; k < 4; k++)
        for (i = 0; i < 3; i++) s_g[k][i] = 0;

    /* 解析: 12 位数字 + 3 个分隔符 */
    i = 0;
    while (s_code[i] && grp < 4)
    {
        uint8_t j;
        for (j = 0; j < 3; j++)
        {
            if (s_code[i] < '0' || s_code[i] > '9') return;
            s_g[grp][j] = (uint8_t)(s_code[i] - '0');
            i++;
        }
        grp++;
        if (grp < 4)
        {
            if (s_code[i] != '+' && s_code[i] != '/' && s_code[i] != ',' && s_code[i] != '-') return;
            i++;
        }
    }
    s_ok = (grp == 4) ? 1u : 0u;
    printf("# 任务码 = %s   解析%s\r\n", s_code, s_ok ? "OK" : "失败");
    if (s_ok)
        printf("#   批1 颜色 %u%u%u 环号 %u%u%u | 批2 颜色 %u%u%u 环号 %u%u%u\r\n",
               s_g[0][0], s_g[0][1], s_g[0][2], s_g[1][0], s_g[1][1], s_g[1][2],
               s_g[2][0], s_g[2][1], s_g[2][2], s_g[3][0], s_g[3][1], s_g[3][2]);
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

/* 第 1 批里该颜色放到了几号环(叠放时用) */
uint8_t Task_RingOfColor(uint8_t color)
{
    uint8_t i;
    for (i = 0; i < 3u; i++)
        if (s_g[0][i] == color) return s_g[1][i];
    return 0;
}

/*==========================================================================
 * 四、公共动作
 *==========================================================================*/
/* 把霍夫圆 1/2/3 的 A/Yaw 位姿都记录一遍(F103 内部保存) */
static void s_ring_learn_all(void)
{
    uint8_t r;
    printf("#   记录霍夫圆位姿 1..3\r\n");
    for (r = 1; r <= 3u; r++)
    {
        if (s_ring_align(r) != ARM_OK) printf("#   ring %u 记录失败\r\n", r);
    }
}

/* 从车上取一件(颜色 c) */
static void s_take_from_car(uint8_t c)
{
    s_vsel(c);                                   /* 选色 + 开 A/Yaw 跟随 */
    (void)s_track_stable(300u, 8000u);           /* 等视觉稳定 */
    s_track_stop();                              /* 锁定 */
    (void)s_move(&POSE_PICK, T_MOVE_MS);         /* 到车上取料位 */
    (void)s_grip(ARM_GRIP_CLAMPED);              /* 夹紧(50 度) */
    (void)s_move(&POSE_LIFT, T_MOVE_MS);         /* 抬起 */
}

/* 把手里这件放到 n 号环 */
static void s_put_on_ring(uint8_t ring)
{
    (void)s_ring_place(ring, POSE_RING.b);       /* B 降到环面 -> 开爪 -> 抬 */
}

/* 从 n 号环上取回一件, 放回车上 */
static void s_get_from_ring(uint8_t ring)
{
    (void)s_ring_pick(ring);                     /* 去位姿 -> 开爪下 -> 夹紧 -> 抬 */
    (void)s_move(&POSE_TRAY, T_MOVE_MS);         /* 回物料盘 */
    (void)s_grip(ARM_GRIP_OPEN);                 /* 松开(65 度) */
}

/* 第 batch 批: 夹取区抓 3 件上车 */
static void s_do_pickup(uint8_t batch)
{
    uint8_t i, c;
    for (i = 0; i < 3u; i++)
    {
        c = Task_Color(batch, i);
        printf("#   抓第%u批 第%u件 颜色=%u\r\n", batch, i + 1u, c);
        s_take_from_car(c);
        (void)s_move(&POSE_TRAY, T_MOVE_MS);     /* 放车上盘 */
        (void)s_grip(ARM_GRIP_OPEN);
    }
}

/* 第 batch 批: 放到粗加工区的环上, 再(可选)取回车上 */
static void s_do_rough(uint8_t batch)
{
    uint8_t i, c, r;
    for (i = 0; i < 3u; i++)
    {
        c = Task_Color(batch, i);
        r = Task_Ring(batch, i);
        printf("#   第%u批 第%u件 颜色=%u -> %u 号环\r\n", batch, i + 1u, c, r);
        s_take_from_car(c);
        s_put_on_ring(r);
    }
}

/* 第 batch 批从环上取回, 放回车上 */
static void s_do_retrieve(uint8_t batch)
{
    uint8_t i, r;
    for (i = 0; i < 3u; i++)
    {
        r = Task_Ring(batch, i);
        printf("#   取回 第%u批 第%u件 <- %u 号环\r\n", batch, i + 1u, r);
        s_get_from_ring(r);
    }
}

/*==========================================================================
 * 五、到站任务 ★ 你调流程就改这里
 *==========================================================================*/
void Task_OnStop(uint8_t n)
{
    switch (n)
    {
    /* ---- 1 启停区: 出发, 读码由 K230d -> F103 自己做, 这里不用动 ---- */
    case 1:
        printf("#   n=1 启停区出发\r\n");
        break;

    /* ---- 2 扫码点: 读任务码 ---- */
    case 2:
        if (!Task_MissionOK())
            printf("#   n=2 还没有任务码(用 <<W 542+321+425+213>> 手动设)\r\n");
        else
            printf("#   n=2 任务码 = %s\r\n", Task_GetMissionCode());
        break;

    /* ---- 3 夹取区 第1批: 按任务码顺序抓 3 件上车 ---- */
    case 3:
        s_do_pickup(1);
        break;

    /* ---- 4 粗加工 第1批: 记录圆位姿 -> 放 3 件 -> 取回车上 ---- */
    case 4:
        (void)s_move(&POSE_HOME, T_MOVE_MS);
        s_ring_learn_all();
        s_do_rough(1);
        s_do_retrieve(1);
        break;

    /* ---- 5 暂存区 第1批: 同上但不取回 ---- */
    case 5:
        s_do_rough(1);              /* 第1批暂存仍按第1批的环号 */
        break;

    /* ---- 6 夹取区 第2批 ---- */
    case 6:
        s_do_pickup(2);
        break;

    /* ---- 7 粗加工 第2批: 按第4组环号放, 再取回 ---- */
    case 7:
        s_do_rough(2);
        s_do_retrieve(2);
        break;

    /* ---- 8 暂存区 第2批: 叠放到第1批对应物料的环上, 不取回 ---- */
    case 8:
    {
        uint8_t i, c, r;
        for (i = 0; i < 3u; i++)
        {
            c = Task_Color(2, i);
            r = Task_Ring(1, i);            /* 叠在第1批第 i 件所在环 */
            printf("#   叠放 第2批第%u件 颜色=%u -> %u 号环(上层)\r\n", i + 1u, c, r);
            s_take_from_car(c);
            (void)s_move_to(1500u, POSE_STACK_B, 0.0f, T_MOVE_MS);   /* 叠放高度 */
            (void)s_grip(ARM_GRIP_OPEN);
        }
        break;
    }

    /* ---- 9 回启停区: 收臂 ---- */
    case 9:
        (void)s_grip(ARM_GRIP_OPEN);
        (void)s_move(&POSE_HOME, T_MOVE_MS);
        break;

    default:
        break;
    }
}

/*==========================================================================
 * 六、任务调度 (不用改)
 *==========================================================================*/
void Task_Init(void)
{
    s_g[0][0] = 0;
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

for name, body in ((os.path.join(INC, 'Task.h'), TASK_H), (os.path.join(SRC, 'Task.c'), TASK_C)):
    txt = body.replace('\r\n', '\n').replace('\n', '\r\n')
    open(name, 'wb').write(txt.encode('gbk'))
    print('%s written (%d bytes)' % (os.path.basename(name), len(txt)))
