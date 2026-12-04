# -*- coding: utf-8 -*-
"""apply59:
   1) 消除 Arm.c 的 4 个无害警告(A_MIN=0 与无符号比较)
   2) Nav.c: 加 暂停/放行、任务占用(抑制 why=8)、到站任务事件(带序号 n)
   3) 生成 Task.h / Task.c 骨架(用户在里面写每个任务点的动作)
   新文件一律转成 GBK + CRLF，与工程一致。
"""
import os

SRC = os.path.join('HAL_H723VGT6_Innovation_Car', 'MDK-ARM', 'USER', 'src')
INC = os.path.join('HAL_H723VGT6_Innovation_Car', 'MDK-ARM', 'USER', 'inc')


def load(p):
    raw = open(p, 'rb').read()
    return raw, b'\r\n' in raw


def save(p, text, crlf):
    if crlf:
        text = text.replace('\r\n', '\n').replace('\n', '\r\n')
    open(p, 'wb').write(text.encode('gbk'))


def rep(t, old, new, tag):
    if t.count(old) != 1:
        raise SystemExit('%s anchor=%d' % (tag, t.count(old)))
    return t.replace(old, new, 1)


# ---------------- 1) Arm.c 警告 ----------------
p = os.path.join(SRC, 'Arm.c')
raw, crlf = load(p)
t = raw.replace(b'\r\n', b'\n').decode('gbk')

# A_MIN / B_MIN 都是 0, 与 uint32_t 比较恒假 -> 直接去掉这两行
for _tag, _pat in (('a', '    if (a < ARM_A_MIN) { a = ARM_A_MIN; clamped = 1; }\n'),
                   ('b', '    if (b < ARM_B_MIN) { b = ARM_B_MIN; clamped = 1; }\n')):
    if t.count(_pat) == 2:
        t = t.replace(_pat, '')
    elif t.count(_pat) != 0:
        raise SystemExit('arm-%s anchor=%d' % (_tag, t.count(_pat)))
save(p, t, crlf)
print('Arm.c warnings cleaned')

# ---------------- 2) Nav.c ----------------
p = os.path.join(SRC, 'Nav.c')
raw, crlf = load(p)
t = raw.replace(b'\r\n', b'\n').decode('gbk')

# 2.1 新状态量
t = rep(t,
        'static uint8_t          s_done_task    = 0;',
        'static uint8_t          s_done_task    = 0;\n'
        'static volatile uint8_t s_task_evt_no  = 0;   /* 第几个任务点(1..9) */\n'
        'static uint8_t          s_task_no      = 0;\n'
        'static volatile uint8_t s_pause        = 0;   /* 1 = 到站后暂停推进 */\n'
        'static volatile uint8_t s_task_busy    = 0;   /* 1 = 任务执行中(抑制 why=8) */',
        'nav-1')

# 2.2 s_leg_close: 任务序号
t = rep(t,
        '    s_done_task = (s_wpi < s_wpn && s_wtask[s_wpi]) ? 1u : 0u;',
        '    s_done_task = (s_wpi < s_wpn && s_wtask[s_wpi]) ? 1u : 0u;\n'
        '    if (s_done_task && s_task_no < 255u) s_task_no++;',
        'nav-2')

t = rep(t,
        '        s_task_evt    = 1;\n        s_task_evt_wp = s_wpi;',
        '        s_task_evt    = 1;\n'
        '        s_task_evt_no = s_task_no;\n'
        '        s_task_evt_wp = s_wpi;',
        'nav-3')

# 2.3 s_leg_report: 只保留 leg 行里的 task=，事件交给 Task_Poll 消费
t = rep(t,
        '    /* 2026-12-03: 到达任务点的一次性事件(机械臂联动就挂在这句之后) */\n'
        '    if (s_task_evt)\n'
        '    {\n'
        '        s_task_evt = 0;\n'
        '        printf("# TASK wp=%d (%.0f,%.0f) arrived\\r\\n",\n'
        '               (int)s_task_evt_wp, s_task_evt_x, s_task_evt_y);\n'
        '    }',
        '    /* 到站任务事件不清除: 由 Task_Poll() 通过 Nav_TakeTaskEvent() 消费 */',
        'nav-4')

# 2.4 why=8 受任务占用抑制
t = rep(t,
        '        if ((uint32_t)(Tick - g_nav_main_beat) > NAV_MAIN_STALL_MS) bad = 8;',
        '        if (!s_task_busy && (uint32_t)(Tick - g_nav_main_beat) > NAV_MAIN_STALL_MS) bad = 8;',
        'nav-5')

# 2.5 暂停: 插在 s_is_task_now 计算之后
t = rep(t,
        '    s_is_task_now = 1;\n    if (rt_line) s_is_task_now = s_stop_at(s_wpi);\n\n    if (s_all_stop) s_is_task_now = 1;',
        '    s_is_task_now = 1;\n'
        '    if (rt_line) s_is_task_now = s_stop_at(s_wpi);\n'
        '    if (s_all_stop) s_is_task_now = 1;\n\n'
        '    /* 2026-12-03: 到站任务期间暂停推进(保持 RUN, 放行后从当前段继续) */\n'
        '    if (s_pause && g_nav_state == NAV_RUN)\n'
        '    {\n'
        '        Chassis_Hold();\n'
        '        return;\n'
        '    }',
        'nav-6')

# 2.6 对外接口
t = rep(t,
        'uint8_t Nav_DestIsTask(void) { return s_dest_stop() ? 1u : 0u; }',
        'uint8_t Nav_DestIsTask(void) { return s_dest_stop() ? 1u : 0u; }\n'
        '/* 2026-12-03: 到站任务联动接口 */\n'
        'void Nav_HoldPause(uint8_t on) { s_pause = on ? 1u : 0u; }\n'
        'void Nav_TaskBusy(uint8_t on)  { s_task_busy = on ? 1u : 0u; }\n'
        'uint8_t Nav_TakeTaskEvent(uint8_t *n, uint8_t *wp, float *x, float *y)\n'
        '{\n'
        '    if (!s_task_evt) return 0;\n'
        '    s_task_evt = 0;\n'
        '    if (n)  *n  = s_task_evt_no;\n'
        '    if (wp) *wp = s_task_evt_wp;\n'
        '    if (x)  *x  = s_task_evt_x;\n'
        '    if (y)  *y  = s_task_evt_y;\n'
        '    return 1;\n'
        '}',
        'nav-7')
save(p, t, crlf)
print('Nav.c patched')

# ---------------- 2.7 Nav.h ----------------
p = os.path.join(INC, 'Nav.h')
raw, crlf = load(p)
t = raw.replace(b'\r\n', b'\n').decode('gbk')
t = rep(t,
        'uint8_t Nav_DestIsTask(void);',
        'uint8_t Nav_DestIsTask(void);\n'
        '/* 2026-12-03: 到站任务联动 */\n'
        'void    Nav_HoldPause(uint8_t on);   /* 1=原地保持, 0=放行 */\n'
        'void    Nav_TaskBusy(uint8_t on);    /* 1=任务执行中(抑制 why=8) */\n'
        'uint8_t Nav_TakeTaskEvent(uint8_t *n, uint8_t *wp, float *x, float *y);',
        'navh-1')
save(p, t, crlf)
print('Nav.h patched')

# ---------------- 3) Task.h ----------------
TASK_H = '''#ifndef __TASK_H__
#define __TASK_H__

#include "main.h"

/*==========================================================================
 * 到站任务层
 *   Nav 在"任务点"到站时产生一个事件; Task_Poll() 在主循环里消费它:
 *     暂停路线 -> Task_OnStop(n) 里执行机械臂动作 -> 放行 -> 跑下一段
 *   n = 第几个任务点(1..9), 与路线任务表顺序一致, 不受 A* 绕行点影响
 *==========================================================================*/

/* 验证用: 暂时让车在每个任务点停这么久(填好动作后改成 0) */
#define TASK_HOLD_MS   800u

void Task_Init(void);
void Task_Poll(void);              /* 主循环里调用(放在 Nav_RoutePoll 之后) */

/* ★ 你写的地方: n = 1..9 第几个任务点 */
void Task_OnStop(uint8_t n);

#endif
'''
open(os.path.join(INC, 'Task.h'), 'wb').write(TASK_H.replace('\n', '\r\n').encode('gbk'))
print('Task.h written')

# ---------------- 4) Task.c ----------------
TASK_C = '''#include <stdio.h>
#include "Task.h"
#include "Nav.h"
#include "Arm.h"

/*==========================================================================
 * 到站任务: 车停稳 -> 这里执行机械臂动作 -> 返回后车自动继续
 *
 * 可用的动作函数(见 Arm.h):
 *   Arm_MoveTo(a, b, yaw_deg, timeout_ms)   A/B/Yaw 一次到位, 自带限位与到位判定
 *   Arm_MoveA / Arm_MoveB / Arm_MoveYaw     单轴
 *   Arm_Grip(ARM_GRIP_OPEN/CLOSE, ms)       夹爪
 *   Arm_Home(ms)                            回安全位 + 夹爪张开
 *   Arm_VisionSelect(1..6)                  选色并开启视觉跟随(0=停止)
 *   Arm_TrackUntilStable(300, 6000)         ★ 等视觉稳定, 返回 CAME_OK 才能夹
 *   Arm_TrackStop()                         锁定 A/Yaw
 *==========================================================================*/

void Task_Init(void)
{
}

/* 每个任务点要做的事 —— n = 1..9 */
void Task_OnStop(uint8_t n)
{
    switch (n)
    {
    case 1:   /* (2075,1225) 扫码点 */
        /* TODO */
        break;

    case 2:   /* (1200,2050) */
        /* TODO */
        break;

    case 3:   /* (1200,400) */
        /* TODO */
        break;

    case 4:   /* (350,1225) 暂存点(有 180 度调头) */
        /* TODO */
        break;

    case 5:   /* (1200,2050) */
        /* TODO */
        break;

    case 6:   /* (1200,400) */
        /* TODO */
        break;

    case 7:   /* (350,1225) */
        /* TODO */
        break;

    case 8:   /* (1200,400) */
        /* TODO */
        break;

    case 9:   /* (2250,150) 回启停区 */
        /* TODO */
        break;

    default:
        break;
    }
}

/* 视觉追踪 + 夹取 + 回盘 的参考写法(填好位姿后直接调用)
static void s_grab_demo(void)
{
    if (Arm_VisionSelect(1) == 0) return;          // 找红色
    if (Arm_TrackUntilStable(300, 6000) == CAME_OK)
    {
        Arm_TrackStop();                           // 锁定
        Arm_MoveTo(1200, 3000, 0.0f, 6000);        // 去抓取位
        Arm_Grip(ARM_GRIP_CLOSE, 600);             // 夹
        Arm_MoveTo(1800, 1200, 0.0f, 5000);        // 抬起
        Arm_MoveTo(1000, 6000, 90.0f, 8000);       // 回物料盘
        Arm_Grip(ARM_GRIP_OPEN, 600);              // 放
        Arm_Home(5000);
    }
}
*/

/* 主循环调用: 消费到站事件, 暂停/执行/放行 */
void Task_Poll(void)
{
    uint8_t n = 0, wp = 0;
    float   x = 0.0f, y = 0.0f;

    if (!Nav_TakeTaskEvent(&n, &wp, &x, &y)) return;

    printf("# TASK n=%u  wp=%u  (%.0f,%.0f)\\r\\n", n, wp, x, y);

    Nav_HoldPause(1);
    Nav_TaskBusy(1);

    Task_OnStop(n);

#if (TASK_HOLD_MS > 0)
    HAL_Delay(TASK_HOLD_MS);          /* 验证用: 暂时停这么久 */
#endif

    Nav_TaskBusy(0);
    Nav_HoldPause(0);
    printf("# TASK n=%u done -> resume\\r\\n", n);
}
'''
open(os.path.join(SRC, 'Task.c'), 'wb').write(TASK_C.replace('\n', '\r\n').encode('gbk'))
print('Task.c written')
print('apply59 done')
