# -*- coding: utf-8 -*-
"""apply98: 发车瞬间切避让位改成"只发指令不等待", 避免阻塞主循环(why=8)
   - Task.c: 新增 Task_TravelAsync()
   - Debug.c: <<R ...>> 里 Task_Home() -> Task_TravelAsync()
"""
import os

INC = os.path.join('HAL_H723VGT6_Innovation_Car', 'MDK-ARM', 'USER', 'inc')
SRC = os.path.join('HAL_H723VGT6_Innovation_Car', 'MDK-ARM', 'USER', 'src')


def load(p):
    raw = open(p, 'rb').read()
    return raw, b'\r\n' in raw


def save(p, t, crlf):
    if crlf:
        t = t.replace('\r\n', '\n').replace('\n', '\r\n')
    open(p, 'wb').write(t.encode('gbk'))


def rep(t, a, b, tag):
    if t.count(a) != 1:
        raise SystemExit('%s anchor=%d' % (tag, t.count(a)))
    return t.replace(a, b, 1)


# ---- Task.h ----
p = os.path.join(INC, 'Task.h')
raw, crlf = load(p)
t = raw.replace(b'\r\n', b'\n').decode('gbk')
if 'Task_TravelAsync' not in t:
    t = rep(t, 'void    Task_Retract(void);',
            'void    Task_Retract(void);\n'
            'void    Task_TravelAsync(void);    /* 发车时切避让位: 只发指令不等待(不阻塞主循环) */',
            'h1')
    save(p, t, crlf)
    print('Task.h: 声明')

# ---- Task.c ----
p = os.path.join(SRC, 'Task.c')
raw, crlf = load(p)
t = raw.replace(b'\r\n', b'\n').decode('gbk')
if 'Task_TravelAsync' not in t:
    if '#include "Link.h"' not in t:
        t = rep(t, '#include "Arm.h"', '#include "Arm.h"\n#include "Link.h"', 'c1')
    IMPL = (
        '/* 发车瞬间把臂切到行驶避让位: 只下发指令, 立刻返回\n'
        '   (不能用 Arm_MoveTo: 它会等 yaw 转到位, 阻塞主循环 -> why=8) */\n'
        'void Task_TravelAsync(void)\n'
        '{\n'
        '#if TASK_ENABLE_ARM_ACTIONS\n'
        '    Link_SendM(3, -2007, 1800, 3);   /* yaw -115 deg */\n'
        '    Link_SendM(2, 20000, 0, 3);      /* B 20000 */\n'
        '    Link_SendM(1, 4000, 0, 3);       /* A 4000 */\n'
        '#endif\n'
        '}\n'
        '\n'
    )
    i = t.find('void Task_Poll(void)')
    if i < 0:
        raise SystemExit('Task_Poll not found')
    t = t[:i] + IMPL + t[i:]
    save(p, t, crlf)
    print('Task.c: Task_TravelAsync')

# ---- Debug.c ----
p = os.path.join(SRC, 'Debug.c')
raw, crlf = load(p)
t = raw.replace(b'\r\n', b'\n').decode('gbk')
if 'Task_TravelAsync' not in t:
    t = rep(t, 'if (on > 0 && Nav_RouteBusy()) Task_Home();',
            'if (on > 0 && Nav_RouteBusy()) Task_TravelAsync();', 'd1')
    save(p, t, crlf)
    print('Debug.c: 发车用 Task_TravelAsync')
