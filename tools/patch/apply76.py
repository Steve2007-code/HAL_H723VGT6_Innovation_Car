# -*- coding: utf-8 -*-
"""apply76: 新增 <<R StopN>> —— 不启动车, 只执行第 N 号任务点的动作
   Task_RunStation(n): 与正常到站完全相同的执行体(暂停/抑制看门狗/跑任务/放行)
   Debug.c: case 'R' 里识别 "StopN"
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


# ---------------- Task.h ----------------
p = os.path.join(INC, 'Task.h')
raw, crlf = load(p)
t = raw.replace(b'\r\n', b'\n').decode('gbk')
if 'Task_RunStation' not in t:
    t = rep(t, 'void Task_OnStop(uint8_t n);',
            'void Task_OnStop(uint8_t n);\n'
            'void Task_RunStation(uint8_t n);   /* <<R StopN>>: 车不动, 只跑该站任务 */',
            'h1')
save(p, t, crlf)
print('Task.h ok')

# ---------------- Task.c ----------------
p = os.path.join(SRC, 'Task.c')
raw, crlf = load(p)
t = raw.replace(b'\r\n', b'\n').decode('gbk')

# Task_Poll 改为调用 Task_RunStation
OLD_POLL = ('    printf("# TASK n=%u  wp=%u  (%.0f,%.0f)\\r\\n", n, wp, x, y);\n'
            '\n'
            '    Nav_HoldPause(1);\n'
            '    Nav_TaskBusy(1);\n'
            '\n'
            '    Task_OnStop(n);\n'
            '\n'
            '    Nav_TaskBusy(0);\n'
            '    Nav_HoldPause(0);\n'
            '    printf("# TASK n=%u done -> resume\\r\\n", n);\n')
NEW_POLL = ('    printf("# TASK n=%u  wp=%u  (%.0f,%.0f)\\r\\n", n, wp, x, y);\n'
            '\n'
            '    Task_RunStation(n);\n'
            '    printf("# TASK n=%u done -> resume\\r\\n", n);\n')
if t.count(OLD_POLL) == 1:
    t = t.replace(OLD_POLL, NEW_POLL, 1)
else:
    print('  (Task_Poll 结构与预期不同, 跳过替换)')

if 'void Task_RunStation' not in t:
    IMPL = (
        '/* 只执行第 n 号任务点的动作, 不启动/不推进路线(远程调试、抱车测试用)\n'
        '   与正常到站完全相同: 暂停路线 + 抑制主循环停顿看门狗 + 跑任务 + 放行 */\n'
        'void Task_RunStation(uint8_t n)\n'
        '{\n'
        '    if (n < 1u || n > 9u)\n'
        '    {\n'
        '        printf("# usage: <<R Stop1>> .. <<R Stop9>>\\r\\n");\n'
        '        return;\n'
        '    }\n'
        '    printf("# TASK n=%u (manual, car held)\\r\\n", n);\n'
        '    Nav_HoldPause(1);\n'
        '    Nav_TaskBusy(1);\n'
        '    Task_OnStop(n);\n'
        '    Nav_TaskBusy(0);\n'
        '    Nav_HoldPause(0);\n'
        '}\n'
        '\n'
    )
    i = t.find('void Task_Poll(void)')
    if i < 0:
        raise SystemExit('Task_Poll not found')
    t = t[:i] + IMPL + t[i:]
save(p, t, crlf)
print('Task.c: Task_RunStation')

# ---------------- Debug.c ----------------
p = os.path.join(SRC, 'Debug.c')
raw, crlf = load(p)
t = raw.replace(b'\r\n', b'\n').decode('gbk')

OLD = ('        int on = s_atoi(&p);\n'
       '        Nav_RouteStart((uint8_t)(on > 0 ? on : 0));   /* 1/2 选路线, 0 停 */\n'
       '        /* 2026-12-04: 发车后机械臂切到行驶避让位 A=4000 */\n'
       '        if (on > 0 && Nav_RouteBusy()) Task_Home();')
NEW = ('        char *q = p;\n'
       '        while (*q == \' \') q++;\n'
       '        /* <<R StopN>> : 不启动车, 只执行第 N 号任务点(远程调试/抱车测试) */\n'
       '        if ((q[0] == \'S\' || q[0] == \'s\') && (q[1] == \'t\' || q[1] == \'T\') &&\n'
       '            (q[2] == \'o\' || q[2] == \'O\') && (q[3] == \'p\' || q[3] == \'P\'))\n'
       '        {\n'
       '            char *r = q + 4;\n'
       '            int  sn = s_atoi(&r);\n'
       '            Task_RunStation((uint8_t)(sn > 0 ? sn : 0));\n'
       '            break;\n'
       '        }\n'
       '        {\n'
       '            int on = s_atoi(&p);\n'
       '            Nav_RouteStart((uint8_t)(on > 0 ? on : 0));   /* 1/2 选路线, 0 停 */\n'
       '            /* 发车后机械臂切到行驶避让位 A=4000 */\n'
       '            if (on > 0 && Nav_RouteBusy()) Task_Home();\n'
       '        }')
if OLD in t:
    t = t.replace(OLD, NEW, 1)
else:
    raise SystemExit('Debug.c R 段锚点不匹配, 请手工加')
save(p, t, crlf)
print('Debug.c: <<R StopN>>')
