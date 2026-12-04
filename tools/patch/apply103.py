# -*- coding: utf-8 -*-
"""apply103: 方案A —— 到站后先让 Nav 转到"到点朝向", 转完才发任务事件
   Nav.c: 新增延迟事件(s_evt_wait) + Nav_TaskEventTick()
   Nav.h: 声明
   Task.c: Task_Poll 顶部调用 Nav_TaskEventTick()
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


# ---------------- Nav.c ----------------
p = os.path.join(SRC, 'Nav.c')
raw, crlf = load(p)
t = raw.replace(b'\r\n', b'\n').decode('gbk')

# 1) 新增延迟事件变量
if 's_evt_wait' not in t:
    t = rep(t, 'static volatile uint8_t s_task_evt_no  = 0;',
            '/* 方案A: 到站后先等车头转到"到点朝向", 转完才发任务事件 */\n'
            'static uint8_t  s_evt_wait    = 0;\n'
            'static uint8_t  s_evt_wait_no = 0;\n'
            'static uint8_t  s_evt_wait_wp = 0;\n'
            'static float    s_evt_wait_x  = 0.0f;\n'
            'static float    s_evt_wait_y  = 0.0f;\n'
            'static volatile uint8_t s_task_evt_no  = 0;',
            'n1')

# 2) s_leg_done 里: 有 dock 就先挂起
OLD = ('    if (s_done_task && !s_task_evt)\n'
       '    {\n'
       '        s_task_evt    = 1;\n'
       '        s_task_evt_no = s_task_no;\n'
       '        s_task_evt_wp = s_wpi;\n'
       '        s_task_evt_x  = s_wpx[s_wpi];\n'
       '        s_task_evt_y  = s_wpy[s_wpi];\n'
       '    }')
NEW = ('    if (s_done_task && !s_task_evt && !s_evt_wait)\n'
       '    {\n'
       '        if (s_dock_on)      /* 还要转车头 -> 先挂起, 等 Nav_TaskEventTick 再发 */\n'
       '        {\n'
       '            s_evt_wait    = 1;\n'
       '            s_evt_wait_no = s_task_no;\n'
       '            s_evt_wait_wp = s_wpi;\n'
       '            s_evt_wait_x  = s_wpx[s_wpi];\n'
       '            s_evt_wait_y  = s_wpy[s_wpi];\n'
       '        }\n'
       '        else\n'
       '        {\n'
       '            s_task_evt    = 1;\n'
       '            s_task_evt_no = s_task_no;\n'
       '            s_task_evt_wp = s_wpi;\n'
       '            s_task_evt_x  = s_wpx[s_wpi];\n'
       '            s_task_evt_y  = s_wpy[s_wpi];\n'
       '        }\n'
       '    }')
t = rep(t, OLD, NEW, 'n2')

# 3) 新增 Nav_TaskEventTick
if 'Nav_TaskEventTick' not in t:
    t = rep(t, '/* 1 = \u5230\u70b9\u7cbe\u5bf9\u51c6(\u8f6c\u5230\u5230\u70b9\u671d\u5411)\u8fd8\u5728\u8fdb\u884c\u4e2d */',
            '/* \u6bcf\u4e2a\u4e3b\u5faa\u73af\u8c03\u7528: \u8f66\u5934\u5bf9\u51c6\u5b8c\u6210\u540e\u624d\u628a\u6302\u8d77\u7684\u4efb\u52a1\u4e8b\u4ef6\u53d1\u51fa\u53bb */\n'
            'void Nav_TaskEventTick(void)\n'
            '{\n'
            '    if (!s_evt_wait) return;\n'
            '    if (s_dock_on)   return;          /* \u8fd8\u5728\u8f6c, \u7b49\u4e0b\u4e00\u6b21 */\n'
            '    if (s_task_evt)  return;\n'
            '    s_evt_wait    = 0;\n'
            '    s_task_evt    = 1;\n'
            '    s_task_evt_no = s_evt_wait_no;\n'
            '    s_task_evt_wp = s_evt_wait_wp;\n'
            '    s_task_evt_x  = s_evt_wait_x;\n'
            '    s_task_evt_y  = s_evt_wait_y;\n'
            '}\n'
            '\n'
            '/* 1 = \u5230\u70b9\u7cbe\u5bf9\u51c6(\u8f6c\u5230\u5230\u70b9\u671d\u5411)\u8fd8\u5728\u8fdb\u884c\u4e2d */',
            'n3')
save(p, t, crlf)
print('Nav.c: 延迟任务事件')

# ---------------- Nav.h ----------------
p = os.path.join(INC, 'Nav.h')
raw, crlf = load(p)
t = raw.replace(b'\r\n', b'\n').decode('gbk')
if 'Nav_TaskEventTick' not in t:
    t = rep(t, 'uint8_t Nav_DockBusy(void);',
            'uint8_t Nav_DockBusy(void);\n'
            'void    Nav_TaskEventTick(void);   /* 主循环调用: 车头对准完才发任务事件 */',
            'h1')
    save(p, t, crlf)
    print('Nav.h: 声明')

# ---------------- Task.c ----------------
p = os.path.join(SRC, 'Task.c')
raw, crlf = load(p)
t = raw.replace(b'\r\n', b'\n').decode('gbk')
if 'Nav_TaskEventTick' not in t:
    t = rep(t, '    if (!Nav_TakeTaskEvent(&n, &wp, &x, &y)) return;',
            '    Nav_TaskEventTick();      /* 车头对准完成后才把到站事件放出来 */\n\n'
            '    if (!Nav_TakeTaskEvent(&n, &wp, &x, &y)) return;',
            'c1')
    save(p, t, crlf)
    print('Task.c: 调用 Nav_TaskEventTick')
