# -*- coding: utf-8 -*-
"""apply101: 方案 A —— 到站后先等导航把车头转到"到点朝向", 再跑机械臂任务
   - Nav.c/h: 新增 Nav_DockBusy()
   - Task.c : Task_Poll 改成两阶段(不阻塞主循环, 避免 why=8)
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


# ---------- Nav.c: 加 Nav_DockBusy ----------
p = os.path.join(SRC, 'Nav.c')
raw, crlf = load(p)
t = raw.replace(b'\r\n', b'\n').decode('gbk')
if 'Nav_DockBusy' not in t:
    t = rep(t, 'void Nav_TaskBusy(uint8_t on)  { s_task_busy = on ? 1u : 0u; }',
            'void Nav_TaskBusy(uint8_t on)  { s_task_busy = on ? 1u : 0u; }\n'
            '/* 1 = \u5230\u70b9\u7cbe\u5bf9\u51c6(\u8f6c\u5230\u5230\u70b9\u671d\u5411)\u8fd8\u5728\u8fdb\u884c\u4e2d */\n'
            'uint8_t Nav_DockBusy(void)     { return s_dock_on ? 1u : 0u; }',
            'n1')
    save(p, t, crlf)
    print('Nav.c: Nav_DockBusy()')

# ---------- Nav.h ----------
p = os.path.join(INC, 'Nav.h')
raw, crlf = load(p)
t = raw.replace(b'\r\n', b'\n').decode('gbk')
if 'Nav_DockBusy' not in t:
    t = rep(t, 'void    Nav_TaskBusy(uint8_t on);',
            'void    Nav_TaskBusy(uint8_t on);\n'
            'uint8_t Nav_DockBusy(void);     /* 1 = 到点精对准(车头转向)进行中 */',
            'h1')
    save(p, t, crlf)
    print('Nav.h: 声明')

# ---------- Task.c: Task_Poll 两阶段 ----------
p = os.path.join(SRC, 'Task.c')
raw, crlf = load(p)
t = raw.replace(b'\r\n', b'\n').decode('gbk')

NEW = '''void Task_Poll(void)
{
    static uint8_t  s_pend = 0;          /* 待执行的任务点(等车头对准完) */
    static uint32_t s_pend_t0 = 0;
    uint8_t n = 0, wp = 0;
    float   x = 0.0f, y = 0.0f;

    /* ---- 阶段2: 有待执行任务, 等导航把车头转到"到点朝向"再跑 ---- */
    if (s_pend)
    {
        /* 车头还在转 且 没超时 -> 下个主循环再看(不阻塞, 否则 why=8) */
        if (Nav_DockBusy() && (uint32_t)(HAL_GetTick() - s_pend_t0) < 6000u) return;

        n = s_pend;
        s_pend = 0;
        printf("# TASK n=%u (车头已对准) -> 开始任务\\r\\n", n);

        Nav_HoldPause(1);
        Nav_TaskBusy(1);
        Task_OnStop(n);
        Nav_TaskBusy(0);
        Nav_HoldPause(0);
        printf("# TASK n=%u done -> resume\\r\\n", n);
        return;
    }

    /* ---- 阶段1: 收到到站事件, 先不跑任务, 让导航转车头 ---- */
    if (!Nav_TakeTaskEvent(&n, &wp, &x, &y)) return;

    n = s_station_no(x, y);
    if (n == 0u)
    {
        printf("# TASK wp=%u (%.0f,%.0f): 未匹配到任务点, 跳过\\r\\n", wp, x, y);
        return;
    }

    s_pend    = n;
    s_pend_t0 = HAL_GetTick();
    printf("# TASK n=%u  wp=%u  (%.0f,%.0f) -> 等车头对准\\r\\n", n, wp, x, y);
}'''

i = t.find('void Task_Poll(void)')
if i < 0:
    raise SystemExit('Task_Poll not found')
j = t.find('{', i)
depth = 0
k = j
while k < len(t):
    if t[k] == '{':
        depth += 1
    elif t[k] == '}':
        depth -= 1
        if depth == 0:
            break
    k += 1
t = t[:i] + NEW + t[k + 1:]
save(p, t, crlf)
print('Task.c: Task_Poll 两阶段(等车头对准)')
