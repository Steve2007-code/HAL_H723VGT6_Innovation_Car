# -*- coding: utf-8 -*-
"""apply82:
   1) 新增 POS_SCAN_YAW = +90, 记录圆/按颜色对准前先转到 +90 (相机朝向识别区)
   2) s_flow 启动等待窗口 1.5s -> 3s (F103 80ms 周期帧, 留足余量)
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


# ---- Task.h: 加 POS_SCAN_YAW ----
p = os.path.join(INC, 'Task.h')
raw, crlf = load(p)
t = raw.replace(b'\r\n', b'\n').decode('gbk')
if 'POS_SCAN_YAW' not in t:
    t = rep(t, '#define POS_HOME_YAW   (-115.0f)',
            '#define POS_HOME_YAW   (-115.0f)\n'
            '#define POS_SCAN_YAW     90.0f          /* 视觉识别姿态: yaw +90, 相机朝向圆/物料区 */',
            'h1')
    save(p, t, crlf)
    print('Task.h: POS_SCAN_YAW')

# ---- Task.c: 记录圆 / 按色对准 都先转 +90 ----
p = os.path.join(SRC, 'Task.c')
raw, crlf = load(p)
t = raw.replace(b'\r\n', b'\n').decode('gbk')

# Task_LearnRings 里的 s_safe
t = rep(t,
        '    s_safe(POS_HOME_YAW);                  /* 先 A4000/B20000/Y-115 */',
        '    s_safe(POS_SCAN_YAW);                  /* 先 A4000/B20000/Y+90 (相机朝向识别区) */',
        't1')

# Task_StackOnColor 里的 s_safe
t = rep(t,
        '    s_safe(POS_HOME_YAW);                  /* 先回 A4000/B20000 再开视觉 */',
        '    s_safe(POS_SCAN_YAW);                  /* 先 A4000/B20000/Y+90 再开视觉 */',
        't2')
save(p, t, crlf)
print('Task.c: 识别前转 +90')

# ---- Arm.c: s_flow 启动窗口 1.5s -> 3s ----
p = os.path.join(SRC, 'Arm.c')
raw, crlf = load(p)
t = raw.replace(b'\r\n', b'\n').decode('gbk')
old = '        if (!seen && (uint32_t)(HAL_GetTick() - t0) > 1500u) return ARM_E_NOACK;'
new = '        if (!seen && (uint32_t)(HAL_GetTick() - t0) > 3000u) return ARM_E_NOACK;'
if t.count(old) == 1:
    t = t.replace(old, new, 1)
    save(p, t, crlf)
    print('Arm.c: 启动窗口 -> 3s')
else:
    print('Arm.c: 启动窗口锚点=%d (跳过)' % t.count(old))
