# -*- coding: utf-8 -*-
"""apply84:
   1) A/B 速度提到和 AutoPickup 一样: A 3000->12000, B 3000->24000 (上限也放到 24000)
   2) Task_LearnRings: 每个圆 B 降到 9000 识别, 识别完升回 20000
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


# ---------- Arm.h ----------
p = os.path.join(INC, 'Arm.h')
raw, crlf = load(p)
t = raw.replace(b'\r\n', b'\n').decode('gbk')
t = rep(t,
        '#define ARM_PPS_DEF          3000',
        '#define ARM_PPS_DEF          12000      /* 兼容旧名: A 轴默认 */\n'
        '#define ARM_A_PPS_DEF        12000      /* A 轴默认 pps (与 AutoPickup 一致) */\n'
        '#define ARM_B_PPS_DEF        24000      /* B 轴默认 pps (与 AutoPickup 一致) */',
        'h1')
t = rep(t, '#define ARM_PPS_MAX          12000', '#define ARM_PPS_MAX          24000', 'h2')
save(p, t, crlf)
print('Arm.h: A/B 默认速度')

# ---------- Arm.c ----------
p = os.path.join(SRC, 'Arm.c')
raw, crlf = load(p)
t = raw.replace(b'\r\n', b'\n').decode('gbk')
lines = t.split('\n')
for i, l in enumerate(lines):
    if 'if (pps == 0u || pps > ARM_PPS_MAX) pps = ARM_PPS_DEF;' in l:
        # 第 1 次出现是 MoveA(99 行附近), 第 2 次是 MoveB
        if 'ARM_A_PPS' not in t.split('\n', i)[0]:
            pass
        lines[i] = l.replace('ARM_PPS_DEF', 'ARM_A_PPS_DEF')
        # 用标记判断是哪一次
        break
# 第二次出现 -> B
cnt = 0
for i, l in enumerate(lines):
    if 'ARM_A_PPS_DEF' in l and 'pps = ARM_A_PPS_DEF' in l:
        cnt += 1
        if cnt == 1:
            continue
for i, l in enumerate(lines):
    if 'if (pps == 0u || pps > ARM_PPS_MAX) pps = ARM_PPS_DEF;' in l:
        lines[i] = l.replace('ARM_PPS_DEF', 'ARM_B_PPS_DEF')
        break
t = '\n'.join(lines)
t = rep(t, 'e = Arm_MoveB(b, ARM_PPS_DEF, s_left(t0, timeout_ms));',
        'e = Arm_MoveB(b, ARM_B_PPS_DEF, s_left(t0, timeout_ms));', 'c1')
t = rep(t, 'e = Arm_MoveA(a, ARM_PPS_DEF, s_left(t0, timeout_ms));',
        'e = Arm_MoveA(a, ARM_A_PPS_DEF, s_left(t0, timeout_ms));', 'c2')
save(p, t, crlf)
print('Arm.c: MoveA/MoveB/MoveTo 默认速度')

# ---------- Task.h: 识别高度 ----------
p = os.path.join(INC, 'Task.h')
raw, crlf = load(p)
t = raw.replace(b'\r\n', b'\n').decode('gbk')
if 'POS_SCAN_B' not in t:
    t = rep(t, '#define POS_SCAN_YAW     90.0f',
            '#define POS_SCAN_B       9000           /* 视觉识别圆时 B 降到这个高度 */\n'
            '#define POS_SCAN_YAW     90.0f', 'h3')
save(p, t, crlf)
print('Task.h: POS_SCAN_B')

# ---------- Task.c: LearnRings 加 B 升降 ----------
p = os.path.join(SRC, 'Task.c')
raw, crlf = load(p)
t = raw.replace(b'\r\n', b'\n').decode('gbk')
old = ('    for (r = 1; r <= 3u; r++)\n'
       '    {\n'
       '        printf("#   对准 %u 号圆...\\r\\n", r);\n'
       '        s_flow_chk("ring align", s_ring_align(r));\n'
       '    }')
new = ('    for (r = 1; r <= 3u; r++)\n'
       '    {\n'
       '        /* 识别前 B 降到 9000, 识别完升回 20000, 再识别下一个圆 */\n'
       '        s_flow_chk("scan down", Arm_MoveB(POS_SCAN_B, ARM_B_PPS_DEF, T_MOVE_MS));\n'
       '        printf("#   对准 %u 号圆...\\r\\n", r);\n'
       '        s_flow_chk("ring align", s_ring_align(r));\n'
       '        s_flow_chk("scan up", Arm_MoveB(POS_HOME_B, ARM_B_PPS_DEF, T_MOVE_MS));\n'
       '    }')
t = rep(t, old, new, 'c3')
save(p, t, crlf)
print('Task.c: 每圆 B 9000<->20000')
