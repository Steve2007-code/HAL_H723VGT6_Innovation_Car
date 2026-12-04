# -*- coding: utf-8 -*-
"""apply85: 让 A/B 默认速度 = AutoPickup 的速度, 由 F103 自己决定
   - F103 mcu_cmd.c: 新增 CMD_A_PPS(12000) / CMD_B_PPS(24000), accel -> 250
     case 1 用 CMD_A_PPS, case 2 用 CMD_B_PPS
   - H723 Arm.h: ARM_A_PPS_DEF / ARM_B_PPS_DEF 改成 0 (= 让 F103 用默认)
"""
import os

F103 = 'CMSIS _F103C8T6_Cartesian_Robot'
INC = os.path.join('HAL_H723VGT6_Innovation_Car', 'MDK-ARM', 'USER', 'inc')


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


# ---------------- F103 ----------------
p = os.path.join(F103, 'mcu_cmd.c')
raw, crlf = load(p)
t = raw.replace(b'\r\n', b'\n').decode('gbk')

t = rep(t,
        '#define CMD_PPS_DEF     3000',
        '#define CMD_PPS_DEF     3000        /* 通用默认(仅其它指令用) */\n'
        '#define CMD_A_PPS       12000       /* A 轴默认 pps = AutoPickup 的 PU_A_PPS */\n'
        '#define CMD_B_PPS       24000       /* B 轴默认 pps = AutoPickup 的 PU_B_PPS */',
        'f1')

t = rep(t, '#define CMD_ACCEL_MS    300', '#define CMD_ACCEL_MS    250        /* = PU_ACCEL_MS */', 'f2')

# case 1 -> A 默认
t = rep(t,
        '    case 1:',
        '    case 1:',
        'noop') if False else t
lines = t.split('\n')
for i, l in enumerate(lines):
    if l.strip() == 'case 1:':
        for k in range(i, min(len(lines), i + 6)):
            if 'cmd_pps((n >= 2) ? v[1] : CMD_PPS_DEF)' in lines[k]:
                lines[k] = lines[k].replace('CMD_PPS_DEF', 'CMD_A_PPS')
                break
        break
for i, l in enumerate(lines):
    if l.strip() == 'case 2:':
        for k in range(i, min(len(lines), i + 6)):
            if 'cmd_pps((n >= 2) ? v[1] : CMD_PPS_DEF)' in lines[k]:
                lines[k] = lines[k].replace('CMD_PPS_DEF', 'CMD_B_PPS')
                break
        break
t = '\n'.join(lines)
save(p, t, crlf)
print('F103: A=12000 / B=24000 / accel=250')

# ---------------- H723 ----------------
p = os.path.join(INC, 'Arm.h')
raw, crlf = load(p)
t = raw.replace(b'\r\n', b'\n').decode('gbk')
t = rep(t, '#define ARM_A_PPS_DEF        6000',
        '#define ARM_A_PPS_DEF        0          /* 0 = 让 F103 用它自己的 A 默认(12000) */', 'h1')
t = rep(t, '#define ARM_B_PPS_DEF        12000',
        '#define ARM_B_PPS_DEF        0          /* 0 = 让 F103 用它自己的 B 默认(24000) */', 'h2')
save(p, t, crlf)
print('H723: A/B 默认 pps = 0 (交给 F103)')
