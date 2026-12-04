# -*- coding: utf-8 -*-
"""apply78: 重新生成 S_PU 表(抓取 B=0)
   每件: 复位 -> 选色 -> 跟随 -> 等对准 -> 锁 -> B降0抓取 -> 爪50 -> 关灯
         -> B20000 -> A4000 -> 转Yaw到槽 -> A到槽 -> B18000 -> 爪65 -> B20000 -> A4000 -> 转回Y+90
"""
import os

p = os.path.join('CMSIS _F103C8T6_Cartesian_Robot', 'auto_pickup.c')
raw = open(p, 'rb').read()
crlf = b'\r\n' in raw
t = raw.replace(b'\r\n', b'\n').decode('gbk')

SLOT_A = [500, 400, 700]
SLOT_YAW = [-2121, -1710, -1292]
NAME = ['1 \u53f7\u69fd (-121.5)', '2 \u53f7\u69fd (-98)', '3 \u53f7\u69fd (-74)']

L = []
L.append('static const PuStep_t S_PU[] =')
L.append('{')
for i in range(3):
    L.append('    /* ---------- \u6293\u7b2c %d \u4ef6 \u2192 \u653e\u4e0a\u8f66 %s ---------- */' % (i + 1, NAME[i]))
    L.append('    { 4000, 20000,  PU_YAW_HOME, 100,  400, PU_ACT_NONE,      %d },  /* \u590d\u4f4d: A4000/B20000/Y+90/\u722a100 */' % i)
    L.append('    { PU_NA, PU_NB, PU_NY,      PU_NS,    0, PU_ACT_COLOR,     %d },  /* \u9009\u8272 + \u5f00\u706f */' % i)
    L.append('    { PU_NA, PU_NB, PU_NY,      PU_NS,  250, PU_ACT_TRACK_ON,  %d },  /* \u5f00\u89c6\u89c9\u8ddf\u968f */' % i)
    L.append('    { PU_NA, PU_NB, PU_NY,      PU_NS,    0, PU_ACT_WAIT,      %d },  /* \u7b49\u5bf9\u51c6 */' % i)
    L.append('    { PU_NA, PU_NB, PU_NY,      PU_NS,  250, PU_ACT_LOCK,      %d },  /* \u9501 yaw/A */' % i)
    L.append('    { PU_NA,     0, PU_NY,      PU_NS,    0, PU_ACT_NONE,      %d },  /* B \u964d\u5230 0 \u6293\u53d6(\u6599\u76d8\u6700\u4f4e\u4f4d) */' % i)
    L.append('    { PU_NA, PU_NB, PU_NY,          50, 350, PU_ACT_NONE,      %d },  /* \u722a50 \u5939\u4f4f */' % i)
    L.append('    { PU_NA, PU_NB, PU_NY,      PU_NS,    0, PU_ACT_LIGHT_OFF, %d },  /* \u5173\u706f */' % i)
    L.append('    { PU_NA, 20000, PU_NY,      PU_NS,    0, PU_ACT_NONE,      %d },  /* \u2460 B \u62ac 20000 */' % i)
    L.append('    { 4000,  PU_NB, PU_NY,      PU_NS,    0, PU_ACT_NONE,      %d },  /* \u2461 A \u7f29\u56de 4000 */' % i)
    L.append('    { PU_NA, PU_NB, %6d,    PU_NS,    0, PU_ACT_NONE,      %d },  /* \u2462 \u518d\u8f6c Yaw \u5230\u69fd\u4f4d(\u7b49\u5230\u4f4d) */' % (SLOT_YAW[i], i))
    L.append('    { %5d,  PU_NB, PU_NY,      PU_NS,    0, PU_ACT_NONE,      %d },  /* A \u5230\u69fd\u4f4d */' % (SLOT_A[i], i))
    L.append('    { PU_NA, 18000, PU_NY,      PU_NS,    0, PU_ACT_NONE,      %d },  /* B \u964d 18000 \u653e\u7f6e */' % i)
    L.append('    { PU_NA, PU_NB, PU_NY,          65, 300, PU_ACT_NONE,      %d },  /* \u722a65 \u677e\u5f00 */' % i)
    L.append('    { PU_NA, 20000, PU_NY,      PU_NS,    0, PU_ACT_NONE,      %d },  /* B \u62ac 20000 */' % i)
    L.append('    { 4000,  PU_NB, PU_NY,      PU_NS,    0, PU_ACT_NONE,      %d },  /* A \u7f29\u56de 4000 */' % i)
    L.append('    { PU_NA, PU_NB, PU_YAW_HOME, PU_NS,   0, PU_ACT_NONE,      %d },  /* \u2463 \u6700\u540e\u624d\u8f6c\u56de Y+90 */' % i)
L.append('')
L.append('    /* ---------- \u56de\u5f85\u673a\u4f4d (A1000 / B20000 / Y-115) ---------- */')
L.append('    { PU_NA, 20000, PU_YAW_PARK, PU_NS,   0, PU_ACT_NONE,   0xFF },')
L.append('    { 1000,  PU_NB, PU_NY,      PU_NS,    0, PU_ACT_NONE,   0xFF },')
L.append('};')
NEW = '\n'.join(L)

i = t.find('static const PuStep_t S_PU[] =')
j = t.find('};', i)
t = t[:i] + NEW + t[j + 2:]

open(p, 'wb').write(t.replace('\n', '\r\n').encode('gbk') if crlf else t.encode('gbk'))
print('S_PU 重新生成: %d 行' % (len(L) - 2))
