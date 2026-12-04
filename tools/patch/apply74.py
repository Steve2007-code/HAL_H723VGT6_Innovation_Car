# -*- coding: utf-8 -*-
"""apply74: 重写 F103 auto_pickup.c 的 S_PU 步表
   槽位(实测): A 500/400/700   Yaw -121.5/-98/-74 度 = -2121/-1710/-1292 mrad
   抓取 B=16000   放到车上 B=18000
   顺序: B20000 -> 转 Yaw(等到位) -> A 4000 -> A 槽位 -> B 降
"""
import os

p = os.path.join('CMSIS _F103C8T6_Cartesian_Robot', 'auto_pickup.c')
raw = open(p, 'rb').read()
crlf = b'\r\n' in raw
t = raw.replace(b'\r\n', b'\n').decode('gbk')

SLOT_A = [500, 400, 700]
SLOT_YAW = [-2121, -1710, -1292]      # mrad: -121.5 / -98 / -74 度
SLOT_NAME = ['1 \u53f7\u69fd (-121.5)', '2 \u53f7\u69fd (-98)', '3 \u53f7\u69fd (-74)']

lines = []
lines.append('static const PuStep_t S_PU[] =')
lines.append('{')
for i in range(3):
    lines.append('    /* ---------- \u6293\u7b2c %d \u4ef6 \u2192 \u653e\u4e0a\u8f66 %s ---------- */' % (i + 1, SLOT_NAME[i]))
    lines.append('    { 4000, 20000,  PU_YAW_HOME, 100,  400, PU_ACT_NONE,      %d },  /* \u590d\u4f4d: A4000/B20000/Y+90/\u722a100 */' % i)
    lines.append('    { PU_NA, PU_NB, PU_NY,      PU_NS,    0, PU_ACT_COLOR,     %d },  /* \u9009\u8272 + \u5f00\u706f */' % i)
    lines.append('    { PU_NA, PU_NB, PU_NY,      PU_NS,  250, PU_ACT_TRACK_ON,  %d },  /* \u5f00\u89c6\u89c9\u8ddf\u968f */' % i)
    lines.append('    { PU_NA, PU_NB, PU_NY,      PU_NS,    0, PU_ACT_WAIT,      %d },  /* \u7b49\u5bf9\u51c6 */' % i)
    lines.append('    { PU_NA, PU_NB, PU_NY,      PU_NS,  250, PU_ACT_LOCK,      %d },  /* \u9501 yaw/A */' % i)
    lines.append('    { PU_NA, 16000, PU_NY,      PU_NS,    0, PU_ACT_NONE,      %d },  /* B \u964d\u5230\u6293\u53d6\u9ad8\u5ea6 16000 */' % i)
    lines.append('    { PU_NA, PU_NB, PU_NY,          50, 350, PU_ACT_NONE,      %d },  /* \u722a50 \u5939\u4f4f */' % i)
    lines.append('    { PU_NA, PU_NB, PU_NY,      PU_NS,    0, PU_ACT_LIGHT_OFF, %d },  /* \u5173\u706f */' % i)
    lines.append('    { PU_NA, 20000, PU_NY,      PU_NS,    0, PU_ACT_NONE,      %d },  /* B \u62ac 20000 */' % i)
    lines.append('    { PU_NA, PU_NB, %6d,    PU_NS,    0, PU_ACT_NONE,      %d },  /* \u5148\u8f6c Yaw \u5230\u69fd\u4f4d(\u7b49\u5b83\u5230\u4f4d) */' % (SLOT_YAW[i], i))
    lines.append('    { 4000,  PU_NB, PU_NY,      PU_NS,    0, PU_ACT_NONE,      %d },  /* A \u56de 4000 */' % i)
    lines.append('    { %5d,  PU_NB, PU_NY,      PU_NS,    0, PU_ACT_NONE,      %d },  /* A \u5230\u69fd\u4f4d */' % (SLOT_A[i], i))
    lines.append('    { PU_NA, 18000, PU_NY,      PU_NS,    0, PU_ACT_NONE,      %d },  /* B \u964d\u5230\u653e\u7f6e\u9ad8\u5ea6 18000 */' % i)
    lines.append('    { PU_NA, PU_NB, PU_NY,          65, 300, PU_ACT_NONE,      %d },  /* \u722a65 \u677e\u5f00 */' % i)
    lines.append('    { PU_NA, 20000, PU_NY,      PU_NS,    0, PU_ACT_NONE,      %d },  /* B \u62ac 20000 */' % i)
    lines.append('    { PU_NA, PU_NB, PU_YAW_HOME, PU_NS,   0, PU_ACT_NONE,      %d },  /* \u8f6c\u56de Y+90(\u7b49\u5b83\u5230\u4f4d) */' % i)
    lines.append('    { 4000,  PU_NB, PU_NY,      PU_NS,    0, PU_ACT_NONE,      %d },  /* A \u56de 4000, \u51c6\u5907\u4e0b\u4e00\u4ef6 */' % i)
lines.append('')
lines.append('    /* ---------- \u56de\u5f85\u673a\u4f4d (A1000 / B20000 / Y-115) ---------- */')
lines.append('    { PU_NA, 20000, PU_YAW_PARK, PU_NS,   0, PU_ACT_NONE,   0xFF },')
lines.append('    { 1000,  PU_NB, PU_NY,      PU_NS,    0, PU_ACT_NONE,   0xFF },')
lines.append('};')

NEW = '\n'.join(lines)

i = t.find('static const PuStep_t S_PU[] =')
if i < 0:
    raise SystemExit('S_PU not found')
j = t.find('};', i)
if j < 0:
    raise SystemExit('S_PU end not found')
t = t[:i] + NEW + t[j + 2:]

open(p, 'wb').write(t.replace('\n', '\r\n').encode('gbk') if crlf else t.encode('gbk'))
print('auto_pickup.c: S_PU 表重写完成 (%d 步)' % (len(lines) - 2 - 1 - 2))
