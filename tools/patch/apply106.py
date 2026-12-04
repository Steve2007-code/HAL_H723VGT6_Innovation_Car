# -*- coding: utf-8 -*-
"""apply106: 给 s_face_heading 加诊断打印(看它是否被调用、当前角度、残余误差)"""
import os

p = os.path.join('HAL_H723VGT6_Innovation_Car', 'MDK-ARM', 'USER', 'src', 'Task.c')
raw = open(p, 'rb').read()
crlf = b'\r\n' in raw
lines = raw.replace(b'\r\n', b'\n').decode('gbk').split('\n')

Q = chr(34)
# 1) 进入打印: 插在 "tgt = deg * 0.0174532925f;" 前
i1 = None
for i, l in enumerate(lines):
    if 'tgt = deg * 0.0174532925f;' in l:
        i1 = i
        break
if i1 is None:
    raise SystemExit('tgt line not found')
if '[face] start' not in '\n'.join(lines):
    lines[i1:i1] = ['    printf(' + Q + '#   [face] start: tgt=%.1f deg  yaw=%.2f rad (%.1f deg)' + Q + ' ' + Q + '\\r\\n' + Q + ',',
                    '           (double)deg, (double)g_pose.yaw, (double)(g_pose.yaw * 57.29578f));']

# 2) 结束打印: 插在 Chassis_Hold(); 之后
i2 = None
for i, l in enumerate(lines):
    if l.strip() == 'Chassis_Hold();' and i > (i1 or 0):
        i2 = i
        break
if i2 is not None and '[face] done' not in '\n'.join(lines):
    lines[i2 + 1:i2 + 1] = ['    printf(' + Q + '#   [face] done: yaw=%.1f deg err=%.1f deg' + Q + ' ' + Q + '\\r\\n' + Q + ',',
                            '           (double)(g_pose.yaw * 57.29578f),',
                            '           (double)((deg - g_pose.yaw * 57.29578f)));']

t = '\n'.join(lines)
open(p, 'wb').write(t.replace('\n', '\r\n').encode('gbk') if crlf else t.encode('gbk'))
print('Task.c: [face] 诊断打印已加')
