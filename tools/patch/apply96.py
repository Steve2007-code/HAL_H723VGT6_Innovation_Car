# -*- coding: utf-8 -*-
"""apply96: 路线模式下任务点编号 +1 (到达序号 -> Task_OnStop 编号)"""
import os

p = os.path.join('HAL_H723VGT6_Innovation_Car', 'MDK-ARM', 'USER', 'src', 'Task.c')
raw = open(p, 'rb').read()
crlf = b'\r\n' in raw
lines = raw.replace(b'\r\n', b'\n').decode('gbk').split('\n')

key = 'if (!Nav_TakeTaskEvent(&n, &wp, &x, &y)) return;'
idx = None
for i, l in enumerate(lines):
    if key in l:
        idx = i
        break
if idx is None:
    raise SystemExit('anchor not found')
if any('n = (uint8_t)(n + 1u);' in l for l in lines):
    print('已存在, 跳过')
else:
    ins = ['',
           '    /* R1 给的是到达序号(1=扫码点), Task_OnStop 按 1=启停/2=扫码/3=夹取... 编号, 所以 +1 */',
           '    n = (uint8_t)(n + 1u);']
    lines[idx + 1:idx + 1] = ins
    t = '\n'.join(lines)
    open(p, 'wb').write(t.replace('\n', '\r\n').encode('gbk') if crlf else t.encode('gbk'))
    print('inserted after line', idx + 1)
