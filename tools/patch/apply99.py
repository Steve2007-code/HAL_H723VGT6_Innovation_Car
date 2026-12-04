# -*- coding: utf-8 -*-
"""apply99: 任务完全结束后先缓冲再放行导航"""
import os

p = os.path.join('HAL_H723VGT6_Innovation_Car', 'MDK-ARM', 'USER', 'src', 'Task.c')
raw = open(p, 'rb').read()
crlf = b'\r\n' in raw
lines = raw.replace(b'\r\n', b'\n').decode('gbk').split('\n')

# 在 Task_Poll 里的 Nav_TaskBusy(0); 之前插入缓冲
start = None
for i, l in enumerate(lines):
    if l.startswith('void Task_Poll(void)'):
        start = i
        break
if start is None:
    raise SystemExit('Task_Poll not found')

idx = None
for i in range(start, min(len(lines), start + 40)):
    if lines[i].strip() == 'Nav_TaskBusy(0);':
        idx = i
        break
if idx is None:
    raise SystemExit('Nav_TaskBusy(0) not found')

if 'HAL_Delay(80);' in '\n'.join(lines[start:start + 40]):
    print('已存在, 跳过')
else:
    ins = ['    /* 任务完全结束后才放行: 暂停状态下喂节拍 + 缓冲, 让 nav 完成停车并重置状态 */',
           '    g_nav_main_beat = HAL_GetTick();',
           '    HAL_Delay(80);',
           '    g_nav_main_beat = HAL_GetTick();',
           '']
    lines[idx:idx] = ins
    t = '\n'.join(lines)
    open(p, 'wb').write(t.replace('\n', '\r\n').encode('gbk') if crlf else t.encode('gbk'))
    print('inserted before line', idx + 1)
