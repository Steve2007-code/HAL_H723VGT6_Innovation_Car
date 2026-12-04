# -*- coding: utf-8 -*-
"""apply60: 把任务层挂到主循环 + 把 Arm.c / Task.c 加进 Keil 工程
   1) main.c: include Task.h / Task_Init() / Task_Poll()   (都写在 USER CODE 区里)
   2) Task.c: Task_Init() 里调用 Arm_Init()
   3) .uvprojx: 增加 Arm.c / Task.c 两个文件项
"""
import os
import shutil

ROOT = 'HAL_H723VGT6_Innovation_Car'
MAIN = os.path.join(ROOT, 'Core', 'Src', 'main.c')
TASKC = os.path.join(ROOT, 'MDK-ARM', 'USER', 'src', 'Task.c')
UV = os.path.join(ROOT, 'MDK-ARM', 'HAL_H723VGT6_Template.uvprojx')

os.makedirs(os.path.join('tools', 'patch', 'orig60'), exist_ok=True)


def load(p):
    raw = open(p, 'rb').read()
    return raw, b'\r\n' in raw


def save(p, t, crlf):
    if crlf:
        t = t.replace('\r\n', '\n').replace('\n', '\r\n')
    open(p, 'wb').write(t.encode('gbk'))


# ---------- 1) main.c ----------
raw, crlf = load(MAIN)
bak = os.path.join('tools', 'patch', 'orig60', 'main.c')
if not os.path.exists(bak):
    shutil.copy2(MAIN, bak)
t = raw.replace(b'\r\n', b'\n').decode('gbk')

if '#include "Task.h"' not in t:
    old = '#include "Link.h"\n'
    if t.count(old) != 1:
        raise SystemExit('main include anchor %d' % t.count(old))
    t = t.replace(old, '#include "Link.h"\n#include "Task.h"\n', 1)

if 'Task_Init();' not in t:
    old = '\tLink_Init();\n'
    if t.count(old) != 1:
        raise SystemExit('main init anchor %d' % t.count(old))
    t = t.replace(old, '\tLink_Init();\n\tTask_Init();\n', 1)

if 'Task_Poll();' not in t:
    old = '\t\tNav_RoutePoll();'
    i = t.find(old)
    if i < 0:
        raise SystemExit('main poll anchor not found')
    j = t.find('\n', i)
    t = t[:j + 1] + '\t\tTask_Poll();           /* 到站任务: 停车 -> 机械臂 -> 放行 */\n' + t[j + 1:]

save(MAIN, t, crlf)
print('main.c hooked')

# ---------- 2) Task.c: Task_Init 里初始化 Arm ----------
raw, crlf = load(TASKC)
t = raw.replace(b'\r\n', b'\n').decode('gbk')
old = 'void Task_Init(void)\n{\n}'
if t.count(old) == 1:
    t = t.replace(old, 'void Task_Init(void)\n{\n    Arm_Init();\n}', 1)
    save(TASKC, t, crlf)
    print('Task.c: Arm_Init() added')
else:
    print('Task.c: Task_Init anchor=%d (skip)' % t.count(old))

# ---------- 3) uvprojx ----------
raw, crlf = load(UV)
bak = os.path.join('tools', 'patch', 'orig60', 'uvprojx')
if not os.path.exists(bak):
    shutil.copy2(UV, bak)
t = raw.replace(b'\r\n', b'\n').decode('gbk')

anchor = ('            <File>\n'
          '              <FileName>Debug.c</FileName>\n'
          '              <FileType>1</FileType>\n'
          '              <FilePath>.\\USER\\src\\Debug.c</FilePath>\n'
          '            </File>\n')
if 'Task.c' not in t:
    if t.count(anchor) != 1:
        raise SystemExit('uvprojx anchor %d' % t.count(anchor))
    add = anchor
    for nm in ('Arm.c', 'Task.c'):
        add += ('            <File>\n'
                '              <FileName>%s</FileName>\n'
                '              <FileType>1</FileType>\n'
                '              <FilePath>.\\USER\\src\\%s</FilePath>\n'
                '            </File>\n' % (nm, nm))
    t = t.replace(anchor, add, 1)
save(UV, t, crlf)

# XML 合法性校验(Keil 打不开就等于没加)
import xml.etree.ElementTree as ET
try:
    ET.parse(UV)
    print('uvprojx: Arm.c / Task.c added, XML OK')
except Exception as e:
    shutil.copy2(bak, UV)
    raise SystemExit('uvprojx XML 坏了, 已回滚: %s' % e)
