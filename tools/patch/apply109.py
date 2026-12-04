# -*- coding: utf-8 -*-
"""apply109: B 轴上限/抬升位置 20000 -> 22000
   H723: ARM_B_MAX, POS_B_LIFT, POS_HOME_B, Task_TravelAsync 的 M,2
   F103: auto_pickup.c / auto_place.c / main.c 里的 B 位置 20000 -> 22000
   (auto_ring.c 的扫描高度 R_SCAN_B 保持不变, 它是功能高度)
"""
import os

H = os.path.join('HAL_H723VGT6_Innovation_Car', 'MDK-ARM', 'USER')
F = 'CMSIS _F103C8T6_Cartesian_Robot'

TASKS = [
    # (path, old, new, tag)
    (os.path.join(H, 'inc', 'Arm.h'), '#define ARM_B_MAX            20000',
     '#define ARM_B_MAX            22000', 'ARM_B_MAX'),
    (os.path.join(H, 'inc', 'Task.h'), '#define POS_B_LIFT       20000',
     '#define POS_B_LIFT       22000', 'POS_B_LIFT'),
    (os.path.join(H, 'inc', 'Task.h'), '#define POS_HOME_B       20000',
     '#define POS_HOME_B       22000', 'POS_HOME_B'),
    (os.path.join(H, 'src', 'Task.c'), 'Link_SendM(2, 20000, 0, 3);      /* B 20000 */',
     'Link_SendM(2, 22000, 0, 3);      /* B 22000 */', 'TravelAsync B'),
]

for p, old, new, tag in TASKS:
    raw = open(p, 'rb').read()
    crlf = b'\r\n' in raw
    t = raw.replace(b'\r\n', b'\n').decode('gbk')
    if t.count(old) == 1:
        t = t.replace(old, new, 1)
        open(p, 'wb').write(t.replace('\n', '\r\n').encode('gbk') if crlf else t.encode('gbk'))
        print('%s: ok' % tag)
    else:
        print('%s: anchor=%d SKIP' % (tag, t.count(old)))

# F103: 整文件把 20000 换成 22000(这些文件里 20000 只表示 B 位置)
for fn in ['auto_pickup.c', 'auto_place.c', 'main.c']:
    p = os.path.join(F, fn)
    if not os.path.exists(p):
        # 尝试查找
        found = None
        for dp, dn, fs in os.walk(F):
            if fn in fs:
                found = os.path.join(dp, fn)
                break
        if not found:
            print('%s: not found' % fn)
            continue
        p = found
    raw = open(p, 'rb').read()
    crlf = b'\r\n' in raw
    t = raw.replace(b'\r\n', b'\n').decode('gbk')
    n = t.count('20000')
    if n:
        t = t.replace('20000', '22000')
        open(p, 'wb').write(t.replace('\n', '\r\n').encode('gbk') if crlf else t.encode('gbk'))
        print('%s: %d 处 20000 -> 22000' % (fn, n))
    else:
        print('%s: 无 20000' % fn)
