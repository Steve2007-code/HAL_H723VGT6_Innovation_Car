# -*- coding: utf-8 -*-
"""显示 orig111 备份与当前文件的 GBK 安全 diff。"""
import difflib
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
BAK = os.path.join(ROOT, 'tools', 'patch', 'orig111')
PAIRS = [
    ('Nav.h', os.path.join(ROOT, 'HAL_H723VGT6_Innovation_Car/MDK-ARM/USER/inc/Nav.h')),
    ('Nav.c', os.path.join(ROOT, 'HAL_H723VGT6_Innovation_Car/MDK-ARM/USER/src/Nav.c')),
    ('Task.c', os.path.join(ROOT, 'HAL_H723VGT6_Innovation_Car/MDK-ARM/USER/src/Task.c')),
    ('Task.h', os.path.join(ROOT, 'HAL_H723VGT6_Innovation_Car/MDK-ARM/USER/inc/Task.h')),
    ('Debug.c', os.path.join(ROOT, 'HAL_H723VGT6_Innovation_Car/MDK-ARM/USER/src/Debug.c')),
    ('Arm.h', os.path.join(ROOT, 'HAL_H723VGT6_Innovation_Car/MDK-ARM/USER/inc/Arm.h')),
    ('auto_pickup.c', os.path.join(ROOT, 'CMSIS _F103C8T6_Cartesian_Robot/auto_pickup.c')),
    ('auto_ring.c', os.path.join(ROOT, 'CMSIS _F103C8T6_Cartesian_Robot/auto_ring.c')),
    ('track.c', os.path.join(ROOT, 'CMSIS _F103C8T6_Cartesian_Robot/track.c')),
    ('track_config.h', os.path.join(ROOT, 'CMSIS _F103C8T6_Cartesian_Robot/track_config.h')),
    ('link_config.h', os.path.join(ROOT, 'CMSIS _F103C8T6_Cartesian_Robot/link_config.h')),
    ('yaw_track.c', os.path.join(ROOT, 'CMSIS _F103C8T6_Cartesian_Robot/yaw_track.c')),
]

want = sys.argv[1:] if len(sys.argv) > 1 else None
for name, cur in PAIRS:
    if want and name not in want:
        continue
    old_p = os.path.join(BAK, name)
    if not os.path.exists(old_p):
        continue
    a = open(old_p, 'rb').read().replace(b'\r\n', b'\n').decode('gbk').split('\n')
    b = open(cur, 'rb').read().replace(b'\r\n', b'\n').decode('gbk').split('\n')
    d = list(difflib.unified_diff(a, b, 'orig/' + name, 'new/' + name, n=3, lineterm=''))
    print('\n'.join(d) if d else '(no change) ' + name)
    print()
