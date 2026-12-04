# -*- coding: utf-8 -*-
"""检查目标源文件是否都能 GBK 无损往返(避免补丁脚本写坏文件)。"""
import sys

PATHS = [
    'HAL_H723VGT6_Innovation_Car/MDK-ARM/USER/src/Nav.c',
    'HAL_H723VGT6_Innovation_Car/MDK-ARM/USER/src/Task.c',
    'HAL_H723VGT6_Innovation_Car/MDK-ARM/USER/src/Debug.c',
    'HAL_H723VGT6_Innovation_Car/MDK-ARM/USER/src/Arm.c',
    'HAL_H723VGT6_Innovation_Car/MDK-ARM/USER/inc/Nav.h',
    'HAL_H723VGT6_Innovation_Car/MDK-ARM/USER/inc/Task.h',
    'HAL_H723VGT6_Innovation_Car/MDK-ARM/USER/inc/Arm.h',
    'CMSIS _F103C8T6_Cartesian_Robot/auto_pickup.c',
    'CMSIS _F103C8T6_Cartesian_Robot/auto_place.c',
    'CMSIS _F103C8T6_Cartesian_Robot/auto_ring.c',
    'CMSIS _F103C8T6_Cartesian_Robot/track.c',
    'CMSIS _F103C8T6_Cartesian_Robot/track_config.h',
    'CMSIS _F103C8T6_Cartesian_Robot/link_config.h',
    'CMSIS _F103C8T6_Cartesian_Robot/yaw_track.c',
]

bad = 0
for p in PATHS:
    b = open(p, 'rb').read()
    try:
        t = b.decode('gbk')
    except Exception as e:
        print('DECODE-FAIL %s %r' % (p, e))
        bad += 1
        continue
    if t.encode('gbk') != b:
        print('ROUNDTRIP-MISMATCH %s' % p)
        bad += 1
        continue
    print('ok %-64s %d bytes  crlf=%s' % (p, len(b), b'\r\n' in b))
print('BAD=%d' % bad)
sys.exit(1 if bad else 0)
