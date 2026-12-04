# -*- coding: utf-8 -*-
"""apply75: auto_ring.c 动作顺序修正
   - R_A_PARK 2500 -> 4000 (行驶避让位)
   - 去记录位姿时: 先转 yaw 并等它到位, 再动 A
   - 新增 R_YAW_TOL / R_S_WAIT_YAW / mcu_link.h
"""
import os

p = os.path.join('CMSIS _F103C8T6_Cartesian_Robot', 'auto_ring.c')
raw = open(p, 'rb').read()
crlf = b'\r\n' in raw
t = raw.replace(b'\r\n', b'\n').decode('gbk')


def rep(t, a, b, tag):
    if t.count(a) != 1:
        raise SystemExit('%s anchor=%d' % (tag, t.count(a)))
    return t.replace(a, b, 1)


# 1) A 避让位
t = rep(t, '#define R_A_PARK        2500u', '#define R_A_PARK        4000u', 'a1')

# 2) yaw 容差
t = rep(t,
        '#define R_YAW_VEL       1500    /* mrad/s */',
        '#define R_YAW_VEL       1500    /* mrad/s */\n'
        '#define R_YAW_TOL       20      /* yaw 到位容差(mrad) */',
        'a2')

# 3) include
t = rep(t,
        '#include "servo.h"',
        '#include "servo.h"\n'
        '#include "mcu_link.h"   /* Link_GetYawPos / Link_IsLost */',
        'a3')

# 4) 状态
t = rep(t, '    R_S_GOTO_YAW,\n    R_S_GOTO_A,', '    R_S_GOTO_YAW,\n    R_S_WAIT_YAW,\n    R_S_GOTO_A,', 'a4')

# 5) 先 yaw 到位再动 A
OLD = ('    case R_S_GOTO_YAW:\n'
       '        YawTrack_SetManual(s_yaw[s_ring], R_YAW_VEL);\n'
       '        Stepper_MoveTo(AXIS_A, s_pos_a[s_ring], R_PPS, R_ACCEL_MS);\n'
       '        s_enter(R_S_GOTO_A);\n'
       '        break;\n')
NEW = ('    case R_S_GOTO_YAW:\n'
       '        YawTrack_SetManual(s_yaw[s_ring], R_YAW_VEL);\n'
       '        s_enter(R_S_WAIT_YAW);\n'
       '        break;\n'
       '\n'
       '    case R_S_WAIT_YAW:\n'
       '    {\n'
       '        /* 先等 yaw 到位, 再动 A (避免伸着的臂旋转) */\n'
       '        int32_t d = Link_GetYawPos() - s_yaw[s_ring];\n'
       '        if (d < 0) d = -d;\n'
       '        if ((!Link_IsLost() && d < R_YAW_TOL) || dt > R_MOVE_TO_MS)\n'
       '        {\n'
       '            Stepper_MoveTo(AXIS_A, s_pos_a[s_ring], R_PPS, R_ACCEL_MS);\n'
       '            s_enter(R_S_GOTO_A);\n'
       '        }\n'
       '        break;\n'
       '    }\n')
t = rep(t, OLD, NEW, 'a5')

open(p, 'wb').write(t.replace('\n', '\r\n').encode('gbk') if crlf else t.encode('gbk'))
print('auto_ring.c patched')
