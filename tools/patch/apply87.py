# -*- coding: utf-8 -*-
"""apply87:
   1) F103 auto_ring.c: 识别完一个圆不再抬 B (保持 9000 继续识别下一个)
   2) H723 Task.c: 三个圆识别完统一抬 B 到 20000
   3) H723 Task.c: s_safe 的 yaw 速度 90 -> ARM_YAW_DPS_DEF(120)
"""
import os

F103 = 'CMSIS _F103C8T6_Cartesian_Robot'
SRC = os.path.join('HAL_H723VGT6_Innovation_Car', 'MDK-ARM', 'USER', 'src')


def load(p):
    raw = open(p, 'rb').read()
    return raw, b'\r\n' in raw


def save(p, t, crlf):
    if crlf:
        t = t.replace('\r\n', '\n').replace('\n', '\r\n')
    open(p, 'wb').write(t.encode('gbk'))


def rep(t, a, b, tag):
    if t.count(a) != 1:
        raise SystemExit('%s anchor=%d' % (tag, t.count(a)))
    return t.replace(a, b, 1)


# ---------- 1) F103 ----------
p = os.path.join(F103, 'auto_ring.c')
raw, crlf = load(p)
t = raw.replace(b'\r\n', b'\n').decode('gbk')
OLD = '        Stepper_MoveTo(AXIS_B, (int32_t)R_B_UP, R_B_PPS, R_ACCEL_MS);   /* 记录完升回 20000 */\n'
NEW = ('        /* 记录完不升 B: 保持 9000 继续识别下一个圆;\n'
       '           三个圆都识别完由 H723 统一抬回 20000 */\n')
t = rep(t, OLD, NEW, 'f1')
save(p, t, crlf)
print('auto_ring.c: 识别后不再抬 B')

# ---------- 2+3) H723 Task.c ----------
p = os.path.join(SRC, 'Task.c')
raw, crlf = load(p)
t = raw.replace(b'\r\n', b'\n').decode('gbk')

OLD2 = ('        /* B 的下降/上升由 F103 圆流程自己做: B20000 开始识别 -> 边降边对齐 -> 到 9000 才算成功 */\n'
        '        printf("#   对准 %u 号圆...\\r\\n", r);\n'
        '        s_flow_chk("ring align", s_ring_align(r));\n'
        '    }')
NEW2 = ('        /* B 由 F103 在第一个圆时降到 9000, 之后一直保持; 三个圆识别完再抬回 20000 */\n'
        '        printf("#   对准 %u 号圆...\\r\\n", r);\n'
        '        s_flow_chk("ring align", s_ring_align(r));\n'
        '    }\n'
        '    s_flow_chk("scan up", Arm_MoveB(POS_HOME_B, ARM_B_PPS_DEF, T_MOVE_MS));')
t = rep(t, OLD2, NEW2, 'h1')

t = rep(t, 'Arm_MoveYaw(yaw, 90.0f, T_MOVE_MS)',
        'Arm_MoveYaw(yaw, ARM_YAW_DPS_DEF, T_MOVE_MS)', 'h2')
save(p, t, crlf)
print('Task.c: 3 圆后抬 B + yaw 120 deg/s')
