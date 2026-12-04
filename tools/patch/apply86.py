# -*- coding: utf-8 -*-
"""apply86: 圆识别改成"B20000 开始识别 -> 边降边对齐 -> 到 9000 且对准才成功 -> 升回 20000"
   F103 auto_ring.c:
     + R_S_SCAN_DOWN 状态: 对准过程中把 B 降到 9000
     + R_S_ALIGN_WAIT 的完成条件加上 "B 已停止(=已到9000)"
     + R_S_ALIGN_REC 记录后 B 升回 20000
   H723 Task.c Task_LearnRings: 去掉 scan down/up(H723 不再管 B)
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


# ---------------- F103 auto_ring.c ----------------
p = os.path.join(F103, 'auto_ring.c')
raw, crlf = load(p)
t = raw.replace(b'\r\n', b'\n').decode('gbk')

# 1) 识别高度 + 状态
if 'R_SCAN_B' not in t:
    t = rep(t, '#define R_B_UP          20000u  /* B 抬起 */',
            '#define R_B_UP          20000u  /* B 抬起 */\n'
            '#define R_SCAN_B        9000u   /* 识别圆时 B 降到这个高度 */\n'
            '#define R_B_PPS         24000u  /* B 速度 = AutoPickup 的 PU_B_PPS */',
            'r1')
    t = rep(t, '    R_S_ALIGN_SEND,', '    R_S_ALIGN_SEND,\n    R_S_SCAN_DOWN,', 'r2')

# 2) ALIGN_SEND 之后进入 SCAN_DOWN
t = rep(t,
        '        s_ok_t0 = 0;\n        s_enter(R_S_ALIGN_WAIT);',
        '        s_ok_t0 = 0;\n'
        '        s_enter(R_S_SCAN_DOWN);        /* 边降 B 边对齐 */',
        'r3')

# 3) 新增 SCAN_DOWN 状态
t = rep(t,
        '    case R_S_ALIGN_WAIT:',
        '    case R_S_SCAN_DOWN:\n'
        '        /* 识别已开始(<<ring N>> 已发), 现在把 B 降到 9000, 下降过程中视觉继续对齐 */\n'
        '        Stepper_MoveTo(AXIS_B, (int32_t)R_SCAN_B, R_B_PPS, R_ACCEL_MS);\n'
        '        s_enter(R_S_ALIGN_WAIT);\n'
        '        break;\n'
        '\n'
        '    case R_S_ALIGN_WAIT:',
        'r4')

# 4) 对准成功条件: 视觉稳定 + B 已到位
t = rep(t,
        '        ok = (Track_GetValid() &&\n'
        '              dx <= R_DZ && dx >= -R_DZ &&\n'
        '              dy <= R_DZ && dy >= -R_DZ) ? 1u : 0u;',
        '        /* 必须"视觉在死区内" 且 "B 已经降到 9000 停稳" 才算对好 */\n'
        '        ok = (Track_GetValid() && !Stepper_IsBusy(AXIS_B) &&\n'
        '              dx <= R_DZ && dx >= -R_DZ &&\n'
        '              dy <= R_DZ && dy >= -R_DZ) ? 1u : 0u;',
        'r5')

# 5) 记录后 B 升回 20000
t = rep(t,
        '        s_has[s_ring]   = 1;\n        Vision_SendStr("<<ring 0>>");',
        '        s_has[s_ring]   = 1;\n'
        '        Stepper_MoveTo(AXIS_B, (int32_t)R_B_UP, R_B_PPS, R_ACCEL_MS);   /* \u8bb0\u5f55\u5b8c\u5347\u56de 20000 */\n'
        '        Vision_SendStr("<<ring 0>>");',
        'r6')

# 6) DONE 等 A/B 都停
t = rep(t,
        '        if (!Stepper_IsBusy(AXIS_A)) s_state = R_S_IDLE;',
        '        if (!Stepper_IsBusy(AXIS_A) && !Stepper_IsBusy(AXIS_B)) s_state = R_S_IDLE;',
        'r7')

save(p, t, crlf)
print('auto_ring.c: 边降边对齐 + 到 9000 才算成功')

# ---------------- H723 Task.c ----------------
p = os.path.join(SRC, 'Task.c')
raw, crlf = load(p)
t = raw.replace(b'\r\n', b'\n').decode('gbk')
old = ('        /* 识别前 B 降到 9000, 识别完升回 20000, 再识别下一个圆 */\n'
       '        s_flow_chk("scan down", Arm_MoveB(POS_SCAN_B, ARM_B_PPS_DEF, T_MOVE_MS));\n'
       '        printf("#   对准 %u 号圆...\\r\\n", r);\n'
       '        s_flow_chk("ring align", s_ring_align(r));\n'
       '        s_flow_chk("scan up", Arm_MoveB(POS_HOME_B, ARM_B_PPS_DEF, T_MOVE_MS));')
new = ('        /* B 的下降/上升由 F103 圆流程自己做: B20000 开始识别 -> 边降边对齐 -> 到 9000 才算成功 */\n'
       '        printf("#   对准 %u 号圆...\\r\\n", r);\n'
       '        s_flow_chk("ring align", s_ring_align(r));')
if t.count(old) == 1:
    t = t.replace(old, new, 1)
    save(p, t, crlf)
    print('Task.c: 去掉 H723 侧的 scan down/up')
else:
    print('Task.c anchor=%d' % t.count(old))
