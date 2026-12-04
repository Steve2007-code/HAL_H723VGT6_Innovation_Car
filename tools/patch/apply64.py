# -*- coding: utf-8 -*-
"""apply64:
   1) 修 auto_ring.c: 放料/取料分支(R_S_B_WAIT), 去掉多余的三条 <<ring N>>
   2) H723 Debug.c: 加 <<W 542+321+425+213>> 设任务码 + 帮助
"""
import os

F103 = 'CMSIS _F103C8T6_Cartesian_Robot'
H723_SRC = os.path.join('HAL_H723VGT6_Innovation_Car', 'MDK-ARM', 'USER', 'src')


def load(p):
    raw = open(p, 'rb').read()
    return raw, b'\r\n' in raw


def save(p, t, crlf):
    if crlf:
        t = t.replace('\r\n', '\n').replace('\n', '\r\n')
    open(p, 'wb').write(t.encode('gbk'))


def rep(t, old, new, tag):
    if t.count(old) != 1:
        raise SystemExit('%s anchor=%d' % (tag, t.count(old)))
    return t.replace(old, new, 1)


# ---------------- 1) auto_ring.c ----------------
p = os.path.join(F103, 'auto_ring.c')
raw, crlf = load(p)
t = raw.replace(b'\r\n', b'\n').decode('gbk')

# 1.1 加状态 R_S_B_WAIT
t = rep(t,
        '    R_S_B_UP,\n    R_S_PLACE_DOWN,',
        '    R_S_B_UP,\n    R_S_B_WAIT,\n    R_S_PLACE_DOWN,',
        'r-state')

# 1.2 去掉没用到的 s_go_b 辅助
t = rep(t,
        'static void s_go_b(uint32_t pos)\n'
        '{\n'
        '    Stepper_MoveTo(AXIS_B, (int32_t)pos, R_PPS, R_ACCEL_MS);\n'
        "    s_enter(R_S_B_UP);          /* 统一的 B 动作等待状态, 由 s_after_b() 决定下一步 */\n"
        '}\n\n'
        '/* B 动作完成后该去哪, 用一个小变量记住 */\n'
        'static uint8_t s_after_b = R_S_IDLE;\n'
        'static void s_after_b_set(uint8_t st) { s_after_b = st; }\n',
        '/* B 动作完成后该去哪(放料 or 取料), 由 Start 时设定 */\n'
        'static uint8_t s_after_b = R_S_PLACE_DOWN;\n',
        'r-gob')

# 1.3 对准时只发必要的圆指令
t = rep(t,
        '        Vision_SendStr("<<ring 0>>");            /* 先清跟踪, 避免旧目标 */\n'
        '        YawTrack_SetAuto();\n'
        '        Track_SetRun(1);\n'
        '        Stepper_TrackOn(AXIS_A, 1);\n'
        '        Vision_SendStr("<<ring 1>>");\n'
        '        Vision_SendStr("<<ring 2>>");\n'
        '        Vision_SendStr("<<ring 3>>");\n'
        '        /* 上面三条只是确认通道; 真正选圆重新发一次 */\n'
        '        {',
        '        Vision_SendStr("<<ring 0>>");            /* 先清掉旧目标 */\n'
        '        YawTrack_SetAuto();\n'
        '        Track_SetRun(1);\n'
        '        Stepper_TrackOn(AXIS_A, 1);\n'
        '        {',
        'r-ring')

# 1.4 R_S_B_UP -> 等待 -> 按 s_after_b 分支
t = rep(t,
        '    case R_S_B_UP:\n'
        '        Stepper_MoveTo(AXIS_B, (int32_t)R_B_UP, R_PPS, R_ACCEL_MS);\n'
        '        s_enter(R_S_PLACE_DOWN);                  /* 用一个中间态等 B */\n'
        '        s_after_b_set((s_after_b == R_S_PICK_DOWN) ? R_S_PICK_DOWN : R_S_PLACE_DOWN);\n'
        '        break;',
        '    case R_S_B_UP:\n'
        '        Stepper_MoveTo(AXIS_B, (int32_t)R_B_UP, R_PPS, R_ACCEL_MS);\n'
        '        s_enter(R_S_B_WAIT);\n'
        '        break;\n\n'
        '    case R_S_B_WAIT:\n'
        '        if (!Stepper_IsBusy(AXIS_B)) s_enter(s_after_b);   /* 放料 / 取料 */\n'
        '        else if (dt > R_MOVE_TO_MS) s_fail(AUTO_RING_E_STEPPER);\n'
        '        break;',
        'r-bup')

# 1.5 Goto 时明确走放料分支
t = rep(t,
        '    s_ring = ring;\n'
        '    s_err  = 0;\n'
        '    s_enter(R_S_GOTO_YAW);\n'
        '}\n\n'
        'void AutoRing_Pick(uint8_t ring)',
        '    s_ring = ring;\n'
        '    s_err  = 0;\n'
        '    s_after_b = R_S_PLACE_DOWN;        /* 放料 */\n'
        '    s_enter(R_S_GOTO_YAW);\n'
        '}\n\n'
        'void AutoRing_Pick(uint8_t ring)',
        'r-goto')

t = rep(t,
        '    s_after_b_set(R_S_PICK_DOWN);\n    s_enter(R_S_GOTO_YAW);',
        '    s_after_b = R_S_PICK_DOWN;         /* 取料 */\n    s_enter(R_S_GOTO_YAW);',
        'r-pick')
save(p, t, crlf)
print('auto_ring.c fixed')

# ---------------- 2) H723 Debug.c: <<W 任务码>> ----------------
p = os.path.join(H723_SRC, 'Debug.c')
raw, crlf = load(p)
t = raw.replace(b'\r\n', b'\n').decode('gbk')

if '#include "Task.h"' not in t:
    t = rep(t, '#include "Nav.h"', '#include "Nav.h"\n#include "Task.h"', 'dbg-inc')

# 帮助
t = rep(t,
        ' printf(" F <0/1/2>',
        ' printf(" W <code>           set mission code, e.g. <<W 542+321+425+213>>\\r\\n");\n'
        ' printf(" F <0/1/2>',
        'dbg-help')

# 命令本体: 插在 case 'M' 之前
t = rep(t,
        '    case \'M\':',
        '    /* 2026-12-03: 任务码(4 组 x 3 位), 例 <<W 542+321+425+213>> */\n'
        '    case \'W\':\n'
        '    {\n'
        '        while (*p == \' \') p++;\n'
        '        if (*p == 0) printf("# mission code = %s  用法: <<W 542+321+425+213>>\\r\\n",\n'
        '                           Task_GetMissionCode());\n'
        '        else         Task_SetMissionCode(p);\n'
        '        break;\n'
        '    }\n\n'
        '    case \'M\':',
        'dbg-case')
save(p, t, crlf)
print('Debug.c: <<W>> added')
