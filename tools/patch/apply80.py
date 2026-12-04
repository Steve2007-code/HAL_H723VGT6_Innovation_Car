# -*- coding: utf-8 -*-
"""apply80: F103 周期上报 S 帧(80ms), 让 H723 能看到流程 step 变化
   - mcu_cmd.c: 状态发送抽成 Cmd_SendStatus(), Cmd_ExecSub 里改为调用它
   - mcu_cmd.h: 声明
   - main.c   : 10ms 循环里每 8 次调用一次 Cmd_SendStatus()
"""
import os

ROOT = 'CMSIS _F103C8T6_Cartesian_Robot'


def load(p):
    raw = open(p, 'rb').read()
    return raw, b'\r\n' in raw


def save(p, t, crlf):
    if crlf:
        t = t.replace('\r\n', '\n').replace('\n', '\r\n')
    open(p, 'wb').write(t.encode('gbk'))


# ---------------- mcu_cmd.c ----------------
p = os.path.join(ROOT, 'mcu_cmd.c')
raw, crlf = load(p)
t = raw.replace(b'\r\n', b'\n').decode('gbk')

FUNC = (
    '/* 状态帧: Cmd_ExecSub 里每条 M 指令后调用一次; 主循环也会每 80ms 调一次。\n'
    '   只靠指令后那一帧的话, 流程(AutoPickup/AutoPlace/AutoRing)跑起来期间 H723\n'
    '   看不到 step 变化, 只能等超时 —— 这是 <<R Stop3>> 报 err=1 的原因。 */\n'
    'void Cmd_SendStatus(void)\n'
    '{\n'
    '    int32_t step_now = 0;\n'
    '\n'
    '    if (AutoPickup_IsRunning())      step_now = (int32_t)AutoPickup_GetStep();\n'
    '    else if (AutoPlace_IsRunning())  step_now = (int32_t)AutoPlace_GetStep();\n'
    '    else if (AutoRing_IsRunning())   step_now = 100 + (int32_t)AutoRing_GetStep();\n'
    '\n'
    '    Link_SendStatus(Stepper_GetPos(AXIS_A), Stepper_GetPos(AXIS_B),\n'
    '                    YawTrack_GetTargetMrad(), Link_GetYawPos(),\n'
    '                    (int32_t)Track_GetRun(), (int32_t)YawTrack_IsManual(),\n'
    '                    step_now,\n'
    '                    (int32_t)Track_GetDx(), (int32_t)Track_GetDy(),\n'
    '                    (int32_t)Link_GetKCode(), (int32_t)Link_IsLost());\n'
    '}\n'
    '\n'
)
if 'void Cmd_SendStatus(void)' not in t:
    anchor = 'void Cmd_ExecSub(int32_t sub, const int32_t *v, uint8_t n)'
    if t.count(anchor) != 1:
        raise SystemExit('Cmd_ExecSub anchor=%d' % t.count(anchor))
    t = t.replace(anchor, FUNC + anchor, 1)

# 把原来的内联块换成调用
OLD = (
    '    if (sub >= 1 && sub <= 18)\n'
    '    {\n'
    '        int32_t step_now = 0;\n'
    '\n'
    '        if (AutoPickup_IsRunning())      step_now = (int32_t)AutoPickup_GetStep();\n'
    '        else if (AutoPlace_IsRunning())  step_now = (int32_t)AutoPlace_GetStep();\n'
    '        else if (AutoRing_IsRunning())   step_now = 100 + (int32_t)AutoRing_GetStep();'
)
i = t.find(OLD)
if i >= 0:
    j = t.find('\n    }\n', i)
    if j < 0:
        raise SystemExit('status block end not found')
    t = t[:i] + '    if (sub >= 1 && sub <= 18) Cmd_SendStatus();\n' + t[j + len('\n    }\n'):]
    print('mcu_cmd.c: 内联块 -> Cmd_SendStatus()')
else:
    print('mcu_cmd.c: 未找到内联块(可能已改), 只加了函数')
save(p, t, crlf)

# ---------------- mcu_cmd.h ----------------
p = os.path.join(ROOT, 'mcu_cmd.h')
raw, crlf = load(p)
t = raw.replace(b'\r\n', b'\n').decode('gbk')
if 'Cmd_SendStatus' not in t:
    a = 'void Cmd_ExecSub('
    if t.count(a) != 1:
        # 退化: 在最后一个 #endif 前插
        a = '#endif'
        if t.count(a) != 1:
            raise SystemExit('mcu_cmd.h anchor')
        t = t.replace(a, 'void Cmd_SendStatus(void);   /* 立即回一帧状态(主循环 80ms 调一次) */\n\n#endif', 1)
    else:
        t = t.replace(a, 'void Cmd_SendStatus(void);   /* 立即回一帧状态(主循环 80ms 调一次) */\n' + a, 1)
    save(p, t, crlf)
    print('mcu_cmd.h: 声明')

# ---------------- main.c ----------------
p = os.path.join(ROOT, 'main.c')
raw, crlf = load(p)
t = raw.replace(b'\r\n', b'\n').decode('gbk')
if 'Cmd_SendStatus' not in t:
    a = '            Link_TxTick();'
    if t.count(a) != 1:
        raise SystemExit('main Link_TxTick anchor=%d' % t.count(a))
    add = (a + '\n'
           '            {   /* 80ms 周期上报状态, 让 H723 能看到流程 step 变化 */\n'
           '                static uint8_t s_st_tick = 0;\n'
           '                if (++s_st_tick >= 8u) { s_st_tick = 0; Cmd_SendStatus(); }\n'
           '            }')
    t = t.replace(a, add, 1)
    save(p, t, crlf)
    print('main.c: 80ms 周期 Cmd_SendStatus()')
