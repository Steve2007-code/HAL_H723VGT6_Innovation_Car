# -*- coding: utf-8 -*-
"""apply71: 按"水平位置 / 高度 / 角度"三类重构标定量
   - 新增 s_lift(): 抬起 = 只升 B 到 POS_B_LIFT, A/Yaw 不动
   - 删除 POS_LIFT_A / POS_LIFT_YAW / POS_PICK_* / POS_TRAY_*
   - 删除废弃接口 Task_TakeFromCar / Task_PutBackToCar
   - Task.h 按用户思路重新分组注释
"""
import os
import re

INC = os.path.join('HAL_H723VGT6_Innovation_Car', 'MDK-ARM', 'USER', 'inc')
SRC = os.path.join('HAL_H723VGT6_Innovation_Car', 'MDK-ARM', 'USER', 'src')


def load(p):
    raw = open(p, 'rb').read()
    return raw, b'\r\n' in raw


def save(p, t, crlf):
    if crlf:
        t = t.replace('\r\n', '\n').replace('\n', '\r\n')
    open(p, 'wb').write(t.encode('gbk'))


def drop_func(t, sig):
    """删掉以 sig 开头的整个函数(含大括号)"""
    i = t.find(sig)
    if i < 0:
        return t
    j = t.find('{', i)
    if j < 0:
        raise SystemExit('brace? ' + sig)
    depth = 0
    k = j
    while k < len(t):
        if t[k] == '{':
            depth += 1
        elif t[k] == '}':
            depth -= 1
            if depth == 0:
                break
        k += 1
    # 连后面多余空行一起删
    end = k + 1
    while end < len(t) and t[end] in ' \t':
        end += 1
    if end < len(t) and t[end] == '\n':
        end += 1
    return t[:i] + t[end:]


# ---------------- Task.h ----------------
p = os.path.join(INC, 'Task.h')
raw, crlf = load(p)
t = raw.replace(b'\r\n', b'\n').decode('gbk')

# 删掉不再需要的宏
for name in ['POS_PICK_A', 'POS_PICK_B', 'POS_PICK_YAW',
             'POS_LIFT_A', 'POS_LIFT_YAW',
             'POS_TRAY_A', 'POS_TRAY_B', 'POS_TRAY_YAW']:
    t = re.sub(r'^#define ' + name + r' .*\n', '', t, flags=re.M)

# POS_LIFT_B -> POS_B_LIFT
t = t.replace('#define POS_LIFT_B       12000', '#define POS_B_LIFT       12000')

# 声明里删掉废弃接口
t = re.sub(r'^void\s+Task_TakeFromCar\(uint8_t color\);.*\n', '', t, flags=re.M)
t = re.sub(r'^void\s+Task_PutBackToCar\(void\);.*\n', '', t, flags=re.M)
save(p, t, crlf)
print('Task.h: 宏清理 + 废弃接口声明删除')

# ---------------- Task.c ----------------
p = os.path.join(SRC, 'Task.c')
raw, crlf = load(p)
t = raw.replace(b'\r\n', b'\n').decode('gbk')

# 1) 加 s_lift()
S_LIFT = (
    '/* 抬起: 只升 B 到抬起高度, A/Yaw 保持不动(避免多标两个量) */\n'
    'static void s_lift(void)\n'
    '{\n'
    '#if TASK_ENABLE_ARM_ACTIONS\n'
    '    (void)Arm_MoveB(POS_B_LIFT, ARM_PPS_DEF, T_MOVE_MS);\n'
    '#else\n'
    '    printf("#   dry: B up to %u\\r\\n", (unsigned)POS_B_LIFT);\n'
    '    HAL_Delay(20);\n'
    '#endif\n'
    '}\n\n'
)
anchor = '/* 从车上第 slot(0~2) 号槽取一件'
i = t.find(anchor)
if i < 0:
    raise SystemExit('TakeFromSlot comment not found')
t = t[:i] + S_LIFT + t[i:]

# 2) 所有 POS_LIFT_* 的移动换成 s_lift()
t = re.sub(r's_flow_chk\(\s*"[^"]*"\s*,\s*s_move\(POS_LIFT_A, POS_LIFT_B, POS_LIFT_YAW, T_MOVE_MS\)\);',
           's_lift();', t)

# 3) 删掉废弃函数
t = drop_func(t, 'void Task_TakeFromCar(uint8_t color)')
t = drop_func(t, 'void Task_PutBackToCar(void)')
save(p, t, crlf)
print('Task.c: s_lift() + 废弃函数删除')
