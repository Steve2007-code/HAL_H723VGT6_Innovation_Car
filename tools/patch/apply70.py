# -*- coding: utf-8 -*-
"""apply70: 车上 3 个槽位
   - Task.h: POS_SLOT_A0/A1/A2/B/YAW + Task_TakeFromSlot() 声明
   - Task.c: 实现 Task_TakeFromSlot(), 并把 case 里的 Task_TakeFromCar(Task_Color(...)) 换成 Task_TakeFromSlot(i)
"""
import os

INC = os.path.join('HAL_H723VGT6_Innovation_Car', 'MDK-ARM', 'USER', 'inc')
SRC = os.path.join('HAL_H723VGT6_Innovation_Car', 'MDK-ARM', 'USER', 'src')


def load(p):
    raw = open(p, 'rb').read()
    return raw, b'\r\n' in raw


def save(p, t, crlf):
    if crlf:
        t = t.replace('\r\n', '\n').replace('\n', '\r\n')
    open(p, 'wb').write(t.encode('gbk'))


def sub(t, a, b, tag):
    if t.count(a) != 1:
        raise SystemExit('%s anchor=%d' % (tag, t.count(a)))
    return t.replace(a, b, 1)


# ---------------- Task.h ----------------
p = os.path.join(INC, 'Task.h')
raw, crlf = load(p)
t = raw.replace(b'\r\n', b'\n').decode('gbk')

if 'POS_SLOT_A0' not in t:
    t = sub(t,
            '#define POS_TRAY_A        1000          /* 待填: 物料盘 A */',
            '#define POS_SLOT_A0       1000          /* 待填: 车上 1 号槽 A */\n'
            '#define POS_SLOT_A1       1000          /* 待填: 车上 2 号槽 A */\n'
            '#define POS_SLOT_A2       1000          /* 待填: 车上 3 号槽 A */\n'
            '#define POS_SLOT_B        3000          /* 待填: 车上槽位 B(三槽共用) */\n'
            '#define POS_SLOT_YAW       0.0f         /* 待填: 车上槽位 Yaw */\n\n'
            '#define POS_TRAY_A        1000          /* 待填: 物料盘 A */',
            'h-slot')

if 'Task_TakeFromSlot' not in t:
    t = sub(t,
            'void    Task_TakeFromCar(uint8_t color);        /* 从车上取一件(颜色 color) */',
            'void    Task_TakeFromCar(uint8_t color);        /* 从车上取一件(旧: 用 POS_PICK) */\n'
            'void    Task_TakeFromSlot(uint8_t slot);        /* ★ 从车上第 slot(0~2) 号槽取一件 */',
            'h-decl')
save(p, t, crlf)
print('Task.h ok')

# ---------------- Task.c ----------------
p = os.path.join(SRC, 'Task.c')
raw, crlf = load(p)
t = raw.replace(b'\r\n', b'\n').decode('gbk')

if 'void Task_TakeFromSlot' not in t:
    IMPL = (
        '/* 从车上第 slot(0~2) 号槽取一件: 固定位姿, 不走视觉 */\n'
        'void Task_TakeFromSlot(uint8_t slot)\n'
        '{\n'
        '    uint32_t a = POS_SLOT_A0;\n'
        '    if (slot == 1u) a = POS_SLOT_A1;\n'
        '    if (slot >= 2u) a = POS_SLOT_A2;\n'
        '\n'
        '    printf("#   取车上第%u号槽 (A=%lu)\\r\\n", slot + 1u, (unsigned long)a);\n'
        '    s_flow_chk("slot", s_move(a, POS_SLOT_B, POS_SLOT_YAW, T_MOVE_MS));\n'
        '    s_grip(ARM_GRIP_CLAMPED);\n'
        '    s_flow_chk("lift", s_move(POS_LIFT_A, POS_LIFT_B, POS_LIFT_YAW, T_MOVE_MS));\n'
        '}\n\n'
    )
    anchor = 'void Task_StackOnColor'
    i = t.find(anchor)
    if i < 0:
        raise SystemExit('Task_StackOnColor not found')
    t = t[:i] + IMPL + t[i:]

# case 里改成按槽位
pairs = [
    ('            Task_TakeFromCar(Task_Color(1, i));   /* 第1批第 i 件的颜色 */',
     '            Task_TakeFromSlot(i);                     /* 车上第 i 号槽 */'),
    ('            Task_TakeFromCar(Task_Color(2, i));   /* 第2批 */',
     '            Task_TakeFromSlot(i);                     /* 第2批第 i 件 */'),
    ('            Task_TakeFromCar(Task_Color(2, i));       /* 从车上取第2批第 i 件 */',
     '            Task_TakeFromSlot(i);                     /* 从车上取第2批第 i 件 */'),
]
for a, b in pairs:
    if t.count(a) == 1:
        t = t.replace(a, b, 1)
    elif t.count(a) > 1:
        t = t.replace(a, b)

# case 5 里那句没注释的也要换
a = '            Task_TakeFromCar(Task_Color(1, i));\n'
if a in t:
    t = t.replace(a, '            Task_TakeFromSlot(i);\n')

save(p, t, crlf)
print('Task.c ok')
