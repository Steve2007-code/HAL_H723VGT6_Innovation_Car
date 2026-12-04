# -*- coding: utf-8 -*-
"""apply89: Stop6 抓料用任务码第 3 组
   F103 auto_pickup.c: 加 s_group_off + AutoPickup_SetGroup(batch)
   F103 mcu_cmd.c   : case 20 = 设置用第几批(1/2)
   H723 Arm.c/h     : Arm_PickupAll(batch, timeout) 先发 M,20 再 M,12
   H723 Task.c      : Task_PickupAll(batch); n=3 -> 1, n=6 -> 2
"""
import os

F103 = 'CMSIS _F103C8T6_Cartesian_Robot'
INC = os.path.join('HAL_H723VGT6_Innovation_Car', 'MDK-ARM', 'USER', 'inc')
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


# ---------------- F103 auto_pickup.c ----------------
p = os.path.join(F103, 'auto_pickup.c')
raw, crlf = load(p)
t = raw.replace(b'\r\n', b'\n').decode('gbk')

t = rep(t, 'static uint8_t pu_parse_task(void)\n{\n    uint8_t i;\n',
        '/* 0 = 用第1组(批1), 8 = 用第3组(批2) */\n'
        'static uint8_t s_group_off = 0;\n'
        '\n'
        'void AutoPickup_SetGroup(uint8_t batch)\n'
        '{\n'
        '    s_group_off = (batch == 2u) ? 8u : 0u;\n'
        '}\n'
        '\n'
        'static uint8_t pu_parse_task(void)\n'
        '{\n'
        '    uint8_t i;\n', 'p1')

t = rep(t, '        char c = g_qr_code[i];',
        '        char c = g_qr_code[s_group_off + i];', 'p2')
save(p, t, crlf)
print('auto_pickup.c: 批次选择')

# ---------------- F103 auto_pickup.h ----------
p = os.path.join(F103, 'auto_pickup.h')
raw, crlf = load(p)
t = raw.replace(b'\r\n', b'\n').decode('gbk')
if 'AutoPickup_SetGroup' not in t:
    t = rep(t, 'void     AutoPickup_Start(void);',
            'void     AutoPickup_Start(void);\n'
            '/* batch=1 -> 用任务码第1组颜色, batch=2 -> 用第3组 */\n'
            'void     AutoPickup_SetGroup(uint8_t batch);', 'ph')
    save(p, t, crlf)
    print('auto_pickup.h: 声明')

# ---------------- F103 mcu_cmd.c: case 20 ----------------
p = os.path.join(F103, 'mcu_cmd.c')
raw, crlf = load(p)
t = raw.replace(b'\r\n', b'\n').decode('gbk')
if 'case 20:' not in t:
    t = rep(t, '    case 19:',
            '    case 20:                                    /* \u8bbe\u7f6e AutoPickup \u7528\u7b2c\u51e0\u6279\u989c\u8272(1/2) */\n'
            '        if (n >= 1) AutoPickup_SetGroup((uint8_t)v[0]);\n'
            '        break;\n'
            '\n'
            '    case 19:', 'c20')
    t = t.replace('if (sub >= 1 && sub <= 19)', 'if (sub >= 1 && sub <= 20)')
    save(p, t, crlf)
    print('mcu_cmd.c: case 20 + sub<=20')

# ---------------- H723 Arm.h ----------------
p = os.path.join(INC, 'Arm.h')
raw, crlf = load(p)
t = raw.replace(b'\r\n', b'\n').decode('gbk')
t = rep(t, 'ArmErr  Arm_PickupAll(uint32_t timeout_ms);',
        'ArmErr  Arm_PickupAll(uint8_t batch, uint32_t timeout_ms);   /* batch=1/2 */', 'ah')
save(p, t, crlf)
print('Arm.h: Arm_PickupAll(batch, timeout)')

# ---------------- H723 Arm.c ----------------
p = os.path.join(SRC, 'Arm.c')
raw, crlf = load(p)
t = raw.replace(b'\r\n', b'\n').decode('gbk')
t = rep(t, 'ArmErr Arm_PickupAll(uint32_t timeout_ms) { return s_flow(12, timeout_ms); }',
        'ArmErr Arm_PickupAll(uint8_t batch, uint32_t timeout_ms)\n'
        '{\n'
        '    Link_SendM(20, (int32_t)(batch == 2u ? 2 : 1), 0, 2);   /* M,20,batch */\n'
        '    HAL_Delay(30);\n'
        '    return s_flow(12, timeout_ms);                          /* M,12 */\n'
        '}', 'ac')
save(p, t, crlf)
print('Arm.c: Arm_PickupAll(batch)')

# ---------------- H723 Task.c ----------------
p = os.path.join(SRC, 'Task.c')
raw, crlf = load(p)
t = raw.replace(b'\r\n', b'\n').decode('gbk')
t = rep(t, 'void Task_PickupAll(void)',
        'void Task_PickupAll(uint8_t batch)', 't1')
t = rep(t, '    s_flow_chk("AutoPickup", Arm_PickupAll(T_FLOW_MS));',
        '    s_flow_chk("AutoPickup", Arm_PickupAll(batch, T_FLOW_MS));', 't2')
t = t.replace('    case 3:\n        Task_PickupAll();', '    case 3:\n        Task_PickupAll(1);   /* 批1: 任务码第1组颜色 */')
t = t.replace('    case 6:\n        Task_PickupAll();', '    case 6:\n        Task_PickupAll(2);   /* 批2: 任务码第3组颜色 */')
save(p, t, crlf)
print('Task.c: PickupAll(batch) + case3/6')

# Task.h 声明
p = os.path.join(INC, 'Task.h')
raw, crlf = load(p)
t = raw.replace(b'\r\n', b'\n').decode('gbk')
t = t.replace('void    Task_PickupAll(void);', 'void    Task_PickupAll(uint8_t batch);')
save(p, t, crlf)
print('Task.h: 声明')
