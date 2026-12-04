# -*- coding: utf-8 -*-
"""apply72: 按用户实测值重写位姿宏 + 行驶/收拢两个位姿
   槽位: A{500,400,700}  Yaw{-121.5,-98,-74}  夹取 B=16000  放上 B=18000
   环面 B=0   叠放 B=9000   抬起 B=20000
   行驶避让 A=4000/B=20000/-115   收拢 A=1000/B=20000/-115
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


def replace_func(t, sig, body):
    i = t.find(sig)
    if i < 0:
        raise SystemExit('func not found: ' + sig)
    j = t.find('{', i)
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
    return t[:i] + body + t[k + 1:]


# ---------------- Task.h : 宏区块整体重写 ----------------
p = os.path.join(INC, 'Task.h')
raw, crlf = load(p)
t = raw.replace(b'\r\n', b'\n').decode('gbk')

START = '/* ===================== 占位数据(改这里) ===================== */'
END = '/* 夹爪档位(见 Arm.h)'
i = t.find(START)
j = t.find(END)
if i < 0 or j < 0 or j < i:
    raise SystemExit('Task.h 宏区块锚点找不到')

NEWM = '''/* ===================== 实测位姿数据 ===================== */
/* 轴范围: A 0~6500 步, B 0~20000 步, Yaw -130~+130 度 */

/* ---- ① 车上 3 个物料槽口(水平位置: A 与 Yaw 每个槽都不同) ---- */
#define POS_SLOT_A0         500         /* 1 号槽 A */
#define POS_SLOT_A1         400         /* 2 号槽 A */
#define POS_SLOT_A2         700         /* 3 号槽 A */
#define POS_SLOT_YAW0    (-121.5f)      /* 1 号槽 Yaw(度) */
#define POS_SLOT_YAW1    (-98.0f)       /* 2 号槽 Yaw */
#define POS_SLOT_YAW2    (-74.0f)       /* 3 号槽 Yaw */

/* ---- ② 槽位的两个高度 ---- */
#define POS_SLOT_B_GRAB  16000          /* 从车上夹取物料时的 B */
#define POS_SLOT_B_PUT   18000          /* 把物料放到车上时的 B */

/* ---- ③ 放置高度 ---- */
#define POS_RING_B           0          /* 放到环面时的 B */
#define POS_STACK_B       9000          /* 叠在第二层(另一个物料上方)时的 B */

/* ---- ④ 抬起高度(动作做完一律回到 20000) ---- */
#define POS_B_LIFT       20000

/* ---- ⑤ 行驶避让位 / 上电收拢位 ---- */
#define POS_TRAVEL_A      4000          /* 发车后行驶时 A 保持在 4000 */
#define POS_RETRACT_A     1000          /* 上电回零后 A 收回到 1000 */
#define POS_HOME_B       20000
#define POS_HOME_YAW   (-115.0f)

/* ---- 夹取物料区(转盘): 到位后 B 降到 16000 抓料(由 F103 AutoPickup 内部执行) ---- */
#define POS_TURNTABLE_B  16000

/* ---- 视觉 ---- */
#define CAM_DEADZONE_PX      12         /* 稳定死区(像素) */
#define CAM_STABLE_MS       300         /* 连续稳定时间(ms) */
#define CAM_TRACK_TO_MS    8000         /* 等稳定超时(ms) */

/* ---- 超时 ---- */
#define T_FLOW_MS         90000u        /* F103 整段流程超时 */
#define T_MOVE_MS          8000u        /* 单次三轴移动超时 */
#define T_RING_MS         25000u        /* 单圆对准/放料超时 */
#define T_GRIP_MS           800u        /* 夹爪动作等待 */

'''
t = t[:i] + NEWM + t[j:]

# 声明: 加 Task_Travel / Task_Retract, 去掉旧的 Task_Home 语义说明
if 'Task_Travel' not in t:
    t = t.replace('void    Task_Home(void);                       /* 回待机位 */',
                  'void    Task_Home(void);                        /* 行驶避让位 A4000/B20000/-115 */\n'
                  'void    Task_Retract(void);                     /* 收拢位 A1000/B20000/-115 */')
save(p, t, crlf)
print('Task.h: 实测位姿宏写入')

# ---------------- Task.c ----------------
p = os.path.join(SRC, 'Task.c')
raw, crlf = load(p)
t = raw.replace(b'\r\n', b'\n').decode('gbk')

# Task_Home -> 行驶避让位; 新增 Task_Retract
t = replace_func(t, 'void Task_Home(void)',
                 'void Task_Home(void)\n'
                 '{\n'
                 '    /* 行驶避让位: 发车后 A 保持 4000 */\n'
                 '    s_flow_chk("travel", s_move(POS_TRAVEL_A, POS_HOME_B, POS_HOME_YAW, T_MOVE_MS));\n'
                 '}\n')

if 'void Task_Retract(void)' not in t:
    i = t.find('void Task_Home(void)')
    j = t.find('\n}', i) + 2
    t = t[:j] + ('\nvoid Task_Retract(void)\n'
                  '{\n'
                  '    /* 收拢位: 上电回零后 / 收车时 */\n'
                  '    s_flow_chk("retract", s_move(POS_RETRACT_A, POS_HOME_B, POS_HOME_YAW, T_MOVE_MS));\n'
                  '}\n') + t[j:]

# Task_TakeFromSlot: 夹取高度 16000 + 每槽独立 Yaw
t = replace_func(t, 'void Task_TakeFromSlot(uint8_t slot)',
                 'void Task_TakeFromSlot(uint8_t slot)\n'
                 '{\n'
                 '    uint32_t a = POS_SLOT_A0;\n'
                 '    float    y = POS_SLOT_YAW0;\n'
                 '    if (slot == 1u) { a = POS_SLOT_A1; y = POS_SLOT_YAW1; }\n'
                 '    if (slot >= 2u) { a = POS_SLOT_A2; y = POS_SLOT_YAW2; }\n'
                 '\n'
                 '    printf("#   取车上第%u号槽 (A=%lu B=%u Yaw=%.1f)\\r\\n",\n'
                 '           slot + 1u, (unsigned long)a, (unsigned)POS_SLOT_B_GRAB, (double)y);\n'
                 '    s_flow_chk("slot", s_move(a, POS_SLOT_B_GRAB, y, T_MOVE_MS));\n'
                 '    s_grip(ARM_GRIP_CLAMPED);\n'
                 '    s_lift();\n'
                 '}\n')

# Task_PutBackToSlot: 放上高度 18000
t = replace_func(t, 'void Task_PutBackToSlot(uint8_t slot)',
                 'void Task_PutBackToSlot(uint8_t slot)\n'
                 '{\n'
                 '    uint32_t a = POS_SLOT_A0;\n'
                 '    float    y = POS_SLOT_YAW0;\n'
                 '    if (slot == 1u) { a = POS_SLOT_A1; y = POS_SLOT_YAW1; }\n'
                 '    if (slot >= 2u) { a = POS_SLOT_A2; y = POS_SLOT_YAW2; }\n'
                 '\n'
                 '    s_flow_chk("putback", s_move(a, POS_SLOT_B_PUT, y, T_MOVE_MS));\n'
                 '    s_grip(ARM_GRIP_OPEN);\n'
                 '    s_lift();\n'
                 '}\n')

# case 9 用收拢位
t = t.replace('        Task_Home();\n        break;\n\n    default:',
              '        Task_Retract();\n        break;\n\n    default:')
save(p, t, crlf)
print('Task.c: 槽位/Yaw/高度 + Task_Retract + case9')
