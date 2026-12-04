# -*- coding: utf-8 -*-
"""apply67: 任务码从 F103 传到 H723
   F103 mcu_link.c: S 帧末尾追加 4 个组(从 g_qr_code 解析), 变成 15 个字段
   H723 Link.c    : 解析上限 14->20, s_arm[11]->[16], 收下 4 个组
   H723 Arm.h/.c  : ArmPos_t 增加 code[4]
   H723 Task.c    : Task_SyncMissionFromArm(), Task_Poll 里自动同步
   H723 Debug.c   : ARM 打印数组放大 + 显示 4 个组
"""
import os

F103 = 'CMSIS _F103C8T6_Cartesian_Robot'
SRC = os.path.join('HAL_H723VGT6_Innovation_Car', 'MDK-ARM', 'USER', 'src')
INC = os.path.join('HAL_H723VGT6_Innovation_Car', 'MDK-ARM', 'USER', 'inc')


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


# ================= F103: mcu_link.c =================
p = os.path.join(F103, 'mcu_link.c')
raw, crlf = load(p)
t = raw.replace(b'\r\n', b'\n').decode('gbk')

if 'qr_scan.h' not in t:
    t = rep(t, '#include "mcu_link.h"', '#include "mcu_link.h"\n#include "qr_scan.h"', 'f-inc')

# 解析 g_qr_code 的第 idx 组(15 字符: 3+'+'+3+'+'+3+'+'+3)
helper = '''
/* 从 g_qr_code 里取第 idx 组(0..3)的三位数字, 没有就返回 0 */
static int32_t s_qr_group(uint8_t idx)
{
    uint8_t i = (uint8_t)(idx * 4u);
    int32_t v = 0;
    uint8_t k;
    if (g_qr_code[i] == 0) return 0;
    for (k = 0; k < 3u; k++)
    {
        char c = g_qr_code[i + k];
        if (c < '0' || c > '9') return 0;
        v = v * 10 + (c - '0');
    }
    return v;
}

'''
t = rep(t, 'void Link_SendStatus(int32_t apos', helper + 'void Link_SendStatus(int32_t apos', 'f-helper')

t = rep(t,
        '    p = i2s(p, kcode);*p++ = \',\';\n'
        '    p = i2s(p, lost);\n'
        "    *p++ = '>';",
        '    p = i2s(p, kcode);*p++ = \',\';\n'
        '    p = i2s(p, lost);  *p++ = \',\';\n'
        '    /* 任务码 4 组(3 位十进制), 让 H723 也能知道颜色/环号 */\n'
        '    p = i2s(p, s_qr_group(0)); *p++ = \',\';\n'
        '    p = i2s(p, s_qr_group(1)); *p++ = \',\';\n'
        '    p = i2s(p, s_qr_group(2)); *p++ = \',\';\n'
        '    p = i2s(p, s_qr_group(3));\n'
        "    *p++ = '>';",
        'f-frame')
save(p, t, crlf)
print('F103 mcu_link.c: S 帧 +4 组')

# ================= H723: Link.c =================
p = os.path.join(SRC, 'Link.c')
raw, crlf = load(p)
t = raw.replace(b'\r\n', b'\n').decode('gbk')

t = rep(t, 'static volatile int32_t s_arm[11];', 'static volatile int32_t s_arm[16];', 'h-arm')
t = rep(t, 'uint8_t i, n = 11;', 'uint8_t i, n = 16;', 'h-n')
t = rep(t, '    int32_t v[14];               /* S 帧最多 11 字段',
        '    int32_t v[20];               /* S 帧最多 15 字段', 'h-v')
t = rep(t, 'nf = s_parse_cmd_ints(body, &cmd, v, 14);',
        'nf = s_parse_cmd_ints(body, &cmd, v, 20);', 'h-parse')
t = rep(t,
        '            s_arm[10]= (nf >= 11u) ? v[10] : -1;     /* F103 的读到的 K 码 */',
        '            s_arm[10]= (nf >= 11u) ? v[10] : -1;     /* F103 的读到的 K 码 */\n'
        '            s_arm[11]= (nf >= 12u) ? v[11] : 0;      /* 任务码第1组 */\n'
        '            s_arm[12]= (nf >= 13u) ? v[12] : 0;      /* 第2组 */\n'
        '            s_arm[13]= (nf >= 14u) ? v[13] : 0;      /* 第3组 */\n'
        '            s_arm[14]= (nf >= 15u) ? v[14] : 0;      /* 第4组 */\n'
        '            s_arm[15]= 0;',
        'h-fields')
save(p, t, crlf)
print('H723 Link.c: 收 4 组')

# ================= H723: Arm.h =================
p = os.path.join(INC, 'Arm.h')
raw, crlf = load(p)
t = raw.replace(b'\r\n', b'\n').decode('gbk')
t = rep(t,
        '    int32_t  step;          /* F103 当前流程步号, 0 = 没有流程 */',
        '    int32_t  step;          /* F103 当前流程步号, 0 = 没有流程 */\n'
        '    int32_t  code[4];       /* 任务码 4 组(每组 3 位十进制的数值), 全 0 = F103 还没读到 */',
        'ha-code')
t = rep(t, 'void    Arm_Init(void);',
        'void    Arm_Init(void);\n'
        '/* 从 F103 读任务码 4 组; 1 = 拿到了 */\n'
        'uint8_t Arm_GetMissionCode(int32_t out[4], uint16_t timeout_ms);', 'ha-decl')
save(p, t, crlf)
print('Arm.h: code[4] + Arm_GetMissionCode')

# ================= H723: Arm.c =================
p = os.path.join(SRC, 'Arm.c')
raw, crlf = load(p)
t = raw.replace(b'\r\n', b'\n').decode('gbk')
t = rep(t,
        '    p->step = s_st[6];',
        '    p->step = s_st[6];\n'
        '    p->code[0] = s_st[11];\n'
        '    p->code[1] = s_st[12];\n'
        '    p->code[2] = s_st[13];\n'
        '    p->code[3] = s_st[14];',
        'ac-code')
t = t.replace('Link_GetArmStat(s_st, 11)', 'Link_GetArmStat(s_st, 16)')
add = '''
/* 从 F103 取任务码 4 组(等它读到二维码) */
uint8_t Arm_GetMissionCode(int32_t out[4], uint16_t timeout_ms)
{
    ArmPos_t p;
    uint32_t t0 = HAL_GetTick();
    uint8_t  i;

    if (out == NULL) return 0;
    while ((uint32_t)(HAL_GetTick() - t0) < (uint32_t)timeout_ms)
    {
        if (s_query(&p, 300u) == ARM_OK)
        {
            if (p.code[0] > 0 && p.code[1] > 0 && p.code[2] > 0 && p.code[3] > 0)
            {
                for (i = 0; i < 4u; i++) out[i] = p.code[i];
                return 1;
            }
        }
        HAL_Delay(100);
    }
    return 0;
}
'''
t = t.rstrip('\n') + '\n' + add
save(p, t, crlf)
print('Arm.c: Arm_GetMissionCode')

# ================= H723: Task.c =================
p = os.path.join(SRC, 'Task.c')
raw, crlf = load(p)
t = raw.replace(b'\r\n', b'\n').decode('gbk')
add = '''
/* 从 F103 同步任务码(4 组数值) -> "542+321+425+213" 形式 */
void Task_SyncMissionFromArm(void)
{
    int32_t g[4];
    char    s[20];
    uint8_t i;

    if (Task_MissionOK()) return;                 /* 已经有了就不重复问 */
    if (!Arm_GetMissionCode(g, 1200u)) return;    /* F103 还没读到二维码 */

    for (i = 0; i < 4u; i++)
    {
        char t3[4];
        uint8_t k;
        int32_t v = g[i];
        if (v < 0) v = 0;
        if (v > 999) v = 999;
        t3[0] = (char)('0' + (v / 100) % 10);
        t3[1] = (char)('0' + (v / 10) % 10);
        t3[2] = (char)('0' + v % 10);
        t3[3] = 0;
        for (k = 0; k < 3u; k++) s[i * 4u + k] = t3[k];
        if (i < 3u) s[i * 4u + 3u] = '+';
    }
    s[15] = 0;
    Task_SetMissionCode(s);
}
'''
t = t.rstrip('\n') + '\n' + add
t = rep(t,
        '    if (!Nav_TakeTaskEvent(&n, &wp, &x, &y)) return;',
        '    if (!Nav_TakeTaskEvent(&n, &wp, &x, &y)) return;\n\n'
        '    Task_SyncMissionFromArm();       /* 每站同步一次任务码(F103 读到就有) */',
        'tc-sync')
save(p, t, crlf)
print('Task.c: Task_SyncMissionFromArm + 每站同步')

# Task.h 声明
p = os.path.join(INC, 'Task.h')
raw, crlf = load(p)
t = raw.replace(b'\r\n', b'\n').decode('gbk')
t = rep(t, 'uint8_t     Task_MissionOK(void);',
        'uint8_t     Task_MissionOK(void);\nvoid        Task_SyncMissionFromArm(void);   /* 从 F103 取任务码 */',
        'th-sync')
save(p, t, crlf)
print('Task.h: decl')

# ================= H723: Debug.c 打印 =================
p = os.path.join(SRC, 'Debug.c')
raw, crlf = load(p)
t = raw.replace(b'\r\n', b'\n').decode('gbk')
t = t.replace('        int32_t st[11];', '        int32_t st[16];')
t = t.replace('if (Link_GetArmStat(st, 11))', 'if (Link_GetArmStat(st, 16))')
save(p, t, crlf)
print('Debug.c: st[16]')
