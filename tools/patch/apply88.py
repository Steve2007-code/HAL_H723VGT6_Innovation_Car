# -*- coding: utf-8 -*-
"""apply88: 加速
   - Arm.c/h: 新增 Arm_MoveA_NQ / Arm_MoveB_NQ (不先查询, 直接下发+等到位)
   - Task.c : s_safe / s_lift / TakeFromSlot / PutBackToSlot 全部改用 _NQ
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


def rep(t, a, b, tag):
    if t.count(a) != 1:
        raise SystemExit('%s anchor=%d' % (tag, t.count(a)))
    return t.replace(a, b, 1)


# ---------------- Arm.h 声明 ----------------
p = os.path.join(INC, 'Arm.h')
raw, crlf = load(p)
t = raw.replace(b'\r\n', b'\n').decode('gbk')
if 'Arm_MoveA_NQ' not in t:
    t = rep(t, 'ArmErr  Arm_MoveB  (uint32_t b, uint16_t pps, uint16_t timeout_ms);',
            'ArmErr  Arm_MoveB  (uint32_t b, uint16_t pps, uint16_t timeout_ms);\n'
            '/* 快速版: 不先查询(省 100~300ms 往返), 直接下发并等到位 */\n'
            'ArmErr  Arm_MoveA_NQ(uint32_t a, uint16_t pps, uint16_t timeout_ms);\n'
            'ArmErr  Arm_MoveB_NQ(uint32_t b, uint16_t pps, uint16_t timeout_ms);',
            'h1')
    save(p, t, crlf)
    print('Arm.h: _NQ 声明')

# ---------------- Arm.c 实现 ----------------
p = os.path.join(SRC, 'Arm.c')
raw, crlf = load(p)
t = raw.replace(b'\r\n', b'\n').decode('gbk')
if 'Arm_MoveA_NQ' not in t:
    IMPL = '''
/*==========================================================================
 * 快速版: 不先查询, 直接下发再等到位 (省掉每次 M,9 的往返)
 * 前提: 调用者知道当前位置合理; 到位仍以 F103 回报的位置为准
 *==========================================================================*/
static ArmErr s_wait_axis(int which, uint32_t target, uint16_t timeout_ms)
{
    uint32_t t0 = HAL_GetTick();
    uint8_t  cnt = 0;

    while ((uint32_t)(HAL_GetTick() - t0) < (uint32_t)timeout_ms)
    {
        Link_Poll();
        if (Link_GetArmStat(s_st, 16))
        {
            uint32_t v = (which == 0)
                       ? ((s_st[0] < 0) ? 0u : (uint32_t)s_st[0])
                       : ((s_st[1] < 0) ? 0u : (uint32_t)s_st[1]);
            if (s_absdiff(target, v) <= ARM_TOL_STEP)
            {
                if (++cnt >= ARM_STABLE_CNT) return ARM_OK;
            }
            else cnt = 0;
        }
        HAL_Delay(10);
    }
    return ARM_E_NOSYNC;
}

ArmErr Arm_MoveA_NQ(uint32_t a, uint16_t pps, uint16_t timeout_ms)
{
    if (a > ARM_A_MAX) a = ARM_A_MAX;
    if (pps == 0u || pps > ARM_PPS_MAX) pps = ARM_A_PPS_DEF;
    Link_SendM(1, (int32_t)a, (int32_t)pps, 3);
    return s_wait_axis(0, a, timeout_ms);
}

ArmErr Arm_MoveB_NQ(uint32_t b, uint16_t pps, uint16_t timeout_ms)
{
    if (b > ARM_B_MAX) b = ARM_B_MAX;
    if (pps == 0u || pps > ARM_PPS_MAX) pps = ARM_B_PPS_DEF;
    Link_SendM(2, (int32_t)b, (int32_t)pps, 3);
    return s_wait_axis(1, b, timeout_ms);
}
'''
    t = t.rstrip('\n') + '\n' + IMPL
    save(p, t, crlf)
    print('Arm.c: _NQ 实现')

# ---------------- Task.c 改用 _NQ ----------------
p = os.path.join(SRC, 'Task.c')
raw, crlf = load(p)
t = raw.replace(b'\r\n', b'\n').decode('gbk')
n = 0
for a, b in [
    ('Arm_MoveB(POS_HOME_B, ARM_PPS_DEF, T_MOVE_MS)',        'Arm_MoveB_NQ(POS_HOME_B, ARM_PPS_DEF, T_MOVE_MS)'),
    ('Arm_MoveA(POS_TRAVEL_A, ARM_PPS_DEF, T_MOVE_MS)',      'Arm_MoveA_NQ(POS_TRAVEL_A, ARM_PPS_DEF, T_MOVE_MS)'),
    ('Arm_MoveB(POS_B_LIFT, ARM_PPS_DEF, T_MOVE_MS)',        'Arm_MoveB_NQ(POS_B_LIFT, ARM_PPS_DEF, T_MOVE_MS)'),
    ('Arm_MoveA(a, ARM_PPS_DEF, T_MOVE_MS)',                 'Arm_MoveA_NQ(a, ARM_PPS_DEF, T_MOVE_MS)'),
    ('Arm_MoveB(POS_SLOT_B_GRAB, ARM_PPS_DEF, T_MOVE_MS)',   'Arm_MoveB_NQ(POS_SLOT_B_GRAB, ARM_PPS_DEF, T_MOVE_MS)'),
    ('Arm_MoveB(POS_SLOT_B_PUT, ARM_PPS_DEF, T_MOVE_MS)',    'Arm_MoveB_NQ(POS_SLOT_B_PUT, ARM_PPS_DEF, T_MOVE_MS)'),
    ('Arm_MoveB(POS_HOME_B, ARM_B_PPS_DEF, T_MOVE_MS)',      'Arm_MoveB_NQ(POS_HOME_B, ARM_B_PPS_DEF, T_MOVE_MS)'),
    ('Arm_MoveB(POS_SCAN_B, ARM_B_PPS_DEF, T_MOVE_MS)',      'Arm_MoveB_NQ(POS_SCAN_B, ARM_B_PPS_DEF, T_MOVE_MS)'),
    ('Arm_MoveB(POS_STACK_B, ARM_PPS_DEF, T_MOVE_MS)',       'Arm_MoveB_NQ(POS_STACK_B, ARM_PPS_DEF, T_MOVE_MS)'),
]:
    c = t.count(a)
    if c:
        t = t.replace(a, b)
        n += c
save(p, t, crlf)
print('Task.c: %d 处改用 _NQ' % n)
