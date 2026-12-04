# -*- coding: utf-8 -*-
"""apply61: Arm 模块升级
   1) 夹爪宏按你确认的物理含义改：0=50夹紧 1=65松开 2=100大打开 3=130让开摄像头
   2) 新增霍夫圆相关: Arm_RingAlign / Arm_RingPlace / Arm_RingPick / Arm_RingClear / Arm_RingBusy
      (对应 F103 的 M,15/16/17/18；完成判据用 S 帧的 step: >=100 表示 auto_ring 在跑)
"""
import os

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


# ---------------- Arm.h ----------------
p = os.path.join(INC, 'Arm.h')
raw, crlf = load(p)
t = raw.replace(b'\r\n', b'\n').decode('gbk')

t = rep(t,
        '/* ---- 夹爪(舵机角度档位) 0=开50 1=小开65 2=合100 3=紧130 ---- */\n'
        '#define ARM_GRIP_OPEN        0\n'
        '#define ARM_GRIP_WIDE        1\n'
        '#define ARM_GRIP_CLOSE       2\n'
        '#define ARM_GRIP_TIGHT       3',
        '/* ---- 夹爪(舵机角度档位, 单位=度) ----\n'
        '   0 -> 50 度: 夹紧物料\n'
        '   1 -> 65 度: 松开\n'
        '   2 -> 100 度: 大打开\n'
        '   3 -> 130 度: 视觉识别时让开, 不遮挡摄像头 */\n'
        '#define ARM_GRIP_CLAMPED     0\n'
        '#define ARM_GRIP_OPEN        1\n'
        '#define ARM_GRIP_WIDE        2\n'
        '#define ARM_GRIP_CAM_CLEAR   3',
        'h-grip')

t = rep(t,
        'void    Arm_SetCamDz(int16_t px);\nint16_t Arm_GetCamDz(void);',
        '/* ---------- 地面霍夫圆 (F103 记录位姿, H723 只发号) ---------- */\n'
        '/* 对准第 ring 号圆(视觉), 并把到达的 A/Yaw 记进 F103 的表里 */\n'
        'ArmErr  Arm_RingAlign(uint8_t ring, uint16_t timeout_ms);\n'
        '/* 去记录的位姿并把物料放下(B 降->开爪->B 升) */\n'
        'ArmErr  Arm_RingPlace(uint8_t ring, uint16_t timeout_ms);\n'
        '/* 去记录的位姿并把物料取回(开爪下->夹紧->B 升) */\n'
        'ArmErr  Arm_RingPick(uint8_t ring, uint16_t timeout_ms);\n'
        '/* 清空圆位姿表 */\n'
        'ArmErr  Arm_RingClear(uint16_t timeout_ms);\n\n'
        'void    Arm_SetCamDz(int16_t px);\nint16_t Arm_GetCamDz(void);',
        'h-ring')
save(p, t, crlf)
print('Arm.h updated')

# ---------------- Arm.c ----------------
p = os.path.join(SRC, 'Arm.c')
raw, crlf = load(p)
t = raw.replace(b'\r\n', b'\n').decode('gbk')

add = '''
/*==========================================================================
 * 地面霍夫圆
 *   F103 侧 auto_ring.c 负责: 对准(视觉) -> 记录该圆的 A/Yaw -> 放料/取料
 *   S 帧的 step 约定: >=100 表示 auto_ring 正在跑(100+内部步号), 0 表示空闲
 *==========================================================================*/
#define ARM_RING_STEP_BASE   100

/* 发一条圆指令并等它跑完(step 从 >=100 回到 0) */
static ArmErr s_ring_cmd(int32_t sub, uint8_t ring, uint16_t timeout_ms)
{
    uint32_t t0 = HAL_GetTick();
    uint8_t  seen = 0;

    if (ring < 1u || ring > 3u) return ARM_E_PARAM;
    Link_SendM(sub, (int32_t)ring, 0, 2);

    while ((uint32_t)(HAL_GetTick() - t0) < (uint32_t)timeout_ms)
    {
        Link_Poll();
        if (Link_GetArmStat(s_st, 11))
        {
            int32_t step = s_st[6];
            if (step >= ARM_RING_STEP_BASE) seen = 1;      /* 已经跑起来 */
            else if (seen) return ARM_OK;                  /* 又回到 0 -> 完成 */
        }
        HAL_Delay(10);
    }
    return seen ? ARM_E_TIMEOUT : ARM_E_NOACK;
}

ArmErr Arm_RingAlign(uint8_t ring, uint16_t timeout_ms)
{
    return s_ring_cmd(15, ring, timeout_ms);      /* M,15,ring */
}

ArmErr Arm_RingPlace(uint8_t ring, uint16_t timeout_ms)
{
    return s_ring_cmd(16, ring, timeout_ms);      /* M,16,ring */
}

ArmErr Arm_RingPick(uint8_t ring, uint16_t timeout_ms)
{
    return s_ring_cmd(17, ring, timeout_ms);      /* M,17,ring */
}

ArmErr Arm_RingClear(uint16_t timeout_ms)
{
    uint32_t t0 = HAL_GetTick();
    Link_SendM(18, 0, 0, 1);                      /* M,18 = 清位姿表 */
    while ((uint32_t)(HAL_GetTick() - t0) < (uint32_t)timeout_ms)
    {
        Link_Poll();
        if (Link_GetArmStat(s_st, 11)) return ARM_OK;
        HAL_Delay(10);
    }
    return ARM_E_NOACK;
}
'''
t = t.rstrip('\n') + '\n' + add
save(p, t, crlf)
print('Arm.c ring APIs appended')
