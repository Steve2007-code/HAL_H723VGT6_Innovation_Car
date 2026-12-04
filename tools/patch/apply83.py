# -*- coding: utf-8 -*-
"""apply83:
   1) Arm_MoveYaw: 等待窗口用满 timeout_ms(原来按理论时间估, 必然超时), 超时打印实际值
   2) s_ring_cmd: 每秒打印一次进度(step/dx/dy), 便于看摄像头有没有看到圆
"""
import os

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


p = os.path.join(SRC, 'Arm.c')
raw, crlf = load(p)
t = raw.replace(b'\r\n', b'\n').decode('gbk')

# 1) 等待窗口: 用满 timeout_ms
t = rep(t,
        '    err = fabsf(yaw_deg - p.yaw_act);\n'
        '    t_est = (uint32_t)(err / deg_per_s * 1000.0f) + 300u;\n'
        '    if (t_est > (uint32_t)timeout_ms) t_est = (uint32_t)timeout_ms;',
        '    /* 等待窗口直接给满: 原来按 err/deg_per_s 估, 转台有斜坡/延迟, 必然误判超时 */\n'
        '    err = fabsf(yaw_deg - p.yaw_act);\n'
        '    (void)err; (void)t_est;\n'
        '    t_est = (uint32_t)timeout_ms;',
        'y1')

# 2) 超时打印实际角度
t = rep(t,
        '    if (cnt < ARM_STABLE_CNT) return ARM_E_TIMEOUT;',
        '    if (cnt < ARM_STABLE_CNT)\n'
        '    {\n'
        '        if (Link_GetArmStat(s_st, 16))\n'
        '            printf("#   yaw 超时: yact=%.1f  目标=%.1f\\r\\n",\n'
        '                   (double)s_st[3] * 0.05729578, (double)yaw_deg);\n'
        '        return ARM_E_TIMEOUT;\n'
        '    }',
        'y2')

# 3) s_ring_cmd 每秒打印进度
t = rep(t,
        '        HAL_Delay(10);\n'
        '    }\n'
        '    return seen ? ARM_E_TIMEOUT : ARM_E_NOACK;',
        '        {\n'
        '            static uint32_t s_dbg_ms = 0;\n'
        '            if ((uint32_t)(HAL_GetTick() - s_dbg_ms) >= 1000u)\n'
        '            {\n'
        '                s_dbg_ms = HAL_GetTick();\n'
        '                if (Link_GetArmStat(s_st, 16))\n'
        '                    printf("#   ring%d step=%ld dx=%ld dy=%ld (seen=%u)\\r\\n",\n'
        '                           ring, (long)s_st[6], (long)s_st[7], (long)s_st[8],\n'
        '                           (unsigned)seen);\n'
        '            }\n'
        '        }\n'
        '        HAL_Delay(10);\n'
        '    }\n'
        '    return seen ? ARM_E_TIMEOUT : ARM_E_NOACK;',
        'y3')

save(p, t, crlf)
print('Arm.c: yaw 满窗口 + 超时打印 + ring 进度打印')
