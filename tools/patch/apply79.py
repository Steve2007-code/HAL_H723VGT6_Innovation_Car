# -*- coding: utf-8 -*-
"""apply79: Arm.c s_ring_cmd 快速失败 —— F103 没启动圆流程时 2.5s 就报错并提示"""
import os

p = os.path.join('HAL_H723VGT6_Innovation_Car', 'MDK-ARM', 'USER', 'src', 'Arm.c')
raw = open(p, 'rb').read()
crlf = b'\r\n' in raw
t = raw.replace(b'\r\n', b'\n').decode('gbk')

OLD = ('        HAL_Delay(10);\n'
       '    }\n'
       '    return seen ? ARM_E_TIMEOUT : ARM_E_NOACK;\n'
       '}\n'
       '\n'
       'ArmErr Arm_RingAlign')
NEW = ('        /* 2.5s 内 F103 没报 step>=100: 它根本没跑圆流程(固件没烧/没连上) */\n'
       '        if (!seen && (uint32_t)(HAL_GetTick() - t0) > 2500u)\n'
       '        {\n'
       '            printf("#   !! F103 没启动圆流程 <<M %ld %u>>\\r\\n", (long)sub, ring);\n'
       '            printf("#      检查 F103 固件是否含 auto_ring(M,15/16/17) 并已重烧\\r\\n");\n'
       '            return ARM_E_NOACK;\n'
       '        }\n'
       '        HAL_Delay(10);\n'
       '    }\n'
       '    return seen ? ARM_E_TIMEOUT : ARM_E_NOACK;\n'
       '}\n'
       '\n'
       'ArmErr Arm_RingAlign')

if OLD not in t:
    raise SystemExit('s_ring_cmd 结尾锚点不匹配')
t = t.replace(OLD, NEW, 1)

open(p, 'wb').write(t.replace('\n', '\r\n').encode('gbk') if crlf else t.encode('gbk'))
print('Arm.c: s_ring_cmd 快速失败')
