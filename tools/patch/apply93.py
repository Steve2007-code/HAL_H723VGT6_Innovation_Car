# -*- coding: utf-8 -*-
"""apply93: dry 模式下 Task_OnStop 直接返回 (只跑路线, 不跑任务流程)"""
import os

p = os.path.join('HAL_H723VGT6_Innovation_Car', 'MDK-ARM', 'USER', 'src', 'Task.c')
raw = open(p, 'rb').read()
crlf = b'\r\n' in raw
t = raw.replace(b'\r\n', b'\n').decode('gbk')

OLD = 'void Task_OnStop(uint8_t n)\n{\n    uint8_t i;\n'
NEW = ('void Task_OnStop(uint8_t n)\n'
       '{\n'
       '    uint8_t i;\n'
       '\n'
       '#if !TASK_ENABLE_ARM_ACTIONS\n'
       '    /* dry 模式: 不跑任何任务流程, 只打一行, 便于单独调车的走向 */\n'
       '    printf("#   [dry] station %u: arm not moved\\r\\n", n);\n'
       '    return;\n'
       '#endif\n')

if t.count(OLD) != 1:
    raise SystemExit('anchor=%d' % t.count(OLD))
t = t.replace(OLD, NEW, 1)

open(p, 'wb').write(t.replace('\n', '\r\n').encode('gbk') if crlf else t.encode('gbk'))
print('Task.c: dry 模式跳过任务流程')
