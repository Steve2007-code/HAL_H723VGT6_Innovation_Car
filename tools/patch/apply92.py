# -*- coding: utf-8 -*-
"""apply92: Task_Poll 恢复内联(不再调用 Task_RunStation)
   - 避免 station 内再同步任务码(阻塞 1.2s 导致 why=8)
   - dry 模式完全不查询任务码
"""
import os

SRC = os.path.join('HAL_H723VGT6_Innovation_Car', 'MDK-ARM', 'USER', 'src')
p = os.path.join(SRC, 'Task.c')
raw = open(p, 'rb').read()
crlf = b'\r\n' in raw
t = raw.replace(b'\r\n', b'\n').decode('gbk')

NEW = '''void Task_Poll(void)
{
    uint8_t n = 0, wp = 0;
    float   x = 0.0f, y = 0.0f;

    if (!Nav_TakeTaskEvent(&n, &wp, &x, &y)) return;

    /* 只有需要真动作、且任务码还没拿到时才同步(避免主循环阻塞导致 why=8) */
#if TASK_ENABLE_ARM_ACTIONS
    if (!Task_MissionOK()) Task_SyncMissionFromArm();
#endif

    printf("# TASK n=%u  wp=%u  (%.0f,%.0f)\\r\\n", n, wp, x, y);

    Nav_HoldPause(1);
    Nav_TaskBusy(1);

    Task_OnStop(n);

    Nav_TaskBusy(0);
    Nav_HoldPause(0);
    printf("# TASK n=%u done -> resume\\r\\n", n);
}'''

i = t.find('void Task_Poll(void)')
if i < 0:
    raise SystemExit('Task_Poll not found')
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
t = t[:i] + NEW + t[k + 1:]

open(p, 'wb').write(t.replace('\n', '\r\n').encode('gbk') if crlf else t.encode('gbk'))
print('Task.c: Task_Poll 已恢复内联')
