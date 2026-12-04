# -*- coding: utf-8 -*-
"""apply102: 紧急回退 Task_Poll 到能工作的单阶段版本
   - 保留 s_station_no() 坐标匹配
   - 去掉两阶段(s_pend/Nav_DockBusy 等待), 恢复 HoldPause->Task->放行
"""
import os

p = os.path.join('HAL_H723VGT6_Innovation_Car', 'MDK-ARM', 'USER', 'src', 'Task.c')
raw = open(p, 'rb').read()
crlf = b'\r\n' in raw
t = raw.replace(b'\r\n', b'\n').decode('gbk')

NEW = '''void Task_Poll(void)
{
    uint8_t n = 0, wp = 0;
    float   x = 0.0f, y = 0.0f;

    if (!Nav_TakeTaskEvent(&n, &wp, &x, &y)) return;

    /* 按坐标匹配站点编号, 不怕 A* 插点/合并 */
    n = s_station_no(x, y);
    if (n == 0u)
    {
        printf("# TASK wp=%u (%.0f,%.0f): 未匹配到任务点, 跳过\\r\\n", wp, x, y);
        return;
    }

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
print('Task.c: Task_Poll 回退为单阶段')
