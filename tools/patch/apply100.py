# -*- coding: utf-8 -*-
"""apply100: Task_Poll 改成"按坐标匹配站点编号"
   - 不再依赖 R1 的到达序号(怕 A* 插点/合并/1mm 段)
   - 同一坐标去两次的用访问计数区分: (1200,2050)=3/6, (1200,375)=4/7, (375,1225)=5/8
   - 去掉同步与 80ms 缓冲(排除 why=8 变量)
"""
import os

p = os.path.join('HAL_H723VGT6_Innovation_Car', 'MDK-ARM', 'USER', 'src', 'Task.c')
raw = open(p, 'rb').read()
crlf = b'\r\n' in raw
t = raw.replace(b'\r\n', b'\n').decode('gbk')

NEW_FUNC = '''/* 按坐标把到站映射成任务点编号(1..9), 不怕 A* 插点/合并
   同一坐标会去两次, 用访问计数区分: 第1次/第2次 */
static uint8_t s_station_no(float x, float y)
{
    static const struct { float x, y; uint8_t n1, n2; } T[] = {
        { 2250.0f,  150.0f, 1, 9 },   /* 启停区: 第1次=出发(空), 第2次=收臂 */
        { 2075.0f, 1225.0f, 2, 2 },   /* 扫码点 */
        { 1200.0f, 2050.0f, 3, 6 },   /* 夹取区: 批1 / 批2 */
        { 1200.0f,  375.0f, 4, 7 },   /* 粗加工: 批1 / 批2 */
        {  375.0f, 1225.0f, 5, 8 }    /* 暂存区: 批1 / 批2 */
    };
    static uint8_t s_visit[5];
    uint8_t i;

    for (i = 0; i < 5u; i++)
    {
        float dx = x - T[i].x, dy = y - T[i].y;
        if (dx < 0.0f) dx = -dx;
        if (dy < 0.0f) dy = -dy;
        if (dx <= 60.0f && dy <= 60.0f)
        {
            uint8_t k = (s_visit[i] == 0u) ? T[i].n1 : T[i].n2;
            if (s_visit[i] < 200u) s_visit[i]++;
            return k;
        }
    }
    return 0;
}

void Task_Poll(void)
{
    uint8_t n = 0, wp = 0;
    float   x = 0.0f, y = 0.0f;

    if (!Nav_TakeTaskEvent(&n, &wp, &x, &y)) return;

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
t = t[:i] + NEW_FUNC + t[k + 1:]

open(p, 'wb').write(t.replace('\n', '\r\n').encode('gbk') if crlf else t.encode('gbk'))
print('Task.c: Task_Poll 改为坐标匹配')
