# -*- coding: utf-8 -*-
"""apply113: 修"跑完一圈回到启停区被判成 1 号站 -> 又跑第二圈"

根因(主机整圈仿真 tools/sim/test_route.exe 复现):
  s_station_no() 靠"同坐标第几次到访"区分 1 号站(出发)和 9 号站(收臂)。
  但航线装载时, 出发点(2250,150)就在脚下, s_commit() 会把它跳过 —— 不发到站事件,
  也不计一次到访。于是跑完一圈回到启停区时 s_visit[0] 还是 0, 被判成"第 1 次到访"
  = 1 号站(case 1 什么都不做), s_n=1 -> 又规划去 2 号站 -> 整张图跑第二圈。

修法:
  1) Task_ResetStations(): 起点就在启停区时先把 s_visit[0] 记成 1(相当于"已经访问过
     1 号站"), 一圈回来自然就是第 2 次 -> 9 号站。
  2) 坐标匹配失败(=0)时用导航给的到站序号兜底(第 k 个到站任务点 = k+1 号站),
     避免位姿漂了几十毫米就"整站被跳过"。
"""
import os

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
SRC = os.path.join(ROOT, 'HAL_H723VGT6_Innovation_Car', 'MDK-ARM', 'USER', 'src')
BAK = os.path.join(ROOT, 'tools', 'patch', 'orig113')
p = os.path.join(SRC, 'Task.c')

raw = open(p, 'rb').read()
crlf = b'\r\n' in raw
t = raw.replace(b'\r\n', b'\n').decode('gbk')

if 'task.startcount' in t:
    raise SystemExit('already applied')

OLD = (
    '    s_tries = 0u;\n'
    '    for (i = 0; i < 5u; i++) s_visit[i] = 0u;\n'
    '    printf("# 站点计数已复位 (<<R 1>> 重新跑图)\\r\\n");\n'
    '}\n'
)
NEW = (
    '    s_tries = 0u;\n'
    '    for (i = 0; i < 5u; i++) s_visit[i] = 0u;\n'
    '    /* 2026-12-04: task.startcount —— 出发点就在启停区时, 先把它记成"已访问 1 次"。\n'
    '       航线装载会把脚下那一点跳过(不发事件、也不计访问), 不补这一下, 跑完一圈\n'
    '       回到启停区会被判成"第 1 次到访" = 1 号站, 然后又去跑第二圈。 */\n'
    '    if (g_pose.x > 2200.0f && g_pose.x < 2300.0f &&\n'
    '        g_pose.y >  100.0f && g_pose.y <  200.0f)\n'
    '        s_visit[0] = 1u;\n'
    '    printf("# 站点计数已复位 (<<R 1>> 重新跑图)\\r\\n");\n'
    '}\n'
)
if t.count(OLD) != 1:
    raise SystemExit('anchor1=%d' % t.count(OLD))
t = t.replace(OLD, NEW, 1)

OLD2 = (
    '    n = s_station_no(x, y);\n'
    '    if (n == 0u)\n'
    '    {\n'
    '        printf("# TASK wp=%u (%.0f,%.0f): 未匹配到任务点, 跳过\\r\\n",\n'
    '               (unsigned)wp, (double)x, (double)y);\n'
    '        return;\n'
    '    }\n'
)
NEW2 = (
    '    /* n 就是导航给的"第几个到站任务点"(1..8); 坐标匹配失败时用它兜底 */\n'
    '    {\n'
    '        uint8_t n_evt = n;\n'
    '        n = s_station_no(x, y);\n'
    '        if (n == 0u && n_evt >= 1u && n_evt <= 8u)\n'
    '        {\n'
    '            /* 2026-12-04: 位姿漂了几十毫米就匹配不上(+-30mm 窗口) -> 以前整站被跳过。\n'
    '               R1 航线的第 k 个到站任务点就是 k+1 号站(1 号站是出发点, 不发事件)。 */\n'
    '            n = (uint8_t)(n_evt + 1u);\n'
    '            printf("# TASK wp=%u (%.0f,%.0f): 坐标没匹配上, 按到站序号取 n=%u\\r\\n",\n'
    '                   (unsigned)wp, (double)x, (double)y, (unsigned)n);\n'
    '        }\n'
    '    }\n'
    '    if (n == 0u)\n'
    '    {\n'
    '        printf("# TASK wp=%u (%.0f,%.0f): 未匹配到任务点, 跳过\\r\\n",\n'
    '               (unsigned)wp, (double)x, (double)y);\n'
    '        return;\n'
    '    }\n'
)
if t.count(OLD2) != 1:
    raise SystemExit('anchor2=%d' % t.count(OLD2))
t = t.replace(OLD2, NEW2, 1)

os.makedirs(BAK, exist_ok=True)
open(os.path.join(BAK, 'Task.c'), 'wb').write(raw)
out = t.replace('\n', '\r\n') if crlf else t
open(p, 'wb').write(out.encode('gbk'))
print('Task.c station-mapping ok')
