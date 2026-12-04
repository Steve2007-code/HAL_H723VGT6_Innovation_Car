# -*- coding: utf-8 -*-
"""fix111: 修 apply111 生成的两处笔误(补丁脚本里的 \\r\\n 被吞成真换行 + splice 重复了函数头)

1) Task.c 里 Task_ResetStations() 的 printf 被写成两行(字符串里出现真换行) -> 编译器会报
   missing terminating " character;
2) Task_Poll 结束处多出一行重复的 "void Task_SyncMissionFromArm(void)"。

只改 Task.c, 仍然 GBK + 原行尾。
"""
import os

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
SRC = os.path.join(ROOT, 'HAL_H723VGT6_Innovation_Car', 'MDK-ARM', 'USER', 'src')
p = os.path.join(SRC, 'Task.c')

raw = open(p, 'rb').read()
crlf = b'\r\n' in raw
t = raw.replace(b'\r\n', b'\n').decode('gbk')

NL = chr(92) + 'r' + chr(92) + 'n'          # 字面量  \r\n  (4 个字符)

# --- 1) 补回被吞掉的转义 ---
bad = '    printf("# 站点计数已复位 (<<R 1>> 重新跑图)\\r\n");'
good = '    printf("# 站点计数已复位 (<<R 1>> 重新跑图)' + NL + '");'
if t.count(bad) != 1:
    raise SystemExit('fix1 anchor=%d' % t.count(bad))
t = t.replace(bad, good, 1)

# --- 2) 去掉重复的函数头 ---
dup = 'void Task_SyncMissionFromArm(void)\n\nvoid Task_SyncMissionFromArm(void)\n'
if t.count(dup) != 1:
    raise SystemExit('fix2 anchor=%d' % t.count(dup))
t = t.replace(dup, 'void Task_SyncMissionFromArm(void)\n', 1)

out = t.replace('\n', '\r\n') if crlf else t
open(p, 'wb').write(out.encode('gbk'))
print('Task.c repaired')
