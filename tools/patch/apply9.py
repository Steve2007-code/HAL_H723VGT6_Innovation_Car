#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""第九刀: 抄近路的偏离额度下限从 125mm 降到 50mm。

第八刀的下限用了参考线走廊宽度(125mm), 结果 (1200,2050)->(1962,2050) 这种
"先横过去 762mm 再直下" 的近路还是被放行: 竖腿在 x=1962, 离轨道 113mm, 刚好 < 125mm。
实际只需要覆盖"格心离轨道 12.5mm"的量化误差, 给 50mm(2 格)就够。
"""
import os

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
SRC = os.path.join(ROOT, "HAL_H723VGT6_Innovation_Car", "MDK-ARM", "USER", "src", "Nav.c")
PATCH = os.path.join(ROOT, "tools", "patch")

raw = open(SRC, "rb").read()
crlf = b"\r\n" in raw
t = raw.replace(b"\r\n", b"\n").decode("gbk")

OLD = u"""                            allow_mm = (float)devp * MAP_CELL_MM + MAP_CELL_MM;
                            if (allow_mm < (float)(ASTAR_GUIDE_BAND * MAP_CELL_MM))
                                allow_mm = (float)(ASTAR_GUIDE_BAND * MAP_CELL_MM);"""
NEW = u"""                            allow_mm = (float)devp * MAP_CELL_MM + MAP_CELL_MM;
                            if (allow_mm < 50.0f) allow_mm = 50.0f;   /* 下限 2 格: 盖住格心 12.5mm 的量化误差 */"""

if t.count(OLD) != 1:
    raise SystemExit("anchor: %d hits" % t.count(OLD))
t = t.replace(OLD, NEW, 1)

d = os.path.join(PATCH, "orig9")
os.makedirs(d, exist_ok=True)
dst = os.path.join(d, "Nav.c")
if not os.path.exists(dst):
    open(dst, "wb").write(raw)

if crlf:
    t = t.replace("\n", "\r\n")
open(SRC, "wb").write(t.encode("gbk"))
print("Nav.c: shortcut allowance floor -> 50mm")
