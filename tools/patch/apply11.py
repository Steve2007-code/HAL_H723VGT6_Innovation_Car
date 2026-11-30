#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""第十一刀: 有参考线时直接不用 L 形抄近路。

绕障这段其实是"先横再竖"的直角路径, 本来就不需要 L 抄近路;
L 反而会在 x=2037/2062 这种地方立一条跟画的 x=2075 差几十毫米的竖线。
有参考线时只允许: 同轴跳(沿 A* 格子) + 斜线跳(把启停区口袋那种楼梯一步收掉)。
A* 本身被限制在参考线走廊里, 沿它走就不会离开画的轨道。
"""
import os

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
SRC = os.path.join(ROOT, "HAL_H723VGT6_Innovation_Car", "MDK-ARM", "USER", "src", "Nav.c")
PATCH = os.path.join(ROOT, "tools", "patch")

raw = open(SRC, "rb").read()
crlf = b"\r\n" in raw
t = raw.replace(b"\r\n", b"\n").decode("gbk")

if "有参考线时不用 L" in t:
    raise SystemExit("already applied")

OLD = u"""        if (ok1 && !s_near_guide(x0, y0, x1, y0, allow_mm)) ok1 = 0;"""
NEW = u"""        /* 有参考线时不用 L 抄近路: L 会在轨道旁边另立一条竖线/横线(实测差 38~138mm)。
           这段路本来就是"横-竖-横"的直角路径, 沿 A* 的格子走 = 沿轨道走。 */
        if (AStar_GuideOn()) { ok1 = 0; ok2 = 0; }
        if (ok1 && !s_near_guide(x0, y0, x1, y0, allow_mm)) ok1 = 0;"""

if t.count(OLD) != 1:
    raise SystemExit("anchor: %d hits" % t.count(OLD))
t = t.replace(OLD, NEW, 1)

d = os.path.join(PATCH, "orig11")
os.makedirs(d, exist_ok=True)
dst = os.path.join(d, "Nav.c")
if not os.path.exists(dst):
    open(dst, "wb").write(raw)

if crlf:
    t = t.replace("\n", "\r\n")
open(SRC, "wb").write(t.encode("gbk"))
print("Nav.c: L shortcut disabled with guide")
