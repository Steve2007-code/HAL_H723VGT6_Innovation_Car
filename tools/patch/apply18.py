#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""第十八刀: <<g>> / <<p>> 之前自动停掉正在跑的航线。

以前要手动 <<R 0>>, 否则旧航线还在推进, 两套路点互相顶。
"""
import os

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
SRC = os.path.join(ROOT, "HAL_H723VGT6_Innovation_Car", "MDK-ARM", "USER", "src", "Debug.c")
PATCH = os.path.join(ROOT, "tools", "patch")

raw = open(SRC, "rb").read()
crlf = b"\r\n" in raw
t = raw.replace(b"\r\n", b"\n").decode("gbk")

if "route stopped by plan cmd" in t:
    raise SystemExit("already applied")

CANCEL = u"""        if (Nav_RouteBusy())
        {
            Nav_RouteStart(0);      /* 2026-12-01: 先停掉正在跑的航线, 免得两套路点互相顶 */
            printf("# (route stopped by plan cmd)\\r\\n");
        }
"""

n = 0
for head in (u"""        if (Nav_PlanToCell((uint8_t)r, (uint8_t)c))""",
             u"""        if (Nav_PlanToMm(x, y))"""):
    if t.count(head) != 1:
        raise SystemExit("anchor: %d hits for %r" % (t.count(head), head[:40]))
    t = t.replace(head, CANCEL + head, 1)
    n += 1

d = os.path.join(PATCH, "orig18")
os.makedirs(d, exist_ok=True)
dst = os.path.join(d, "Debug.c")
if not os.path.exists(dst):
    open(dst, "wb").write(raw)

if crlf:
    t = t.replace("\n", "\r\n")
open(SRC, "wb").write(t.encode("gbk"))
print("Debug.c: g/p auto-stop route (%d sites)" % n)
