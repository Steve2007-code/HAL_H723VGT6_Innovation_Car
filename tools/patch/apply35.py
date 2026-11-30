#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""第三十五刀: <<R>> 装载航线时, 如果位姿离航线起点太远, 打印警告。

2026-12-01: 用户忘了发 <<q 2250 150 90>>, 位姿还是上次跑完的 (1112,1288),
于是整条航线从场地中间规划成 24 个点, 第一段还往回走, 最后 why=9 停车。
这里加一句提示, 免得再靠猜。
"""
import os

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
SRC = os.path.join(ROOT, "HAL_H723VGT6_Innovation_Car", "MDK-ARM", "USER", "src", "Nav.c")
PATCH = os.path.join(ROOT, "tools", "patch")

raw = open(SRC, "rb").read()
crlf = b"\r\n" in raw
t = raw.replace(b"\r\n", b"\n").decode("gbk")

if "did you forget <<q" in t:
    raise SystemExit("already applied")

OLD = u"""    s_load_bad = 0;
    s_tn = 0;"""

NEW = u"""    s_load_bad = 0;
    s_tn = 0;

    /* 2026-12-01: 位姿离航线起点太远 -> 多半是忘了 <<q x y yaw>> */
    if (rt_n > 0)
    {
        float ddx = cx - rt_x[0];
        float ddy = cy - rt_y[0];
        if (ddx * ddx + ddy * ddy > 160000.0f)          /* 400mm */
            printf("# route%d WARN: pose (%.0f,%.0f) is far from the route start (%.0f,%.0f)"
                   " - did you forget <<q x y yaw>> ?\\r\\n",
                   rt_id, cx, cy, rt_x[0], rt_y[0]);
    }"""

if t.count(OLD) != 1:
    raise SystemExit("anchor: %d hits" % t.count(OLD))
t = t.replace(OLD, NEW, 1)

d = os.path.join(PATCH, "orig35")
os.makedirs(d, exist_ok=True)
dst = os.path.join(d, "Nav.c")
if not os.path.exists(dst):
    open(dst, "wb").write(raw)

if crlf:
    t = t.replace("\n", "\r\n")
open(SRC, "wb").write(t.encode("gbk"))
print("Nav.c: route load pose warning added")
