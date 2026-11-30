#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""第二十四刀: <<p>> 的目标就在脚下时给个提示。

2026-12-01: 用户想重设位姿, 发成了 <<p 2075 2058>>(目标是当前位置), 规划一提交
就因为"距离 < 5mm 即到达"立刻 DONE, 车一动不动, 看着像死机。
这里在命令层加一句提示, 指向正确的 <<q>>。
"""
import os

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
SRC = os.path.join(ROOT, "HAL_H723VGT6_Innovation_Car", "MDK-ARM", "USER", "src", "Debug.c")
PATCH = os.path.join(ROOT, "tools", "patch")

raw = open(SRC, "rb").read()
crlf = b"\r\n" in raw
t = raw.replace(b"\r\n", b"\n").decode("gbk")

if "target is already under the car" in t:
    raise SystemExit("already applied")

OLD = u"""        float x = s_atof(&p);
        float y = s_atof(&p);
        if (Nav_RouteBusy())"""
NEW = u"""        float x = s_atof(&p);
        float y = s_atof(&p);
        {
            float dx = x - g_pose.x, dy = y - g_pose.y;
            if (dx * dx + dy * dy < 900.0f)
                printf("# p: target is already under the car (use <<q>> to set the pose)\\r\\n");
        }
        if (Nav_RouteBusy())"""

if t.count(OLD) != 1:
    raise SystemExit("anchor: %d hits" % t.count(OLD))
t = t.replace(OLD, NEW, 1)

d = os.path.join(PATCH, "orig24")
os.makedirs(d, exist_ok=True)
dst = os.path.join(d, "Debug.c")
if not os.path.exists(dst):
    open(dst, "wb").write(raw)

if crlf:
    t = t.replace("\n", "\r\n")
open(SRC, "wb").write(t.encode("gbk"))
print("Debug.c: <<p>> already-there hint")
