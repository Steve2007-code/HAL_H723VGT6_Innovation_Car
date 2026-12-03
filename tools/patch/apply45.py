#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""第四十五刀: 刹车包络补偿 jerk 带来的额外停车距离。

第四十二~四十四刀把底盘斜坡改成二阶(带 jerk)后, 停车距离不再等于 v^2/(2a),
而是多出 v*a/(2*j) (实测 0.75 m/s、a=1.5、j=4 时约 0.14 米)。
不补的话每个停点都会冲过头。

这里把包络改成解 v = sqrt(2*a*(d - v*a/(2j))), 迭代两次即可。
"""
import os

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
SRC = os.path.join(ROOT, "HAL_H723VGT6_Innovation_Car", "MDK-ARM", "USER", "src", "Nav.c")
PATCH = os.path.join(ROOT, "tools", "patch")

raw = open(SRC, "rb").read()
crlf = b"\r\n" in raw
t = raw.replace(b"\r\n", b"\n").decode("gbk")

if "jerk 带来的额外停车距离" in t:
    raise SystemExit("already applied")


def sub(old, new, tag):
    global t
    if t.count(old) != 1:
        raise SystemExit("ANCHOR %s: %d hits" % (tag, t.count(old)))
    t = t.replace(old, new, 1)


sub(u"""    vlim = sqrtf(2.0f * g_nav_a_dec * d * 0.001f);   /* T: max allowed by braking */""",
    u"""    /* T: max allowed by braking。2026-12-01: 二阶斜坡停车会多走 v*a/(2*j),
       所以把这段余量从可用距离里扣掉(迭代一次足够)。 */
    {
        float am = g_nav_a_dec;
        float dj = (g_ch_acc_jerk > 0.2f) ? g_ch_acc_jerk : 0.2f;
        float de = d * 0.001f;
        float v0 = sqrtf(2.0f * am * (de > 0.001f ? de : 0.001f));
        float ex = v0 * am / (2.0f * dj);
        de -= ex;
        if (de < 0.001f) de = 0.001f;
        vlim = sqrtf(2.0f * am * de);
    }""",
    "env2")

d = os.path.join(PATCH, "orig45")
os.makedirs(d, exist_ok=True)
dst = os.path.join(d, "Nav.c")
if not os.path.exists(dst):
    open(dst, "wb").write(raw)

if crlf:
    t = t.replace("\n", "\r\n")
open(SRC, "wb").write(t.encode("gbk"))
print("Nav.c: braking envelope compensates jerk")
