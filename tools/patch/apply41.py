#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""第四十一刀: 把 <<D 0.4>> 设为默认 (实测把整圈误差从 6cm 降到 2cm)。

2026-12-01 实测: <<D 0.4>> 之后误差 6cm -> 2cm。
说明主要误差来自"起步/刹停瞬间麦轮空转被里程计当成位移", 不是路径规划。

把 g_ch_acc_v / g_nav_a_dec 的默认值都改成 0.45f(略高于 0.40, 留一点余量),
NAV_JERK 保持 1.5。现场仍可用 <<D x>> 覆盖。
"""
import os

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
U = os.path.join(ROOT, "HAL_H723VGT6_Innovation_Car", "MDK-ARM", "USER")
PATCH = os.path.join(ROOT, "tools", "patch")


def rd(p):
    raw = open(p, "rb").read()
    return raw.replace(b"\r\n", b"\n").decode("gbk"), (b"\r\n" in raw)


def wr(p, t, crlf):
    if crlf:
        t = t.replace("\n", "\r\n")
    open(p, "wb").write(t.encode("gbk"))


def bk(p, tag):
    d = os.path.join(PATCH, "orig41")
    os.makedirs(d, exist_ok=True)
    dst = os.path.join(d, tag)
    if not os.path.exists(dst):
        open(dst, "wb").write(open(p, "rb").read())


def sub(t, old, new, tag):
    if t.count(old) != 1:
        raise SystemExit("ANCHOR %s: %d hits" % (tag, t.count(old)))
    return t.replace(old, new, 1)


p = os.path.join(U, "src", "Chassis.c")
bk(p, "Chassis.c")
t, crlf = rd(p)
t = sub(t, "float g_ch_acc_v = 0.8f;",
        "float g_ch_acc_v = 0.45f;", "accv")
wr(p, t, crlf)
print("Chassis.c ok")

p = os.path.join(U, "src", "Nav.c")
bk(p, "Nav.c")
t, crlf = rd(p)
t = sub(t, "float   g_nav_a_dec = 0.80f;",
        "float   g_nav_a_dec = 0.45f;", "adec")
wr(p, t, crlf)
print("Nav.c ok")
