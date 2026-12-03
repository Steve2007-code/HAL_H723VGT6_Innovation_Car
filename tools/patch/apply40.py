#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""第四十刀: 放缓 S 形加减速。

2026-12-01 用户判断: 起步/刹停时加速度突变让麦轮打滑, 想放缓。
现状: S 曲线 NAV_JERK=4.0 m/s^3 (等效 4 m/s^2) 从来没生效, 真正限住车的是
      g_ch_acc_v = 1.0 (底盘斜坡) 和 g_nav_a_dec = 1.0 (刹车包络), 两者一致。

改成:
      NAV_JERK   4.0 -> 1.5     指令本身更圆滑(等效 1.5 m/s^2, 开始参与)
      g_ch_acc_v 1.0 -> 0.8     起步/减速更柔
      g_nav_a_dec 1.0 -> 0.8    刹车包络同步, 保持"倒数第二段开始减速"一致
现场还可以 <<D x>> 继续调 (0.10~8.0, 同时改这两个), 不用重编译。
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
    d = os.path.join(PATCH, "orig40")
    os.makedirs(d, exist_ok=True)
    dst = os.path.join(d, tag)
    if not os.path.exists(dst):
        open(dst, "wb").write(open(p, "rb").read())


def sub(t, old, new, tag):
    if t.count(old) != 1:
        raise SystemExit("ANCHOR %s: %d hits" % (tag, t.count(old)))
    return t.replace(old, new, 1)


# NAV_JERK
p = os.path.join(U, "src", "Nav.c")
bk(p, "Nav.c")
t, crlf = rd(p)
t = sub(t, "#define NAV_JERK   4.0f",
        "#define NAV_JERK   1.5f   /* 2026-12-01: 4.0 -> 1.5, 指令本身更圆滑 */", "jerk")
t = sub(t, "float   g_nav_a_dec = 1.00f;",
        "float   g_nav_a_dec = 0.80f;   /* 2026-12-01: 1.0 -> 0.8, 刹车更柔 */", "adec")
wr(p, t, crlf)
print("Nav.c ok")

# 底盘斜坡
p = os.path.join(U, "src", "Chassis.c")
bk(p, "Chassis.c")
t, crlf = rd(p)
t = sub(t, "float g_ch_acc_v = 1.0f;",
        "float g_ch_acc_v = 0.8f;    /* 2026-12-01: 1.0 -> 0.8, 起步更柔 */", "accv")
wr(p, t, crlf)
print("Chassis.c ok")
