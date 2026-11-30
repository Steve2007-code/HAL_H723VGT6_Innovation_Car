#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""第三刀: 绕开 armcc 在 "%d %d + 3个double" 变参上漏装第一个实参的问题。

证据(反汇编 Nav_RoutePoll):
    DONE 分支在调用 printf 前只装了 r2 = rt_n, 从头到尾没有 LDRB r1,[rt_id],
    而 r1 是 caller-saved; 上一条语句 Nav_SetDockYaw(999) 里正好有 MOVS r1,#0,
    于是打印出来的是 "route0"。两处 DONE 打印(直线/单点)都有这个问题。
解决办法: 把 DONE 行拆成两条 printf, 一条纯整数, 一条纯浮点。
"""
import os

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
SRC = os.path.join(ROOT, "HAL_H723VGT6_Innovation_Car", "MDK-ARM", "USER", "src", "Nav.c")
PATCH = os.path.join(ROOT, "tools", "patch")

raw = open(SRC, "rb").read()
crlf = b"\r\n" in raw
t = raw.replace(b"\r\n", b"\n").decode("gbk")

if "armcc" in t:
    raise SystemExit("already applied")

NOTE = (u"        /* 2026-11-30: 拆成两条 printf。原来 \"/%d %d + 3 个 double/\" 混在一条里,\n"
        u"           armcc 把第一个 %d 的实参漏装了(反汇编里没有 LDRB r1,[rt_id]),\n"
        u"           打印出来的是上一条语句 Nav_SetDockYaw 残留的 r1=0 -> \"route1\" 变 \"route0\"。 */\n")

old1 = (u"        printf(\"# route%d DONE (LINE, %d pts)  final odom=(%.0f,%.0f) yaw=%.1f\\r\\n\",\n"
        u"               rt_id, rt_n, g_pose.x, g_pose.y, g_pose.yaw * 57.29578f);\n")
new1 = (u"        printf(\"# route%d DONE (LINE, %d pts)\\r\\n\", (int)rt_id, (int)rt_n);\n"
        u"        printf(\"#   final odom=(%.0f,%.0f) yaw=%.1f\\r\\n\",\n"
        u"               g_pose.x, g_pose.y, g_pose.yaw * 57.29578f);\n")

old2 = (u"        printf(\"# route%d DONE (%d pts)  final odom=(%.0f,%.0f) yaw=%.1f\\r\\n\",\n"
        u"               rt_id, rt_n, g_pose.x, g_pose.y, g_pose.yaw * 57.29578f);\n")
new2 = (u"        printf(\"# route%d DONE (%d pts)\\r\\n\", (int)rt_id, (int)rt_n);\n"
        u"        printf(\"#   final odom=(%.0f,%.0f) yaw=%.1f\\r\\n\",\n"
        u"               g_pose.x, g_pose.y, g_pose.yaw * 57.29578f);\n")

for old, new, tag in ((old1, new1, "line"), (old2, new2, "point")):
    if t.count(old) != 1:
        raise SystemExit("anchor %s: %d hits" % (tag, t.count(old)))
    t = t.replace(old, NOTE + new, 1)

d = os.path.join(PATCH, "orig3")
os.makedirs(d, exist_ok=True)
dst = os.path.join(d, "Nav.c")
if not os.path.exists(dst):
    open(dst, "wb").write(raw)

if crlf:
    t = t.replace("\n", "\r\n")
open(SRC, "wb").write(t.encode("gbk"))
print("Nav.c: DONE prints split")

OUT = os.path.join(ROOT, ".dsh_utf8")
os.makedirs(OUT, exist_ok=True)
open(os.path.join(OUT, "src_Nav.c"), "w", encoding="utf-8").write(t.replace("\r\n", "\n"))
print("mirror refreshed")
