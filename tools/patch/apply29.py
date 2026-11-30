#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""第二十九刀: 摆尾过弯再收一半 (拐前速度 0.25 -> 0.12, 提前量 350 -> 450mm)。

2026-12-01: <<J 1>>(每个拐点停车转正) 在 W1(2075,400) 原地转时失败 why=2 ——
实车在那个位置根本转不动(800ms 没有角变化), 说明 R1 的航点是按"路过"画的,
有些点位没有原地自转的余量(车半对角线 198mm)。所以全停车方案不可行。

改回"带过"(<<J 0>>), 但把摆尾的弧收小:
    拐前速度 0.12 m/s / 转向 1.2 rad/s -> 弧半径 100mm
    90 度弧横向甩出 = 29mm (原来 61mm)
    过拐点后多走     = 57mm (原来 119mm)
代价: 每个拐点慢约 0.3~0.5 秒。
"""
import os

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
SRC = os.path.join(ROOT, "HAL_H723VGT6_Innovation_Car", "MDK-ARM", "USER", "src", "Nav.c")
PATCH = os.path.join(ROOT, "tools", "patch")

raw = open(SRC, "rb").read()
crlf = b"\r\n" in raw
t = raw.replace(b"\r\n", b"\n").decode("gbk")

if "NAV_CORNER_V    0.12f" in t:
    raise SystemExit("already applied")

OLD = u"""#define NAV_CORNER_MM   350.0f
#define NAV_CORNER_V    0.25f"""
NEW = u"""/* 2026-12-01: 收小摆尾。0.12 m/s 配 1.2 rad/s -> 弧半径 100mm,
   90 度弧横向甩出 29mm (原来 61mm), 过拐点多走 57mm (原来 119mm)。 */
#define NAV_CORNER_MM   450.0f
#define NAV_CORNER_V    0.12f"""

if t.count(OLD) != 1:
    raise SystemExit("anchor: %d hits" % t.count(OLD))
t = t.replace(OLD, NEW, 1)

d = os.path.join(PATCH, "orig29")
os.makedirs(d, exist_ok=True)
dst = os.path.join(d, "Nav.c")
if not os.path.exists(dst):
    open(dst, "wb").write(raw)

if crlf:
    t = t.replace("\n", "\r\n")
open(SRC, "wb").write(t.encode("gbk"))
print("Nav.c: corner speed 0.25 -> 0.12, lead 350 -> 450mm")
