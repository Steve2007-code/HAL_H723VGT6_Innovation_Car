#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""第三十九刀: 修"一卡一卡"(纯 ASCII 锚点版)。

no-strafe 模式下航向偏置会主动让车斜着切回线(最多 8 度), 而 mode2 里
    if (s_turn_phase != 0 && fabsf(yaw_err) > NAV_TURN_GATE) s_turn_phase = 0;
会把"故意斜"当成"歪了" -> 停车转正 -> 再压歪 -> 0.5 秒一次的走走停停。
该模式下把门槛放宽到 15 度。
"""
import os

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
SRC = os.path.join(ROOT, "HAL_H723VGT6_Innovation_Car", "MDK-ARM", "USER", "src", "Nav.c")
PATCH = os.path.join(ROOT, "tools", "patch")

raw = open(SRC, "rb").read()
crlf = b"\r\n" in raw
t = raw.replace(b"\r\n", b"\n").decode("gbk")

if "gate = s_no_strafe" in t:
    raise SystemExit("already applied")

OLD = ("    if (s_turn_phase != 0 && fabsf(yaw_err) > NAV_TURN_GATE)\n"
       "        s_turn_phase = 0;")
NEW = ("    {\n"
       "        /* 2026-12-01: no-strafe 下航向偏置会主动让车斜切回线(最多 8 度), 门槛放宽到 15 度 */\n"
       "        float gate = s_no_strafe ? 0.26f : NAV_TURN_GATE;\n"
       "        if (s_turn_phase != 0 && fabsf(yaw_err) > gate)\n"
       "            s_turn_phase = 0;\n"
       "    }")

if t.count(OLD) != 1:
    raise SystemExit("anchor: %d hits" % t.count(OLD))
t = t.replace(OLD, NEW, 1)

d = os.path.join(PATCH, "orig39")
os.makedirs(d, exist_ok=True)
dst = os.path.join(d, "Nav.c")
if not os.path.exists(dst):
    open(dst, "wb").write(raw)

if crlf:
    t = t.replace("\n", "\r\n")
open(SRC, "wb").write(t.encode("gbk"))
print("Nav.c: phase-reset gate widened (no-strafe)")
