#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""第三十八刀: 修"一卡一卡" —— 航向偏置纠偏与"歪了就停车对准"规则打架。

2026-12-01 现象: 粗加工区 -> 暂存区 那段 (leg 6, 朝西 850mm) 车走走停停,
遥测 vx = 0.39 -> 0.29 -> 0.19 -> 0.09 -> 0.00 (按底盘 1 m/s^2 斜坡降到 0)
然后 0.09 -> 0.14 -> 0.03 -> 0.00, 周期约 0.5 秒。

原因: 上一刀加了"航向偏置(最多 8 度)斜切回线", 车于是故意偏着走;
而 mode2 里有一条
    if (s_turn_phase != 0 && |yaw_err| > NAV_TURN_GATE(1.5 度)) s_turn_phase = 0;
-> 车"故意斜"被当成"歪了", 停车原地转正; 转正后偏置又把它压歪 -> 再停 -> 极限环。

改法: no-strafe 模式下把这个门槛放大到 15 度(因为斜着走是纠偏手段)。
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

OLD = u"""    /* ---- 到达状态机: 0=需要对准  1=停车驻留  2=已放行(之后正常平移) ---- */
    if (s_turn_phase != 0 && fabsf(yaw_err) > NAV_TURN_GATE)
        s_turn_phase = 0;              /* 平移中航向偏差过大 -> 重新停住对准 */"""

NEW = u"""    /* ---- 到达状态机: 0=需要对准  1=停车驻留  2=已放行(之后正常平移) ---- */
    {
        /* 2026-12-01: no-strafe 模式下航向偏置会主动让车斜着切回线(最多 8 度),
           这里若还用 1.5 度门槛, 车会被反复判成"歪了" -> 停车转正 -> 再压歪,
           表现就是"一卡一卡"。所以该模式下放宽到 15 度。 */
        float gate = s_no_strafe ? 0.26f : NAV_TURN_GATE;
        if (s_turn_phase != 0 && fabsf(yaw_err) > gate)
            s_turn_phase = 0;          /* 平移中航向偏差过大 -> 重新停住对准 */
    }"""

if t.count(OLD) != 1:
    raise SystemExit("anchor: %d hits" % t.count(OLD))
t = t.replace(OLD, NEW, 1)

d = os.path.join(PATCH, "orig38")
os.makedirs(d, exist_ok=True)
dst = os.path.join(d, "Nav.c")
if not os.path.exists(dst):
    open(dst, "wb").write(raw)

if crlf:
    t = t.replace("\n", "\r\n")
open(SRC, "wb").write(t.encode("gbk"))
print("Nav.c: phase-reset gate widened for no-strafe mode")
