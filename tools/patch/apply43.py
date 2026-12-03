#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""第四十三刀: 修 s_ramp2 的量纲错误。

第四十二刀里 s_ramp2 的形参 damax/djerk 传进去的是"每拍速度增量"(a*0.005),
而函数内部 need 是"加速度"量纲, 直接比较 -> 加速度被钳到 0.0075, 车几乎不动。
改成传加速度量纲, 函数内部自己乘 0.005。
"""
import os

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
SRC = os.path.join(ROOT, "HAL_H723VGT6_Innovation_Car", "MDK-ARM", "USER", "src", "Chassis.c")
PATCH = os.path.join(ROOT, "tools", "patch")

raw = open(SRC, "rb").read()
crlf = b"\r\n" in raw
t = raw.replace(b"\r\n", b"\n").decode("gbk")

if "static float s_ramp2(float *acc, float cur, float tgt, float amax, float jerk)" in t:
    raise SystemExit("already applied")


def sub(old, new, tag):
    global t
    if t.count(old) != 1:
        raise SystemExit("ANCHOR %s: %d hits" % (tag, t.count(old)))
    t = t.replace(old, new, 1)


sub(u"""static float s_ramp2(float *acc, float cur, float tgt, float damax, float djerk)
{
    float need, da;
    if (cur == tgt) { *acc = 0.0f; return tgt; }
    need = (tgt - cur) / 0.005f;              /* 需要的加速度 */
    if (need >  damax) need =  damax;
    if (need < -damax) need = -damax;
    da = *acc;                                /* 当前加速度 */
    if (need > da + djerk)      da += djerk;  /* 加速度本身限斜率 = jerk */
    else if (need < da - djerk) da -= djerk;
    else                        da  = need;
    *acc = da;
    cur += da * 0.005f;
    if ((tgt - cur) * da <= 0.0f) { cur = tgt; *acc = 0.0f; }   /* 别冲过目标 */
    return cur;
}""",
u"""static float s_ramp2(float *acc, float cur, float tgt, float amax, float jerk)
{
    float need, da, dj;
    if (cur == tgt) { *acc = 0.0f; return tgt; }
    need = (tgt - cur) / 0.005f;              /* 需要的加速度 (m/s^2) */
    if (need >  amax) need =  amax;
    if (need < -amax) need = -amax;
    dj = jerk * 0.005f;                       /* 每拍允许的加速度变化 (m/s^2) */
    da = *acc;                                /* 当前加速度 */
    if (need > da + dj)      da += dj;        /* 加速度本身限斜率 = jerk */
    else if (need < da - dj) da -= dj;
    else                     da  = need;
    *acc = da;
    cur += da * 0.005f;
    if ((tgt - cur) * da <= 0.0f) { cur = tgt; *acc = 0.0f; }   /* 别冲过目标 */
    return cur;
}""",
"func")

sub(u"""    g_chassis.cvx = s_ramp2(&s_avx, g_chassis.cvx, g_chassis.vx,
                            g_ch_acc_v * 0.005f, g_ch_acc_jerk * 0.005f);
    g_chassis.cvy = s_ramp2(&s_avy, g_chassis.cvy, g_chassis.vy,
                            g_ch_acc_v * 0.005f, g_ch_acc_jerk * 0.005f);""",
u"""    g_chassis.cvx = s_ramp2(&s_avx, g_chassis.cvx, g_chassis.vx,
                            g_ch_acc_v, g_ch_acc_jerk);
    g_chassis.cvy = s_ramp2(&s_avy, g_chassis.cvy, g_chassis.vy,
                            g_ch_acc_v, g_ch_acc_jerk);""",
"call")

d = os.path.join(PATCH, "orig43")
os.makedirs(d, exist_ok=True)
dst = os.path.join(d, "Chassis.c")
if not os.path.exists(dst):
    open(dst, "wb").write(raw)

if crlf:
    t = t.replace("\n", "\r\n")
open(SRC, "wb").write(t.encode("gbk"))
print("Chassis.c: s_ramp2 units fixed")
