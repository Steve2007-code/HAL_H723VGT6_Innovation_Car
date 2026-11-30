#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""第二十五刀: 航向环加小积分 (PI), 消掉平移时 0.4 度的稳态偏差。

2026-12-01 实测(去-回 1650+1661mm, <<T 1.2>> 和 <<T 0.8>> 两次完全一样):
    横向右偏 25mm  ->  横移率 7.5mm/米
    而两段 yaw_dev 都是 -0.3~-0.5 deg  ->  tan(0.4) * 3300mm = 23mm  完全吻合
纯 P 环(wz = 4.0 * err, 无积分)必须留一个偏差才能顶住轮子造成的恒定偏航力矩,
于是车头一直斜 0.4 度, 每米横移 7mm —— 这不是打滑, 所以降 <<T>> 没用。

加一个只在"平移相"工作的积分(误差 <8.6 度才累加, 防饱和), 稳态偏差 -> 0。
"""
import os

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
SRC = os.path.join(ROOT, "HAL_H723VGT6_Innovation_Car", "MDK-ARM", "USER", "src", "Nav.c")
PATCH = os.path.join(ROOT, "tools", "patch")

raw = open(SRC, "rb").read()
crlf = b"\r\n" in raw
t = raw.replace(b"\r\n", b"\n").decode("gbk")

if "NAV_KI_YAW" in t:
    raise SystemExit("already applied")


def sub(old, new, tag):
    global t
    if t.count(old) != 1:
        raise SystemExit("ANCHOR %s: %d hits" % (tag, t.count(old)))
    t = t.replace(old, new, 1)


sub(u"""static float s_kp_yaw = 4.00f;
static float s_kd_yaw = 0.00f;""",
    u"""static float s_kp_yaw = 4.00f;
static float s_kd_yaw = 0.00f;
/* 2026-12-01: 航向积分。纯 P 环会留 0.4 度稳态偏差 -> 每米横移 7mm (往返 25mm) */
static float s_yaw_i    = 0.00f;
#define NAV_KI_YAW     1.0f      /* 积分增益 (1/s^2) */
#define NAV_YW_I_MAX   0.25f     /* 积分项限幅 rad/s */""",
    "nav.ki.decl")

sub(u"""    yaw_err = Attitude_WrapPi(s_yaw_t - g_pose.yaw);
    wz = s_kp_yaw * yaw_err - s_kd_yaw * g_att.yaw_rate;
""",
    u"""    yaw_err = Attitude_WrapPi(s_yaw_t - g_pose.yaw);
    wz = s_kp_yaw * yaw_err - s_kd_yaw * g_att.yaw_rate;

    /* 2026-12-01: 航向小积分。只在"正在平移"(phase 2)且偏差小于 8.6 度时累加,
       大角度转向/对准阶段清零, 避免积分饱和。作用: 把 0.4 度的稳态偏差压到 0。 */
    if (s_turn_phase == 2 && fabsf(yaw_err) < 0.15f)
    {
        s_yaw_i += yaw_err * NAV_KI_YAW * 0.005f;
        if (s_yaw_i >  NAV_YW_I_MAX) s_yaw_i =  NAV_YW_I_MAX;
        if (s_yaw_i < -NAV_YW_I_MAX) s_yaw_i = -NAV_YW_I_MAX;
    }
    else s_yaw_i = 0.0f;
    wz += s_yaw_i;
""",
    "nav.ki.apply")

sub(u"""    s_yaw_lock = g_pose.yaw;
    if (s_wpi == 1)""",
    u"""    s_yaw_i = 0.0f;                 /* 2026-12-01: 新规划, 积分清零 */
    s_yaw_lock = g_pose.yaw;
    if (s_wpi == 1)""",
    "nav.ki.reset1")

sub(u"""    s_seg_x0 = s_wpx[s_wpi - 1];
    s_seg_y0 = s_wpy[s_wpi - 1];""",
    u"""    s_yaw_i = 0.0f;                 /* 2026-12-01: 新段, 积分清零 */
    s_seg_x0 = s_wpx[s_wpi - 1];
    s_seg_y0 = s_wpy[s_wpi - 1];""",
    "nav.ki.reset2")

d = os.path.join(PATCH, "orig25")
os.makedirs(d, exist_ok=True)
dst = os.path.join(d, "Nav.c")
if not os.path.exists(dst):
    open(dst, "wb").write(raw)

if crlf:
    t = t.replace("\n", "\r\n")
open(SRC, "wb").write(t.encode("gbk"))
print("Nav.c: yaw loop PI added")
