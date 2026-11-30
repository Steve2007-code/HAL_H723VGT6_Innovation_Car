#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""第十五刀: 修第十四刀里的两处小问题。

1) 借 g_nav_dbg_t 报"主循环接近卡住"是坏主意(它会污染 why=6 的诊断), 删掉;
2) "边走边转失控"的条件用了 s_turn_phase == 2 —— 但只有任务点那一段才会走到 2,
   带过的拐点一直是 0, 于是最需要保护的那种"边走边转过不去"反而没被检查。
   改成看底盘实际速度: 车真在平移(|fb_vx| 或 |fb_vy| > 0.02 m/s)时才查。
"""
import os

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
SRC = os.path.join(ROOT, "HAL_H723VGT6_Innovation_Car", "MDK-ARM", "USER", "src", "Nav.c")
PATCH = os.path.join(ROOT, "tools", "patch")

raw = open(SRC, "rb").read()
crlf = b"\r\n" in raw
t = raw.replace(b"\r\n", b"\n").decode("gbk")

if "g_chassis.fb_vx) > 0.02f" in t:
    raise SystemExit("already applied")


def sub(old, new, tag):
    global t
    if t.count(old) != 1:
        raise SystemExit("ANCHOR %s: %d hits" % (tag, t.count(old)))
    t = t.replace(old, new, 1)


sub(u"""        if ((uint32_t)(Tick - g_nav_main_beat) > NAV_MAIN_STALL_MS) bad = 8;
        else if ((uint32_t)(Tick - g_nav_main_beat) > NAV_MAIN_STALL_MS / 2u)
                 g_nav_dbg_t = (float)(uint32_t)(Tick - g_nav_main_beat);   /* 只是预警, 借用诊断量 */
""",
    u"""        if ((uint32_t)(Tick - g_nav_main_beat) > NAV_MAIN_STALL_MS) bad = 8;
""",
    "nav.wd.clean")

sub(u"""        if (s_turn_phase == 2 &&
            fabsf(Attitude_WrapPi(s_yaw_t - g_pose.yaw)) > 1.0472f)""",
    u"""        /* 车真在平移(|fb_vx|/|fb_vy| 有量)却一直转不过去 -> 已经不在跟航向了。
           原地对准阶段 fb_vx/vy 接近 0, 不会被误判。 */
        if ((fabsf(g_chassis.fb_vx) > 0.02f || fabsf(g_chassis.fb_vy) > 0.02f) &&
            fabsf(Attitude_WrapPi(s_yaw_t - g_pose.yaw)) > 1.0472f)""",
    "nav.wd.translate")

d = os.path.join(PATCH, "orig15")
os.makedirs(d, exist_ok=True)
dst = os.path.join(d, "Nav.c")
if not os.path.exists(dst):
    open(dst, "wb").write(raw)

if crlf:
    t = t.replace("\n", "\r\n")
open(SRC, "wb").write(t.encode("gbk"))
print("Nav.c: watchdog cleanups")
