#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""第十九刀: 修 <<q>>/<<r>> 设定朝向不准的 bug。

ATT_DIRECT_EULER=1 时, g_att.yaw 每 5ms 都被 IMU 欧拉角覆盖,
所以 Attitude_ZeroYaw() 是**空的**; 而这三个函数都是
    Attitude_ZeroYaw();  s_yaw_off = 目标角;
结果 map_yaw = 欧拉角 + 目标角 —— 只有"上电后车没转过(欧拉角=0)"时才对。
2026-12-01 实测: 摆好车发 <<q 2075 400 90>>, <<i>> 里 euler yaw=-1.43,
车实际按 91.4 度开直线, 1650mm 走完偏 41mm —— 这就是"明明摆正了还跑歪"。

正确做法: 按"当前欧拉角"反算基准 —— s_yaw_off = 目标角 - 欧拉角,
这样 map_yaw 立刻等于目标角, 与车怎么摆无关。
"""
import os

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
SRC = os.path.join(ROOT, "HAL_H723VGT6_Innovation_Car", "MDK-ARM", "USER", "src", "Nav.c")
PATCH = os.path.join(ROOT, "tools", "patch")

raw = open(SRC, "rb").read()
crlf = b"\r\n" in raw
t = raw.replace(b"\r\n", b"\n").decode("gbk")

if "直读欧拉角模式下 Attitude_ZeroYaw" in t:
    raise SystemExit("already applied")


def sub(old, new, tag):
    global t
    if t.count(old) != 1:
        raise SystemExit("ANCHOR %s: %d hits" % (tag, t.count(old)))
    t = t.replace(old, new, 1)


NOTE = (u"    /* 2026-12-01: 直读欧拉角模式下 Attitude_ZeroYaw() 是空的(下个 5ms 就被\n"
        u"       欧拉角覆盖), 必须按当前欧拉角反算基准, 否则 <<q>> 报的朝向与实际差一个\n"
        u"       euler 值 —— 摆正了也会斜着跑。 */\n")

sub(u"""    Attitude_ZeroYaw();                 /* 摆车时车头须朝地图上方 */
    s_yaw_off  = NAV_YAW_INIT;""",
    u"""    Attitude_ZeroYaw();                 /* 摆车时车头须朝地图上方 */
""" + NOTE + u"""    s_yaw_off  = Attitude_WrapPi(NAV_YAW_INIT - g_att.yaw);""",
    "nav.resetpose")

sub(u"""    Nav_ResetPose(row, col);
    __disable_irq();
    s_yaw_off = ya;""",
    u"""    Nav_ResetPose(row, col);
    __disable_irq();
    s_yaw_off = Attitude_WrapPi(ya - g_att.yaw);""",
    "nav.resetposeto")

sub(u"""    Attitude_ZeroYaw();
    s_yaw_off = ya;""",
    u"""    Attitude_ZeroYaw();
    s_yaw_off = Attitude_WrapPi(ya - g_att.yaw);""",
    "nav.setposemm")

d = os.path.join(PATCH, "orig19")
os.makedirs(d, exist_ok=True)
dst = os.path.join(d, "Nav.c")
if not os.path.exists(dst):
    open(dst, "wb").write(raw)

if crlf:
    t = t.replace("\n", "\r\n")
open(SRC, "wb").write(t.encode("gbk"))
print("Nav.c: <<q>>/<<r>> yaw datum fixed")
