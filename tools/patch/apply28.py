#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""第二十八刀: 转向超时改成"卡住检测", 不再按时间一刀切。

2026-12-01: <<J 1>> 之后在 W1(2075,400) 停一下转 35 度, 结果 why=2 转向超时失败,
用户观察"起步转向好慢, 然后就不动了"。
上一刀的公式 1200 + |err|*1500 对 35 度只给 2.1 秒, 而原地起步要克服静摩擦,
前一两秒几乎不怎么转 —— 于是被判超时。这是保护器太紧, 不是车坏。

改法: 不看总时间, 看"还在不在转":
    - 每 5ms 比较 pose.yaw 与上次记录, 动了 >1.1 度就刷新进度时间戳;
    - 进度时间戳超过 800ms 没更新 -> 真的卡住 -> why=2;
    - 另外保留 20 秒绝对上限, 防无限自转。
"""
import os

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
SRC = os.path.join(ROOT, "HAL_H723VGT6_Innovation_Car", "MDK-ARM", "USER", "src", "Nav.c")
PATCH = os.path.join(ROOT, "tools", "patch")

raw = open(SRC, "rb").read()
crlf = b"\r\n" in raw
t = raw.replace(b"\r\n", b"\n").decode("gbk")

if "s_turn_prog_ms" in t:
    raise SystemExit("already applied")


def sub(old, new, tag):
    global t
    if t.count(old) != 1:
        raise SystemExit("ANCHOR %s: %d hits" % (tag, t.count(old)))
    t = t.replace(old, new, 1)


sub(u"""static uint32_t s_turn_allow_ms = NAV_TURN_TIMEOUT_MS;""",
    u"""static uint32_t s_turn_allow_ms = NAV_TURN_TIMEOUT_MS;
/* 2026-12-01: 转向"卡住检测" —— 只要还在转就一直等, 800ms 不动才算失败 */
static uint32_t s_turn_prog_ms  = 0;
static float    s_turn_last_yaw = 0.0f;
#define NAV_TURN_STUCK_MS   800u
#define NAV_TURN_HARD_MS    20000u""",
    "decl")

# 运行段原地转向
sub(u"""            if (s_turn_ms == 0)
            {
                s_turn_ms = Tick;
                s_turn_allow_ms = 1200u + (uint32_t)(fabsf(yaw_err) * 1500.0f);
            }
            else if ((uint32_t)(Tick - s_turn_ms) > s_turn_allow_ms)
            {
                s_turn_ms = 0;
                s_settle_ms = 0;  s_settle_t0 = 0;
                Chassis_Hold();
                g_nav_fail_why = 2;
                g_nav_state = NAV_FAIL;
                return;
            }""",
    u"""            if (s_turn_ms == 0)
            {
                s_turn_ms = Tick;
                s_turn_prog_ms  = Tick;
                s_turn_last_yaw = g_pose.yaw;
            }
            else
            {
                float dy = fabsf(Attitude_WrapPi(g_pose.yaw - s_turn_last_yaw));
                if (dy > 0.02f) { s_turn_prog_ms = Tick; s_turn_last_yaw = g_pose.yaw; }
                if ((uint32_t)(Tick - s_turn_prog_ms) > NAV_TURN_STUCK_MS ||
                    (uint32_t)(Tick - s_turn_ms)      > NAV_TURN_HARD_MS)
                {
                    s_turn_ms = 0;
                    s_settle_ms = 0;  s_settle_t0 = 0;
                    Chassis_Hold();
                    g_nav_fail_why = 2;
                    g_nav_state = NAV_FAIL;
                    return;
                }
            }""",
    "run")

# 到点对准(NAV_ALIGN)
sub(u"""        if (s_turn_ms == 0)
        {
            s_turn_ms = Tick;
            s_turn_allow_ms = 1200u + (uint32_t)(fabsf(yaw_err) * 1500.0f);
        }
        else if ((uint32_t)(Tick - s_turn_ms) > s_turn_allow_ms)
        {
            s_turn_ms = 0;
            Chassis_Hold();
            g_nav_fail_why = 2;
            g_nav_state = NAV_FAIL;
            return;
        }""",
    u"""        if (s_turn_ms == 0)
        {
            s_turn_ms = Tick;
            s_turn_prog_ms  = Tick;
            s_turn_last_yaw = g_pose.yaw;
        }
        else
        {
            float dy = fabsf(Attitude_WrapPi(g_pose.yaw - s_turn_last_yaw));
            if (dy > 0.02f) { s_turn_prog_ms = Tick; s_turn_last_yaw = g_pose.yaw; }
            if ((uint32_t)(Tick - s_turn_prog_ms) > NAV_TURN_STUCK_MS ||
                (uint32_t)(Tick - s_turn_ms)      > NAV_TURN_HARD_MS)
            {
                s_turn_ms = 0;
                Chassis_Hold();
                g_nav_fail_why = 2;
                g_nav_state = NAV_FAIL;
                return;
            }
        }""",
    "align")

d = os.path.join(PATCH, "orig28")
os.makedirs(d, exist_ok=True)
dst = os.path.join(d, "Nav.c")
if not os.path.exists(dst):
    open(dst, "wb").write(raw)

if crlf:
    t = t.replace("\n", "\r\n")
open(SRC, "wb").write(t.encode("gbk"))
print("Nav.c: turn timeout -> stuck detection")
