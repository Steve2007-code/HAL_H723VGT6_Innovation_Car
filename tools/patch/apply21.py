#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""第二十一刀: 转向超时按角度给, 不再固定 3.5 秒。

复现(主机侧状态机仿真, <<p 2075 400>> 从 (2075,2050) 车头朝上):
    t=0     wz=-1.20  yaw=90.0
    t=2500  wz=-1.20  yaw=-79.9
    t=3500  wz= +0.00 yaw=-88.9  ph=1   <-- 到这一步用了 3.5 秒
而 NAV_TURN_TIMEOUT_MS 是写死的 3500ms, 实车任何一点滞后就会在这里判 why=2,
于是车停在半路、车头停在"左/斜"的位置 —— 就是用户看到的"转一会就停了、车头朝左"。

改成按角度给: 1.2s + 1.5s/rad (180 度 = 3.14rad -> 5.9s, 90 度 -> 3.55s)。
"""
import os

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
SRC = os.path.join(ROOT, "HAL_H723VGT6_Innovation_Car", "MDK-ARM", "USER", "src", "Nav.c")
PATCH = os.path.join(ROOT, "tools", "patch")

raw = open(SRC, "rb").read()
crlf = b"\r\n" in raw
t = raw.replace(b"\r\n", b"\n").decode("gbk")

if "s_turn_allow_ms" in t:
    raise SystemExit("already applied")


def sub(old, new, tag):
    global t
    if t.count(old) != 1:
        raise SystemExit("ANCHOR %s: %d hits" % (tag, t.count(old)))
    t = t.replace(old, new, 1)


sub(u"""#define NAV_TURN_TIMEOUT_MS    3500u""",
    u"""#define NAV_TURN_TIMEOUT_MS    3500u   /* 兜底值, 实际按角度算, 见 s_turn_allow_ms */
static uint32_t s_turn_allow_ms = NAV_TURN_TIMEOUT_MS;""",
    "nav.timeout.decl")

# 运行段的原地转向
sub(u"""            /* 超时: 转不动就判失败, 绝不无限转 */
            if (s_turn_ms == 0) s_turn_ms = Tick;
            else if ((uint32_t)(Tick - s_turn_ms) > NAV_TURN_TIMEOUT_MS)
            {""",
    u"""            /* 超时: 转不动就判失败, 绝不无限转。2026-12-01: 按起始角度给足时间,
               否则 180 度掉头(实测 3.5s)会正好撞上固定 3.5s 的阈值。 */
            if (s_turn_ms == 0)
            {
                s_turn_ms = Tick;
                s_turn_allow_ms = 1200u + (uint32_t)(fabsf(yaw_err) * 1500.0f);
            }
            else if ((uint32_t)(Tick - s_turn_ms) > s_turn_allow_ms)
            {""",
    "nav.timeout.run")

# 到点对准(NAV_ALIGN)
sub(u"""        if (s_turn_ms == 0) s_turn_ms = Tick;
        else if ((uint32_t)(Tick - s_turn_ms) > NAV_TURN_TIMEOUT_MS)
        {
            s_turn_ms = 0;
            Chassis_Hold();
            g_nav_fail_why = 2;
            g_nav_state = NAV_FAIL;
            return;
        }
        Chassis_SetBodyVel(0.0f, 0.0f, wz);""",
    u"""        if (s_turn_ms == 0)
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
        }
        Chassis_SetBodyVel(0.0f, 0.0f, wz);""",
    "nav.timeout.align")

d = os.path.join(PATCH, "orig21")
os.makedirs(d, exist_ok=True)
dst = os.path.join(d, "Nav.c")
if not os.path.exists(dst):
    open(dst, "wb").write(raw)

if crlf:
    t = t.replace("\n", "\r\n")
open(SRC, "wb").write(t.encode("gbk"))
print("Nav.c: turn timeout proportional to angle")
