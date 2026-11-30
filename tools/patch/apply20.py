#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""第二十刀: 修 <<p>> 反向时"转一下就停"。

现象: 在 (2075,2050) 车头朝上, 发 <<p 2075 400>> (正后方), 车动一下就停。
原因: mode2 里有一条 G51 规则
        if (s_wpi == 1) { s_turn_phase = 2; wz = 0; }   /* 第一段不转车头 */
      它是给"航线第一段斜着出启停区"用的; 但 <<p>> 单点规划时第一个航点就在脚下,
      s_wpi 也是 1 -> 车头被锁住、直接倒车/硬平移, 航向差 180 度。
      然后我新加的 why=9 保护(平移时航向偏差 >60 度持续 1.5s)就把车停住了
      -> 看起来就是"转一下就停"。

改法:
  1) G51 只对航线模式(rt_line)生效;
  2) <<p>>/<<g>>/<<z>> 单点规划时把 rt_line 清 0;
  3) 单点规划失败时也把原因打出来 (以前只有航线模式才打印)。
"""
import os

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
SRC = os.path.join(ROOT, "HAL_H723VGT6_Innovation_Car", "MDK-ARM", "USER", "src", "Nav.c")
PATCH = os.path.join(ROOT, "tools", "patch")

raw = open(SRC, "rb").read()
crlf = b"\r\n" in raw
t = raw.replace(b"\r\n", b"\n").decode("gbk")

if "G51 只对航线模式" in t:
    raise SystemExit("already applied")


def sub(old, new, tag):
    global t
    if t.count(old) != 1:
        raise SystemExit("ANCHOR %s: %d hits" % (tag, t.count(old)))
    t = t.replace(old, new, 1)


# 1) G51 限定航线模式
sub(u"""    if (s_wpi == 1)
    {
        s_turn_phase = 2;      /* 直接进入平移相 */
        wz = 0.0f;             /* 不转车头 */
    }""",
    u"""    /* G51 只对航线模式(第一段斜着出启停区)生效。2026-12-01: 单点 <<p>> 反向时
       第一个航点也在脚下, 以前也被这条锁住车头 -> 倒车 180 度 -> why=9 停车。 */
    if (s_wpi == 1 && rt_line)
    {
        s_turn_phase = 2;      /* 直接进入平移相 */
        wz = 0.0f;             /* 不转车头 */
    }""",
    "nav.g51")

# 2) 单点规划不是航线
sub(u"""static uint8_t s_plan_cells(uint8_t row, uint8_t col)
{
    int sr, sc, gr, gc, n;""",
    u"""static uint8_t s_plan_cells(uint8_t row, uint8_t col)
{
    int sr, sc, gr, gc, n;

    rt_line = 0;                 /* 2026-12-01: 单点规划不是航线模式 */""",
    "nav.planline")

# 3) 单点规划失败也报原因
sub(u"""void Nav_RoutePoll(void)
{
    g_nav_main_beat = Tick;   /* 2026-12-01: 主循环活着的心跳 */""",
    u"""void Nav_RoutePoll(void)
{
    static uint8_t s_fail_printed = 0;

    g_nav_main_beat = Tick;   /* 2026-12-01: 主循环活着的心跳 */

    /* 2026-12-01: 单点规划(<<p>>/<<g>>)没有航线, 失败原因以前不打, 这里补上 */
    if (g_nav_state == NAV_FAIL && !s_route_on && !s_fail_printed)
    {
        s_fail_printed = 1;
        printf("# nav FAIL  why=%d  (1=IMU失效 2=转向超时 3=规划失败 4=起终点不可规划 5=yaw冻结 7=欧拉角冻结 8=主循环卡死 9=边走边转失控)\\r\\n",
               g_nav_fail_why);
    }
    if (g_nav_state != NAV_FAIL) s_fail_printed = 0;""",
    "nav.failprint")
d = os.path.join(PATCH, "orig20")
os.makedirs(d, exist_ok=True)
dst = os.path.join(d, "Nav.c")
if not os.path.exists(dst):
    open(dst, "wb").write(raw)

if crlf:
    t = t.replace("\n", "\r\n")
open(SRC, "wb").write(t.encode("gbk"))
print("Nav.c: G51 limited to line routes + single-point fail print")
