#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""第二十三刀: 单点规划的"同轴判断"给 30mm 容差, 消掉 37mm 的横移。

现象(2026-12-01):
  <<q 2075 2058 90>> 之后发 <<p 2075 400>>, 规划成
      (2075,2057) -> (2112,2062) -> (2112,400) -> (2075,400)
  那个 37mm 横移实车要 2.2 秒(两个原地 90 度), 纯打滑。

原因: 设完位姿到发 <<p>> 之间, 里程计又漂了 0.05mm, x 从 2075.0 变成 2074.95;
  而这里的判断是 int16 精确相等 ((int16)2074.95 = 2074 != 2075),
  于是"起点和终点同一列"不成立 -> 不做直连简化 -> A* 的格心路径留下来
  (格心 2112) -> 多一段横移。

改法: 同行/同列判断给 30mm 容差, 并且用 s_los(允许斜线) 检查;
30mm / 1650mm = 1 度以内的"斜"肉眼看不出来, 车本来就是按段航向直线走。
"""
import os

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
SRC = os.path.join(ROOT, "HAL_H723VGT6_Innovation_Car", "MDK-ARM", "USER", "src", "Nav.c")
PATCH = os.path.join(ROOT, "tools", "patch")

raw = open(SRC, "rb").read()
crlf = b"\r\n" in raw
t = raw.replace(b"\r\n", b"\n").decode("gbk")

if "30mm 容差" in t:
    raise SystemExit("already applied")

OLD = u"""        /* 2026-11-29: same-row / same-col jump only. A diagonal LOS
           shortcut would turn the orthogonal A* path back into a tilt. */
        while (j > i + 1)
        {
            if ((s_px[j] == s_px[i] || s_py[j] == s_py[i]) &&
                s_los_axis((float)s_px[i], (float)s_py[i],
                           (float)s_px[j], (float)s_py[j])) break;
            j--;
        }"""
NEW = u"""        /* 2026-12-01: 同行/同列的判断给 30mm 容差。
           以前用 int16 精确相等: 车停在 2074.95 和终点 2075 就差 0.05mm,
           截断成 2074 != 2075, 直连被拒 -> 留下 A* 格心的 37mm 横移
           (实车为这 37mm 要转两个 90 度, 2.2 秒白打滑)。
           30mm / 1650mm 不到 1 度, 肉眼就是一条直线。 */
        while (j > i + 1)
        {
            if ((fabsf((float)s_px[j] - (float)s_px[i]) < 30.0f ||
                 fabsf((float)s_py[j] - (float)s_py[i]) < 30.0f) &&
                s_los((float)s_px[i], (float)s_py[i],
                      (float)s_px[j], (float)s_py[j])) break;
            j--;
        }"""
if t.count(OLD) != 1:
    raise SystemExit("anchor: %d hits" % t.count(OLD))
t = t.replace(OLD, NEW, 1)

d = os.path.join(PATCH, "orig23")
os.makedirs(d, exist_ok=True)
dst = os.path.join(d, "Nav.c")
if not os.path.exists(dst):
    open(dst, "wb").write(raw)

if crlf:
    t = t.replace("\n", "\r\n")
open(SRC, "wb").write(t.encode("gbk"))
print("Nav.c: 30mm tolerance on the same-axis jump")
