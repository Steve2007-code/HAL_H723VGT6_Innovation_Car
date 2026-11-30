#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""第七刀: 抄近路也要整段贴着参考线。

第六刀只检查了 L 拐角那个点, 结果 (1937,2050)->(1937,387) 还是被放行:
拐角 (1937,387) 恰好离底部那条 y=400 的轨道只有 12.5mm(一格), 但整条 1663mm
的竖腿其实离最近的竖直轨道(x=2075)有 138mm —— 车就是沿着这条"谁也没画过"的线走的。
现在改成: 整段(直线/L两条腿/斜线)每 50mm 采一点, 全部落在参考线走廊内才允许抄近路。
"""
import os

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
SRC = os.path.join(ROOT, "HAL_H723VGT6_Innovation_Car", "MDK-ARM", "USER", "src", "Nav.c")
PATCH = os.path.join(ROOT, "tools", "patch")

raw = open(SRC, "rb").read()
crlf = b"\r\n" in raw
t = raw.replace(b"\r\n", b"\n").decode("gbk")

if "s_near_guide" in t:
    raise SystemExit("already applied")


def sub(old, new, tag):
    global t
    if t.count(old) != 1:
        raise SystemExit("ANCHOR %s: %d hits" % (tag, t.count(old)))
    t = t.replace(old, new, 1)


# 1) 新增整段贴近判据, 放在 s_jump 前面
FUNC = u"""/* 这条直线段是否整段都落在参考线走廊内。
   有参考线时才检查: 每 50mm 采一点, 全部要在 ASTAR_GUIDE_BAND 格(125mm)内。
   没有参考线(单点导航 <<p>>)时一律放行。 */
static uint8_t s_near_guide(float x0, float y0, float x1, float y1)
{
    int i, n;
    float lim;

    if (!AStar_GuideOn()) return 1u;
    lim = (float)(ASTAR_GUIDE_BAND * MAP_CELL_MM);
    n = (int)(sqrtf((x1 - x0) * (x1 - x0) + (y1 - y0) * (y1 - y0)) / 50.0f) + 1;
    for (i = 0; i <= n; i++)
    {
        float tt = (float)i / (float)n;
        int r, c;
        s_xy_to_cell(x0 + (x1 - x0) * tt, y0 + (y1 - y0) * tt, &r, &c);
        if (AStar_GuideDistMm(r, c) > lim) return 0u;
    }
    return 1u;
}

/* 两点之间能不能一跳到位:"""
sub("/* 两点之间能不能一跳到位:", FUNC, "nav.nearguide")

# 2) 同轴直连也要贴线
sub("    *cx = x1;\n    *cy = y1;\n    if (s_los_axis(x0, y0, x1, y1)) return 1;                 /* 1) 同轴 */",
        "    *cx = x1;\n    *cy = y1;\n"
        "    if (s_los_axis(x0, y0, x1, y1) && s_near_guide(x0, y0, x1, y1))\n"
        "        return 1;                                             /* 1) 同轴 */",
        "nav.jump.axis")

# 3) L: 两条腿都要贴线(替换掉第六刀只查拐角的写法)
OLD_L = u"""        /* 有参考线时, 只允许"贴着参考线"的 L 拐角, 否则老老实实走 A*(A* 也被限在走廊里):
           不然会出现 (1937,2050)->(1937,387) 这种抄近路, 拐角离人画的竖直轨道 138mm,
           实车就走出一条谁也没画过的线。 */
        if (AStar_GuideOn())
        {
            int r, c;
            float lim = (float)(ASTAR_GUIDE_BAND * MAP_CELL_MM);
            if (ok1)
            {
                s_xy_to_cell(x1, y0, &r, &c);
                if (AStar_GuideDistMm(r, c) > lim) ok1 = 0;
            }
            if (ok2)
            {
                s_xy_to_cell(x0, y1, &r, &c);
                if (AStar_GuideDistMm(r, c) > lim) ok2 = 0;
            }
        }
        if (ok1) { *cx = x1;  *cy = y0;  return 1; }
        if (ok2) { *cx = x0;  *cy = y1;  return 1; }"""
NEW_L = u"""        /* L 的两条腿都要整段贴着参考线, 否则老老实实走 A*(A* 本身也被限在走廊里):
           不然会出现 (1937,2050)->(1937,387) 这种抄近路 —— 拐角离轨道只有一格,
           但那条 1663mm 的竖腿离最近的竖直轨道 138mm, 车就走出谁也没画过的线了。 */
        if (ok1 && !s_near_guide(x0, y0, x1, y0)) ok1 = 0;
        if (ok1 && !s_near_guide(x1, y0, x1, y1)) ok1 = 0;
        if (ok2 && !s_near_guide(x0, y0, x0, y1)) ok2 = 0;
        if (ok2 && !s_near_guide(x0, y1, x1, y1)) ok2 = 0;
        if (ok1) { *cx = x1;  *cy = y0;  return 1; }
        if (ok2) { *cx = x0;  *cy = y1;  return 1; }"""
sub(OLD_L, NEW_L, "nav.jump.L")

# 4) 斜线兜底: 整段贴线
OLD_D = u"""    /* 3) 斜线兜底: 同样要求中点贴着参考线(启停区口袋那两条斜线本来就在参考线上) */
    if (allow_diag && s_los(x0, y0, x1, y1))
    {
        if (AStar_GuideOn())
        {
            int r, c;
            s_xy_to_cell((x0 + x1) * 0.5f, (y0 + y1) * 0.5f, &r, &c);
            if (AStar_GuideDistMm(r, c) > (float)(ASTAR_GUIDE_BAND * MAP_CELL_MM)) return 0;
        }
        return 1;
    }
    return 0;"""
NEW_D = u"""    /* 3) 斜线兜底: 整段贴线(启停区口袋那两条斜线本来就在参考线上) */
    if (allow_diag && s_los(x0, y0, x1, y1) && s_near_guide(x0, y0, x1, y1)) return 1;
    return 0;"""
sub(OLD_D, NEW_D, "nav.jump.diag")

d = os.path.join(PATCH, "orig7")
os.makedirs(d, exist_ok=True)
dst = os.path.join(d, "Nav.c")
if not os.path.exists(dst):
    open(dst, "wb").write(raw)

if crlf:
    t = t.replace("\n", "\r\n")
open(SRC, "wb").write(t.encode("gbk"))
print("Nav.c: whole-segment guide check added")
