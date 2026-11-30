#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""第六刀: 让"重新规划"的路线也贴着人画的轨道。

问题(2026-11-30 实车): 封中心大格后, 中竖那段被绕成
    (1200,2050) -> (1937,2050) -> (1937,387) -> (1200,400)
x=1937 根本不在地画的轨道上(x=2075 才是). 两个原因:
  1) A* 只按"贴墙罚 + 参考线罚"选路, 参考线罚在 250mm 外就饱和了,
     两条通道代价一样时它就选近的那条(抄近路);
  2) 更主要的是航线装载里的 L 形抄近路: 从 (1937,2050) 一步 L 到 (1937,387),
     拐角离参考线 138mm, 但当时没人在乎.
改法:
  A. 有参考线时 A* 只在参考线两侧 ASTAR_GUIDE_BAND 格(125mm)内搜索,
     走廊被堵死才放开整张图(并置 g_astar_offline, 日志会打);
  B. s_jump 的 L 拐角 / 斜线中点也必须在这个走廊内, 否则不许抄近路.
"""
import os

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
U = os.path.join(ROOT, "HAL_H723VGT6_Innovation_Car", "MDK-ARM", "USER")
PATCH = os.path.join(ROOT, "tools", "patch")


def read_gbk(p):
    raw = open(p, "rb").read()
    return raw.replace(b"\r\n", b"\n").decode("gbk"), (b"\r\n" in raw)


def write_gbk(p, t, crlf):
    if crlf:
        t = t.replace("\n", "\r\n")
    open(p, "wb").write(t.encode("gbk"))


def backup(p, tag):
    d = os.path.join(PATCH, "orig6")
    os.makedirs(d, exist_ok=True)
    dst = os.path.join(d, tag)
    if not os.path.exists(dst):
        open(dst, "wb").write(open(p, "rb").read())


def sub(t, old, new, tag, n=1):
    if t.count(old) != n:
        raise SystemExit("ANCHOR %s: %d hits" % (tag, t.count(old)))
    return t.replace(old, new, n)


# ============================ AStar.h ============================
p = os.path.join(U, "inc", "AStar.h")
backup(p, "AStar.h")
t, crlf = read_gbk(p)
t = sub(t, "#define BIG_N   5",
        "#define BIG_N   5\n"
        "/* 有参考线时 A* 只在参考线两侧这么多格(5 格 = 125mm)内搜索:\n"
        "   绕行也顺着人画的轨道绕, 不抄近路切到两条轨道中间的空白里。 */\n"
        "#define ASTAR_GUIDE_BAND  5\nextern uint8_t g_astar_offline;   /* 1 = 这次 A* 走出了参考线走廊 */",
        "astar.h-band")
write_gbk(p, t, crlf)
print("AStar.h ok")

# ============================ AStar.c ============================
p = os.path.join(U, "src", "AStar.c")
backup(p, "AStar.c")
t, crlf = read_gbk(p)

# 1) s_search 改名 + 记录是否为"出线"规划
t = sub(t, "int AStar_Search(int sr, int sc, int gr, int gc, uint8_t *out, int max_cells)\n{\n    int i, r, c, nr, nc, dr, dc, cur, n = 0;",
        "static int s_search(int sr, int sc, int gr, int gc, uint8_t *out, int max_cells)\n{\n    int i, r, c, nr, nc, dr, dc, cur, n = 0;",
        "astar.rename")

# 2) 走廊开关变量(必须在 s_search 之前声明)
t = sub(t, "static uint8_t s_gdist[MAP_CELLS];",
        "static uint8_t s_gdist[MAP_CELLS];\n"
        "static uint8_t s_band = 0;             /* 0=不限制; >0 = 只搜参考线两侧这么多格 */\n"
        "uint8_t        g_astar_offline = 0;    /* 1 = 这次 A* 走出了参考线走廊 */",
        "astar.bandvar")

# 3) 邻域里加走廊限制
t = sub(t, "                if (!Map_Free(nr, nc)) continue;\n                /* 步长代价",
        "                if (!Map_Free(nr, nc)) continue;\n"
        "                if (s_band && s_gdist[IDX(nr, nc)] > s_band) continue;   /* 参考线走廊外不搜 */\n"
        "                /* 步长代价",
        "astar.band")

# 4) 文件末尾追加: 对外的 AStar_Search(先走廊内搜, 搜不到再放开)
WRAP = u"""
/* 2026-11-30: 参考线走廊。
   有参考线时先只在这条走廊里搜(贴着人画的轨道绕), 搜不到(轨道被障碍彻底截断)
   才放开整张图再搜一次 —— 那一次会置 g_astar_offline=1, Nav 会打印出来。 */
int AStar_Search(int sr, int sc, int gr, int gc, uint8_t *out, int max_cells)
{
    int n;

    g_astar_offline = 0;
    s_band = AStar_GuideOn() ? (uint8_t)ASTAR_GUIDE_BAND : (uint8_t)0;
    n = s_search(sr, sc, gr, gc, out, max_cells);
    if (n < 0 && s_band)
    {
        s_band = 0;
        n = s_search(sr, sc, gr, gc, out, max_cells);
        g_astar_offline = 1;
    }
    s_band = 0;
    return n;
}
"""
if not t.endswith("\n"):
    t += "\n"
t += WRAP
write_gbk(p, t, crlf)
print("AStar.c ok")

# ============================ Nav.c ============================
p = os.path.join(U, "src", "Nav.c")
backup(p, "Nav.c")
t, crlf = read_gbk(p)

OLD = u"""        if (ok1 && ok2 && AStar_GuideOn())
        {
            int ra, ca, rb, cb;
            s_xy_to_cell(x1, y0, &ra, &ca);
            s_xy_to_cell(x0, y1, &rb, &cb);
            if (AStar_GuideDistMm(rb, cb) + 1.0f < AStar_GuideDistMm(ra, ca))
                ok1 = 0;                                          /* 另一个拐角更贴参考线 */
            else
                ok2 = 0;
        }
        if (ok1) { *cx = x1;  *cy = y0;  return 1; }
        if (ok2) { *cx = x0;  *cy = y1;  return 1; }
    }

    if (allow_diag && s_los(x0, y0, x1, y1)) return 1;        /* 3) 斜线兜底 */
    return 0;"""
NEW = u"""        if (ok1 && ok2 && AStar_GuideOn())
        {
            int ra, ca, rb, cb;
            s_xy_to_cell(x1, y0, &ra, &ca);
            s_xy_to_cell(x0, y1, &rb, &cb);
            if (AStar_GuideDistMm(rb, cb) + 1.0f < AStar_GuideDistMm(ra, ca))
                ok1 = 0;                                          /* 另一个拐角更贴参考线 */
            else
                ok2 = 0;
        }
        /* 有参考线时, 只允许"贴着参考线"的 L 拐角, 否则老老实实走 A*(A* 也被限在走廊里):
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
        if (ok2) { *cx = x0;  *cy = y1;  return 1; }
    }

    /* 3) 斜线兜底: 同样要求中点贴着参考线(启停区口袋那两条斜线本来就在参考线上) */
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
t = sub(t, OLD, NEW, "nav.jump.band")

# 装载时统计"出线"规划, 一起打印
t = sub(t, "                    astar_legs++;\n                    if (AStar_PathDevMm() > dev_max) dev_max = AStar_PathDevMm();",
        "                    astar_legs++;\n"
        "                    if (g_astar_offline) offline_legs++;   /* 走廊被堵死, 这条是出线绕的 */\n"
        "                    if (AStar_PathDevMm() > dev_max) dev_max = AStar_PathDevMm();",
        "nav.astar.offline")

t = sub(t, "    uint8_t astar_legs = 0;",
        "    uint8_t astar_legs = 0;\n    uint8_t offline_legs = 0;",
        "nav.astar.decl")

t = sub(t, u"""    printf("# route%d planned: %d targets -> %d waypoints, %d A* detour(s), worst deviation from reference %.0fmm\\r\\n",
           rt_id, rt_n, s_tn, astar_legs, dev_max);""",
        u"""    printf("# route%d planned: %d targets -> %d waypoints, %d A* detour(s) (%d off-line), worst deviation %.0fmm\\r\\n",
           rt_id, rt_n, s_tn, astar_legs, offline_legs, dev_max);""",
        "nav.astar.print")

write_gbk(p, t, crlf)
print("Nav.c ok")
