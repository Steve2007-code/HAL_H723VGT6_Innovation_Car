#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""第八刀: 抄近路的"偏离额度"改成相对值。

第七刀用的是固定 125mm 走廊, 结果 (13,78)->(80,83) 这种 L 还是被放行:
竖腿在 x=1962, 离 x=2075 的竖直轨道 112mm —— 刚好在 125mm 以内, 车又走了一条没画过的线。

现在改成: 一次抄近路, 允许的偏离 = 它替掉的那段 A* 路径自己的最大偏离 + 1 格。
   - 绕障碍时 A* 路径本来就贴着轨道(12mm), 额度 37mm -> 112mm 的近路被拒 -> 老实按 A* 走;
   - 启停区口袋那种楼梯, A* 路径自己就偏在弦上, 额度跟着放宽 -> 仍然一跳归并, 不会又变 9 个碎段。
"""
import os

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
SRC = os.path.join(ROOT, "HAL_H723VGT6_Innovation_Car", "MDK-ARM", "USER", "src", "Nav.c")
PATCH = os.path.join(ROOT, "tools", "patch")

raw = open(SRC, "rb").read()
crlf = b"\r\n" in raw
t = raw.replace(b"\r\n", b"\n").decode("gbk")

if "s_pdev" in t:
    raise SystemExit("already applied")


def sub(old, new, tag):
    global t
    if t.count(old) != 1:
        raise SystemExit("ANCHOR %s: %d hits" % (tag, t.count(old)))
    t = t.replace(old, new, 1)


# 1) 每条 A* 路径逐格偏离(格), 供"相对额度"用
sub("static uint8_t s_otask[NAV_WP_BUF];",
    "static uint8_t s_otask[NAV_WP_BUF];\n"
    "static uint8_t s_pdev[MAP_CELLS];     /* 临时: 本次 A* 路径每格离参考线的距离(格) */",
    "nav.pdev.decl")

# 2) s_near_guide 带额度参数
sub("static uint8_t s_near_guide(float x0, float y0, float x1, float y1)\n{\n    int i, n;\n    float lim;\n\n    if (!AStar_GuideOn()) return 1u;\n    lim = (float)(ASTAR_GUIDE_BAND * MAP_CELL_MM);",
    "static uint8_t s_near_guide(float x0, float y0, float x1, float y1, float lim)\n{\n    int i, n;\n\n    if (!AStar_GuideOn()) return 1u;",
    "nav.nearguide.sig")

# 3) s_jump 带额度参数
sub("static uint8_t s_jump(float x0, float y0, float x1, float y1,\n                      float *cx, float *cy, uint8_t allow_diag)",
    "static uint8_t s_jump(float x0, float y0, float x1, float y1,\n                      float *cx, float *cy, uint8_t allow_diag, float allow_mm)",
    "nav.jump.sig")

for a, b in (
    ("s_los_axis(x0, y0, x1, y1) && s_near_guide(x0, y0, x1, y1)",
     "s_los_axis(x0, y0, x1, y1) && s_near_guide(x0, y0, x1, y1, allow_mm)"),
    ("if (ok1 && !s_near_guide(x0, y0, x1, y0)) ok1 = 0;",
     "if (ok1 && !s_near_guide(x0, y0, x1, y0, allow_mm)) ok1 = 0;"),
    ("if (ok1 && !s_near_guide(x1, y0, x1, y1)) ok1 = 0;",
     "if (ok1 && !s_near_guide(x1, y0, x1, y1, allow_mm)) ok1 = 0;"),
    ("if (ok2 && !s_near_guide(x0, y0, x0, y1)) ok2 = 0;",
     "if (ok2 && !s_near_guide(x0, y0, x0, y1, allow_mm)) ok2 = 0;"),
    ("if (ok2 && !s_near_guide(x0, y1, x1, y1)) ok2 = 0;",
     "if (ok2 && !s_near_guide(x0, y1, x1, y1, allow_mm)) ok2 = 0;"),
    ("if (allow_diag && s_los(x0, y0, x1, y1) && s_near_guide(x0, y0, x1, y1)) return 1;",
     "if (allow_diag && s_los(x0, y0, x1, y1) && s_near_guide(x0, y0, x1, y1, allow_mm)) return 1;"),
):
    sub(a, b, "nav.jump.call")

# 4) 直接连线的调用: 固定走廊额度
sub("            if (s_jump(cx, cy, tx, ty, &jx, &jy, 0))",
    "            if (s_jump(cx, cy, tx, ty, &jx, &jy, 0,\n"
    "                       (float)(ASTAR_GUIDE_BAND * MAP_CELL_MM)))",
    "nav.jump.call1")

# 5) A* 分支: 先算好每格偏离, 再按"相对额度"挑近路
sub("""                    s_px[0] = (int16_t)cx;      /* 段首用真实位姿, 不用格心 */
                    s_py[0] = (int16_t)cy;
""",
    """                    s_px[0] = (int16_t)cx;      /* 段首用真实位姿, 不用格心 */
                    s_py[0] = (int16_t)cy;
                    for (j = 0; j < n; j++)
                    {
                        float d = AStar_GuideDistMm(s_cells[2 * j], s_cells[2 * j + 1]);
                        if (d > 6000.0f) d = 6000.0f;
                        s_pdev[j] = (uint8_t)(d / MAP_CELL_MM + 0.5f);
                    }
""",
    "nav.pdev.fill")

sub("""                        int reached = n - 1;
                        int jumped  = 0;
                        float jx = (float)s_px[k + 1];
                        float jy = (float)s_py[k + 1];
""",
    """                        int reached = n - 1;
                        int jumped  = 0;
                        float jx = (float)s_px[k + 1];
                        float jy = (float)s_py[k + 1];
                        float allow_mm = (float)(ASTAR_GUIDE_BAND * MAP_CELL_MM);
""",
    "nav.jump.decl")

sub("""                        for (m = reached; m > k + 1; m--)
                        {
                            if (s_jump((float)s_px[k], (float)s_py[k],
                                       (float)s_px[m], (float)s_py[m],
                                       &jx, &jy, 1))
                            {
                                jumped = 1;
                                break;
                            }
                        }
""",
    """                        for (m = reached; m > k + 1; m--)
                        {
                            /* 允许的偏离额度 = 这段 A* 路径自己的最大偏离 + 1 格:
                               近路不许比它替掉的那段路更远离人画的轨道。 */
                            uint8_t devp = s_pdev[k];
                            int jj;
                            for (jj = k; jj <= m; jj++)
                                if (s_pdev[jj] > devp) devp = s_pdev[jj];
                            allow_mm = (float)devp * MAP_CELL_MM + MAP_CELL_MM;
                            if (allow_mm < (float)(ASTAR_GUIDE_BAND * MAP_CELL_MM))
                                allow_mm = (float)(ASTAR_GUIDE_BAND * MAP_CELL_MM);

                            if (s_jump((float)s_px[k], (float)s_py[k],
                                       (float)s_px[m], (float)s_py[m],
                                       &jx, &jy, 1, allow_mm))
                            {
                                jumped = 1;
                                break;
                            }
                        }
""",
    "nav.jump.allow")

d = os.path.join(PATCH, "orig8")
os.makedirs(d, exist_ok=True)
dst = os.path.join(d, "Nav.c")
if not os.path.exists(dst):
    open(dst, "wb").write(raw)

if crlf:
    t = t.replace("\n", "\r\n")
open(SRC, "wb").write(t.encode("gbk"))
print("Nav.c: relative shortcut allowance")
