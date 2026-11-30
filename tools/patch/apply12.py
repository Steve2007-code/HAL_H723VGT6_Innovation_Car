#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""第十二刀: 斜线抄近路只用来收"楼梯", 不用来切直角路径。

第十一刀之后还是偏: (1200,2050)->(2087,2012)->(2037,387), 因为斜线跳把
"沿 x=2075 直下"的两段接成了一条 -1.8 度 的斜线 —— 位置上离轨道只有 13mm,
但它不是那条竖直轨道。

现在按 A* 路径拐弯次数判断: 这段路如果是直角/L(拐 <=3 次), 只允许同轴跳,
一段段沿格子走(格子贴着轨道); 只有真的是楼梯(拐 >=4 次, 启停区口袋那种)
才允许斜线一步收掉。
"""
import os

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
SRC = os.path.join(ROOT, "HAL_H723VGT6_Innovation_Car", "MDK-ARM", "USER", "src", "Nav.c")
PATCH = os.path.join(ROOT, "tools", "patch")

raw = open(SRC, "rb").read()
crlf = b"\r\n" in raw
t = raw.replace(b"\r\n", b"\n").decode("gbk")

if "allow_diag = (uint8_t)(turns >= 4)" in t:
    raise SystemExit("already applied")

OLD = u"""                            allow_mm = (float)devp * MAP_CELL_MM + MAP_CELL_MM;
                            if (allow_mm < 50.0f) allow_mm = 50.0f;   /* 下限 2 格: 盖住格心 12.5mm 的量化误差 */

                            if (s_jump((float)s_px[k], (float)s_py[k],
                                       (float)s_px[m], (float)s_py[m],
                                       &jx, &jy, 1, allow_mm))"""
NEW = u"""                            allow_mm = (float)devp * MAP_CELL_MM + MAP_CELL_MM;
                            if (allow_mm < 50.0f) allow_mm = 50.0f;   /* 下限 2 格: 盖住格心 12.5mm 的量化误差 */

                            /* 这段 A* 路径拐了几次? 直角/L(<=3) 只许同轴跳, 沿格子走;
                               真是楼梯(>=4 次)才用斜线一步收掉, 免得又回到 9 个碎段。 */
                            {
                                int turns = 0;
                                int pr = 0, pc = 0;
                                for (jj = k + 1; jj <= m; jj++)
                                {
                                    int dr = (int)s_px[jj] - (int)s_px[jj - 1];
                                    int dc = (int)s_py[jj] - (int)s_py[jj - 1];
                                    int sr = (dr > 0) - (dr < 0);
                                    int sc = (dc > 0) - (dc < 0);
                                    if (jj > k + 1 && (sr != pr || sc != pc)) turns++;
                                    pr = sr;  pc = sc;
                                }
                                allow_diag = (uint8_t)(turns >= 4);
                            }

                            if (s_jump((float)s_px[k], (float)s_py[k],
                                       (float)s_px[m], (float)s_py[m],
                                       &jx, &jy, allow_diag, allow_mm))"""
if t.count(OLD) != 1:
    raise SystemExit("anchor: %d hits" % t.count(OLD))
t = t.replace(OLD, NEW, 1)

# 需要 allow_diag 变量
OLD2 = u"""                        float allow_mm = (float)(ASTAR_GUIDE_BAND * MAP_CELL_MM);"""
NEW2 = u"""                        float allow_mm = (float)(ASTAR_GUIDE_BAND * MAP_CELL_MM);
                        uint8_t allow_diag = 1;"""
if t.count(OLD2) != 1:
    raise SystemExit("anchor2: %d hits" % t.count(OLD2))
t = t.replace(OLD2, NEW2, 1)

d = os.path.join(PATCH, "orig12")
os.makedirs(d, exist_ok=True)
dst = os.path.join(d, "Nav.c")
if not os.path.exists(dst):
    open(dst, "wb").write(raw)

if crlf:
    t = t.replace("\n", "\r\n")
open(SRC, "wb").write(t.encode("gbk"))
print("Nav.c: diagonal shortcut only for staircases")
