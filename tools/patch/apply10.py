#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""第十刀: L 形抄近路只在"真的省路"时才用(>=150mm)。

现在的问题是: 从 (1200,2050) 出发, 跳点循环从最远的格往回试, 第一次能跳的
是路径末尾附近 (x=2037~2062) 的格子 —— L 拐角落在离轨道 13~38mm 的地方,
虽然勉强在走廊里, 但车实际走的竖线就不再是画的 x=2075 了。
其实这种 L 只省 50mm, 根本不值得离开轨道; 而启停区口袋那种楼梯, L 能省几百 mm。
所以加一条: L 形必须至少省 150mm 才允许用, 否则老老实实沿 A* 的格子走
(A* 本来就被限制在参考线走廊里, 沿它走就不会离轨道)。
"""
import os

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
SRC = os.path.join(ROOT, "HAL_H723VGT6_Innovation_Car", "MDK-ARM", "USER", "src", "Nav.c")
PATCH = os.path.join(ROOT, "tools", "patch")

raw = open(SRC, "rb").read()
crlf = b"\r\n" in raw
t = raw.replace(b"\r\n", b"\n").decode("gbk")

if "plen" in t:
    raise SystemExit("already applied")

OLD = u"""                        for (m = reached; m > k + 1; m--)
                        {
                            /* 允许的偏离额度 = 这段 A* 路径自己的最大偏离 + 1 格:
                               近路不许比它替掉的那段路更远离人画的轨道。 */
                            uint8_t devp = s_pdev[k];
                            int jj;
                            for (jj = k; jj <= m; jj++)
                                if (s_pdev[jj] > devp) devp = s_pdev[jj];
                            allow_mm = (float)devp * MAP_CELL_MM + MAP_CELL_MM;
                            if (allow_mm < 50.0f) allow_mm = 50.0f;   /* 下限 2 格: 盖住格心 12.5mm 的量化误差 */

                            if (s_jump((float)s_px[k], (float)s_py[k],
                                       (float)s_px[m], (float)s_py[m],
                                       &jx, &jy, 1, allow_mm))
                            {
                                jumped = 1;
                                break;
                            }
                        }"""
NEW = u"""                        for (m = reached; m > k + 1; m--)
                        {
                            /* 允许的偏离额度 = 这段 A* 路径自己的最大偏离 + 1 格:
                               近路不许比它替掉的那段路更远离人画的轨道。
                               plen 顺便把这小段 A* 路径的长度算出来, 用于判断 L 值不值得。 */
                            uint8_t devp = s_pdev[k];
                            int jj;
                            float plen = 0.0f;

                            for (jj = k; jj <= m; jj++)
                            {
                                if (s_pdev[jj] > devp) devp = s_pdev[jj];
                                if (jj > k)
                                    plen += fabsf((float)s_px[jj] - (float)s_px[jj - 1]) +
                                            fabsf((float)s_py[jj] - (float)s_py[jj - 1]);
                            }
                            allow_mm = (float)devp * MAP_CELL_MM + MAP_CELL_MM;
                            if (allow_mm < 50.0f) allow_mm = 50.0f;   /* 下限 2 格: 盖住格心 12.5mm 的量化误差 */

                            if (s_jump((float)s_px[k], (float)s_py[k],
                                       (float)s_px[m], (float)s_py[m],
                                       &jx, &jy, 1, allow_mm))
                            {
                                if (fabsf(jx - (float)s_px[m]) > 0.5f ||
                                    fabsf(jy - (float)s_py[m]) > 0.5f)
                                {
                                    /* 需要拐角(不是直着过去): 只在真的省路时才用 */
                                    float slen = fabsf(jx - (float)s_px[k]) + fabsf(jy - (float)s_py[k]) +
                                                 fabsf((float)s_px[m] - jx) + fabsf((float)s_py[m] - jy);
                                    if (plen - slen < 150.0f) continue;
                                }
                                jumped = 1;
                                break;
                            }
                        }"""
if t.count(OLD) != 1:
    raise SystemExit("anchor: %d hits" % t.count(OLD))
t = t.replace(OLD, NEW, 1)

d = os.path.join(PATCH, "orig10")
os.makedirs(d, exist_ok=True)
dst = os.path.join(d, "Nav.c")
if not os.path.exists(dst):
    open(dst, "wb").write(raw)

if crlf:
    t = t.replace("\n", "\r\n")
open(SRC, "wb").write(t.encode("gbk"))
print("Nav.c: L shortcut must save >=150mm")
