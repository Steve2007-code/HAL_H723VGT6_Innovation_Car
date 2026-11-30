#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""第五刀: 避障的安全阀。

1) 目标点本身落在封锁格里时, 不再把航点硬改成那个点(否则车会往障碍物里开),
   改成保留最后一个可走格, 并把这次装载标记为"降级";
2) 作业点(任务点)被障碍盖住/不可达时, Nav_RouteStart 直接拒绝起跑,
   避免"少停一站还继续跑完"这种比停住更危险的失败。
"""
import os

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
SRC = os.path.join(ROOT, "HAL_H723VGT6_Innovation_Car", "MDK-ARM", "USER", "src", "Nav.c")
PATCH = os.path.join(ROOT, "tools", "patch")

raw = open(SRC, "rb").read()
crlf = b"\r\n" in raw
t = raw.replace(b"\r\n", b"\n").decode("gbk")

if "s_load_bad" in t:
    raise SystemExit("already applied")


def sub(old, new, tag):
    global t
    if t.count(old) != 1:
        raise SystemExit("ANCHOR %s: %d hits" % (tag, t.count(old)))
    t = t.replace(old, new, 1)


# 1) 标志位
sub("static uint8_t s_task_valid = 0;",
    "static uint8_t s_task_valid = 0;      /* 1 = s_ttask 由航线装载生成, 可信 */\n"
    "static uint8_t s_load_bad = 0;        /* 1 = 有作业点被障碍盖住/不可达, 不许起跑 */",
    "nav.loadbad")

# 2) 装载开头清标志
sub("    s_tn = 0;\n    s_tx[0] = cx;  s_ty[0] = cy;  s_ttask[0] = 0;  s_tn = 1;",
    "    s_load_bad = 0;\n"
    "    s_tn = 0;\n    s_tx[0] = cx;  s_ty[0] = cy;  s_ttask[0] = 0;  s_tn = 1;",
    "nav.loadbad.clear")

# 3) 终点改精确 mm 之前, 先确认它本身可走
OLD_END = u"""                    /* 终点一律用精确 mm: (tx,ty) 落在同一格里, 改坐标不会跑出可走格。
                       这一步很关键: 不改的话每个停靠点都停在格心(和图上差 12.5mm),
                       下一段开头还得再横移 12.5mm 去对线 -> 又变成一个碎段。 */
                    if (s_tn > 1)
                    {
                        s_tx[s_tn - 1] = tx;
                        s_ty[s_tn - 1] = ty;
                        s_ttask[s_tn - 1] = task;   /* 停靠点: 坐标怎么调整都还是任务点 */
                    }"""
NEW_END = u"""                    /* 终点用精确 mm: (tx,ty) 落在同一格里, 改坐标不会跑出可走格。
                       前提是这一格本身可走 —— 如果障碍正好盖住了作业点,
                       硬改坐标会让车往障碍物里开, 那就保留最后一个可走格并标记降级。 */
                    if (s_tn > 1)
                    {
                        int tr, tc;
                        s_xy_to_cell(tx, ty, &tr, &tc);
                        if (Map_Free(tr, tc))
                        {
                            s_tx[s_tn - 1] = tx;
                            s_ty[s_tn - 1] = ty;
                        }
                        else
                        {
                            if (task) s_load_bad = 1;
                            printf("# route%d WARN: target %d (%.0f,%.0f) is INSIDE an obstacle, stop at (%.0f,%.0f)\\r\\n",
                                   rt_id, i + 1, tx, ty, s_tx[s_tn - 1], s_ty[s_tn - 1]);
                        }
                        s_ttask[s_tn - 1] = task;   /* 停靠点: 坐标怎么调整都还是任务点 */
                    }"""
sub(OLD_END, NEW_END, "nav.loadbad.exact")

# 4) 整段不可达时: 作业点算降级
OLD_WARN = u"""        if (!appended)
        {
            printf("# route%d WARN: target %d (%.0f,%.0f) unreachable, SKIPPED\\r\\n",
                   rt_id, i + 1, tx, ty);
        }"""
NEW_WARN = u"""        if (!appended)
        {
            if (task) s_load_bad = 1;
            printf("# route%d WARN: target %d (%.0f,%.0f) unreachable, SKIPPED\\r\\n",
                   rt_id, i + 1, tx, ty);
        }"""
sub(OLD_WARN, NEW_WARN, "nav.loadbad.skip")

# 5) 起跑前检查
OLD_START = u"""        s_line_route_load();
        s_commit();
        printf("# route%d LINE mode: %d targets -> %d waypoints (L-merged)\\r\\n",
               rt_id, rt_n, s_tn);
        return;"""
NEW_START = u"""        s_line_route_load();
        if (s_load_bad)
        {
            /* 有作业点被障碍盖住 / 规划不到: 宁可不跑, 也不要少停一站还跑完 */
            s_route_on = 0;
            s_route_mode_restore();
            Nav_Stop();
            printf("# route%d REFUSED: a task station is blocked by an obstacle. Send <<O>> to check the 5x5 mask.\\r\\n",
                   rt_id);
            return;
        }
        s_commit();
        printf("# route%d LINE mode: %d targets -> %d waypoints (L-merged)\\r\\n",
               rt_id, rt_n, s_tn);
        return;"""
sub(OLD_START, NEW_START, "nav.loadbad.refuse")

d = os.path.join(PATCH, "orig5")
os.makedirs(d, exist_ok=True)
dst = os.path.join(d, "Nav.c")
if not os.path.exists(dst):
    open(dst, "wb").write(raw)

if crlf:
    t = t.replace("\n", "\r\n")
open(SRC, "wb").write(t.encode("gbk"))
print("Nav.c: obstacle safety valve added")
