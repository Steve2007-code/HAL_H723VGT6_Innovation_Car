#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""第二十二刀: 把场地边界也算进"离墙余量"。

2026-12-01 实测(主机侧):
  从 (2074.9,2058) 规划到 (2075,400), 结果绕成
      (2075,2058) -> (2137,2062) -> (2137,412) -> (2075,412) -> (2075,400)
  两个 62mm 的小横移, 每段实车要 2.4 秒(基本都在原地转 90 度) —— 白转、白打滑。

原因: s_dist 只统计到 kind!=0/2 的障碍, 场地边界不算墙; 于是贴着场边(c=85)的格
离墙余量反而最大, A* 就往场边飘。x=2075 正好在格子边界上, 车停偏 0.1mm 就换一格,
路径就变成"先往东飘两格再下来"。

改法: BFS 之后, 用"到场地边界的最短距离"去夹 s_dist。这样场边也算墙,
A* 会走通道中间, 不会往场边飘。
"""
import os

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
SRC = os.path.join(ROOT, "HAL_H723VGT6_Innovation_Car", "MDK-ARM", "USER", "src", "AStar.c")
PATCH = os.path.join(ROOT, "tools", "patch")

raw = open(SRC, "rb").read()
crlf = b"\r\n" in raw
t = raw.replace(b"\r\n", b"\n").decode("gbk")

if "到场地边界的最短距离" in t:
    raise SystemExit("already applied")

OLD = u"""    for (r = 0; r < MAP_N; r++)
    {
        for (c = 0; c < MAP_N; c++)
        {
            k = s_kind[IDX(r, c)];
            s_free[IDX(r, c)] = 0;"""
NEW = u"""    /* 2026-12-01: 场地边界也当墙, 夹进离墙余量 (见上) */
    for (r = 0; r < MAP_N; r++)
    {
        for (c = 0; c < MAP_N; c++)
        {
            int d1 = (r < c) ? r : c;
            int d2 = (MAP_N - 1 - r < MAP_N - 1 - c) ? (MAP_N - 1 - r) : (MAP_N - 1 - c);
            uint8_t db = (uint8_t)((d1 < d2) ? d1 : d2);
            if (s_dist[IDX(r, c)] > db) s_dist[IDX(r, c)] = db;
        }
    }

    for (r = 0; r < MAP_N; r++)
    {
        for (c = 0; c < MAP_N; c++)
        {
            k = s_kind[IDX(r, c)];
            s_free[IDX(r, c)] = 0;"""

if t.count(OLD) != 1:
    raise SystemExit("anchor: %d hits" % t.count(OLD))
t = t.replace(OLD, NEW, 1)

d = os.path.join(PATCH, "orig22")
os.makedirs(d, exist_ok=True)
dst = os.path.join(d, "AStar.c")
if not os.path.exists(dst):
    open(dst, "wb").write(raw)

if crlf:
    t = t.replace("\n", "\r\n")
open(SRC, "wb").write(t.encode("gbk"))
print("AStar.c: border counted as wall")
