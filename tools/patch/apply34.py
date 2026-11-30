#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""第三十四刀: 把摆尾/过弯的参数改回之前跑得顺的那一组, 只保留消误差的部分。

用户反馈: 现在这套走起来不如以前顺, 而且改得越来越臃肿。
所以只回滚"运动手感"这一处 (上一刀 apply29 把拐前减速从 0.25 压到 0.12、
提前量 350 拉到 450, 结果一圈从 47.9 秒变 56 秒, 而且摆尾拖得更长),
其余全部保留:
    保留 = yaw 基准修正(<<q>> 真正设定朝向) + 航向 PI(消 0.4 度稳态偏差)
          + 转向卡住检测 + 4KB 栈 + 三个看门狗 + 速度 <<V>> + 规划容差
    回滚 = 拐前减速 450/0.12 -> 350/0.25
"""
import os

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
SRC = os.path.join(ROOT, "HAL_H723VGT6_Innovation_Car", "MDK-ARM", "USER", "src", "Nav.c")
PATCH = os.path.join(ROOT, "tools", "patch")

raw = open(SRC, "rb").read()
crlf = b"\r\n" in raw
t = raw.replace(b"\r\n", b"\n").decode("gbk")

OLD = u"""/* 2026-12-01: 收小摆尾。0.12 m/s 配 1.2 rad/s -> 弧半径 100mm,
   90 度弧横向甩出 29mm (原来 61mm), 过拐点多走 57mm (原来 119mm)。 */
#define NAV_CORNER_MM   450.0f
#define NAV_CORNER_V    0.12f"""
NEW = u"""/* 拐前减速: 到拐点还剩 350mm 且要拐 >45 度时, 先把速度压到 0.25。
   (2026-12-01 曾试过 450/0.12, 摆尾是小了但整圈慢 8 秒、拖得更长, 已回滚) */
#define NAV_CORNER_MM   350.0f
#define NAV_CORNER_V    0.25f"""

if t.count(OLD) != 1:
    raise SystemExit("anchor: %d hits" % t.count(OLD))
t = t.replace(OLD, NEW, 1)

d = os.path.join(PATCH, "orig34")
os.makedirs(d, exist_ok=True)
dst = os.path.join(d, "Nav.c")
if not os.path.exists(dst):
    open(dst, "wb").write(raw)

if crlf:
    t = t.replace("\n", "\r\n")
open(SRC, "wb").write(t.encode("gbk"))
print("Nav.c: corner 450/0.12 -> 350/0.25 (back to the fast/smooth set)")
