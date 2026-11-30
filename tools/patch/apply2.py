#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""第二刀: 修"任务点停车错位一站"的判定, 并把末点朝向补回 90 度。

背景(2026-11-30 实车日志):
  # leg 4 (2075,2050)->(1200,2050) 875mm 5220ms   <- 停过车
  # leg 6 (1200,400)->(350,400)    850mm 3150ms   <- 没停, 边走边转 -> yaw_dev=+4.8
  说明停车判定用的是"本段终点"的任务标记, 而这段代码跑在段首 ->
  车停在了每个十字的前一个节点, 十字本身被带过(扫码/初加工/暂存都没停)。
"""
import os
import re

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
SRC = os.path.join(ROOT, "HAL_H723VGT6_Innovation_Car", "MDK-ARM", "USER", "src", "Nav.c")
PATCH = os.path.join(ROOT, "tools", "patch")


def read_gbk(path):
    raw = open(path, "rb").read()
    crlf = b"\r\n" in raw
    return raw.replace(b"\r\n", b"\n").decode("gbk"), crlf


def write_gbk(path, text, crlf):
    if crlf:
        text = text.replace("\n", "\r\n")
    open(path, "wb").write(text.encode("gbk"))


def backup(path):
    d = os.path.join(PATCH, "orig2")
    os.makedirs(d, exist_ok=True)
    dst = os.path.join(d, os.path.basename(path))
    if not os.path.exists(dst):
        open(dst, "wb").write(open(path, "rb").read())


t, crlf = read_gbk(SRC)
backup(SRC)

if "s_stop_at" in t:
    raise SystemExit("already applied")

# 1) 把判定抽成可测试的小函数, 放在 Nav_Update 前面
FUNC = u"""/* 2026-11-30: 到点停车判定。
   原来这里用的是 s_wpx[s_wpi] 的任务标记 = 本段的【终点】, 而这几个分支是在
   【段首】执行的 -> 车在每个十字的前一个节点停车转向, 到了十字本身反而被带过。
   实车日志: 停车段耗时 ~5.1s / 带过段 ~3.1s, 且带过段 yaw_dev 有 +4~5 度
   (边走边转), 正好对上。改成"刚到达的那个航点"(s_wpi - 1): 该停的站停,
   纯拐点继续带过。单点导航 <<p>> 没有任务表 -> 每个航点都停。 */
static uint8_t s_stop_at(uint8_t wpi)
{
    if (!rt_line) return 1;
    if (wpi == 0) return 0;
    return s_wtask[wpi - 1];
}

void Nav_Update(void)"""
t = t.replace("void Nav_Update(void)", FUNC, 1)

# 2) 用新判定
old = "    if (rt_line) s_is_task_now = s_wtask[s_wpi];"
if t.count(old) != 1:
    raise SystemExit("anchor s_is_task_now not found once")
t = t.replace(old, "    if (rt_line) s_is_task_now = s_stop_at(s_wpi);")

# 3) 末点朝向补回 90 度(路线表注释里写的就是 90, 但数组全是 999)
m = re.search(r"static const int16_t s_r1_f\[NAV_R1_N\] =\n\{\n([^\n]*)\n\};", t)
if not m:
    raise SystemExit("s_r1_f initializer not found")
vals = m.group(1).split(",")
if len(vals) != 17:
    raise SystemExit("s_r1_f has %d values" % len(vals))
vals[-1] = "    90"
new_init = "static const int16_t s_r1_f[NAV_R1_N] =\n{\n" + ",".join(vals) + "\n};"
t = t[:m.start()] + new_init + t[m.end():]

# 4) 打了补丁以后"strict ortho"不再贴切(首末段是启停区口袋斜线)
t = t.replace("-> %d waypoints (strict ortho)", "-> %d waypoints (L-merged)")

write_gbk(SRC, t, crlf)
print("Nav.c patched: task-stop semantics + final yaw + log wording")

# UTF-8 副本便于 review
OUT = os.path.join(ROOT, ".dsh_utf8")
os.makedirs(OUT, exist_ok=True)
open(os.path.join(OUT, "src_Nav.c"), "w", encoding="utf-8").write(read_gbk(SRC)[0])
print("mirror refreshed")
