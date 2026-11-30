#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""把 AStar.c/AStar.h/Nav.c 的改动打进去, 并且保持【GBK 编码】不变。

Keil MDK + ARMCC V5 工程里这几个文件是 GBK(中文注释), 用 UTF-8 工具直接写会把
注释变成乱码。这里统一: 读 gbk -> 精确替换 -> 写 gbk, 每个锚点要求命中恰好一次,
打不中就报错退出, 不会写坏文件。
"""
import io
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
SRC = os.path.join(ROOT, "HAL_H723VGT6_Innovation_Car", "MDK-ARM", "USER", "src")
INC = os.path.join(ROOT, "HAL_H723VGT6_Innovation_Car", "MDK-ARM", "USER", "inc")
PATCH = os.path.join(ROOT, "tools", "patch")

# 一次性迁移脚本: 已经打过的文件再跑一次会把 API 插两遍, 直接拒绝
with open(os.path.join(INC, "AStar.h"), "rb") as _f:
    if b"ASTAR_GUIDE_MAX" in _f.read():
        raise SystemExit("already applied (AStar.h has ASTAR_GUIDE_MAX); nothing to do")


def read_gbk(path):
    """读 GBK 源文件, 同时把 CRLF 归一成 LF 方便做精确替换"""
    with open(path, "rb") as f:
        raw = f.read()
    crlf = b"\r\n" in raw
    text = raw.replace(b"\r\n", b"\n").decode("gbk")
    return text, crlf


def write_gbk(path, text, crlf):
    if crlf:
        text = text.replace("\n", "\r\n")
    with open(path, "wb") as f:
        f.write(text.encode("gbk"))


def backup(path):
    """只在第一次运行时留原始备份(重跑不会覆盖)"""
    d = os.path.join(PATCH, "orig")
    os.makedirs(d, exist_ok=True)
    dst = os.path.join(d, os.path.basename(path))
    if os.path.exists(dst):
        return
    with open(path, "rb") as f:
        raw = f.read()
    with open(dst, "wb") as f:
        f.write(raw)


def inc(name):
    with open(os.path.join(PATCH, name), "r", encoding="utf-8") as f:
        return f.read()


def sub(text, old, new, tag, count=1):
    n = text.count(old)
    if n != count:
        raise SystemExit("ANCHOR %s: found %d times, expected %d\n%r" % (tag, n, count, old[:80]))
    return text.replace(old, new)


def splice(text, start, end, replacement, tag, keep_end=False):
    """把 [start, end) 换成 replacement; keep_end=False 时 end 本身也一起换掉"""
    i = text.find(start)
    if i < 0:
        raise SystemExit("SPLICE %s: start not found\n%r" % (tag, start[:80]))
    j = text.find(end, i)
    if j < 0:
        raise SystemExit("SPLICE %s: end not found\n%r" % (tag, end[:80]))
    if not keep_end:
        j += len(end)
    return text[:i] + replacement + text[j:]


def drop_line(text, needle, tag):
    out = []
    hit = 0
    for line in text.split("\n"):
        if needle in line:
            hit += 1
            continue
        out.append(line)
    if hit != 1:
        raise SystemExit("DROP %s: hit %d" % (tag, hit))
    return "\n".join(out)


# ============================ AStar.h ============================
p = os.path.join(INC, "AStar.h")
backup(p)
t, crlf = read_gbk(p)
API = u"""
/* ---- 参考路径引导 (2026-11-30) ----
   把"人画的航线"整条折线(世界 mm)喂给规划器: A* 仍然只走可规划格,
   但会按"离参考线多远"付代价, 于是绕行也贴着人画的线走。
   不调用或调用 AStar_ClearGuide() 时 = 普通 A*(与改动前一致)。 */
#define ASTAR_GUIDE_MAX   64
void    AStar_SetGuide(const float *x_mm, const float *y_mm, int n);
void    AStar_ClearGuide(void);
uint8_t AStar_GuideOn(void);
float   AStar_GuideDistMm(int r, int c);   /* 该格到参考线的距离(mm), 诊断用 */
float   AStar_PathDevMm(void);             /* 上次 A* 结果对参考线的最大偏离(mm) */

#endif
"""
t = sub(t, "\n#endif\n", API, "astar.h-api")
write_gbk(p, t, crlf)
print("AStar.h  ok")

# ============================ AStar.c ============================
p = os.path.join(SRC, "AStar.c")
backup(p)
t, crlf = read_gbk(p)

# 1) 旧的 G47 段内弦引导 -> 新的整条折线引导 (一直到 AStar_Search 的开头)
t = splice(t,
           "/* ---- G47: Path-guided A* ----",
           "    for (i = 0; i < MAP_CELLS; i++)",
           inc("astar_guide.inc").rstrip("\n"),
           "astar.guide")

# 2) 步长代价: 贴墙罚 + 参考线罚
t = splice(t,
           "                /* soft wall penalty",
           "                ng = (uint16_t)(s_g[cur] + step);",
           inc("astar_step.inc").rstrip("\n"),
           "astar.step")

# 3) 规划结果对参考线的最大偏离
t = sub(t, "    return n;\n}", inc("astar_tail.inc"), "astar.tail")

write_gbk(p, t, crlf)
print("AStar.c  ok")

# ============================ Nav.c ============================
p = os.path.join(SRC, "Nav.c")
backup(p)
t, crlf = read_gbk(p)

# --- 1. 任务标记 / 参考路径缓冲 ---
t = sub(t,
        "static uint8_t s_tn = 0;\n",
        "static uint8_t s_tn = 0;\n"
        "static uint8_t s_ttask[NAV_WP_MAX];   /* 与 s_tx/s_ty 平行: 1 = 任务点(到点停车) */\n"
        "static uint8_t s_wtask[NAV_WP_MAX];   /* 运行时的任务标记(中断只读) */\n"
        "#define NAV_GUIDE_MAX  40\n"
        "static float   s_gx[NAV_GUIDE_MAX];   /* 参考路径(世界 mm), 只给 A* 做引导 */\n"
        "static float   s_gy[NAV_GUIDE_MAX];\n",
        "nav.decl")

# --- 2. 航段质量统计 (放在 s_oy 后面) ---
LEG = u"""static uint8_t s_otask[NAV_WP_BUF];   /* 与 s_ox/s_oy 平行 */

/* ---- 2026-11-30: 每段"走直了没有"的统计 ----
   跑歪只有两种原因, 这两个数能把它们分开:
     yaw_dev 大            -> 车头真的歪了, 是 yaw 漂(6 轴 IMU 没有绝对参考,
                              漂移按【时间】累积, 和转了几圈无关)
     cross_dev 大 yaw_dev 小 -> 车头正但横向滑了, 是打滑/里程计看不见的侧滑,
                              软件改不了, 只能降速、清胶辊、加配重
   只在直段的有效区间采样(段首/段尾各留 150mm), 避开转向过渡。 */
static float s_leg_cross_max = 0.0f;
static float s_leg_yaw_max   = 0.0f;
static float s_leg_len       = 0.0f;
static float s_leg_fx, s_leg_fy, s_leg_tx, s_leg_ty;
static uint32_t s_leg_t0     = 0;
static volatile uint8_t s_done_pending = 0;
static float s_done_cross = 0.0f, s_done_yaw = 0.0f, s_done_len = 0.0f;
static float s_done_fx, s_done_fy, s_done_tx, s_done_ty;
static uint32_t s_done_ms = 0;
static uint8_t  s_done_idx = 0;

static void s_leg_begin(void)
{
    s_leg_cross_max = 0.0f;
    s_leg_yaw_max   = 0.0f;
    s_leg_t0        = Tick;
    s_leg_fx = s_seg_x0;
    s_leg_fy = s_seg_y0;
    s_leg_tx = s_wpx[s_wpi];
    s_leg_ty = s_wpy[s_wpi];
    s_leg_len = sqrtf((s_leg_tx - s_leg_fx) * (s_leg_tx - s_leg_fx) +
                      (s_leg_ty - s_leg_fy) * (s_leg_ty - s_leg_fy));
}

/* 中断里调用: 把刚跑完的一段打包给主循环(中断里不能 printf) */
static void s_leg_close(void)
{
    s_done_cross = s_leg_cross_max;
    s_done_yaw   = s_leg_yaw_max;
    s_done_len   = s_leg_len;
    s_done_fx = s_leg_fx;  s_done_fy = s_leg_fy;
    s_done_tx = s_leg_tx;  s_done_ty = s_leg_ty;
    s_done_ms = (uint32_t)(Tick - s_leg_t0);
    s_done_idx = s_wpi;
    s_done_pending = 1;
}

/* 主循环调用: 一段跑完打一行 */
static void s_leg_report(void)
{
    if (!s_done_pending) return;
    s_done_pending = 0;
    printf("# leg %d (%.0f,%.0f)->(%.0f,%.0f) %.0fmm %lums  yaw_dev=%+.1fdeg  cross_dev=%+.0fmm\\r\\n",
           (int)s_done_idx, s_done_fx, s_done_fy, s_done_tx, s_done_ty,
           s_done_len, (unsigned long)s_done_ms, s_done_yaw, s_done_cross);
}
"""
t = sub(t, "static float   s_oy[NAV_WP_BUF];\n", "static float   s_oy[NAV_WP_BUF];\n" + LEG, "nav.legdiag")

# --- 3. s_emit 带上任务标记, 并且不合并掉任务点 ---
t = sub(t,
        "static void s_emit(uint8_t *m, float x, float y)\n{\n    if (*m >= NAV_WP_MAX) return;",
        "static void s_emit(uint8_t *m, float x, float y, uint8_t task)\n{\n    if (*m >= NAV_WP_MAX) return;",
        "nav.emit.sig")
t = sub(t,
        "        if (la > 0.5f && lb > 0.5f)\n"
        "        {\n"
        "            float cr = (ax * by - ay * bx) / (la * lb);\n"
        "            if (fabsf(cr) < 0.03f",
        "        if (la > 0.5f && lb > 0.5f && !s_otask[*m - 1])\n"
        "        {\n"
        "            float cr = (ax * by - ay * bx) / (la * lb);\n"
        "            if (fabsf(cr) < 0.03f",
        "nav.emit.merge")
t = sub(t,
        "    s_ox[*m] = x;\n    s_oy[*m] = y;\n    (*m)++;",
        "    s_ox[*m] = x;\n    s_oy[*m] = y;\n    s_otask[*m] = task;\n    (*m)++;",
        "nav.emit.push")
import re
t, ncall = re.subn(r"s_emit\(&m, ([^()]*)\);", r"s_emit(&m, \1, 0);", t)
if ncall != 8:
    raise SystemExit("s_emit call sites: %d, expected 8" % ncall)
t = sub(t,
        "    s_ox[0] = s_tx[0];\n    s_oy[0] = s_ty[0];\n    m = 1;",
        "    s_ox[0] = s_tx[0];\n    s_oy[0] = s_ty[0];\n    s_otask[0] = 0;\n    m = 1;",
        "nav.emit.first")

# --- 4. 碎腿归并也要保住任务点 ---
t = sub(t,
        "        if ((row || col) && (d1 < NAV_FOLD_MM || d2 < NAV_FOLD_MM))",
        "        if ((row || col) && (d1 < NAV_FOLD_MM || d2 < NAV_FOLD_MM) && !s_ttask[i])",
        "nav.fold.task")

# --- 5. s_commit: 任务标记一起交给中断; 并给第一段开统计 ---
t = sub(t,
        "        s_wpx[i] = s_tx[i];\n        s_wpy[i] = s_ty[i];",
        "        s_wpx[i] = s_tx[i];\n        s_wpy[i] = s_ty[i];\n        s_wtask[i] = s_task_valid ? s_ttask[i] : 1;",
        "nav.commit.task")
t = sub(t, "    s_yaw_lock = g_pose.yaw;",
        "    s_leg_begin();\n    s_yaw_lock = g_pose.yaw;", "nav.commit.leg")

# --- 5b. 只有航线装载的任务表才可信; 单点导航 <<p>> 一律"每点都停" ---
t = sub(t, "static uint8_t s_ttask[NAV_WP_MAX];",
        "static uint8_t s_task_valid = 0;      /* 1 = s_ttask 由航线装载生成, 可信 */\n"
        "static uint8_t s_ttask[NAV_WP_MAX];",
        "nav.taskvalid.decl")
t = sub(t, "static void s_build_from_cells(int n)\n{\n    int i, j;\n    s_tn = 0;",
        "static void s_build_from_cells(int n)\n{\n    int i, j;\n    s_task_valid = 0;   /* 单点导航没有任务表 */\n    s_tn = 0;",
        "nav.taskvalid.plan")

# --- 6. s_wp_next: 关旧段 / 开新段 ---
t = sub(t, "    s_wpi++;\n    g_nav_wp_index = s_wpi;",
        "    s_leg_close();\n    s_wpi++;\n    g_nav_wp_index = s_wpi;", "nav.next.close")
t = sub(t,
        "    s_seg_x0 = s_wpx[s_wpi - 1];\n    s_seg_y0 = s_wpy[s_wpi - 1];",
        "    s_seg_x0 = s_wpx[s_wpi - 1];\n    s_seg_y0 = s_wpy[s_wpi - 1];\n    s_leg_begin();",
        "nav.next.begin")

# --- 7. 每 5ms 采样"航向偏差 / 横向偏差" ---
TRACK = u"""    /* ---- 2026-11-30: 本段走直程度采样(只取直段中部的有效区间) ---- */
    if (fabsf(g_att.yaw_rate) < 0.35f)      /* 正在甩头的采样丢掉 */
    {
        float lx = s_wpx[s_wpi] - s_seg_x0;
        float ly = s_wpy[s_wpi] - s_seg_y0;
        float ll = sqrtf(lx * lx + ly * ly);
        if (ll > 300.0f)
        {
            float t = ((g_pose.x - s_seg_x0) * lx + (g_pose.y - s_seg_y0) * ly) / ll;
            if (t > 150.0f && t < ll - 150.0f)
            {
                float ct = ((g_pose.x - s_seg_x0) * (-ly) +
                            (g_pose.y - s_seg_y0) * lx) / ll;
                float ye = Attitude_WrapPi(g_pose.yaw - s_yaw_t) * 57.29578f;
                if (fabsf(ct) > fabsf(s_leg_cross_max)) s_leg_cross_max = ct;
                if (fabsf(ye) > fabsf(s_leg_yaw_max))   s_leg_yaw_max   = ye;
            }
        }
    }
"""
t = sub(t, "    d  = sqrtf(ex * ex + ey * ey);\n",
        "    d  = sqrtf(ex * ex + ey * ey);\n" + TRACK, "nav.track")

# --- 8. 任务点判定改为"跟着航点走" ---
t = sub(t, "    if (rt_line) s_is_task_now = s_is_task_at(s_wpx[s_wpi], s_wpy[s_wpi]);",
        "    if (rt_line) s_is_task_now = s_wtask[s_wpi];   /* 任务标记随航点走, 不再靠坐标 +-10mm 匹配 */",
        "nav.istask")

# --- 9. 删掉 s_is_task_at (声明 + 定义) ---
t = drop_line(t, "static uint8_t s_is_task_at(float x, float y);", "nav.istask.decl")
t = splice(t, "/* G67:", "    return 0;\n}", "", "nav.istask.def")

# --- 10. rt_task 成员 ---
t = sub(t, "static uint8_t rt_id = 0;",
        "static uint8_t rt_id = 0;\n"
        "static const uint8_t *rt_task = 0;   /* 当前路线的任务点表; 0 = 每个点都停车 */",
        "nav.rttask.decl")
t = sub(t, "        rt_x = s_r1_x;  rt_y = s_r1_y;  rt_s = s_r1_s;  rt_f = s_r1_f;\n        rt_n = NAV_R1_N;",
        "        rt_x = s_r1_x;  rt_y = s_r1_y;  rt_s = s_r1_s;  rt_f = s_r1_f;\n"
        "        rt_n = NAV_R1_N;\n        rt_task = s_r1_task;", "nav.bind.r1")
t = sub(t, "        rt_x = s_r3_x;  rt_y = s_r3_y;  rt_s = s_r3_s;   rt_f = s_r3_f;\n        rt_n = NAV_R3_N;",
        "        rt_x = s_r3_x;  rt_y = s_r3_y;  rt_s = s_r3_s;   rt_f = s_r3_f;\n"
        "        rt_n = NAV_R3_N;\n        rt_task = 0;", "nav.bind.r3")
t = sub(t, "        rt_x = s_r2_x;  rt_y = s_r2_y;  rt_s = 0;        rt_f = s_r2_f;\n        rt_n = NAV_R2_N;",
        "        rt_x = s_r2_x;  rt_y = s_r2_y;  rt_s = 0;        rt_f = s_r2_f;\n"
        "        rt_n = NAV_R2_N;\n        rt_task = 0;", "nav.bind.r2")

# --- 11. 整条航线装载: 参考路径引导 + L 形归并 ---
#      连同上面那段已经过时的 "Line-mode route load (2026-11-29)" 说明一起换掉
_k = t.find(" *  Line-mode route load")
if _k < 0:
    raise SystemExit("nav.load: old comment marker not found")
_s = t.rfind("/*", 0, _k)
if _s < 0 or (t.find("static void s_line_route_load", _k) < 0):
    raise SystemExit("nav.load: cannot locate old loader block")
_e = t.find("static void s_route_bind(uint8_t id)", _k)
if _e < 0:
    raise SystemExit("nav.load: s_route_bind not found")
t = t[:_s] + inc("nav_line_load.inc") + "\n" + t[_e:]
# --- 12. 主循环打印每段统计 ---
t = sub(t, "void Nav_RoutePoll(void)\n{\n    if (!s_route_on) return;",
        "void Nav_RoutePoll(void)\n{\n    s_leg_report();          /* 2026-11-30: 每段跑完打一行航向/横向统计 */\n    if (!s_route_on) return;",
        "nav.poll.report")

write_gbk(p, t, crlf)
print("Nav.c    ok")

# ---- 顺便导出一份 UTF-8 副本, 方便 review/检索 ----
OUT = os.path.join(ROOT, ".dsh_utf8")
os.makedirs(OUT, exist_ok=True)
for src, dst in ((os.path.join(SRC, "AStar.c"), "src_AStar.c"),
                 (os.path.join(SRC, "Nav.c"), "src_Nav.c"),
                 (os.path.join(INC, "AStar.h"), "inc_AStar.h")):
    with open(os.path.join(OUT, dst), "w", encoding="utf-8") as f:
        f.write(read_gbk(src)[0])
print("utf8 mirrors refreshed")
