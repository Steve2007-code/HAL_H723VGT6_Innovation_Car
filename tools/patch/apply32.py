#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""第三十二刀: <<B mm>> 大角度掉头前先倒退, 把自转圆心挪离物料。

2026-12-01: 暂存区 (350,1225) 是 R1 里唯一的 180 度掉头点, 而物料就放在那儿。
车半对角线 198mm, 原地转要扫直径 396mm 的圆, 圆心压在物料上必然碰。
第一次经过暂存区不碰(不停车不转), 第二次掉头才碰 —— 正是这个原因。

<<B 250>>: 任何 >=150 度的原地转之前, 先沿当前航向倒车 250mm, 再转。
旋转圆心就离开物料 250mm。<<B 0>> 关闭, 默认关闭。
"""
import os

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
U = os.path.join(ROOT, "HAL_H723VGT6_Innovation_Car", "MDK-ARM", "USER")
PATCH = os.path.join(ROOT, "tools", "patch")


def rd(p):
    raw = open(p, "rb").read()
    return raw.replace(b"\r\n", b"\n").decode("gbk"), (b"\r\n" in raw)


def wr(p, t, crlf):
    if crlf:
        t = t.replace("\n", "\r\n")
    open(p, "wb").write(t.encode("gbk"))


def bk(p, tag):
    d = os.path.join(PATCH, "orig32")
    os.makedirs(d, exist_ok=True)
    dst = os.path.join(d, tag)
    if not os.path.exists(dst):
        open(dst, "wb").write(open(p, "rb").read())


def sub(t, old, new, tag):
    if t.count(old) != 1:
        raise SystemExit("ANCHOR %s: %d hits" % (tag, t.count(old)))
    return t.replace(old, new, 1)


# ---------- Nav.h ----------
p = os.path.join(U, "inc", "Nav.h")
bk(p, "Nav.h")
t, crlf = rd(p)
t = sub(t, "void    Nav_SetRouteOffset(float dx, float dy);",
        "/* 2026-12-01: <<B mm>> 大角度掉头前先倒退, 把自转圆心挪离物料 */\n"
        "void    Nav_SetBackoff(float mm);\n"
        "float   Nav_GetBackoff(void);\n"
        "void    Nav_SetRouteOffset(float dx, float dy);", "h")
wr(p, t, crlf)
print("Nav.h ok")

# ---------- Nav.c ----------
p = os.path.join(U, "src", "Nav.c")
bk(p, "Nav.c")
t, crlf = rd(p)

t = sub(t, "static float s_route_dx = 0.0f;",
        "static float s_route_dx = 0.0f;\n"
        "/* 2026-12-01: 大角度掉头前的倒退量(mm) 与执行状态 */\n"
        "static float   s_backoff_mm   = 0.0f;\n"
        "static uint8_t s_backing      = 0;\n"
        "static float   s_bo_x = 0.0f, s_bo_y = 0.0f;", "c.decl")

# why=9 守卫: 倒退过程中不算"失控"
t = sub(t, "        if ((fabsf(g_chassis.fb_vx) > 0.02f || fabsf(g_chassis.fb_vy) > 0.02f) &&\n"
           "            fabsf(Attitude_WrapPi(s_yaw_t - g_pose.yaw)) > 1.0472f)",
        "        if (!s_backing &&\n"
        "            (fabsf(g_chassis.fb_vx) > 0.02f || fabsf(g_chassis.fb_vy) > 0.02f) &&\n"
        "            fabsf(Attitude_WrapPi(s_yaw_t - g_pose.yaw)) > 1.0472f)", "c.guard")

# 倒退相: 插在"到点后对准"之前
t = sub(t, "    /* ---- 到点后对准指定朝向 ---- */\n    if (g_nav_state == NAV_ALIGN)",
        "    /* ---- 2026-12-01: 大角度掉头前先倒退 <<B mm>> ----\n"
        "       目的: 原地转的扫掠圆心压在物料上会碰, 先退开一段再转。 */\n"
        "    if (g_nav_state == NAV_RUN && s_is_task_now && s_turn_phase == 0 &&\n"
        "        s_backoff_mm > 0.0f && fabsf(Attitude_WrapPi(s_yaw_t - g_pose.yaw)) > 2.60f)\n"
        "    {\n"
        "        if (!s_backing)\n"
        "        {\n"
        "            s_backing = 1;\n"
        "            s_bo_x = g_pose.x;  s_bo_y = g_pose.y;\n"
        "        }\n"
        "        else\n"
        "        {\n"
        "            float bx = g_pose.x - s_bo_x, by = g_pose.y - s_bo_y;\n"
        "            if (sqrtf(bx * bx + by * by) >= s_backoff_mm)\n"
        "            {\n"
        "                s_backing = 0;\n"
        "                Chassis_Hold();\n"
        "                s_turn_ms = 0;\n"
        "                return;\n"
        "            }\n"
        "            Chassis_SetBodyVel(-0.12f, 0.0f, 0.0f);   /* 沿当前航向倒车 */\n"
        "            return;\n"
        "        }\n"
        "    }\n"
        "    else if (s_turn_phase != 0) s_backing = 0;\n"
        "\n"
        "    /* ---- 到点后对准指定朝向 ---- */\n"
        "    if (g_nav_state == NAV_ALIGN)", "c.phase")

# 新段/新规划时清状态
t = sub(t, "    s_yaw_i = 0.0f;                 /* 2026-12-01: 新段, 积分清零 */",
        "    s_yaw_i = 0.0f;                 /* 2026-12-01: 新段, 积分清零 */\n"
        "    s_backing = 0;", "c.reset")

t = sub(t, "void Nav_SetRouteOffset(float dx, float dy)",
        "void Nav_SetBackoff(float mm)\n"
        "{\n"
        "    if (mm >= 0.0f && mm <= 400.0f) s_backoff_mm = mm;\n"
        "    printf(\"# backoff before big turn = %.0f mm  (<<B 0>> off)\\r\\n\", s_backoff_mm);\n"
        "}\n"
        "float Nav_GetBackoff(void) { return s_backoff_mm; }\n"
        "\n"
        "void Nav_SetRouteOffset(float dx, float dy)", "c.func")
wr(p, t, crlf)
print("Nav.c ok")

# ---------- Debug.c ----------
p = os.path.join(U, "src", "Debug.c")
bk(p, "Debug.c")
t, crlf = rd(p)
t = sub(t, "case 'J': case 'Q':", "case 'J': case 'Q': case 'B':", "d.frame")
VHEAD = ("    case 'V':\n"
         "    {\n"
         "        char *q = p;\n"
         "        while (*q == ' ' || *q == ',') q++;\n"
         "        if (*q == 0) printf(\"# vmax = %.2f m/s  (<<V x>>)\\r\\n\", Nav_GetVmax());")
BBLOCK = ("    case 'B':\n"
          "    {\n"
          "        char *q = p;\n"
          "        while (*q == ' ' || *q == ',') q++;\n"
          "        if (*q == 0) printf(\"# backoff = %.0f mm  (<<B mm>>)\\r\\n\", Nav_GetBackoff());\n"
          "        else         Nav_SetBackoff(s_atof(&p));\n"
          "        break;\n"
          "    }\n\n")
sub(VHEAD, BBLOCK + VHEAD, "d.B")
sub('    printf(" Q <dx> <dy>        shift the whole route',
    '    printf(" B <mm>             back off before a >=150deg turn (keeps the spin circle off the prop)\\r\\n");\n'
    '    printf(" Q <dx> <dy>        shift the whole route', "d.help")
wr(p, t, crlf)
print("Debug.c ok")
