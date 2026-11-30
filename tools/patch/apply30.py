#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""第三十刀: <<Q dx dy>> 整条航线整体平移 (mm), 用来抵消系统性的场地偏置。

2026-12-01: 跑完一圈只剩 2cm 左偏(上下已归零), 但这 2cm 是麦轮无外部参考的累积本底,
再想靠控制环压下去收益很小。更直接的办法: 把整条航线在加载时整体挪一点,
让物理落点回到画的线上。
    <<Q 25 0>>   航线整体右移 25mm
    <<Q 0 0>>    取消
    <<Q>>        查当前偏置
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
    d = os.path.join(PATCH, "orig30")
    os.makedirs(d, exist_ok=True)
    dst = os.path.join(d, tag)
    if not os.path.exists(dst):
        open(dst, "wb").write(open(p, "rb").read())


def sub(t, old, new, tag):
    if t.count(old) != 1:
        raise SystemExit("ANCHOR %s: %d hits" % (tag, t.count(old)))
    return t.replace(old, new, 1)


# --- Nav.h ---
p = os.path.join(U, "inc", "Nav.h")
bk(p, "Nav.h")
t, crlf = rd(p)
t = sub(t, "void    Nav_SetAllStop(uint8_t on);",
        "/* 2026-12-01: <<Q dx dy>> 整条航线整体平移 mm, 抵消系统性偏置 */\n"
        "void    Nav_SetRouteOffset(float dx, float dy);\n"
        "float   Nav_GetRouteOffsetX(void);\n"
        "float   Nav_GetRouteOffsetY(void);\n"
        "void    Nav_SetAllStop(uint8_t on);", "h")
wr(p, t, crlf)
print("Nav.h ok")

# --- Nav.c ---
p = os.path.join(U, "src", "Nav.c")
bk(p, "Nav.c")
t, crlf = rd(p)

t = sub(t, "static uint8_t s_all_stop = 0;",
        "static uint8_t s_all_stop = 0;\n"
        "/* 2026-12-01: 航线整体偏置(mm), <<Q>> 现场调 */\n"
        "static float s_route_dx = 0.0f;\n"
        "static float s_route_dy = 0.0f;", "c.decl")

# 参考路径也跟着挪
t = sub(t, "            float x = rt_x[i], y = rt_y[i];\n"
           "            if (x < 0.0f) x = 0.0f;",
        "            float x = rt_x[i] + s_route_dx, y = rt_y[i] + s_route_dy;\n"
        "            if (x < 0.0f) x = 0.0f;", "c.guide")

# 目标点挪
t = sub(t, "        float tx = rt_x[i], ty = rt_y[i];\n"
           "        uint8_t task = (rt_task != 0) ? rt_task[i] : 1;",
        "        float tx = rt_x[i] + s_route_dx, ty = rt_y[i] + s_route_dy;\n"
        "        uint8_t task = (rt_task != 0) ? rt_task[i] : 1;", "c.target")

t = sub(t, "void Nav_SetAllStop(uint8_t on)",
        "void Nav_SetRouteOffset(float dx, float dy)\n"
        "{\n"
        "    if (dx > -300.0f && dx < 300.0f) s_route_dx = dx;\n"
        "    if (dy > -300.0f && dy < 300.0f) s_route_dy = dy;\n"
        "    printf(\"# route offset = (%+.0f, %+.0f) mm  (takes effect on next <<R>>)\\r\\n\",\n"
        "           s_route_dx, s_route_dy);\n"
        "}\n"
        "float Nav_GetRouteOffsetX(void) { return s_route_dx; }\n"
        "float Nav_GetRouteOffsetY(void) { return s_route_dy; }\n"
        "\n"
        "void Nav_SetAllStop(uint8_t on)", "c.func")

# 在航线头里显示偏置
t = sub(t, '        printf("# route%d: guide = %d-leg hand-drawn reference (%s)\\r\\n",\n'
           '               rt_id, (int)gn - 1, AStar_GuideOn() ? "A* on" : "A* plain");',
        '        printf("# route%d: guide = %d-leg hand-drawn reference (%s)\\r\\n",\n'
        '               rt_id, (int)gn - 1, AStar_GuideOn() ? "A* on" : "A* plain");\n'
        '        if (s_route_dx != 0.0f || s_route_dy != 0.0f)\n'
        '            printf("# route%d: offset (%+.0f, %+.0f) mm applied\\r\\n",\n'
        '                   rt_id, s_route_dx, s_route_dy);', "c.print")
wr(p, t, crlf)
print("Nav.c ok")

# --- Debug.c ---
p = os.path.join(U, "src", "Debug.c")
bk(p, "Debug.c")
t, crlf = rd(p)
t = sub(t, "case 'K': case 'V': case 'J':", "case 'K': case 'V': case 'J': case 'Q':", "d.frame")
VHEAD = (u"    case 'V':\n"
         u"    {\n"
         u"        char *q = p;\n"
         u"        while (*q == ' ' || *q == ',') q++;\n"
         u"        if (*q == 0) printf(\"# vmax = %.2f m/s  (<<V x>>)\\r\\n\", Nav_GetVmax());")
QBLOCK = (u"    case 'Q':\n"
          u"    {\n"
          u"        char *q = p;\n"
          u"        while (*q == ' ' || *q == ',') q++;\n"
          u"        if (*q == 0)\n"
          u"            printf(\"# route offset = (%+.0f, %+.0f) mm  (<<Q dx dy>>)\\r\\n\",\n"
          u"                   Nav_GetRouteOffsetX(), Nav_GetRouteOffsetY());\n"
          u"        else\n"
          u"        {\n"
          u"            float dx = s_atof(&p);\n"
          u"            float dy = s_atof(&p);\n"
          u"            Nav_SetRouteOffset(dx, dy);\n"
          u"        }\n"
          u"        break;\n"
          u"    }\n\n")
t = sub(VHEAD, QBLOCK + VHEAD, "d.Q")t = sub(u'    printf(" J <0/1>            all-stop',
        u'    printf(" Q <dx> <dy>        shift the whole route (mm) to cancel a systematic field offset\\r\\n");\n'
        u'    printf(" J <0/1>            all-stop', "d.help")
wr(p, t, crlf)
print("Debug.c ok")
