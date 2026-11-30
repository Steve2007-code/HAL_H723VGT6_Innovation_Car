#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""第二十六刀: <<J 1>> 让每个拐点都停车转正 (关掉"摆尾")。

2026-12-01 整圈实测: 47.9 秒, 但向左累积 5cm; 左边放置区第二次经过时明显偏左、撞物料。
几何核算(W6 处 从朝西转朝北):
    拐前速度 0.25 m/s, 转向限速 1.2 rad/s -> 弧半径 208mm
    90 度弧长 327mm, 横向甩出 61mm, 过拐点后还要再走 119mm 才转完
-> 这就是"摆尾过弯太靠左"的来源; 里程计看不见, 因为它自己就沿着这条弧。
<<J 1>> 把带过的拐点也当成任务点(停车 -> 原地转正 -> 直走), 摆尾消失。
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
    d = os.path.join(PATCH, "orig26")
    os.makedirs(d, exist_ok=True)
    dst = os.path.join(d, tag)
    if not os.path.exists(dst):
        open(dst, "wb").write(open(p, "rb").read())


def sub(t, old, new, tag):
    if t.count(old) != 1:
        raise SystemExit("ANCHOR %s: %d hits" % (tag, t.count(old)))
    return t.replace(old, new, 1)


p = os.path.join(U, "inc", "Nav.h")
bk(p, "Nav.h")
t, crlf = rd(p)
t = sub(t, "void    Nav_SetVmax(float v);",
        "/* 2026-12-01: <<J 1>> 每个拐点都停车转正(关掉摆尾), 精度换时间 */\n"
        "void    Nav_SetAllStop(uint8_t on);\n"
        "uint8_t Nav_GetAllStop(void);\n"
        "void    Nav_SetVmax(float v);", "h.allstop")
wr(p, t, crlf)
print("Nav.h ok")

p = os.path.join(U, "src", "Nav.c")
bk(p, "Nav.c")
t, crlf = rd(p)
t = sub(t, "static float s_yaw_i    = 0.00f;",
        "static float s_yaw_i    = 0.00f;\n"
        "/* 2026-12-01: 1 = 每个拐点都停车转正(不再摆尾过弯) */\n"
        "static uint8_t s_all_stop = 0;", "c.allstop.decl")
t = sub(t, "    if (rt_line) s_is_task_now = s_stop_at(s_wpi);",
        "    if (rt_line) s_is_task_now = s_stop_at(s_wpi);\n"
        "    if (s_all_stop) s_is_task_now = 1;   /* <<J 1>>: 所有拐点都停车转正 */", "c.allstop.use")
t = sub(t, "void Nav_SetVmax(float v)",
        "void Nav_SetAllStop(uint8_t on)\n"
        "{\n"
        "    s_all_stop = on ? 1 : 0;\n"
        "    printf(\"# all-stop = %d  (1=每个拐点都停车转正)\\r\\n\", s_all_stop);\n"
        "}\n"
        "uint8_t Nav_GetAllStop(void) { return s_all_stop; }\n"
        "\n"
        "void Nav_SetVmax(float v)", "c.allstop.func")
wr(p, t, crlf)
print("Nav.c ok")

p = os.path.join(U, "src", "Debug.c")
bk(p, "Debug.c")
t, crlf = rd(p)
t = sub(t, "case 'K': case 'V':", "case 'K': case 'V': case 'J':", "d.frame")
t = sub(t, "    case 'V':",
        "    case 'J':\n"
        "    {\n"
        "        char *q = p;\n"
        "        while (*q == ' ' || *q == ',') q++;\n"
        "        if (*q == 0) printf(\"# all-stop = %d  (<<J 0/1>>)\\r\\n\", Nav_GetAllStop());\n"
        "        else         Nav_SetAllStop((uint8_t)(s_atoi(&p) != 0));\n"
        "        break;\n"
        "    }\n"
        "\n"
        "    case 'V':", "d.J")
t = sub(t, '    printf(" V <m/s>            cruise speed',
        '    printf(" J <0/1>            all-stop: stop-turn at every corner (kills corner swing)\\r\\n");\n'
        '    printf(" V <m/s>            cruise speed', "d.help")
wr(p, t, crlf)
print("Debug.c ok")
