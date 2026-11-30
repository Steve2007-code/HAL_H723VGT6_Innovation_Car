#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""第二十七刀: 补上 <<J>> 的命令解析 (第二十六刀里 Debug.c 的锚点撞车了)。"""
import os

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
SRC = os.path.join(ROOT, "HAL_H723VGT6_Innovation_Car", "MDK-ARM", "USER", "src", "Debug.c")
PATCH = os.path.join(ROOT, "tools", "patch")

raw = open(SRC, "rb").read()
crlf = b"\r\n" in raw
t = raw.replace(b"\r\n", b"\n").decode("gbk")

if "case 'J'" in t:
    raise SystemExit("already applied")


def sub(old, new, tag):
    global t
    if t.count(old) != 1:
        raise SystemExit("ANCHOR %s: %d hits" % (tag, t.count(old)))
    t = t.replace(old, new, 1)


sub("case 'K': case 'V':", "case 'K': case 'V': case 'J':", "frame")

VHEAD = (u"    case 'V':\n"
         u"    {\n"
         u"        char *q = p;\n"
         u"        while (*q == ' ' || *q == ',') q++;\n"
         u"        if (*q == 0) printf(\"# vmax = %.2f m/s  (<<V x>>)\\r\\n\", Nav_GetVmax());")

sub(VHEAD,
    u"    case 'J':\n"
    u"    {\n"
    u"        char *q = p;\n"
    u"        while (*q == ' ' || *q == ',') q++;\n"
    u"        if (*q == 0) printf(\"# all-stop = %d  (<<J 0/1>>)\\r\\n\", Nav_GetAllStop());\n"
    u"        else         Nav_SetAllStop((uint8_t)(s_atoi(&p) != 0));\n"
    u"        break;\n"
    u"    }\n"
    u"\n" + VHEAD,
    "Jcase")

sub(u'    printf(" V <m/s>            cruise speed',
    u'    printf(" J <0/1>            all-stop: stop-turn at every corner (kills corner swing)\\r\\n");\n'
    u'    printf(" V <m/s>            cruise speed',
    "help")

d = os.path.join(PATCH, "orig27")
os.makedirs(d, exist_ok=True)
dst = os.path.join(d, "Debug.c")
if not os.path.exists(dst):
    open(dst, "wb").write(raw)

if crlf:
    t = t.replace("\n", "\r\n")
open(SRC, "wb").write(t.encode("gbk"))
print("Debug.c: <<J>> command added")
