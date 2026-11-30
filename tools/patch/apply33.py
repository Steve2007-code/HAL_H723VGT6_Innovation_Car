#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""第三十三刀: 只补 Debug.c 的 <<B>> 命令 (第三十二刀的 Nav.c 侧已写好)。"""
import os

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
SRC = os.path.join(ROOT, "HAL_H723VGT6_Innovation_Car", "MDK-ARM", "USER", "src", "Debug.c")
PATCH = os.path.join(ROOT, "tools", "patch")

raw = open(SRC, "rb").read()
crlf = b"\r\n" in raw
t = raw.replace(b"\r\n", b"\n").decode("gbk")

if "Nav_SetBackoff" in t:
    raise SystemExit("already applied")


def sub(old, new, tag):
    global t
    if t.count(old) != 1:
        raise SystemExit("ANCHOR %s: %d hits" % (tag, t.count(old)))
    t = t.replace(old, new, 1)


sub("case 'J': case 'Q':", "case 'J': case 'Q': case 'B':", "frame")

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

sub(VHEAD, BBLOCK + VHEAD, "Bcase")

sub('    printf(" Q <dx> <dy>        shift the whole route',
    '    printf(" B <mm>             back off before a >=150deg turn (keeps the spin circle off the prop)\\r\\n");\n'
    '    printf(" Q <dx> <dy>        shift the whole route',
    "help")

d = os.path.join(PATCH, "orig33")
os.makedirs(d, exist_ok=True)
dst = os.path.join(d, "Debug.c")
if not os.path.exists(dst):
    open(dst, "wb").write(raw)

if crlf:
    t = t.replace("\n", "\r\n")
open(SRC, "wb").write(t.encode("gbk"))
print("Debug.c: <<B>> command added")
