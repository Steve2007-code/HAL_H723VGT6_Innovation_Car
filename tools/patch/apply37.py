#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""第三十七刀: 只补 Debug.c 的 <<F>> 命令。"""
import os

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
SRC = os.path.join(ROOT, "HAL_H723VGT6_Innovation_Car", "MDK-ARM", "USER", "src", "Debug.c")
PATCH = os.path.join(ROOT, "tools", "patch")

raw = open(SRC, "rb").read()
crlf = b"\r\n" in raw
t = raw.replace(b"\r\n", b"\n").decode("gbk")

if "Nav_SetNoStrafe" in t:
    raise SystemExit("already applied")


def sub(old, new, tag):
    global t
    if t.count(old) != 1:
        raise SystemExit("ANCHOR %s: %d hits" % (tag, t.count(old)))
    t = t.replace(old, new, 1)


sub("case 'Q': case 'B':", "case 'Q': case 'B': case 'F':", "frame")

VHEAD = ("    case 'V':\n"
         "    {\n"
         "        char *q = p;\n"
         "        while (*q == ' ' || *q == ',') q++;\n"
         "        if (*q == 0) printf(\"# vmax = %.2f m/s  (<<V x>>)\\r\\n\", Nav_GetVmax());")

FBLOCK = ("    case 'F':\n"
          "    {\n"
          "        char *q = p;\n"
          "        while (*q == ' ' || *q == ',') q++;\n"
          "        if (*q == 0) printf(\"# no-strafe = %d  (<<F 0/1>>)\\r\\n\", Nav_GetNoStrafe());\n"
          "        else         Nav_SetNoStrafe((uint8_t)(s_atoi(&p) != 0));\n"
          "        break;\n"
          "    }\n\n")

sub(VHEAD, FBLOCK + VHEAD, "Fcase")

sub('    printf(" B <mm>             back off',
    '    printf(" F <0/1>            no-strafe cross correction (1=steer back to the line, default)\\r\\n");\n'
    '    printf(" B <mm>             back off',
    "help")

d = os.path.join(PATCH, "orig37")
os.makedirs(d, exist_ok=True)
dst = os.path.join(d, "Debug.c")
if not os.path.exists(dst):
    open(dst, "wb").write(raw)

if crlf:
    t = t.replace("\n", "\r\n")
open(SRC, "wb").write(t.encode("gbk"))
print("Debug.c: <<F>> command added")
