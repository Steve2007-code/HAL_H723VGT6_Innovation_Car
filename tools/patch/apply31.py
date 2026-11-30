#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""第三十一刀: 只补 Debug.c 里的 <<Q>> 命令 (Nav.c 侧第三十刀已经写好)。"""
import os

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
SRC = os.path.join(ROOT, "HAL_H723VGT6_Innovation_Car", "MDK-ARM", "USER", "src", "Debug.c")
PATCH = os.path.join(ROOT, "tools", "patch")

raw = open(SRC, "rb").read()
crlf = b"\r\n" in raw
t = raw.replace(b"\r\n", b"\n").decode("gbk")

if "Nav_SetRouteOffset" in t:
    raise SystemExit("already applied")


def sub(old, new, tag):
    global t
    if t.count(old) != 1:
        raise SystemExit("ANCHOR %s: %d hits" % (tag, t.count(old)))
    t = t.replace(old, new, 1)


sub("case 'K': case 'V': case 'J':", "case 'K': case 'V': case 'J': case 'Q':", "frame")

VHEAD = ("    case 'V':\n"
         "    {\n"
         "        char *q = p;\n"
         "        while (*q == ' ' || *q == ',') q++;\n"
         "        if (*q == 0) printf(\"# vmax = %.2f m/s  (<<V x>>)\\r\\n\", Nav_GetVmax());")

QBLOCK = ("    case 'Q':\n"
          "    {\n"
          "        char *q = p;\n"
          "        while (*q == ' ' || *q == ',') q++;\n"
          "        if (*q == 0)\n"
          "            printf(\"# route offset = (%+.0f, %+.0f) mm  (<<Q dx dy>>)\\r\\n\",\n"
          "                   Nav_GetRouteOffsetX(), Nav_GetRouteOffsetY());\n"
          "        else\n"
          "        {\n"
          "            float dx = s_atof(&p);\n"
          "            float dy = s_atof(&p);\n"
          "            Nav_SetRouteOffset(dx, dy);\n"
          "        }\n"
          "        break;\n"
          "    }\n\n")

sub(VHEAD, QBLOCK + VHEAD, "Qcase")

sub('    printf(" J <0/1>            all-stop',
    '    printf(" Q <dx> <dy>        shift the whole route (mm), cancel a systematic offset\\r\\n");\n'
    '    printf(" J <0/1>            all-stop',
    "help")

d = os.path.join(PATCH, "orig31")
os.makedirs(d, exist_ok=True)
dst = os.path.join(d, "Debug.c")
if not os.path.exists(dst):
    open(dst, "wb").write(raw)

if crlf:
    t = t.replace("\n", "\r\n")
open(SRC, "wb").write(t.encode("gbk"))
print("Debug.c: <<Q>> command added")
