#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""第十三刀: 碎段折叠用真实长度(欧氏) <50mm, 把绕行起点那个 37mm 的斜 stub 收掉。

现在绕行是 (1200,2050)->(1237,2062)->(2087,2062)->(2087,387)->(1200,400),
前两段里 (1200,2050)->(1237,2062) 只有 37mm, 却是 18 度方向:
车在这个任务点刚停稳, 为了 37mm 要原地转 162 度, 然后再转回来 —— 纯属折腾。
它出现的原因只是 A* 起点格心(1212,2062) 和真实位点(1200,2050) 差了 12mm。
s_fold_stub 原来用曼哈顿和(49mm) 判断, 差一点没到 40 的阈值; 改成欧氏长度 <50mm 就折叠。
"""
import os

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
SRC = os.path.join(ROOT, "HAL_H723VGT6_Innovation_Car", "MDK-ARM", "USER", "src", "Nav.c")
PATCH = os.path.join(ROOT, "tools", "patch")

raw = open(SRC, "rb").read()
crlf = b"\r\n" in raw
t = raw.replace(b"\r\n", b"\n").decode("gbk")

if "s_fold_stub" not in t:
    raise SystemExit("s_fold_stub not found")
if "float l1 = sqrtf(" in t:
    raise SystemExit("already applied")

OLD = u"""        float l1 = fabsf(s_tx[i] - s_tx[i - 1]) + fabsf(s_ty[i] - s_ty[i - 1]);
        float l2 = fabsf(s_tx[i + 1] - s_tx[i]) + fabsf(s_ty[i + 1] - s_ty[i]);

        if (!s_ttask[i] && (l1 < 40.0f || l2 < 40.0f) &&
            s_los(s_tx[i - 1], s_ty[i - 1], s_tx[i + 1], s_ty[i + 1]))"""
NEW = u"""        float l1 = sqrtf((s_tx[i] - s_tx[i - 1]) * (s_tx[i] - s_tx[i - 1]) +
                         (s_ty[i] - s_ty[i - 1]) * (s_ty[i] - s_ty[i - 1]));
        float l2 = sqrtf((s_tx[i + 1] - s_tx[i]) * (s_tx[i + 1] - s_tx[i]) +
                         (s_ty[i + 1] - s_ty[i]) * (s_ty[i + 1] - s_ty[i]));

        if (!s_ttask[i] && (l1 < 50.0f || l2 < 50.0f) &&
            s_los(s_tx[i - 1], s_ty[i - 1], s_tx[i + 1], s_ty[i + 1]))"""
if t.count(OLD) != 1:
    raise SystemExit("anchor: %d hits" % t.count(OLD))
t = t.replace(OLD, NEW, 1)

d = os.path.join(PATCH, "orig13")
os.makedirs(d, exist_ok=True)
dst = os.path.join(d, "Nav.c")
if not os.path.exists(dst):
    open(dst, "wb").write(raw)

if crlf:
    t = t.replace("\n", "\r\n")
open(SRC, "wb").write(t.encode("gbk"))
print("Nav.c: stub folding uses euclidean 50mm")
