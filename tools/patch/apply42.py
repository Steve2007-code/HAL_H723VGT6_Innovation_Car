#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""第四十二刀: 给底盘斜坡加 jerk 限制 (柔和起步/收尾 + 中段仍可快)。

2026-12-01 实测: a=1.0 时一圈偏 6cm, a=0.45 时偏 2cm —— 说明误差主要来自
起步/刹停瞬间麦轮空转被里程计当成位移。但纯降加速度会把一圈从 48 秒拖到 55 秒。

现在改成二阶(带 jerk)斜坡:
    加速度不再瞬间建立, 而是按 g_ch_acc_jerk (m/s^3) 爬升;
    爬升到 g_ch_acc_v 后维持。起步/收尾因此是"软"的, 中段仍可用大加速度。
    <<D a>>   设置中段加速度(同时给刹车包络)
    <<J x>>   (原 <<J>> 是全停车开关, 这里改用 Chassis_SetAccJerk 只由代码定)
jerk 默认 4.0 m/s^3 -> 加速度 0->1.5 用 0.375 秒。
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
    d = os.path.join(PATCH, "orig42")
    os.makedirs(d, exist_ok=True)
    dst = os.path.join(d, tag)
    if not os.path.exists(dst):
        open(dst, "wb").write(open(p, "rb").read())


def sub(t, old, new, tag):
    if t.count(old) != 1:
        raise SystemExit("ANCHOR %s: %d hits" % (tag, t.count(old)))
    return t.replace(old, new, 1)


# ---------- Chassis.h ----------
p = os.path.join(U, "inc", "Chassis.h")
bk(p, "Chassis.h")
t, crlf = rd(p)
t = sub(t, "extern float     g_ch_acc_v;",
        "extern float     g_ch_acc_v;        /* 中段加速度 m/s^2 */\n"
        "extern float     g_ch_acc_jerk;     /* 加速度变化率 m/s^3 (起步/收尾柔和度) */", "h")
wr(p, t, crlf)
print("Chassis.h ok")

# ---------- Chassis.c ----------
p = os.path.join(U, "src", "Chassis.c")
bk(p, "Chassis.c")
t, crlf = rd(p)

t = sub(t, "float g_ch_acc_v = 0.45f;",
        "float g_ch_acc_v = 0.45f;\n"
        "/* 2026-12-01: 加速度变化率上限。起步/收尾靠它变柔和, 中段仍用 g_ch_acc_v。 */\n"
        "float g_ch_acc_jerk = 4.0f;", "c.decl")

# 二阶斜坡: 用加速度状态量
t = sub(t, "    /* ---- 斜坡 ---- */\n"
           "    g_chassis.cvx = s_ramp(g_chassis.cvx, g_chassis.vx, dtv);\n"
           "    g_chassis.cvy = s_ramp(g_chassis.cvy, g_chassis.vy, dtv);\n"
           "    g_chassis.cwz = s_ramp(g_chassis.cwz, g_chassis.wz, dtw);",
        "    /* ---- 斜坡 ----\n"
        "       2026-12-01: vx/vy 改成二阶(带 jerk)斜坡: 加速度按 g_ch_acc_jerk 爬升,\n"
        "       到达 g_ch_acc_v 后维持。起步/收尾因此是平滑的, 不会瞬间给扭矩让轮子空转,\n"
        "       而中段仍能用较大的加速度跑起来。wz 保持一阶。 */\n"
        "    g_chassis.cvx = s_ramp2(&s_avx, g_chassis.cvx, g_chassis.vx,\n"
        "                            g_ch_acc_v * 0.005f, g_ch_acc_jerk * 0.005f);\n"
        "    g_chassis.cvy = s_ramp2(&s_avy, g_chassis.cvy, g_chassis.vy,\n"
        "                            g_ch_acc_v * 0.005f, g_ch_acc_jerk * 0.005f);\n"
        "    g_chassis.cwz = s_ramp(g_chassis.cwz, g_chassis.wz, dtw);", "c.ramp")

# 新增 s_ramp2 与状态量 (放在 Chassis_Update 之前)
t = sub(t, "void Chassis_Update(void)",
        "/* 2026-12-01: 带 jerk 限制的二阶斜坡。\n"
        "   sth: 当前加速度(m/s^2), 每拍允许变化 djerk; 速度每拍最多变 sth*0.005。 */\n"
        "static float s_avx = 0.0f;\n"
        "static float s_avy = 0.0f;\n"
        "static float s_ramp2(float *acc, float cur, float tgt, float damax, float djerk)\n"
        "{\n"
        "    float need, da;\n"
        "    if (cur == tgt) { *acc = 0.0f; return tgt; }\n"
        "    need = (tgt - cur) / 0.005f;              /* 需要的加速度 */\n"
        "    if (need >  damax) need =  damax;\n"
        "    if (need < -damax) need = -damax;\n"
        "    da = *acc;                                /* 当前加速度 */\n"
        "    if (need > da + djerk)      da += djerk;  /* 加速度本身限斜率 = jerk */\n"
        "    else if (need < da - djerk) da -= djerk;\n"
        "    else                        da  = need;\n"
        "    *acc = da;\n"
        "    cur += da * 0.005f;\n"
        "    if ((tgt - cur) * da <= 0.0f) { cur = tgt; *acc = 0.0f; }   /* 别冲过目标 */\n"
        "    return cur;\n"
        "}\n"
        "\n"
        "void Chassis_Update(void)", "c.ramp2")

t = sub(t, "float Chassis_GetAccV(void) { return g_ch_acc_v; }",
        "float Chassis_GetAccV(void) { return g_ch_acc_v; }\n"
        "void  Chassis_SetAccJerk(float j) { if (j > 0.2f && j < 30.0f) g_ch_acc_jerk = j; }\n"
        "float Chassis_GetAccJerk(void) { return g_ch_acc_jerk; }", "c.func")
wr(p, t, crlf)
print("Chassis.c ok")
