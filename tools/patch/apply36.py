#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""第三十六刀: 不再用横向平移(vy)纠偏, 改成航向偏置切回线; 同时关掉拐前减速。

用户观察(2026-12-01): "转弯完成后车会向左移动一小段, 它以为在修正路线, 其实不是,
自己以为走的和现实还是不一致。"

代码里正是 vy = kp_pos * by: 横向偏差 -> 横向速度。而麦轮横移最易打滑,
轮子转了/里程计记了, 车实际没走那么多 -> 里程计以为已修正, 现实还在偏,
每段暗中累积几十毫米。这就是剩下 2~4.5cm 的主要来源。

改法: 平移相里 vy 强制 0, 把横向偏差折算成航向偏置(最多 8 度)斜着切回线
(只用前后 + 转向, 两者都可信)。首段(G51 出启停区的斜向平移)保持不变。
<<F 0>> 回到旧的横移纠偏, 默认 <<F 1>>。

另外按用户要求关掉拐前减速(NAV_CORNER_V 直接等于 vmax, 等于不生效)。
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
    d = os.path.join(PATCH, "orig36")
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
t = sub(t, "void    Nav_SetBackoff(float mm);",
        "/* 2026-12-01: <<F 0/1>> 1=不用横移纠偏(默认), 改成航向切回线 */\n"
        "void    Nav_SetNoStrafe(uint8_t on);\n"
        "uint8_t Nav_GetNoStrafe(void);\n"
        "void    Nav_SetBackoff(float mm);", "h")
wr(p, t, crlf)
print("Nav.h ok")

# ---------- Nav.c ----------
p = os.path.join(U, "src", "Nav.c")
bk(p, "Nav.c")
t, crlf = rd(p)

t = sub(t, "static float   s_backoff_mm   = 0.0f;",
        "static float   s_backoff_mm   = 0.0f;\n"
        "/* 2026-12-01: 1 = 平移相不用横移纠偏, 改成航向偏置斜切回线 */\n"
        "static uint8_t s_no_strafe    = 1;", "c.decl")

# 拐前减速关掉
t = sub(t, "#define NAV_CORNER_V    0.25f",
        "#define NAV_CORNER_V    0.75f   /* 2026-12-01: 按用户要求关掉拐前减速(等于不生效) */", "c.corner")

# 平移相: vy 归零 + 航向偏置
t = sub(t, "    Chassis_SetBodyVel(vx, vy, wz);\n}",
        "    /* 2026-12-01: 不用横移纠偏。麦轮横移打滑, 里程计会虚增位移。\n"
        "       改成把横向偏差折算成航向偏置(最多 8 度), 像汽车一样斜着切回线。\n"
        "       首段(G51 出启停区的斜向平移)保持原样。 */\n"
        "    if (s_no_strafe && s_turn_phase == 2 && s_wpi != 1)\n"
        "    {\n"
        "        float gx = s_wpx[s_wpi] - s_seg_x0;\n"
        "        float gy = s_wpy[s_wpi] - s_seg_y0;\n"
        "        float gl = sqrtf(gx * gx + gy * gy);\n"
        "        vy = 0.0f;\n"
        "        if (gl > 100.0f)\n"
        "        {\n"
        "            float ct = ((g_pose.x - s_seg_x0) * (-gy) +\n"
        "                        (g_pose.y - s_seg_y0) * gx) / gl;\n"
        "            float look = (d > 300.0f) ? d : 300.0f;\n"
        "            float bias = -atanf(ct / look);\n"
        "            float we;\n"
        "            if (bias >  0.14f) bias =  0.14f;\n"
        "            if (bias < -0.14f) bias = -0.14f;\n"
        "            we = Attitude_WrapPi(s_yaw_t + bias - g_pose.yaw);\n"
        "            wz = s_kp_yaw * we - s_kd_yaw * g_att.yaw_rate + s_yaw_i;\n"
        "            if (wz >  s_turn_wz_max) wz =  s_turn_wz_max;\n"
        "            if (wz < -s_turn_wz_max) wz = -s_turn_wz_max;\n"
        "        }\n"
        "    }\n"
        "    Chassis_SetBodyVel(vx, vy, wz);\n}", "c.nostrafe")

t = sub(t, "void Nav_SetBackoff(float mm)",
        "void Nav_SetNoStrafe(uint8_t on)\n"
        "{\n"
        "    s_no_strafe = on ? 1 : 0;\n"
        "    printf(\"# no-strafe = %d  (1=航向切回线, 0=旧横移纠偏)\\r\\n\", s_no_strafe);\n"
        "}\n"
        "uint8_t Nav_GetNoStrafe(void) { return s_no_strafe; }\n"
        "\n"
        "void Nav_SetBackoff(float mm)", "c.func")
wr(p, t, crlf)
print("Nav.c ok")

# ---------- Debug.c ----------
p = os.path.join(U, "src", "Debug.c")
bk(p, "Debug.c")
t, crlf = rd(p)
t = sub(t, "case 'Q': case 'B':", "case 'Q': case 'B': case 'F':", "d.frame")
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
sub(VHEAD, FBLOCK + VHEAD, "d.F")
sub('    printf(" B <mm>             back off',
    '    printf(" F <0/1>            no-strafe cross correction (1=steer back to the line, default)\\r\\n");\n'
    '    printf(" B <mm>             back off', "d.help")
wr(p, t, crlf)
print("Debug.c ok")
