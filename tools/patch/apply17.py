#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""第十七刀: 巡航速度 0.30 -> 0.75 m/s + 拐前减速 + 串口调速。

用户要求把速度改成 0.75 m/s (里程计比例 g_odom_scale=0.9755 正是在 0.75 m/s 下标定的,
所以 0.75 跑起来里程计才"名实相符")。

但 0.75 m/s 直接跑有两个硬问题:
  1) 制动距离 = v^2/(2a) = 0.75^2/2 = 281mm, 而通道只有 400mm 宽;
  2) 带过的拐点上要一边 0.75 平移一边转 90 度, 弧半径 0.75/1.2 = 625mm, 直接甩出通道。
所以:
  - 拐点前 NAV_CORNER_MM(350mm) 内, 若下一个拐弯 >45 度, 先把速度压到 0.25;
  - 新增 <<V x>> 现场改巡航速度 (0.10~0.75), 不用重新编译。
"""
import os

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
U = os.path.join(ROOT, "HAL_H723VGT6_Innovation_Car", "MDK-ARM", "USER")
PATCH = os.path.join(ROOT, "tools", "patch")


def read_gbk(p):
    raw = open(p, "rb").read()
    return raw.replace(b"\r\n", b"\n").decode("gbk"), (b"\r\n" in raw)


def write_gbk(p, t, crlf):
    if crlf:
        t = t.replace("\n", "\r\n")
    open(p, "wb").write(t.encode("gbk"))


def backup(p, tag):
    d = os.path.join(PATCH, "orig17")
    os.makedirs(d, exist_ok=True)
    dst = os.path.join(d, tag)
    if not os.path.exists(dst):
        open(dst, "wb").write(open(p, "rb").read())


def sub(t, old, new, tag, n=1):
    if t.count(old) != n:
        raise SystemExit("ANCHOR %s: %d hits" % (tag, t.count(old)))
    return t.replace(old, new, n)


# ---------- Nav.h ----------
p = os.path.join(U, "inc", "Nav.h")
backup(p, "Nav.h")
t, crlf = read_gbk(p)
t = sub(t, "void    Nav_SetYawTrim(float deg_per_s);",
        "/* 2026-12-01: 巡航速度现场可调 <<V x>> (0.10~0.75 m/s) */\n"
        "void    Nav_SetVmax(float v);\n"
        "float   Nav_GetVmax(void);\n"
        "void    Nav_SetYawTrim(float deg_per_s);",
        "navh.vmax")
write_gbk(p, t, crlf)
print("Nav.h ok")

# ---------- Nav.c ----------
p = os.path.join(U, "src", "Nav.c")
backup(p, "Nav.c")
t, crlf = read_gbk(p)

# 1) 巡航速度 0.30 -> 0.75
t = sub(t, "/* G9 P2: task leg speed cap (provincial firmware runs 20cm/s: \"车重，快了就打滑\") */\n"
           "static float s_nav_vmax = 0.30f;",
        "/* 2026-12-01: 巡航速度改 0.75 m/s (按用户要求)。\n"
        "   注意 g_odom_scale=0.9755 就是在 0.75 m/s 下标定的, 所以这个速度下里程计最准。\n"
        "   现场可用 <<V x>> 随时改回 0.30。 */\n"
        "static float s_nav_vmax = 0.75f;\n"
        "/* 拐前减速: 到拐点还剩这么多 mm, 且接下来要拐 >45 度 -> 先把速度压到 NAV_CORNER_V */\n"
        "#define NAV_CORNER_MM   350.0f\n"
        "#define NAV_CORNER_V    0.25f\n"
        "static float s_turn_ahead = 0.0f;   /* 本段终点之后要拐多少(rad, 带符号) */",
        "nav.vmax")

# 2) 拐点转角计算函数 + 在两处调用
t = sub(t, "/* 推进到下一航点: 新段起点=刚过的航点, 更新段航向 */\nstatic void s_wp_next(void)",
        "/* 2026-12-01: 算\"这一段走完还要拐多少度\", 供拐前减速用 */\n"
        "static void s_turn_ahead_update(void)\n"
        "{\n"
        "    s_turn_ahead = 0.0f;\n"
        "    if (s_wpi + 1 < s_wpn)\n"
        "    {\n"
        "        float a1 = atan2f(s_wpy[s_wpi] - s_seg_y0, s_wpx[s_wpi] - s_seg_x0);\n"
        "        float a2 = atan2f(s_wpy[s_wpi + 1] - s_wpy[s_wpi],\n"
        "                          s_wpx[s_wpi + 1] - s_wpx[s_wpi]);\n"
        "        s_turn_ahead = Attitude_WrapPi(a2 - a1);\n"
        "    }\n"
        "}\n"
        "\n"
        "/* 推进到下一航点: 新段起点=刚过的航点, 更新段航向 */\nstatic void s_wp_next(void)",
        "nav.turnahead.func")

t = sub(t, "        s_yaw_t = s_yaw_pick(sy);\n    }\n}",
        "        s_yaw_t = s_yaw_pick(sy);\n    }\n    s_turn_ahead_update();\n}",
        "nav.turnahead.call1")

t = sub(t, "    else\n        s_yaw_t = s_yaw_pick(s_seg_yaw(s_seg_x0, s_seg_y0, s_wpx[0], s_wpy[0]));",
        "    else\n        s_yaw_t = s_yaw_pick(s_seg_yaw(s_seg_x0, s_seg_y0, s_wpx[0], s_wpy[0]));\n"
        "    s_turn_ahead_update();",
        "nav.turnahead.call2")

# 3) 速度限幅里加"拐前减速"
t = sub(t, "    vlim = sqrtf(2.0f * g_nav_a_dec * d * 0.001f);   /* T: max allowed by braking */\n"
           "    if (vlim > s_nav_vmax) vlim = s_nav_vmax;",
        "    vlim = sqrtf(2.0f * g_nav_a_dec * d * 0.001f);   /* T: max allowed by braking */\n"
        "    if (vlim > s_nav_vmax) vlim = s_nav_vmax;\n"
        "    /* 2026-12-01: 拐前减速。0.75 m/s 下一段直线 1.3 秒就到了, 等到拐点再拐\n"
        "       弧半径 625mm 会直接甩出 400mm 通道; 所以离拐点 350mm 且要拐 >45 度时先压到 0.25。 */\n"
        "    if (d < NAV_CORNER_MM && fabsf(s_turn_ahead) > 0.7854f && vlim > NAV_CORNER_V)\n"
        "        vlim = NAV_CORNER_V;",
        "nav.corner")

# 4) 调速接口
t = sub(t, "void Nav_SetYawTrim(float deg_per_s)",
        "void Nav_SetVmax(float v)\n"
        "{\n"
        "    if (v >= 0.10f && v <= 0.75f) s_nav_vmax = v;\n"
        "    printf(\"# vmax = %.2f m/s\\r\\n\", s_nav_vmax);\n"
        "}\n"
        "float Nav_GetVmax(void) { return s_nav_vmax; }\n"
        "\n"
        "void Nav_SetYawTrim(float deg_per_s)",
        "nav.vmax.func")
write_gbk(p, t, crlf)
print("Nav.c ok")

# ---------- Debug.c ----------
p = os.path.join(U, "src", "Debug.c")
backup(p, "Debug.c")
t, crlf = read_gbk(p)
t = sub(t, "case 'I': case 'O': case 'K':", "case 'I': case 'O': case 'K': case 'V':", "dbg.frame")
t = sub(t, "    case 'K':",
        "    case 'V':\n"
        "    {\n"
        "        char *q = p;\n"
        "        while (*q == ' ' || *q == ',') q++;\n"
        "        if (*q == 0) printf(\"# vmax = %.2f m/s  (<<V x>>)\\r\\n\", Nav_GetVmax());\n"
        "        else         Nav_SetVmax(s_atof(&p));\n"
        "        break;\n"
        "    }\n"
        "\n"
        "    case 'K':",
        "dbg.V")
t = sub(t, '    printf(" K <deg/s>          yaw drift trim',
        '    printf(" V <m/s>            cruise speed 0.10~0.75 (default 0.75)\\r\\n");\n'
        '    printf(" K <deg/s>          yaw drift trim',
        "dbg.help")
write_gbk(p, t, crlf)
print("Debug.c ok")
