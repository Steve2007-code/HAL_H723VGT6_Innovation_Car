#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""第十六刀: yaw 漂移补偿 (<<K x>>, 度/秒)。

现象(2026-12-01):
  左边走廊上 `cross_dev` 只有 +1mm, 车却实实在在压到了左边的障碍;
  跑完回启停区, 物理位置右偏 9~10cm、上偏 5.5cm, 而里程计说 (2252,149) 正确。
  => 误差对里程计完全不可见, 只能是"里程计坐标系整体相对场地转了" = yaw 漂移。
  证据: 每次上电的陀螺零偏 0.00004 / 0.00032 / 0.00092 / 0.00104 / 0.00168 / 0.00217 rad/s,
  一路涨(板子热了)。0.00217 rad/s = 0.124 度/秒, 一圈 75 秒就是 9 度 —— 和看到的完全对得上。

<<K x>> 让基准 yaw 每秒再转 x 度, 用来把这段漂移压掉:
  静止时 pose_yaw 以 +0.1 度/秒 往上爬 -> <<K -0.1>>。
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
    d = os.path.join(PATCH, "orig16")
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
t = sub(t, "void    Nav_PrintInfo(void);",
        "void    Nav_PrintInfo(void);\n"
        "/* 2026-12-01: yaw 漂移补偿 (度/秒)。正数 = 基准 yaw 每秒往上加。\n"
        "   IMU 静止时 pose_yaw 若以 +0.1 度/秒 爬, 就 <<K -0.1>> 压掉它。 */\n"
        "void    Nav_SetYawTrim(float deg_per_s);\n"
        "float   Nav_GetYawTrim(void);",
        "navh.trim")
write_gbk(p, t, crlf)
print("Nav.h ok")

# ---------- Nav.c ----------
p = os.path.join(U, "src", "Nav.c")
backup(p, "Nav.c")
t, crlf = read_gbk(p)

t = sub(t, "float   g_odom_scale = 0.9755f;",
        "float   g_odom_scale = 0.9755f;\n"
        "/* 2026-12-01: yaw 漂移补偿(rad/s), <<K>> 现场调。见 Nav.h 说明。 */\n"
        "static float s_yaw_trim = 0.0f;",
        "nav.trim.decl")

t = sub(t, "    g_pose.x += (vx * c - vy * s) * 5.0f;       /* 0.005s * 1000mm/m */\n"
           "    g_pose.y += (vx * s + vy * c) * 5.0f;\n"
           "    g_pose.yaw = Attitude_WrapPi(g_att.yaw + s_yaw_off);",
        "    g_pose.x += (vx * c - vy * s) * 5.0f;       /* 0.005s * 1000mm/m */\n"
        "    g_pose.y += (vx * s + vy * c) * 5.0f;\n"
        "    /* yaw 漂移补偿: 基准每秒再转 s_yaw_trim 弧度 (<<K 度/秒>>) */\n"
        "    if (s_yaw_trim != 0.0f)\n"
        "        s_yaw_off = Attitude_WrapPi(s_yaw_off + s_yaw_trim * 0.005f);\n"
        "    g_pose.yaw = Attitude_WrapPi(g_att.yaw + s_yaw_off);",
        "nav.trim.apply")

t = sub(t, "void Nav_PrintInfo(void)",
        "void Nav_SetYawTrim(float deg_per_s)\n"
        "{\n"
        "    if (deg_per_s > -2.0f && deg_per_s < 2.0f)\n"
        "        s_yaw_trim = deg_per_s * 0.0174532925f;\n"
        "    printf(\"# yaw trim = %+.3f deg/s\\r\\n\", s_yaw_trim * 57.29578f);\n"
        "}\n"
        "float Nav_GetYawTrim(void) { return s_yaw_trim * 57.29578f; }\n"
        "\n"
        "void Nav_PrintInfo(void)",
        "nav.trim.func")
write_gbk(p, t, crlf)
print("Nav.c ok")

# ---------- Debug.c ----------
p = os.path.join(U, "src", "Debug.c")
backup(p, "Debug.c")
t, crlf = read_gbk(p)
t = sub(t, "    case 'D': case 'S': case 'M': case 'X': case 'I': case 'O':",
        "    case 'D': case 'S': case 'M': case 'X': case 'I': case 'O': case 'K':",
        "dbg.frame")
t = sub(t, "    case 'O':",
        "    case 'K':\n"
        "    {\n"
        "        char *q = p;\n"
        "        while (*q == ' ' || *q == ',') q++;\n"
        "        if (*q == 0) printf(\"# yaw trim = %+.3f deg/s  (<<K x>>)\\r\\n\", Nav_GetYawTrim());\n"
        "        else         Nav_SetYawTrim(s_atof(&p));\n"
        "        break;\n"
        "    }\n"
        "\n"
        "    case 'O':",
        "dbg.K")
t = sub(t, '    printf(" ---- 5x5 big cell obstacle ----\\r\\n");',
        '    printf(" K <deg/s>          yaw drift trim: datum yaw += x deg/s (cancel IMU drift)\\r\\n");\n'
        '    printf(" ---- 5x5 big cell obstacle ----\\r\\n");',
        "dbg.help")
write_gbk(p, t, crlf)
print("Debug.c ok")
