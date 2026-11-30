#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""第十四刀: 把"跑飞/转圈"变成"停下来报原因"。

2026-12-01 实车现象(封中心大格跑 21 点航线):
  第一次: 跑到 leg 13 之后日志戛然而止, 车一直往前开出场地;
  第二次: 跑到 leg 17 之后开始原地转圈, 日志同样戛然而止。
两次都发生在规划完全正常(21 点、0 off-line)的航线上, 且日志在出错瞬间就断了 ——
说明是固件层面卡住/复位, 不是 A* 规划错。查 map 发现: STACK 只有 0x400 = 1KB。

这一刀做四件事:
  1) STACK 0x400 -> 0x1000 (4KB)。printf(带一堆 float)+HAL 回调+中断嵌套, 1KB 太薄;
     栈一溢出就会悄悄踩坏紧挨着的 link.o/debug.o 缓冲区。
  2) 主循环心跳: 5ms 中断里检查主循环还在不在跑, 500ms 没动静就停车报 why=8
     (主循环卡死时, 中断还在按最后一帧速度开车 = 直接跑飞)。
  3) 欧拉角冻结保护 why=7: ATT_DIRECT_EULER=1 时 yaw 直接取 IMU 欧拉角,
     原来的 why=5 只比较"轮速 vs 陀螺", 陀螺正常但欧拉角冻结时不触发 -> 车会一直转。
     这里改成"欧拉角增量 vs 陀螺积分"互检。
  4) 边走边转失控保护 why=9: 平移状态下车头偏差持续 >60 度超过 1.5s -> 停车。
     (原地对准阶段不算, 那里本来就要大角度转。)
"""
import os

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
U = os.path.join(ROOT, "HAL_H723VGT6_Innovation_Car", "MDK-ARM")
PATCH = os.path.join(ROOT, "tools", "patch")


def read_gbk(p):
    raw = open(p, "rb").read()
    return raw.replace(b"\r\n", b"\n").decode("gbk"), (b"\r\n" in raw)


def write_gbk(p, t, crlf):
    if crlf:
        t = t.replace("\n", "\r\n")
    open(p, "wb").write(t.encode("gbk"))


def backup(p, tag):
    d = os.path.join(PATCH, "orig14")
    os.makedirs(d, exist_ok=True)
    dst = os.path.join(d, tag)
    if not os.path.exists(dst):
        open(dst, "wb").write(open(p, "rb").read())


def sub(t, old, new, tag, n=1):
    if t.count(old) != n:
        raise SystemExit("ANCHOR %s: %d hits" % (tag, t.count(old)))
    return t.replace(old, new, n)


# ---------- 1) 栈加大 ----------
p = os.path.join(U, "startup_stm32h723xx.s")
backup(p, "startup_stm32h723xx.s")
t, crlf = read_gbk(p)
if t.count("Stack_Size\t\tEQU     0x400") == 1:
    t = sub(t, "Stack_Size\t\tEQU     0x400", "Stack_Size\t\tEQU     0x1000", "stack")
else:
    print("startup: already 0x1000 (skip)")
write_gbk(p, t, crlf)
print("startup .s: stack 0x400 -> 0x1000")

# ---------- 2) Nav.h: 心跳变量 + 失败原因 ----------
p = os.path.join(U, "USER", "inc", "Nav.h")
backup(p, "Nav.h")
t, crlf = read_gbk(p)
t = sub(t, "/* 失败原因: 1=IMU失效 2=转向超时 3=规划失败 4=起点/终点不可规划 */",
        "/* 失败原因: 1=IMU失效 2=转向超时 3=规划失败 4=起点/终点不可规划\n"
        "   7=欧拉角冻结 8=主循环卡死 9=边走边转失控 */", "navh.why")
t = sub(t, "extern volatile uint8_t g_nav_fail_why;",
        "extern volatile uint8_t g_nav_fail_why;\n"
        "extern volatile uint32_t g_nav_main_beat;   /* 主循环心跳, 5ms 中断里检查它 */", "navh.beat")
write_gbk(p, t, crlf)
print("Nav.h ok")

# ---------- 3) Nav.c ----------
p = os.path.join(U, "USER", "src", "Nav.c")
backup(p, "Nav.c")
t, crlf = read_gbk(p)

t = sub(t, "static uint32_t s_yawfz_t0 = 0;",
        "static uint32_t s_yawfz_t0 = 0;\n"
        "/* 2026-12-01: 主循环心跳 + 欧拉角冻结 + 边走边转失控 三个保护 */\n"
        "volatile uint32_t g_nav_main_beat = 0;\n"
        "#define NAV_MAIN_STALL_MS   500u    /* 主循环 500ms 没动静 -> 停车 */\n"
        "static float    s_euler_prev = 0.0f;\n"
        "static uint32_t s_eulerstuck_t0 = 0;\n"
        "#define NAV_EULERSTUCK_MS   300u\n"
        "static uint32_t s_align_bad_t0 = 0;\n"
        "#define NAV_ALIGN_BAD_MS    1500u   /* 平移时车头差 >60 度持续这么久 -> 停车 */",
        "nav.wd.decl")

# 心跳: 主循环每轮都刷
t = sub(t, "void Nav_RoutePoll(void)\n{\n    s_leg_report();",
        "void Nav_RoutePoll(void)\n{\n    g_nav_main_beat = Tick;   /* 2026-12-01: 主循环活着的心跳 */\n    s_leg_report();",
        "nav.wd.beat")

# 三个检查插在 H3 之后 (NAV_RUN 段内)
OLD = u"""        else s_yawfz_t0 = 0;
    }
    else s_yawfz_t0 = 0;

    /* ---- 到点后对准指定朝向 ---- */"""
NEW = u"""        else s_yawfz_t0 = 0;
    }
    else s_yawfz_t0 = 0;

    /* ---- 2026-12-01: 三个人为/硬件异常的保护, 一律"停车 + 报 why" ----
       1) 主循环卡死: 中断还在按最后一帧速度开车, 表现为直接跑飞出场地;
       2) 欧拉角冻结: ATT_DIRECT_EULER=1 时 yaw 直接取 IMU 欧拉角, 陀螺正常但欧拉角
          不走时, 原来的 why=5 抓不到, 航向环永远差一个角度 -> 原地一直转;
       3) 边走边转失控: 平移状态下偏差持续 >60 度, 说明它已经不在跟航向了。 */
    if (g_nav_state == NAV_RUN)
    {
        uint8_t bad = 0;

        if ((uint32_t)(Tick - g_nav_main_beat) > NAV_MAIN_STALL_MS) bad = 8;
        else if ((uint32_t)(Tick - g_nav_main_beat) > NAV_MAIN_STALL_MS / 2u)
                 g_nav_dbg_t = (float)(uint32_t)(Tick - g_nav_main_beat);   /* 只是预警, 借用诊断量 */

        {
            float de = Attitude_WrapPi(g_att.yaw - s_euler_prev);
            float dg = g_att.yaw_rate * 0.005f;
            s_euler_prev = g_att.yaw;
            if (fabsf(dg) > 0.0025f && fabsf(de) < 0.30f * fabsf(dg))
            {
                if (s_eulerstuck_t0 == 0u) s_eulerstuck_t0 = Tick;
                else if ((uint32_t)(Tick - s_eulerstuck_t0) > NAV_EULERSTUCK_MS) bad = 7;
            }
            else s_eulerstuck_t0 = 0;
        }

        if (s_turn_phase == 2 &&
            fabsf(Attitude_WrapPi(s_yaw_t - g_pose.yaw)) > 1.0472f)
        {
            if (s_align_bad_t0 == 0u) s_align_bad_t0 = Tick;
            else if ((uint32_t)(Tick - s_align_bad_t0) > NAV_ALIGN_BAD_MS) bad = 9;
        }
        else s_align_bad_t0 = 0;

        if (bad)
        {
            Chassis_Hold();
            s_yawfz_t0 = 0;
            s_eulerstuck_t0 = 0;
            s_align_bad_t0 = 0;
            g_nav_fail_why = bad;
            g_nav_state = NAV_FAIL;
            s_turn_ms = 0;
            return;
        }
    }

    /* ---- 到点后对准指定朝向 ---- */"""
t = sub(t, OLD, NEW, "nav.wd.checks")

# FAIL 打印补充提示
OLD2 = u"""        if (g_nav_fail_why == 6)
            printf("#   -> stuck at segment tail: t=%.1f fd=%.1f cross=%.1f gate=%.0f\\r\\n",
                   g_nav_dbg_t, g_nav_dbg_fd, g_nav_dbg_cross, s_cross_gate);"""
NEW2 = u"""        if (g_nav_fail_why == 6)
            printf("#   -> stuck at segment tail: t=%.1f fd=%.1f cross=%.1f gate=%.0f\\r\\n",
                   g_nav_dbg_t, g_nav_dbg_fd, g_nav_dbg_cross, s_cross_gate);
        if (g_nav_fail_why == 7)
            printf("#   -> IMU euler frozen: gyro says turning but euler yaw not moving; send <<I>> or power-cycle\\r\\n");
        if (g_nav_fail_why == 8)
            printf("#   -> main loop stalled >%ums (printf/UART/fault); car stopped by the 5ms ISR\\r\\n",
                   (unsigned)NAV_MAIN_STALL_MS);
        if (g_nav_fail_why == 9)
            printf("#   -> heading never caught up while translating (slip/lock); check wheel contact\\r\\n");"""
t = sub(t, OLD2, NEW2, "nav.wd.print")

write_gbk(p, t, crlf)
print("Nav.c ok")
