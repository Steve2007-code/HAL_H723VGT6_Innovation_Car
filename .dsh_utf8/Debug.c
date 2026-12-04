#include <stdio.h>
#include <string.h>
#include <math.h>
#include "Debug.h"
#include "Chassis.h"
#include "Attitude.h"
#include "Nav.h"
#include "Task.h"
#include "AStar.h"
#include "Time.h"
#include "UART_Data.h"
#include "Link.h"

/*==========================================================================
 * 串口协议:
 *   运动类命令必须包在包头 << 与包尾 >> 之间, 防止总线噪声拼成命令让车自走:
 *       <<命令 参数>>
 *   只读/急停命令 (? o i m t x e) 直接敲, 不用包头包尾
 * 手动速度 (v) 带 800ms 看门狗, 超时自动停
 *==========================================================================*/

static char     s_line[96];
static uint8_t  s_len = 0;
static uint8_t  s_telem = 0;
static uint32_t s_last = 0;

/*---------------- 轻量数值解析 ----------------*/
static float s_atof(char **pp)
{
    char *p = *pp;
    float v = 0.0f, f;
    int sign = 1;
    while (*p == ' ' || *p == ',') p++;
    if (*p == '-') { sign = -1; p++; }
    else if (*p == '+') { p++; }
    while (*p >= '0' && *p <= '9') { v = v * 10.0f + (float)(*p - '0'); p++; }
    if (*p == '.')
    {
        p++;
        f = 0.1f;
        while (*p >= '0' && *p <= '9') { v += (float)(*p - '0') * f; f *= 0.1f; p++; }
    }
    *pp = p;
    return v * (float)sign;
}

static int s_atoi(char **pp)
{
    char *p = *pp;
    int v = 0, sign = 1;
    while (*p == ' ' || *p == ',') p++;
    if (*p == '-') { sign = -1; p++; }
    while (*p >= '0' && *p <= '9') { v = v * 10 + (*p - '0'); p++; }
    *pp = p;
    return v * sign;
}

/*---------------- 必须带帧的命令 ----------------*/
static uint8_t s_need_frame(char cmd)
{
    switch (cmd)
    {
    case 'v': case 's': case 'd': case 'g': case 'z':
    case 'p': case 'r': case 'k': case 'h': case 'c': case 'w':
    case 'f': case 'R': case 'y': case 'q': case 'a': case 'G': case 'A': case 'T':
    case 'D': case 'S': case 'M': case 'X': case 'I': case 'O': case 'K': case 'V': case 'J': case 'Q': case 'B': case 'F':
        return 1;
    }
    return 0;
}

/* 1 = 下一条状态帧打印成 # ARM ... (只在发 M 命令后打印, 避免 80ms 周期上报刷屏) */
static uint8_t s_arm_print = 0;

static void s_help(void)
{
    printf("\r\n---- 工创小车底盘调试 v2 (带校验帧) ----\r\n");
    printf(" 协议: 运动类要包起来  <<命令 参数>>\r\n");
    printf("       例: <<v 0.15 0 0>>   <<g 23 46>>   <<p 2325 1225>>\r\n");
    printf(" ---- 只读/急停 (直接敲) ----\r\n");
    printf(" ?                  帮助\r\n");
    printf(" o                  打印位姿/里程计/方向\r\n");
    printf(" i                  打印 IMU 诊断\r\n");
    printf(" m                  打印增益\r\n");
    printf(" t <0|1>            CSV 遥测开关\r\n");
    printf("   $格式: Tick,row,col,x,y,pose_yaw,vx,vy,wz,state,wp,imu_yaw,imu_rate,euler,yaw_tgt\r\n");
    printf(" x                  急停\r\n");
    printf(" e                  退出单轮模式\r\n");
    printf(" ---- 运动类 (需帧) ----\r\n");
    printf(" v <vx> <vy> <wz>   手动速度 (800ms 看门狗)\r\n");
    printf(" s <idx> <rad>      单轮点动\r\n");
    printf(" d <idx> <1|-1>     轮方向标定\r\n");
    printf(" g <row> <col>      规划到格子\r\n");
    printf(" p <x> <y>          规划到世界坐标 mm\r\n");
    printf(" z <kind> <idx>     规划到功能区\r\n");
    printf(" r <row> <col> [yaw] 重置位姿, 可指定真实车头角(度, 0右/90上/-90下/180左)\r\n");
    printf(" k <kp> <kd>        位置环\r\n");
    printf(" h <kp> <kd>        航向环\r\n");
    printf(" c <scale>          里程计比例\r\n");
    printf(" w <0|1>            手动看门狗开关\r\n");
    printf(" f <deg>            到点后对准朝向 (999=取消)\r\n");
    printf(" R <0|1|2>          跑内置路线 1/2=开始 0=停止\r\n");
    printf("       注: <<R 1>> 自动切 yaw_mode=3(圆弧过渡), 停止时自动恢复\r\n");
    printf(" y <0|1|2|3>        转向策略 0锁车头 1只大角度 2跟随(默认) 3圆弧过渡\r\n");
    printf(" q <x> <y> [yaw]    按毫米设位姿(比 r 精确, 可停任意点)\r\n");
    printf(" a <deg>            原地转到指定角度(0右/90上/-90下/180左)\r\n");
    printf(" A <deg>            相对当前角度再转 deg (正=逆时针, 可连发)\r\n");
    printf(" G <scale>          陀螺刻度修正 0.85~1.15 (转一圈少 E 度 -> (360+E)/360)\r\n");
    printf(" T <wz>             原地转向限速 rad/s (0.3~2.5, 越小越慢但打滑越少)\r\n");
    printf(" D <a> [a_dec]      加/减速度 m/s^2 (T 形曲线); 只给一个数 = 加减速一致\r\n");
    printf(" S <ms>             转向后停稳驻留时长 ms (0~800), 默认 300, 越大越稳越慢\r\n");
    printf(" X <gate> [k] [warn] 纯追踪横向闭环: 越过门限mm(45)/回拉系数(0.6)/告警mm(100)\r\n");
    printf(" X 0                一键关闭横向闭环, 回到 2026-11-29 之前的跟随行为\r\n");
    printf(" X <gate> [k] [warn] [carrot] 第4参=纯追踪前瞻mm(默认100), 越小拐角切角越少\r\n");
    printf(" I                  强制恢复 IMU: 清 DEAD 标志 + 发软复位帧(链路恢复后用)\r\n");
    printf(" ---- 机械臂 (经 UART7 转发 F103) ----\r\n");
    printf(" M A <pos> [pps]    A 轴绝对位置(微步, 0~6500), 自动暂停视觉跟随\r\n");
    printf(" M B <pos> [pps]    B 轴绝对位置(微步, 0~20000)\r\n");
    printf(" M Y <deg> [deg/s]  4340 yaw 目标角(度,-130~130,可小数) + 角速度(度/秒,0~343)\r\n");
    printf(" M T <0|1>          A 轴视觉跟随 0=停 1=开\r\n");
    printf(" M H                yaw 恢复视觉跟随\r\n");
    printf(" M G <0|1|2|3>      夹爪 0=合(50) 1=小开(65) 2=大开(100) 3=最大(130)\r\n");
    printf(" M L <0|1>          补光 0=关 1=开\r\n");
    printf(" M Q                查询机械臂状态 (回 # ARM ... step=流程步号)\r\n");
    printf(" M P                启动自动放料: 依次抓 3 个物料放进车上 1/2/3 号盘\r\n");
    printf(" M U                启动自动卸料: 依次从 3/2/1 号盘取出送回抓取位\r\n");
    printf(" M C                启动任务码夹取: 按二维码第1组颜色抓 3 个料上车\r\n");
    printf(" M V <color>        视觉跟随测试: 1~6 发色+补光+跟随, 0 停止(不跑流程)\r\n");
    printf(" M E                强制重新请求使能 4340 (yaw 不动的恢复手段)\r\n");
    printf(" M S                中止自动流程(放料/卸料/夹取都停)\r\n");
    printf("   例: <<M A 3000 6000>>  <<M Y 90>>  <<M Y 40 120>>  <<M Q>>\r\n");
    printf(" F <0/1>            no-strafe cross correction (1=steer back to the line, default)\r\n");
    printf(" B <mm>             back off before a >=150deg turn (keeps the spin circle off the prop)\r\n");
    printf(" Q <dx> <dy>        shift the whole route (mm), cancel a systematic offset\r\n");
    printf(" J <0/1>            all-stop: stop-turn at every corner (kills corner swing)\r\n");
    printf(" V <m/s>            cruise speed 0.10~0.75 (default 0.75)\r\n");
    printf(" K <deg/s>          yaw drift trim: datum yaw += x deg/s (cancel IMU drift)\r\n");
    printf(" ---- 5x5 big cell obstacle ----\r\n");
    printf(" O i j [0]          block / clear big cell (i=0 bottom..4 top, j=0 left..4 right)\r\n");
    printf(" O                  show 5x5 mask;     O c = clear all\r\n");
    printf("------------------------------------------\r\n");
}

static void s_exec(char *ln, uint8_t framed)
{
    char *p = ln;
    char cmd;

    while (*p == ' ') p++;
    cmd = *p;
    if (cmd == 0) return;
    p++;

    if (s_need_frame(cmd) && !framed)
    {
        printf("# '%c' 需要包在 << >> 里: <<%s>>\r\n", cmd, ln);
        return;
    }

    switch (cmd)
    {
    case '?':
        s_help();
        break;

    case 'v':
    {
        float vx = s_atof(&p);
        float vy = s_atof(&p);
        float wz = s_atof(&p);
        /* G4: full takeover - cancel route/dock/ALIGN so nothing can steal
           the chassis back on the next 5ms tick. A zero command is a HARD
           stop (Chassis_Hold now clears the ramp state), not a 65ms ramp. */
        Nav_ManualOverride();
        if (fabsf(vx) < 1e-6f && fabsf(vy) < 1e-6f && fabsf(wz) < 1e-6f)
            Chassis_Hold();
        else
            Chassis_SetBodyVel(vx, vy, wz);
        printf("# set vel %.3f %.3f %.3f\r\n", vx, vy, wz);
        break;
    }

    case 'x':
        Nav_Stop();
        Chassis_SingleExit();
        printf("# stop\r\n");
        break;

    case 's':
    {
        int i = s_atoi(&p);
        float r = s_atof(&p);
        Chassis_Single((uint8_t)i, r);
        printf("# single %d = %.3f rad/s\r\n", i, r);
        break;
    }

    case 'e':
        Chassis_SingleExit();
        printf("# single exit\r\n");
        break;

    case 'd':
    {
        int i = s_atoi(&p);
        int sgn = s_atoi(&p);
        Chassis_SetDir((uint8_t)i, (float)sgn);
        printf("# dir %d = %d\r\n", i, sgn);
        break;
    }

    case 'g':
    {
        int r = s_atoi(&p);
        int c = s_atoi(&p);
        if (Nav_RouteBusy())
        {
            Nav_RouteStart(0);      /* 2026-12-01: 先停掉正在跑的航线, 免得两套路点互相顶 */
            printf("# (route stopped by plan cmd)\r\n");
        }
        if (Nav_PlanToCell((uint8_t)r, (uint8_t)c))
            printf("# plan ok  wp=%d  state=%d\r\n", g_nav_wp_total, g_nav_state);
        else
            printf("# plan FAILED\r\n");
        break;
    }

    case 'p':
    {
        float x = s_atof(&p);
        float y = s_atof(&p);
        {
            float dx = x - g_pose.x, dy = y - g_pose.y;
            if (dx * dx + dy * dy < 900.0f)
                printf("# p: target is already under the car (use <<q>> to set the pose)\r\n");
        }
        if (Nav_RouteBusy())
        {
            Nav_RouteStart(0);      /* 2026-12-01: 先停掉正在跑的航线, 免得两套路点互相顶 */
            printf("# (route stopped by plan cmd)\r\n");
        }
        if (Nav_PlanToMm(x, y))
            printf("# plan to (%.0f, %.0f) ok  wp=%d  state=%d\r\n", x, y, g_nav_wp_total, g_nav_state);
        else
            printf("# plan FAILED\r\n");
        break;
    }

    case 'z':
    {
        int k = s_atoi(&p);
        int i = s_atoi(&p);
        uint8_t r = 0, c = 0;
        if (Nav_DockCell((uint8_t)k, (uint8_t)i, &r, &c))
            printf("# dock cell (%d,%d)\r\n", r, c);
        if (Nav_PlanToZone((uint8_t)k, (uint8_t)i))
            printf("# plan ok  wp=%d  state=%d\r\n", g_nav_wp_total, g_nav_state);
        else
            printf("# plan FAILED\r\n");
        break;
    }

    case 'r':
    {
        int r = s_atoi(&p);
        int c = s_atoi(&p);
        /* 可选第三个参数: 车的真实车头角(度), 不填则默认朝上(90) */
        while (*p == ' ' || *p == ',') p++;
        if (*p == '-' || (*p >= '0' && *p <= '9'))
        {
            float yd = s_atof(&p);
            Nav_ResetPoseTo((uint8_t)r, (uint8_t)c, yd);
            printf("# pose reset to (%d,%d)  yaw=%.0f deg\r\n", r, c, yd);
        }
        else
        {
            Nav_ResetPose((uint8_t)r, (uint8_t)c);
            printf("# pose reset to (%d,%d)\r\n", r, c);
        }
        break;
    }

    case 'o':
        Nav_PrintInfo();
        printf("# clear=%d cells  odom_scale=%.4f\r\n", g_map_clear_cells, g_odom_scale);
        break;

    case 'i':
        Attitude_PrintDiag();
        break;

    case 'k':
    {
        float a = s_atof(&p);
        float b = s_atof(&p);
        Nav_SetGains(a, b, 0.0f, -1.0f);
        printf("# pos kp=%.2f kd=%.2f\r\n", a, b);
        break;
    }

    case 'h':
    {
        float a = s_atof(&p);
        float b = s_atof(&p);
        Nav_SetGains(0.0f, -1.0f, a, b);
        printf("# yaw kp=%.2f kd=%.2f\r\n", a, b);
        break;
    }

    case 'm':
    {
        float a, b, c, d;
        Nav_GetGains(&a, &b, &c, &d);
        printf("# pos kp=%.2f kd=%.2f   yaw kp=%.2f kd=%.2f\r\n", a, b, c, d);
        break;
    }

    case 'c':
    {
        float sc = s_atof(&p);
        if (sc > 0.2f && sc < 5.0f) g_odom_scale = sc;
        printf("# odom scale = %.4f\r\n", g_odom_scale);
        break;
    }

    case 'w':
    {
        int on = s_atoi(&p);
        Nav_SetManualWd((uint8_t)(on != 0));
        printf("# manual watchdog %d\r\n", on != 0);
        break;
    }

    case 'f':
    {
        float d = s_atof(&p);
        Nav_SetDockYaw(d);
        printf("# dock yaw %.0f deg %s\r\n", d, (d < -360.0f || d > 360.0f) ? "off" : "on");
        break;
    }

    case 'T':
    {
        float wz = s_atof(&p);
        if (wz > 0.0f) Nav_SetTurnWz(wz);
        printf("# turn wz = %.2f rad/s\r\n", Nav_GetTurnWz());
        break;
    }

    case 'D':
    {
        float a1 = s_atof(&p), a2 = a1;
        while (*p == ' ' || *p == ',') p++;
        if (*p == '-' || (*p >= '0' && *p <= '9')) a2 = s_atof(&p);
        Nav_SetADec(a2);
        Chassis_SetAccV(a1);
        printf("# acc = %.2f  dec = %.2f m/s2\r\n", Chassis_GetAccV(), Nav_GetADec());
        break;
    }

    case 'S':
    {
        int ms = s_atoi(&p);
        Nav_SetSettleMs((uint16_t)ms);
        printf("# settle = %u ms\r\n", (unsigned)Nav_GetSettleMs());
        break;
    }

    case 'X':
    {
        float g = s_atof(&p);
        float k = s_atof(&p);
        float w = s_atof(&p);
        float cr = s_atof(&p);
        float gg, kk, ww;
        if (g <= 0.0f)
        {
            /* 0 = 关掉横向回正、越过门限与偏航降速, 完全等价旧行为 */
            Nav_SetCross(1.0e9f, 0.0f, 1.0e9f);
        }
        else
        {
            if (k <= 0.0f) k = 0.60f;
            if (w <= 0.0f) w = 100.0f;
            Nav_SetCross(g, k, w);
        }
        if (cr > 0.0f) Nav_SetCarrot(cr);
        Nav_GetCross(&gg, &kk, &ww);
        printf("# cross gate=%.0fmm k=%.2f warn=%.0fmm %s  carrot=%.0fmm\r\n",
               gg, kk, ww, (gg > 1.0e8f) ? "(OFF)" : "(ON)", Nav_GetCarrot());
        break;
    }


    case 'I':
    {
        Attitude_ForceRecover();
        printf("# IMU force recover: dead cleared, restart cmd #%lu sent\r\n",
               (unsigned long)g_imu_restart_cnt);
        printf("# 若 FDCAN3 确实断帧, 0.5s 后会重新判 DEAD\r\n");
        break;
    }

    case 'G':
    {
        float sc = s_atof(&p);
        if (sc > 0.85f && sc < 1.15f) g_gyro_scale = sc;
        printf("# gyro scale = %.4f\r\n", g_gyro_scale);
        break;
    }

    case 'A':
    {
        float deg = s_atof(&p);
        Nav_RotateBy(deg);
        printf("# rotate by %.0f deg (now %.1f)\r\n", deg, g_pose.yaw * 57.29578f);
        break;
    }

    case 'a':
    {
        float deg = s_atof(&p);
        Nav_RotateTo(deg);
        printf("# rotate to %.0f deg\r\n", deg);
        break;
    }

    case 'q':
    {
        float x = s_atof(&p);
        float y = s_atof(&p);
        float yd = 90.0f;
        while (*p == ' ' || *p == ',') p++;
        if (*p == '-' || (*p >= '0' && *p <= '9')) yd = s_atof(&p);
        Nav_SetPoseMm(x, y, yd);
        printf("# pose = (%.0f,%.0f)  yaw=%.0f deg\r\n", x, y, yd);
        break;
    }

    case 'y':
    {
        int m = s_atoi(&p);
        if (m >= 0 && m <= 3) g_yaw_mode = (uint8_t)m;
        printf("# yaw mode %d  %s\r\n", g_yaw_mode,
               g_yaw_mode == 0 ? "锁车头永不转" :
               (g_yaw_mode == 1 ? "只在大角度转(90度用横移)" :
               (g_yaw_mode == 3 ? "纯追踪圆弧过渡(不停车)" : "车头跟随段方向")));
        break;
    }

    case 'R':
    {
        char *q = p;
        while (*q == ' ') q++;
        /* <<R StopN>> : 不启动车, 只执行第 N 号任务点(远程调试/抱车测试) */
        if ((q[0] == 'S' || q[0] == 's') && (q[1] == 't' || q[1] == 'T') &&
            (q[2] == 'o' || q[2] == 'O') && (q[3] == 'p' || q[3] == 'P'))
        {
            char *r = q + 4;
            int  sn = s_atoi(&r);
            Task_RunStation((uint8_t)(sn > 0 ? sn : 0));
            break;
        }
        {
            int on = s_atoi(&p);
            /* 2026-12-04: 重新跑图先清站点访问计数, 否则第二圈起点就被当成 9 号站 */
            if (on > 0) Task_ResetStations();
            Nav_RouteStart((uint8_t)(on > 0 ? on : 0));
            /* 发车后机械臂切到行驶避让位 A=4000 */
            if (on > 0 && Nav_RouteBusy()) Task_TravelAsync();   /* 1/2 选路线, 0 停 */
        }
        break;
    }

    case 'J':
    {
        char *q = p;
        while (*q == ' ' || *q == ',') q++;
        if (*q == 0) printf("# all-stop = %d  (<<J 0/1>>)\r\n", Nav_GetAllStop());
        else         Nav_SetAllStop((uint8_t)(s_atoi(&p) != 0));
        break;
    }

    case 'Q':
    {
        char *q = p;
        while (*q == ' ' || *q == ',') q++;
        if (*q == 0)
            printf("# route offset = (%+.0f, %+.0f) mm  (<<Q dx dy>>)\r\n",
                   Nav_GetRouteOffsetX(), Nav_GetRouteOffsetY());
        else
        {
            float dx = s_atof(&p);
            float dy = s_atof(&p);
            Nav_SetRouteOffset(dx, dy);
        }
        break;
    }

    case 'B':
    {
        char *q = p;
        while (*q == ' ' || *q == ',') q++;
        if (*q == 0) printf("# backoff = %.0f mm  (<<B mm>>)\r\n", Nav_GetBackoff());
        else         Nav_SetBackoff(s_atof(&p));
        break;
    }

    case 'F':
    {
        char *q = p;
        while (*q == ' ' || *q == ',') q++;
        if (*q == 0) printf("# no-strafe = %d  (<<F 0/1>>)\r\n", Nav_GetNoStrafe());
        else         Nav_SetNoStrafe((uint8_t)(s_atoi(&p) != 0));
        break;
    }

    case 'V':
    {
        char *q = p;
        while (*q == ' ' || *q == ',') q++;
        if (*q == 0) printf("# vmax = %.2f m/s  (<<V x>>)\r\n", Nav_GetVmax());
        else         Nav_SetVmax(s_atof(&p));
        break;
    }

    case 'K':
    {
        char *q = p;
        while (*q == ' ' || *q == ',') q++;
        if (*q == 0) printf("# yaw trim = %+.3f deg/s  (<<K x>>)\r\n", Nav_GetYawTrim());
        else         Nav_SetYawTrim(s_atof(&p));
        break;
    }

    case 'O':
    {
        int i, j, on = 1;
        char *q = p;

        while (*q == ' ' || *q == ',') q++;
        if (*q == 0)                       /* <<O>>   只看当前 5x5 封锁表 */
        {
            Nav_PrintObstacles();
            break;
        }
        if (*q == 'c' || *q == 'C')        /* <<O c>>  全部解除 */
        {
            Nav_ClearObstacles();
            break;
        }
        i = s_atoi(&p);
        j = s_atoi(&p);
        {
            char *q2 = p;
            while (*q2 == ' ' || *q2 == ',') q2++;
            if (*q2 == '-' || (*q2 >= '0' && *q2 <= '9')) on = (s_atoi(&p) != 0);
        }
        if (!Nav_SetObstacle((uint8_t)i, (uint8_t)j, (uint8_t)(on ? 1 : 0)))
            printf("# O: i,j must be 0..4  (i=0 bottom..4 top, j=0 left..4 right)\r\n");
        break;
    }

    case 't':
        s_telem = (uint8_t)(s_atoi(&p) != 0);
        printf("# telem %d\r\n", s_telem);
        break;

    /* 2026-12-03: 任务码(4 组 x 3 位), 例 <<W 542+321+425+213>> */
    case 'W':
    {
        while (*p == ' ') p++;
        if (*p == 0) printf("# mission code = %s   用法: <<W 542+321+425+213>>\r\n",
                           Task_GetMissionCode());
        else         Task_SetMissionCode(p);
        break;
    }

    case 'M':
    {
        int sub = 0, v1, v2;
        uint8_t nv;
        float deg = 0.0f;
        float vspd = 0.0f;

        while (*p == ' ') p++;

        /* 数字形式: <<M 15 1>> = 直接以 sub=15 下发(调试用, 绕过字母映射) */
        if (*p >= '0' && *p <= '9')
        {
            sub = (int)s_atoi(&p);
            v1  = (int)s_atoi(&p);
            v2  = (int)s_atoi(&p);
            nv  = (sub == 1 || sub == 2 || sub == 3) ? 3u : 2u;
            Link_SendM(sub, v1, v2, nv);
            s_arm_print = 1;
            printf("# M %d (%d,%d) -> F103  [raw]\r\n", sub, v1, v2);
            break;
        }

        switch (*p)
        {
        case 'A': case 'a': sub = 1; p++; break;   /* A 轴位置 */
        case 'B': case 'b': sub = 2; p++; break;   /* B 轴位置 */
        case 'Y': case 'y': sub = 3; p++; break;   /* 4340 yaw 角度 */
        case 'T': case 't': sub = 4; p++; break;   /* A 轴跟随开关 */
        case 'H': case 'h': sub = 5; p++; break;   /* yaw 回视觉 */
        case 'G': case 'g': sub = 6; p++; break;   /* 夹爪 */
        case 'L': case 'l': sub = 7; p++; break;   /* 补光 */
        case 'Q': case 'q': sub = 9; p++; break;   /* 查询 */
        case 'P': case 'p': sub = 8; p++; break;   /* 启动自动放料 */
        case 'U': case 'u': sub = 11; p++; break;  /* 启动自动卸料 */
        case 'C': case 'c': sub = 12; p++; break;  /* 启动任务码夹取 */
        case 'V': case 'v': sub = 13; p++; break;  /* 视觉跟随测试 */
        case 'E': case 'e': sub = 14; p++; break;  /* 强制重新使能 4340 */
        case 'S': case 's': sub = 10; p++; break;  /* 中止自动流程 */
        default: break;
        }
        if (sub == 0)
        {
            printf("# 用法: <<M A|B|Y|T|H|G|L|Q [v1] [v2]>>\r\n");
            break;
        }
        if (sub == 3)
        {
            /* yaw 用角度（度）输入，可带小数；协议层仍是 mrad */
            deg = s_atof(&p);
            v1  = (int)(deg * 17.4532925f + (deg >= 0.0f ? 0.5f : -0.5f));

            /* 可选第 2 参数: 角速度(度/秒)；缺省或 0 = 用 F103 默认 6 rad/s */
            vspd = s_atof(&p);
            if (vspd < 0.0f) vspd = -vspd;
            v2 = (int)(vspd * 17.4532925f + 0.5f);
            if (v2 > 6000) v2 = 6000;            /* 与 LINK_VEL_LIM 一致 (6 rad/s) */

            if (deg < -130.0f || deg > 130.0f)
            {
                printf("# 注意: %.1f deg 超出 -130~130, 会被 F103 钳位\r\n", deg);
            }
            if (vspd > 343.0f)
            {
                printf("# 注意: %.0f deg/s 超上限, 已按 343 deg/s 下发\r\n", vspd);
            }
        }
        else
        {
            v1 = s_atoi(&p);
            v2 = s_atoi(&p);
        }

        nv = (sub == 1 || sub == 2 || sub == 3) ? 3u :
             ((sub == 4 || sub == 6 || sub == 7 || sub == 13) ? 2u : 1u);
        Link_SendM(sub, v1, v2, nv);
        s_arm_print = 1;   /* 这条命令的状态要打印 */

        if (sub == 3)
        {
            if (v2 > 0)
                printf("# yaw = %.1f deg @ %.0f deg/s -> F103\r\n", deg, vspd);
            else
                printf("# yaw = %.1f deg @ 默认速度 -> F103\r\n", deg);
        }
        else
            printf("# M %d (%d,%d) -> F103\r\n", sub, v1, v2);
        break;
    }

    default:
        printf("# unknown cmd '%c', try '?'\r\n", cmd);
        break;
    }
}

static void s_handle(char *ln)
{
    /* 包头 << */
    if (ln[0] == '<' && ln[1] == '<')
    {
        char *body = ln + 2;
        char *end  = strstr(body, ">>");
        if (end == NULL)
        {
            printf("# 缺包尾 >>\r\n");
            return;
        }
        *end = 0;
        s_exec(body, 1);
        return;
    }
    /* 裸命令: 只允许只读/急停 */
    s_exec(ln, 0);
}

void Debug_Init(void)
{
    s_len = 0;
    s_telem = 0;
}

void Debug_Task(void)
{
    char ch;

    while (UART1_RX_Rd != UART1_RX_idx)
    {
        ch = (char)UART1_RX_Fifo[UART1_RX_Rd];
        UART1_RX_Rd++;
        if (UART1_RX_Rd >= 128) UART1_RX_Rd = 0;

        if (ch == '\r' || ch == '\n')
        {
            if (s_len > 0)
            {
                s_line[s_len] = 0;
                s_handle(s_line);
                s_len = 0;
            }
        }
        else if (s_len < (uint8_t)(sizeof(s_line) - 1))
        {
            s_line[s_len++] = ch;
        }
    }

    /* M 命令没回执: 说明 F103 没收到(链路)或固件不支持该子命令 */
    if (Link_TakeMiss())
    {
        printf("# 警告: F103 未回执(M 命令发出 800ms 无 S 帧) —— 检查 F103 固件版本或 UART7 链路\r\n");
    }

    /* 机械臂状态回显: Link 层暂存, 这里取出打印(yaw 折成度) */
    {
        int32_t st[16];
        if (s_arm_print && Link_GetArmStat(st, 16))
        {
            s_arm_print = 0;
            printf("# ARM apos=%ld bpos=%ld yaw=%.1f yact=%.1f trun=%ld yman=%ld step=%ld dx=%ld dy=%ld k=%ld lost=%ld\r\n",
                   (long)st[0], (long)st[1],
                   (double)st[2] * 0.05729578,
                   (double)st[3] * 0.05729578,
                   (long)st[4], (long)st[5], (long)st[6],
                   (long)st[7], (long)st[8], (long)st[9], (long)st[10]);
        }
    }

    if (s_telem && (Tick - s_last) >= 100)
    {
        int r, c;
        s_last = Tick;
        r = (MAP_N - 1) - (int)(g_pose.y / MAP_CELL_MM);
        c = (int)(g_pose.x / MAP_CELL_MM);
        if (r < 0) r = 0;  if (r > MAP_N - 1) r = MAP_N - 1;
        if (c < 0) c = 0;  if (c > MAP_N - 1) c = MAP_N - 1;
        /* 列: 1Tick 2row 3col 4x 5y 6pose_yaw 7vx 8vy 9wz 10state 11wp
               12imu_yaw 13imu_rate 14euler_yaw 15yaw_target
           12=IMU 积分角(相对上电, 度)  13=IMU 角速度(rad/s)
           14=IMU 内部欧拉 yaw(度)     15=本段目标航向(度) */
        printf("$%lu,%d,%d,%.1f,%.1f,%.2f,%.3f,%.3f,%.3f,%d,%d,%.2f,%.4f,%.2f,%.2f\r\n",
               (unsigned long)Tick, r, c, g_pose.x, g_pose.y,
               g_pose.yaw * 57.29578f,
               g_chassis.fb_vx, g_chassis.fb_vy, g_chassis.fb_wz,
               g_nav_state, g_nav_wp_index,
               g_att.yaw * 57.29578f,              /* 12 IMU 积分 yaw */
               g_att.yaw_rate,                     /* 13 IMU 角速度 */
               g_att.euler[1],                     /* 14 IMU 欧拉 yaw */
               Nav_GetYawTarget() * 57.29578f);    /* 15 目标航向 */
    }
}
