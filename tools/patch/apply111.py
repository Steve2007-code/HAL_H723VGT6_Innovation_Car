# -*- coding: utf-8 -*-
"""apply111: 2026-12-04 全图任务流畅性 + 停车精度 + 视觉对准判据

H723 侧
  Nav.c
    1) 到任务站的瞬间在中断里冻结导航(s_pause=1)。以前要等主循环走到 Task_Poll
       才停, 中间 150ms + 40mm 提前量, 0.75m/s 下往前飘 110mm —— 停车点不准的主因。
    2) 任务站用新的 NAV_TASK_MM(12mm) 判到达, 拐点仍 40mm, 末点 5mm。
    3) 驻车/重新规划/放行时清 S 曲线速度状态, 放行不再从 0 突跳到 0.75m/s。
    4) 站内原地对准转不动时不再判整圈 FAIL(以前 why=2 直接终结全图任务),
       改为放弃这次对准回 RUN, 由任务层兜底继续做动作。
    5) 主循环没人调 Nav_TaskEventTick() —— 一旦到站事件被挂起(s_dock_on)就永久卡死。
       现在挂在 Nav_RoutePoll 里, 每圈都调。
    6) 清掉 s_commit 时残留的到站事件; 新航线重算 s_task_no。
    7) 新增 Nav_RouteLeft() / Nav_AlignCancel()。
  Nav.h   NAV_TASK_MM + 两个新接口
  Task.c
    1) 任务做完不再无条件重新 A* 规划: 航线还有下一段就直接沿已装好的航线续跑
       (重规划会丢掉人画的圆角/带过拐点 -> 每站多停多转, 整圈慢一大截)。
    2) 阶段1 不再自己往底盘塞 wz(和导航中断抢控制), 改成"看状态 + 重新下一次对准",
       6s 硬超时兜底, 不再阻塞。
    3) 车头本来就对准时跳过原地转, 省 1~2s/站。
    4) 站点访问计数改成可复位(<<R 1>> 时清零), 否则第二圈起点就被当成 9 号站。
    5) Task_RunStation 用 Nav_ResumeAfterTask() 收尾(先喂心跳再清 busy, 防 why=8)。
  Debug.c  <<R 1/2/3>> 时 Task_ResetStations()

F103 侧
  auto_pickup.c  连续 5 帧 -> 3 帧; 等对准超时 12s -> 6s
  auto_ring.c    170ms 计时判据 -> 连续 3 帧 |dx|,|dy|<=2px(和 auto_pickup 统一)
  track.c        死区改用【原始】dy 判(低通滞后会让轴在 2px 外蹭不停);
                 新增"短距离压缩": 小误差时输出再压一次, 保底速度 600pps 线性降到 120pps
  track_config.h TRACK_DEAD_PX 3->2(必须 <= 对准判据 2px), 新增压缩区参数
  link_config.h  YAW_ANGLE_DEAD 3->2, YAW_SLOW_PX 100->160(软着陆压缩更狠)
  yaw_track.c    最小步长 4mrad -> 2mrad
  Arm.h          ARM_CAM_DZ_PX 12 -> 2px
  Task.h         CAM_STABLE_MS 170 -> 100ms(约 3 帧)
"""
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
SRC = os.path.join(ROOT, 'HAL_H723VGT6_Innovation_Car', 'MDK-ARM', 'USER', 'src')
INC = os.path.join(ROOT, 'HAL_H723VGT6_Innovation_Car', 'MDK-ARM', 'USER', 'inc')
F103 = os.path.join(ROOT, 'CMSIS _F103C8T6_Cartesian_Robot')
SIM = os.path.join(ROOT, 'tools', 'sim')
BAK = os.path.join(ROOT, 'tools', 'patch', 'orig111')

MARK = '2026-12-04'          # 幂等标记


def load(p):
    with open(p, 'rb') as f:
        raw = f.read()
    crlf = b'\r\n' in raw
    return raw.replace(b'\r\n', b'\n').decode('gbk'), crlf, raw


def save(p, t, crlf, raw):
    out = t.replace('\n', '\r\n') if crlf else t
    data = out.encode('gbk')
    if data == raw:
        print('   (unchanged) %s' % os.path.basename(p))
        return
    os.makedirs(BAK, exist_ok=True)
    with open(os.path.join(BAK, os.path.basename(p)), 'wb') as f:
        f.write(raw)
    with open(p, 'wb') as f:
        f.write(data)
    print('   written %s' % os.path.basename(p))


def rep(t, a, b, tag):
    n = t.count(a)
    if n != 1:
        raise SystemExit('ANCHOR %s: found %d, expected 1\n%r' % (tag, n, a[:120]))
    return t.replace(a, b, 1)


def splice(t, start, end, new, tag):
    i = t.find(start)
    if i < 0:
        raise SystemExit('SPLICE %s: start missing\n%r' % (tag, start[:120]))
    j = t.find(end, i)
    if j < 0:
        raise SystemExit('SPLICE %s: end missing\n%r' % (tag, end[:80]))
    return t[:i] + new + t[j:]


# =====================================================================
#  Nav.h
# =====================================================================
p = os.path.join(INC, 'Nav.h')
t, crlf, raw = load(p)
if MARK + ': task-mm' not in t:
    t = rep(t,
            '#define NAV_FINAL_MM      5.0f      /* 终点到达判据 (8->5, 实测原来总差 7.5mm) */\n',
            '#define NAV_FINAL_MM      5.0f      /* 终点到达判据 (8->5, 实测原来总差 7.5mm) */\n'
            '/* 2026-12-04: task-mm —— 任务站(到站要停车做机械臂/视觉动作)的到达判据。\n'
            '   40mm 对"要拍照/对圆"的站太宽(停早了偏 4cm, 相机视野边缘畸变大);\n'
            '   12mm 兼顾精度和"不用蠕行太久"。普通拐点仍用 NAV_ARRIVE_MM。 */\n'
            '#define NAV_TASK_MM      12.0f\n',
            'navh.taskmm')
    t = rep(t,
            'void    Nav_ResumeAfterTask(void);   /* 任务做完后恢复路线 */\n',
            'void    Nav_ResumeAfterTask(void);   /* 任务做完后恢复路线 */\n'
            '/* 2026-12-04: 航线里还有没跑完的航点吗(1=有)。任务做完优先沿已装好的航线\n'
            '   续跑, 不再每站重新 A* —— 重规划会丢掉人画的圆角/带过拐点, 整圈慢一大截。 */\n'
            'uint8_t Nav_RouteLeft(void);\n'
            '/* 2026-12-04: 放弃"到点朝向"的原地对准(站内转不动/任务层等不及)。\n'
            '   不破坏航线: 有航线就回 NAV_RUN 继续推进, 否则停车。 */\n'
            'void    Nav_AlignCancel(void);\n',
            'navh.routeleft')
    save(p, t, crlf, raw)

# =====================================================================
#  Nav.c
# =====================================================================
p = os.path.join(SRC, 'Nav.c')
t, crlf, raw = load(p)

# (1) 任务站到达判据
if MARK + ': arrive-tol' not in t:
    t = rep(t,
            'static uint8_t s_dest_stop(void)\n'
            '{\n'
            '    if (!rt_line) return 1;\n'
            '    if (s_wpi >= s_wpn) return 0;\n'
            '    return s_wtask[s_wpi] ? 1 : 0;\n'
            '}\n',
            'static uint8_t s_dest_stop(void)\n'
            '{\n'
            '    if (!rt_line) return 1;\n'
            '    if (s_wpi >= s_wpn) return 0;\n'
            '    return s_wtask[s_wpi] ? 1 : 0;\n'
            '}\n'
            '\n'
            '/* 2026-12-04: arrive-tol 到点判据。\n'
            '   分三档: 末点最严(5mm) / 任务站 12mm(要停车做动作, 停准一点) /\n'
            '   普通拐点 40mm(太小会以 0.19m/s 冲过头, 反而更不准)。 */\n'
            'static float s_arrive_tol(void)\n'
            '{\n'
            '    if (s_wpi + 1u >= s_wpn) return NAV_FINAL_MM;\n'
            '    if (s_wtask[s_wpi])      return NAV_TASK_MM;\n'
            '    return NAV_ARRIVE_MM;\n'
            '}\n',
            'nav.arrivetol')
    t = rep(t,
            '    /* ---- 到点/越过判据 ---- */\n'
            '    if (d < ((s_wpi + 1 >= s_wpn) ? NAV_FINAL_MM : NAV_ARRIVE_MM))\n',
            '    /* ---- 到点/越过判据 ---- */\n'
            '    if (d < s_arrive_tol())\n',
            'nav.arriveuse')

# (2) 任务站一到就冻结导航
if MARK + ': pause-at-task' not in t:
    t = rep(t,
            '    s_done_task = (s_wpi < s_wpn && s_wtask[s_wpi]) ? 1u : 0u;\n'
            '    if (s_done_task && s_task_no < 255u) s_task_no++;\n',
            '    s_done_task = (s_wpi < s_wpn && s_wtask[s_wpi]) ? 1u : 0u;\n'
            '    /* 2026-12-04: pause-at-task —— 到任务站立刻在中断里把导航冻住。\n'
            '       以前要等主循环转到 Task_Poll 才 Hold, 中间还有 HAL_Delay(150),\n'
            '       0.75m/s 下就是 110mm 的"往前飘"(实测停车点总是过站)。 */\n'
            '    if (s_done_task) s_pause = 1;\n'
            '    if (s_done_task && s_task_no < 255u) s_task_no++;\n',
            'nav.pausetask')

# (3) 驻车时清 S 曲线状态
if MARK + ': pause-sc' not in t:
    t = rep(t,
            '    if (s_pause && g_nav_state == NAV_RUN)\n'
            '    {\n'
            '        Chassis_Hold();\n'
            '        return;\n'
            '    }   /* <<J 1>>: 所有拐点都停车转正 */\n',
            '    if (s_pause && g_nav_state == NAV_RUN)\n'
            '    {\n'
            '        /* 2026-12-04: pause-sc —— 驻车期间把 S 曲线状态清零,\n'
            '           放行时不会一下跳到上次的 0.75m/s(轮子空转/打滑, 里程计还看不见) */\n'
            '        s_v_cmd = 0.0f;\n'
            '        Chassis_Hold();\n'
            '        return;\n'
            '    }   /* <<J 1>>: 所有拐点都停车转正 */\n',
            'nav.pausesc')

# (4) s_commit: 清残留事件 + 清 S 曲线
if MARK + ': commit-clean' not in t:
    t = rep(t,
            '    s_wpi = 0;\n'
            '    g_nav_wp_total = s_tn;\n'
            '    g_nav_wp_index = 0;\n',
            '    s_wpi = 0;\n'
            '    g_nav_wp_total = s_tn;\n'
            '    g_nav_wp_index = 0;\n'
            '    /* 2026-12-04: commit-clean —— 新航线/新规划, 丢掉上一次没消费掉的到站事件,\n'
            '       否则 <<R 1>> 之后第一次轮询就会把旧事件当成"刚到站"直接跑机械臂 */\n'
            '    s_task_evt = 0;\n'
            '    s_evt_wait = 0;\n'
            '    s_task_no  = 0;\n'
            '    s_v_cmd    = 0.0f;\n',
            'nav.commitclean')

# (5) Nav_HoldPause: 冻结时清 S 曲线
if MARK + ': holdpause-sc' not in t:
    t = rep(t,
            'void Nav_HoldPause(uint8_t on) { s_pause = on ? 1u : 0u; }\n',
            'void Nav_HoldPause(uint8_t on)\n'
            '{\n'
            '    s_pause = on ? 1u : 0u;\n'
            '    /* 2026-12-04: holdpause-sc —— 冻结时把 S 曲线清零, 放行不突跳 */\n'
            '    if (on) s_v_cmd = 0.0f;\n'
            '}\n',
            'nav.holdpause')

# (6) Nav_RoutePoll 里补调 Nav_TaskEventTick
if MARK + ': tasktick-call' not in t:
    t = rep(t,
            '    g_nav_main_beat = Tick;   /* 2026-12-01: 主循环活着的心跳 */\n',
            '    g_nav_main_beat = Tick;   /* 2026-12-01: 主循环活着的心跳 */\n'
            '    /* 2026-12-04: tasktick-call —— 以前主循环里根本没人调这个函数,\n'
            '       一旦到站事件因为"到点朝向还没转完"被挂起(s_evt_wait), 就永久卡死。 */\n'
            '    Nav_TaskEventTick();\n',
            'nav.tasktickcall')

# (7) 站内对准超时不再判整圈失败
if MARK + ': align-fail' not in t:
    t = rep(t,
            '            if ((uint32_t)(Tick - s_turn_prog_ms) > NAV_TURN_STUCK_MS ||\n'
            '                (uint32_t)(Tick - s_turn_ms)      > NAV_TURN_HARD_MS)\n'
            '            {\n'
            '                s_turn_ms = 0;\n'
            '                Chassis_Hold();\n'
            '                g_nav_fail_why = 2;\n'
            '                g_nav_state = NAV_FAIL;\n'
            '                return;\n'
            '            }\n',
            '            if ((uint32_t)(Tick - s_turn_prog_ms) > NAV_TURN_STUCK_MS ||\n'
            '                (uint32_t)(Tick - s_turn_ms)      > NAV_TURN_HARD_MS)\n'
            '            {\n'
            '                /* 2026-12-04: align-fail —— 站内原地对准转不动(麦轮打滑/\n'
            '                   压到东西)时, 不要判整圈 FAIL: 那会直接把全图任务终结。\n'
            '                   放弃这次对准回 RUN, 由 Task_Poll 的 6s 兜底继续做动作。 */\n'
            '                if (s_mid_align)\n'
            '                {\n'
            '                    Nav_AlignCancel();\n'
            '                }\n'
            '                else\n'
            '                {\n'
            '                    s_turn_ms = 0;\n'
            '                    s_dock_on = 0;      /* 失败也要清, 否则到站事件永远发不出去 */\n'
            '                    Chassis_Hold();\n'
            '                    g_nav_fail_why = 2;\n'
            '                    g_nav_state = NAV_FAIL;\n'
            '                }\n'
            '                return;\n'
            '            }\n',
            'nav.alignfail')

# (8) Nav_AlignCancel 定义(放在 Nav_RotateTo 之后)
if MARK + ': aligncancel' not in t:
    t = rep(t,
            'void Nav_Stop(void)\n'
            '{\n'
            '    g_nav_state = NAV_IDLE;\n',
            '/* 2026-12-04: aligncancel —— 放弃"到点朝向"的原地对准。\n'
            '   不破坏航线: 有航线就回 NAV_RUN(由 s_pause 决定要不要立刻走), 否则停车。 */\n'
            'void Nav_AlignCancel(void)\n'
            '{\n'
            '    s_dock_on   = 0;\n'
            '    s_mid_align = 0;\n'
            '    s_turn_ms   = 0;\n'
            '    Chassis_Hold();\n'
            '    if (g_nav_state == NAV_ALIGN)\n'
            '        g_nav_state = s_route_on ? NAV_RUN : NAV_DONE;\n'
            '}\n'
            '\n'
            'void Nav_Stop(void)\n'
            '{\n'
            '    g_nav_state = NAV_IDLE;\n',
            'nav.aligncancel')

# (9) Nav_ResumeAfterTask: 有下一段就续跑, 没有就收摊
if MARK + ': resume-tail' not in t:
    t = rep(t,
            '    s_seg_x0 = g_pose.x;\n'
            '    s_seg_y0 = g_pose.y;\n'
            '    s_leg_begin();\n'
            '\n'
            '    if (s_route_on && g_nav_state != NAV_FAIL) g_nav_state = NAV_RUN;\n'
            '}\n',
            '    s_seg_x0 = g_pose.x;\n'
            '    s_seg_y0 = g_pose.y;\n'
            '    s_leg_begin();\n'
            '    s_v_cmd    = 0.0f;      /* 2026-12-04: 放行从 0 起步 */\n'
            '    s_evt_wait = 0;         /* 丢掉过期的挂起事件 */\n'
            '\n'
            '    if (s_route_on && g_nav_state != NAV_FAIL)\n'
            '    {\n'
            '        if (s_wpi < s_wpn)\n'
            '        {\n'
            '            g_nav_state = NAV_RUN;   /* 航线还有下一段: 直接续跑(不重规划) */\n'
            '        }\n'
            '        else\n'
            '        {\n'
            '            /* 2026-12-04: resume-tail —— 已经到航线末尾, 没有下一段。\n'
            '               以前会留一个 NAV_RUN + s_wpn=0 的空转态, 看着像卡死。 */\n'
            '            s_wpn      = 0;\n'
            '            s_route_on = 0;\n'
            '            s_route_mode_restore();\n'
            '            g_nav_state = NAV_IDLE;\n'
            '        }\n'
            '    }\n'
            '}\n',
            'nav.resumetail')

# (10) Nav_RouteLeft
if MARK + ': routeleft' not in t:
    t = rep(t,
            'uint8_t Nav_RouteBusy(void)  { return s_route_on; }\n',
            '/* 2026-12-04: routeleft —— 航线里还有没跑完的航点吗 */\n'
            'uint8_t Nav_RouteLeft(void)\n'
            '{\n'
            '    return (s_route_on && s_wpn > 0u && s_wpi < s_wpn) ? 1u : 0u;\n'
            '}\n'
            '\n'
            'uint8_t Nav_RouteBusy(void)  { return s_route_on; }\n',
            'nav.routeleft')

save(p, t, crlf, raw)

# =====================================================================
#  Task.c
# =====================================================================
p = os.path.join(SRC, 'Task.c')
t, crlf, raw = load(p)

# (1) s_visit 提到文件级 + 复位函数
if MARK + ': visit-scope' not in t:
    t = rep(t,
            '/* 按坐标把到站映射成任务点编号(1..9), 不怕 A* 插点/合并\n'
            '   同一坐标会去两次, 用访问计数区分: 第1次/第2次 */\n'
            'static uint8_t s_station_no(float x, float y)\n'
            '{\n',
            '/* 2026-12-04: visit-scope —— 访问计数提到文件级, 才能被 <<R 1>> 复位。\n'
            '   以前是 s_station_no() 里的 static: 跑第二圈时起点坐标的计数已经是 1,\n'
            '   于是 <<R 1>> 后到起点就被判成 9 号站(收臂站), 整圈直接"全部完成"不动。 */\n'
            'static uint8_t s_visit[5];\n'
            '\n'
            '/* 按坐标把到站映射成任务点编号(1..9), 不怕 A* 插点/合并\n'
            '   同一坐标会去两次, 用访问计数区分: 第1次/第2次 */\n'
            'static uint8_t s_station_no(float x, float y)\n'
            '{\n',
            'task.visitscope')
    t = rep(t,
            '    static uint8_t s_visit[5];\n'
            '    uint8_t i;\n'
            '\n'
            '    for (i = 0; i < 5u; i++)\n',
            '    uint8_t i;\n'
            '\n'
            '    for (i = 0; i < 5u; i++)\n',
            'task.visitlocal')

# (2) 任务调度状态 + 复位函数(放在 s_station_no 之后 / Task_Poll 之前)
if MARK + ': reset-fn' not in t:
    t = rep(t,
            'void Task_Poll(void)\n'
            '{\n',
            '/* 2026-12-04: reset-fn —— 任务调度状态提到文件级,\n'
            '   这样 <<R 1>> 重新跑图时能整体复位(否则 s_ph/s_n 残留 + 站点计数污染)。 */\n'
            'static uint8_t  s_ph    = 0;      /* 0=收事件 1=等车头转向 2=跑任务 */\n'
            'static uint8_t  s_n     = 0;\n'
            'static uint32_t s_t0    = 0;\n'
            'static float    s_tgt   = 0.0f;   /* 目标朝向(rad) */\n'
            'static float    s_tdeg  = 0.0f;   /* 目标朝向(deg) */\n'
            'static uint8_t  s_tries = 0;      /* 本次转车头已经补发了几次 */\n'
            '\n'
            '#define TASK_FACE_TOL   0.045f    /* 2.6 度: 车头到位判据 */\n'
            '#define TASK_FACE_MS    6000u     /* 单站转车头硬超时(到点就不等了) */\n'
            '#define TASK_SETTLE_MS  60u       /* 到站后先等 60ms 让车停稳再做动作 */\n'
            '\n'
            'void Task_ResetStations(void)\n'
            '{\n'
            '    uint8_t i;\n'
            '    s_ph    = 0u;\n'
            '    s_n     = 0u;\n'
            '    s_t0    = 0u;\n'
            '    s_tgt   = 0.0f;\n'
            '    s_tdeg  = 0.0f;\n'
            '    s_tries = 0u;\n'
            '    for (i = 0; i < 5u; i++) s_visit[i] = 0u;\n'
            '    printf("# 站点计数已复位 (<<R 1>> 重新跑图)\\r\n");\n'
            '}\n'
            '\n'
            'void Task_Poll(void)\n'
            '{\n',
            'task.resetfn')

# (3) 整个 Task_Poll 换掉
NEW_POLL = '''void Task_Poll(void)
{
    uint8_t n = 0, wp = 0;
    float   x = 0.0f, y = 0.0f;

    /* ---------- 阶段1: 导航正在原地转车头, 等它转完(不阻塞主循环) ----------
       2026-12-04: 这里【不再自己往底盘写速度】。以前每圈都塞一次 wz, 而导航的
       5ms 中断也在写, 两边互相覆盖 —— 车要么一动不动、要么拖到 6s 超时。
       现在只"看状态": 不到位就重新下一次 Nav_AlignMid, 有次数+时间双重兜底。 */
    if (s_ph == 1u)
    {
        float e = s_tgt - g_pose.yaw;
        uint32_t el;

        while (e >  3.14159265f) e -= 6.2831853f;
        while (e < -3.14159265f) e += 6.2831853f;
        el = (uint32_t)(HAL_GetTick() - s_t0);

        if (Nav_DockBusy() && el < TASK_FACE_MS) return;      /* 导航还在转, 继续等 */

        if (e > -TASK_FACE_TOL && e < TASK_FACE_TOL)          /* 到位 */
        {
            Chassis_Hold();
            printf("#   -> 车头已到 %.1f deg\\r\\n", (double)(g_pose.yaw * 57.29578f));
            s_ph = 2u;
            return;
        }

        if (el >= TASK_FACE_MS || s_tries >= 2u)              /* 兜底: 不再等 */
        {
            Nav_AlignCancel();                                /* 停掉原地转, 别抢底盘 */
            printf("#   -> 转车头没到位(现在 %.1f deg, 差 %.1f), 继续任务\\r\\n",
                   (double)(g_pose.yaw * 57.29578f), (double)(e * 57.29578f));
            s_ph = 2u;
            return;
        }

        s_tries++;
        printf("#   -> 车头还差 %.1f deg, 再下一次原地对准\\r\\n", (double)(e * 57.29578f));
        Nav_AlignMid(s_tdeg);
        s_t0 = HAL_GetTick();
        return;
    }

    /* ---------- 阶段2: 车头已就位 -> 暂停导航 -> 跑任务 ---------- */
    if (s_ph == 2u)
    {
        uint8_t nxt;

        s_ph = 0u;
        Nav_HoldPause(1);      /* 机械臂动作期间冻结导航, 不许转车头/开走 */
        Nav_TaskBusy(1);       /* 抑制"主循环卡死"看门狗 */

#if TASK_ENABLE_ARM_ACTIONS
        if (!Task_MissionOK()) Task_SyncMissionFromArm();
#endif

        printf("# TASK n=%u (车头已就位) -> 开始任务\\r\\n", s_n);
        Task_OnStop(s_n);

        Nav_ResumeAfterTask();   /* 先喂心跳再清 busy, 然后回 NAV_RUN */
        printf("#   [resume] state=%u wp=%u yaw=%.1f tgt=%.1f\\r\\n",
               (unsigned)g_nav_state, (unsigned)g_nav_wp_index,
               (double)(g_pose.yaw * 57.29578f),
               (double)(Nav_GetYawTarget() * 57.29578f));

        nxt = (s_n < 9u) ? (uint8_t)(s_n + 1u) : 0u;

        if (Nav_RouteLeft())
        {
            /* 2026-12-04: 航线还装着下一段 -> 直接续跑。
               以前每站都重新 A* 规划: 丢掉人画的圆角/带过拐点, 每个拐点都
               停车转向 + 200ms 驻留, 整圈白白多几十秒, 还容易在窄道里蹭。 */
            printf("#   -> 沿航线继续 (wp=%u/%u)\\r\\n",
                   (unsigned)g_nav_wp_index, (unsigned)g_nav_wp_total);
        }
        else if (nxt >= 2u && nxt <= 9u)
        {
            /* 没有航线(手动/航线被停): 才按坐标自己规划到下一站 */
            static const float sx[10] = { 2250.0f, 2250.0f, 2075.0f, 1200.0f, 1200.0f,
                                          375.0f, 1200.0f, 1200.0f,  375.0f, 2250.0f };
            static const float sy[10] = {  150.0f,  150.0f, 1225.0f, 2050.0f,  375.0f,
                                         1225.0f, 2050.0f,  375.0f, 1225.0f,  150.0f };

            if (Nav_PlanToStation(sx[nxt], sy[nxt]))
                printf("#   -> 已规划到下一站 n=%u (%.0f,%.0f)\\r\\n",
                       (unsigned)nxt, (double)sx[nxt], (double)sy[nxt]);
            else
                printf("#   !! 规划到 n=%u 失败\\r\\n", (unsigned)nxt);
        }
        else
        {
            printf("#   全部站点完成\\r\\n");
        }
        printf("# TASK n=%u done -> resume\\r\\n", s_n);
        return;
    }

    /* ---------- 阶段0: 收到到站事件, 先把车头转到地图朝向 ---------- */
    if (!Nav_TakeTaskEvent(&n, &wp, &x, &y)) return;

    /* 导航已经判失败: 事件直接丢掉, 不要带着不可信的朝向去做机械臂动作 */
    if (g_nav_state == NAV_FAIL)
    {
        printf("# TASK wp=%u: 导航已失败(why=%u), 丢弃本次到站事件\\r\\n",
               (unsigned)wp, (unsigned)g_nav_fail_why);
        return;
    }

    n = s_station_no(x, y);
    if (n == 0u)
    {
        printf("# TASK wp=%u (%.0f,%.0f): 未匹配到任务点, 跳过\\r\\n",
               (unsigned)wp, (double)x, (double)y);
        return;
    }

    s_n     = n;
    s_t0    = HAL_GetTick();
    s_tries = 0;
    Nav_TaskBusy(1);           /* 抑制看门狗(导航保持运行, 让它自己转) */
    HAL_Delay(TASK_SETTLE_MS); /* 车已经被导航冻住了, 这里只等机械振动停 */

    {
        /* n:       1     2     3     4      5     6      7     8     9 */
        static const float s_face[10] =
            { 0.0f, 999.0f, 90.0f, 0.0f, 180.0f, 90.0f, 0.0f, 180.0f, 90.0f, 90.0f };

        printf("# TASK n=%u  wp=%u  (%.0f,%.0f) 当前车头=%.1f deg\\r\\n",
               n, wp, (double)x, (double)y, (double)(g_pose.yaw * 57.29578f));

        if (s_face[n] >= 900.0f)
        {
            s_ph = 2u;                 /* 这站不用转, 下个周期直接跑任务 */
        }
        else
        {
            float e0 = s_face[n] * 0.0174532925f - g_pose.yaw;

            while (e0 >  3.14159265f) e0 -= 6.2831853f;
            while (e0 < -3.14159265f) e0 += 6.2831853f;

            s_tdeg = s_face[n];
            s_tgt  = s_tdeg * 0.0174532925f;

            if (e0 > -TASK_FACE_TOL && e0 < TASK_FACE_TOL)
            {
                /* 2026-12-04: 车头本来就对着 -> 不必再原地转 1~2 秒 */
                printf("#   -> 车头已对准 %.0f deg, 不必转\\r\\n", (double)s_tdeg);
                s_ph = 2u;
            }
            else
            {
                printf("#   -> 转车头到 %.0f deg\\r\\n", (double)s_tdeg);
                Nav_AlignMid(s_tdeg);   /* 导航自己原地转, 完成自动回 NAV_RUN */
                s_ph = 1u;
            }
        }
    }
}
'''

if MARK + ': new-poll' not in t:
    t = splice(t,
               'void Task_Poll(void)\n{\n',
               '\nvoid Task_SyncMissionFromArm(void)\n',
               NEW_POLL + '\nvoid Task_SyncMissionFromArm(void)\n',
               'task.poll')

# (4) Task_RunStation 收尾: 用 Nav_ResumeAfterTask
if MARK + ': runstation' not in t:
    t = rep(t,
            '    printf("# TASK n=%u (manual, car held)\\r\\n", n);\n'
            '    Nav_HoldPause(1);\n'
            '    Nav_TaskBusy(1);\n'
            '    Task_OnStop(n);\n'
            '    Nav_TaskBusy(0);\n'
            '    Nav_HoldPause(0);\n',
            '    printf("# TASK n=%u (manual, car held)\\r\\n", n);\n'
            '    Nav_HoldPause(1);\n'
            '    Nav_TaskBusy(1);\n'
            '    Task_OnStop(n);\n'
            '    /* 2026-12-04: runstation —— 必须"先喂心跳再清 busy", 直接 Nav_TaskBusy(0)\n'
            '       会让 5ms 中断看到"心跳停在 90 秒前", 立刻判 why=8 把车停死。 */\n'
            '    Nav_ResumeAfterTask();\n'
            '    Nav_HoldPause(0);\n',
            'task.runstation')

save(p, t, crlf, raw)

# =====================================================================
#  Task.h
# =====================================================================
p = os.path.join(INC, 'Task.h')
t, crlf, raw = load(p)
if MARK + ': taskh' not in t:
    t = rep(t,
            '#define CAM_STABLE_MS    170      /* 连续稳定 170ms ≈ 5 帧 */\n',
            '/* 2026-12-04: 统一对准判据 —— 连续 3 帧 |dx|,|dy| <= 2px 就算对准。\n'
            '   170ms 是按 30fps 折算的 5 帧, 多等 2 帧; 现在按 3 帧(≈100ms)。 */\n'
            '#define CAM_STABLE_MS    100      /* 连续稳定 100ms ≈ 3 帧 */\n',
            'taskh.stable')
    t = rep(t,
            'void Task_Poll(void);\n',
            'void Task_Poll(void);\n'
            'void Task_ResetStations(void);   /* <<R 1>> 重新跑图: 清站点访问计数/调度状态 */\n',
            'taskh.reset')
    save(p, t, crlf, raw)

# =====================================================================
#  Debug.c
# =====================================================================
p = os.path.join(SRC, 'Debug.c')
t, crlf, raw = load(p)
if MARK + ': debugR' not in t:
    t = rep(t,
            '            int on = s_atoi(&p);\n'
            '            Nav_RouteStart((uint8_t)(on > 0 ? on : 0));\n',
            '            int on = s_atoi(&p);\n'
            '            /* 2026-12-04: 重新跑图先清站点访问计数, 否则第二圈起点就被当成 9 号站 */\n'
            '            if (on > 0) Task_ResetStations();\n'
            '            Nav_RouteStart((uint8_t)(on > 0 ? on : 0));\n',
            'debug.route')
    save(p, t, crlf, raw)

# =====================================================================
#  Arm.h  (H723 侧视觉稳定死区)
# =====================================================================
p = os.path.join(INC, 'Arm.h')
t, crlf, raw = load(p)
if MARK + ': armdz' not in t:
    t = rep(t,
            '#define ARM_CAM_DZ_PX        12         /* 稳定死区(像素), 运行时可用 Arm_SetCamDz 改 */\n',
            '/* 2026-12-04: 12px 太松(叠放时会差 1cm 以上就判"对准了"), 收到和\n'
            '   F103 侧一致的 ±2px; 配合 CAM_STABLE_MS=100ms(3 帧) 判稳。 */\n'
            '#define ARM_CAM_DZ_PX        2          /* 稳定死区(像素), 运行时可用 Arm_SetCamDz 改 */\n',
            'armh.dz')
    save(p, t, crlf, raw)

# =====================================================================
#  F103: auto_pickup.c
# =====================================================================
p = os.path.join(F103, 'auto_pickup.c')
t, crlf, raw = load(p)
if MARK + ': pickup' not in t:
    t = rep(t,
            '#define PU_ALIGN_PX      2        /* 对准死区: |dx|,|dy| <= 2 像素 */\n'
            '#define PU_ALIGN_FRAMES  5        /* 连续 5 帧都在死区就开抓 (30fps 约 0.17s) */\n',
            '#define PU_ALIGN_PX      2        /* 对准死区: |dx|,|dy| <= 2 像素 */\n'
            '/* 2026-12-04: 5 帧 -> 3 帧。死区收到 2px(见 track_config.h)后收敛很快,\n'
            '   3 帧(30fps 约 0.1s)足够排除单帧抖动, 又不像 5 帧那样白等。 */\n'
            '#define PU_ALIGN_FRAMES  3        /* 连续 3 帧都在死区就开抓 */\n',
            'pu.frames')
    t = rep(t,
            '#define PU_WAIT_TIMEOUT 12000u      /* 等对准超时(6000->12000): 2px/50帧 需要更长收敛时间 */\n',
            '#define PU_WAIT_TIMEOUT 6000u       /* 2026-12-04: 3 帧判据 + 2px 死区, 6s 足够;\n'
            '                                       超时说明目标丢了, 再等也是白等 */\n',
            'pu.timeout')
    save(p, t, crlf, raw)

# =====================================================================
#  F103: auto_ring.c  (170ms -> 连续 3 帧)
# =====================================================================
p = os.path.join(F103, 'auto_ring.c')
t, crlf, raw = load(p)
if MARK + ': ring' not in t:
    t = rep(t,
            '#define R_DZ             2        /* 对准死区(像素): ±2 */\n'
            '#define R_STABLE_MS      170u     /* = 30fps 下连续 5 帧都在死区 */\n',
            '#define R_DZ             2        /* 对准死区(像素): ±2 */\n'
            '/* 2026-12-04: 判据从"170ms 计时"改成"连续 3 帧 |dx|,|dy| <= R_DZ",\n'
            '   和 auto_pickup 的 PU_ALIGN_FRAMES 统一。计时法的问题: 相机掉一帧\n'
            '   照样累计时间, 会在只有 2 帧达标时就判"对准"。 */\n'
            '#define R_ALIGN_FRAMES   3u       /* 连续 3 帧都在 ±2px 内就判对准 */\n'
            '#define R_STABLE_MS      100u     /* 仅用于日志/兼容, 不再参与判据 */\n',
            'ring.frames')
    t = rep(t,
            'static int32_t  s_pos_a[AUTO_RING_NUM + 1];\n',
            '/* 2026-12-04: 对准帧计数(只在收到新视觉帧时 +1) */\n'
            'static uint32_t s_align_seen = 0;\n'
            'static uint8_t  s_align_cnt  = 0;\n'
            '\n'
            'static int32_t  s_pos_a[AUTO_RING_NUM + 1];\n',
            'ring.stat')
    t = rep(t,
            '        s_ok_t0 = 0;\n'
            '        s_enter(R_S_SCAN_DOWN);        /* 边降 B 边对齐 */\n',
            '        s_ok_t0 = 0;\n'
            '        s_align_seen = 0;              /* 2026-12-04: 新圆, 帧计数清零 */\n'
            '        s_align_cnt  = 0;\n'
            '        s_enter(R_S_SCAN_DOWN);        /* 边降 B 边对齐 */\n',
            'ring.reset')
    t = rep(t,
            '    case R_S_ALIGN_WAIT:\n'
            '    {\n'
            '        int16_t dx = Track_GetDx();\n'
            '        int16_t dy = Track_GetDy();\n'
            '        uint8_t ok;\n'
            '        /* 必须"视觉在死区内" 且 "B 已经降到 9000 停稳" 才算对好 */\n'
            '        ok = (Track_GetValid() && !Stepper_IsBusy(AXIS_B) &&\n'
            '              dx <= R_DZ && dx >= -R_DZ &&\n'
            '              dy <= R_DZ && dy >= -R_DZ) ? 1u : 0u;\n'
            '        if (ok)\n'
            '        {\n'
            '            if (s_ok_t0 == 0) s_ok_t0 = g_ms;\n'
            '            else if ((uint32_t)(g_ms - s_ok_t0) >= R_STABLE_MS) s_enter(R_S_ALIGN_LOCK);\n'
            '        }\n'
            '        else s_ok_t0 = 0;\n'
            '\n'
            '        if (dt > R_ALIGN_TO_MS) s_fail(AUTO_RING_E_VISION);\n'
            '        break;\n'
            '    }\n',
            '    case R_S_ALIGN_WAIT:\n'
            '    {\n'
            '        int16_t dx = Track_GetDx();\n'
            '        int16_t dy = Track_GetDy();\n'
            '\n'
            '        /* 2026-12-04: 连续 3 帧 ±2px。只在收到【新的视觉帧】时数一次:\n'
            '           本函数 10ms 跑一次, 相机才 20~30fps, 不判帧号会把同一帧数 3 遍。 */\n'
            '        if (g_last_frame_ms != s_align_seen)\n'
            '        {\n'
            '            s_align_seen = g_last_frame_ms;\n'
            '            if (Track_GetValid() &&\n'
            '                dx <= R_DZ && dx >= -R_DZ &&\n'
            '                dy <= R_DZ && dy >= -R_DZ)\n'
            '            {\n'
            '                if (s_align_cnt < 255u) s_align_cnt++;\n'
            '            }\n'
            '            else s_align_cnt = 0;\n'
            '        }\n'
            '        /* 连续 3 帧都在死区 + B 轴已经降到 9000 停稳 -> 锁定 */\n'
            '        if (s_align_cnt >= R_ALIGN_FRAMES && !Stepper_IsBusy(AXIS_B))\n'
            '        {\n'
            '            s_ok_t0 = g_ms;\n'
            '            s_enter(R_S_ALIGN_LOCK);\n'
            '        }\n'
            '\n'
            '        if (dt > R_ALIGN_TO_MS) s_fail(AUTO_RING_E_VISION);\n'
            '        break;\n'
            '    }\n',
            'ring.wait')
    save(p, t, crlf, raw)

# =====================================================================
#  F103: track_config.h + track.c  (短距离 PID 压缩)
# =====================================================================
p = os.path.join(F103, 'track_config.h')
t, crlf, raw = load(p)
if MARK + ': trackcfg' not in t:
    t = rep(t,
            '#define TRACK_DEAD_PX          3         /* 死区(mrad/px): 对准判据 5px, 死区 3px 既能压进去又不持续微抖 */\n',
            '/* 2026-12-04: 死区必须 <= 对准判据(±2px)。原来 3px 比判据还大:\n'
            '   PID 把 2~3px 的误差直接当 0, 轴停在 3px 外面, 3 帧判据永远凑不齐,\n'
            '   结果每次都靠 12s 超时才去抓/放(既慢又偏)。 */\n'
            '#define TRACK_DEAD_PX          2         /* 死区(px): 与对准判据 ±2px 对齐 */\n',
            'tc.dead')
    t = rep(t,
            '#define TRACK_LPF_ALPHA        0.5f      /* dy 一阶低通，1.0 表示不滤波 */\n',
            '#define TRACK_LPF_ALPHA        0.5f      /* dy 一阶低通，1.0 表示不滤波 */\n'
            '\n'
            '/* ---------- 2026-12-04: 短距离误差压缩 ----------\n'
            '   |dy| 进入 TRACK_SOFT_PX 以后: 输出先按 (|dy|-死区)/(压缩区-死区) 压一次,\n'
            '   保底速度也从 TRACK_MIN_PPS 线性降到 TRACK_SOFT_MIN_PPS。\n'
            '   目的: 2px 附近不再"一冲就过头、回头再冲", 才能连续 3 帧落进死区。\n'
            '   现场觉得末段太慢就调大 SOFT_MIN_PPS, 觉得来回蹭就调小。 */\n'
            '#define TRACK_SOFT_PX          10        /* 压缩区: |dy| < 10px 开始压 */\n'
            '#define TRACK_SOFT_MIN_PPS     120       /* 压缩区内的保底速度(600 -> 120) */\n',
            'tc.soft')
    save(p, t, crlf, raw)

p = os.path.join(F103, 'track.c')
t, crlf, raw = load(p)
if MARK + ': trackc' not in t:
    t = rep(t,
            '    g_track_valid = 1;\n'
            '\n'
            '    /* 一阶低通抑制像素抖动 (A 轴跟 dy) */\n'
            '    s_dy_f += TRACK_LPF_ALPHA * ((float)s_dy - s_dy_f);\n'
            '\n'
            '    v = PID_Calc(&s_pid, (int16_t)s_dy_f, (float)TRACK_PERIOD_MS / 1000.0f);\n'
            '\n'
            '    /* 小误差保底速度: 纯比例项在误差很小时输出接近于 0, 表现为蹭着走很慢。\n'
            '       死区外强制至少 TRACK_MIN_PPS, 由速度斜坡平滑加速, 不会突变。 */\n'
            '    if (v > 0 && v <  TRACK_MIN_PPS) v =  TRACK_MIN_PPS;\n'
            '    if (v < 0 && v > -TRACK_MIN_PPS) v = -TRACK_MIN_PPS;\n'
            '\n'
            '    Stepper_SetVel(TRACK_AXIS, (int32_t)TRACK_SIGN * v);\n',
            '    g_track_valid = 1;\n'
            '\n'
            '    /* 2026-12-04: 死区用【原始】dy 判, 不经过低通。\n'
            '       低通有滞后: 误差已经进 ±2px 了, 滤波值还在外面, 轴就一直蹭,\n'
            '       于是 3 帧判据永远凑不齐(以前实际是等到超时才抓料)。 */\n'
            '    if (s_dy <= TRACK_DEAD_PX && s_dy >= -TRACK_DEAD_PX)\n'
            '    {\n'
            '        PID_Reset(&s_pid);\n'
            '        s_dy_f = (float)s_dy;\n'
            '        Stepper_SetVel(TRACK_AXIS, 0);\n'
            '        return;\n'
            '    }\n'
            '\n'
            '    /* 一阶低通抑制像素抖动 (A 轴跟 dy) */\n'
            '    s_dy_f += TRACK_LPF_ALPHA * ((float)s_dy - s_dy_f);\n'
            '\n'
            '    v = PID_Calc(&s_pid, (int16_t)s_dy_f, (float)TRACK_PERIOD_MS / 1000.0f);\n'
            '\n'
            '    /* 2026-12-04: 短距离压缩 —— 误差越小, 输出压得越狠、保底速度越低。\n'
            '       原来死区外一律保底 600pps, 2px 附近必然冲过头 -> 来回蹭, 永远\n'
            '       凑不出"连续 3 帧 ±2px"。 */\n'
            '    {\n'
            '        int32_t ae   = (s_dy < 0) ? -(int32_t)s_dy : (int32_t)s_dy;\n'
            '        int32_t lo   = TRACK_MIN_PPS;\n'
            '        int32_t span = TRACK_SOFT_PX - TRACK_DEAD_PX;\n'
            '\n'
            '        if (span < 1) span = 1;\n'
            '        if (ae < TRACK_SOFT_PX)\n'
            '        {\n'
            '            int32_t k = ae - TRACK_DEAD_PX;\n'
            '\n'
            '            if (k < 0)    k = 0;\n'
            '            if (k > span) k = span;\n'
            '            v  = (v * k) / span;      /* 输出按余量比例压缩 */\n'
            '            lo = TRACK_SOFT_MIN_PPS +\n'
            '                 ((TRACK_MIN_PPS - TRACK_SOFT_MIN_PPS) * k) / span;\n'
            '            if (lo < 1) lo = 1;\n'
            '        }\n'
            '        if (v > 0 && v <  lo) v =  lo;\n'
            '        if (v < 0 && v > -lo) v = -lo;\n'
            '    }\n'
            '\n'
            '    Stepper_SetVel(TRACK_AXIS, (int32_t)TRACK_SIGN * v);\n',
            'track.compress')
    save(p, t, crlf, raw)

# =====================================================================
#  F103: link_config.h + yaw_track.c  (yaw 软着陆压得更狠)
# =====================================================================
p = os.path.join(F103, 'link_config.h')
t, crlf, raw = load(p)
if MARK + ': yawcfg' not in t:
    t = rep(t,
            '#define YAW_ANGLE_DEAD          3       /* 像素死区: 对准判据 5px, 死区 3px 兼顾稳定 */\n',
            '/* 2026-12-04: 死区 3px -> 2px, 与"连续 3 帧 ±2px"的对准判据对齐。\n'
            '   死区比判据大 = yaw 永远停在判据外面, 3 帧永远凑不齐。 */\n'
            '#define YAW_ANGLE_DEAD          2       /* 像素死区: 与对准判据 ±2px 对齐 */\n',
            'yc.dead')
    t = rep(t,
            '#define YAW_SLOW_PX             100     /* 误差小于该像素值时, 领头量按比例收紧 -> 软着陆不超调 */\n',
            '/* 2026-12-04: 短距离压缩更狠 —— 收紧半径 100 -> 160px(更早开始减速),\n'
            '   小误差段不再冲过头, 才能连续 3 帧落在 ±2px 里。 */\n'
            '#define YAW_SLOW_PX             160     /* 误差小于该像素值时, 领头量按比例收紧 -> 软着陆不超调 */\n',
            'yc.slow')
    save(p, t, crlf, raw)

p = os.path.join(F103, 'yaw_track.c')
t, crlf, raw = load(p)
if MARK + ': yawtrack' not in t:
    t = rep(t,
            '    if (d == 0 && s_phi_f != 0) d = (s_phi_f > 0) ? 4 : -4;   /* 微小误差最小步长 1->4, 确保能快速贴上去 */\n',
            '    /* 2026-12-04: 最小步长 4mrad -> 2mrad。4mrad(0.23 度)在末段是"一直\n'
            '       往前顶"的来源, 会让 yaw 在 ±2px 附近来回越界。 */\n'
            '    if (d == 0 && s_phi_f != 0) d = (s_phi_f > 0) ? 2 : -2;   /* 微小误差最小步长 */\n',
            'yt.step')
    save(p, t, crlf, raw)

# =====================================================================
#  主机回归: test_nav.c 里两条过期断言(航线用 375, 不是 350; 中间停 7 站)
# =====================================================================
p = os.path.join(SIM, 'test_nav.c')
t = open(p, 'r', encoding='utf-8').read()
if MARK + ': testfix' not in t:
    old1 = '''            if (s_ttask[i] && fabsf(s_tx[i] - 350.0f) < 1.0f && fabsf(s_ty[i] - 1225.0f) < 1.0f) ok_store = 1;'''
    new1 = '''            /* 2026-12-04: 航线表里暂存区是 (375,1225), 断言原来写 350 永远不可能通过 */
            if (s_ttask[i] && fabsf(s_tx[i] - 375.0f) < 1.0f && fabsf(s_ty[i] - 1225.0f) < 1.0f) ok_store = 1;'''
    if t.count(old1) != 1:
        raise SystemExit('test anchor1 %d' % t.count(old1))
    t = t.replace(old1, new1, 1)

    old2 = '''        chk(stops == 8, "should stop at 8 intermediate task stations");'''
    new2 = '''        /* 2026-12-04: 9 个任务站里第 1 个就是出发点(不新增航点), 最后 1 个是航点表末尾
           (由 DONE 分支硬停), 所以中间停站数 = 7 */
        chk(stops == 7, "should stop at 7 intermediate task stations");'''
    if t.count(old2) != 1:
        raise SystemExit('test anchor2 %d' % t.count(old2))
    t = t.replace(old2, new2, 1)

    # 新增: 任务站到达后必须立刻冻结导航(防"往前飘")
    old3 = '''    /* ---------------- 3) 单点导航 <<p>> 回归 (走 s_build_from_cells/s_ortho) ---------------- */'''
    new3 = '''    /* ---------------- 2c) 停车不飘: 到任务站必须立刻冻结导航 ---------------- */
    {
        int k, task_wp = -1;
        for (k = 1; k < (int)s_wpn; k++)
        {
            if (s_wtask[k]) { task_wp = k; break; }
        }
        chk(task_wp > 0, "route must contain a task waypoint");
        if (task_wp > 0)
        {
            s_pause = 0;
            s_wpi   = (uint8_t)task_wp;
            s_wp_next();                       /* 相当于中断里刚刚到站 */
            chk(s_pause == 1, "arriving at a task waypoint must freeze the nav at once");
            chk(s_task_evt == 1, "arriving at a task waypoint must raise a task event");
            s_pause = 0;
            s_task_evt = 0;
        }
        /* 普通拐点不许停 */
        s_wpi = 1;
        s_pause = 0;
        s_wp_next();
        chk(s_pause == 0, "a plain corner must NOT freeze the nav");
        s_pause = 0;
        s_task_evt = 0;
    }

''' + old3
    if t.count(old3) != 1:
        raise SystemExit('test anchor3 %d' % t.count(old3))
    t = t.replace(old3, new3, 1)
    open(p, 'w', encoding='utf-8', newline='\n').write(t)
    print('   written test_nav.c')

print('ALL OK')
