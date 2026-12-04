#include <math.h>
#include <stdio.h>
#include "Nav.h"
#include "AStar.h"
#include "Chassis.h"
#include "Attitude.h"
#include "Time.h"

Pose_t  g_pose;
/* 里程计比例: 2026-11-21 二次标定 (0.75 m/s, a=1.0)
   直线 2050mm 指令: 原 0.99 时实测 2020mm (少 30mm = 1.46%)
   新值 = 0.99 * 2020/2050 = 0.9755 -> 复测正好 2050mm, 误差 <3mm
   反推有效轮径 48.5 * 0.9755/0.99 = 47.79mm (胶辊受压, 比硬轮缘小 0.7mm)
   注意: 改了速度/加速度/地面之后必须重标, <<c>> 可现场改 */
float   g_odom_scale = 0.9755f;
/* 2026-12-01: yaw 漂移补偿(rad/s), <<K>> 现场调。见 Nav.h 说明。 */
static float s_yaw_trim = 0.0f;

/* G35b: IMU 加速度 x 编码器 互补融合（只纵向，补打滑）
   标定: <<v 0.4 0 0>> -> acc x = -2.358（前进为负，取反）
   高通去重力/零偏 -> 积分成速度 -> 10% 权重校正编码器速度 */
#define NAV_ACC_FUSE   1
static float s_acc_lp[2] = {0.0f, 0.0f};
static float s_va[2]     = {0.0f, 0.0f};
/* 到点前减速度 (T 形曲线的下降段): v_allow = sqrt(2*a*d)
   原来是写死的 1.6f = 2*0.8, 现改成变量, 用 <<D a>> 现场扫参 */
float   g_nav_a_dec = 0.45f;   /* 2026-12-01: 1.0 -> 0.8, 刹车更柔 */   /* 与 g_ch_acc_v 对称, 才是真正的 T 形梯形 */
uint8_t g_nav_state      = NAV_IDLE;
uint8_t g_nav_wp_total   = 0;
uint8_t g_nav_wp_index   = 0;

/* 正在跟随的航点 (中断里只读) */
static float   s_wpx[NAV_WP_MAX];
static float   s_wpy[NAV_WP_MAX];
static uint8_t s_wpn = 0;
static uint8_t s_wpi = 0;
static float   s_yaw_t = 0.0f;          /* 当前段目标航向 */
static float   s_yaw_off = NAV_YAW_INIT; /* IMU yaw -> 地图 yaw 偏置 */
static float   s_seg_x0 = 0.0f;         /* 当前段起点 */
static float   s_seg_y0 = 0.0f;
static float   s_dock_yaw = 0.0f;       /* 到点后对准的朝向 (rad) */
static uint8_t s_dock_on  = 0;
/* 2026-12-04: 1 = 这次对准是"路线中途的到点朝向", 完成回 NAV_RUN 而不是 NAV_DONE */
static uint8_t s_mid_align = 0;

/* 强制横移: 1 = 本段锁定车头, 只平移不转向 */
uint8_t g_force_strafe = 0;
uint8_t g_yaw_mode = 2;             /* 0=锁车头 1=只大角度转 2=跟随段方向 */
static float s_yaw_lock = 0.0f;     /* 进入本计划时锁定的车头 */
static float   s_goal_x = 0.0f, s_goal_y = 0.0f;   /* <<p>> 的精确终点 */
static uint8_t s_goal_exact = 0;
volatile uint8_t g_nav_fail_why = 0;   /* 1=IMU dead 2=turn timeout 3=plan fail 4=bad start/goal 5=yaw feedback frozen 6=stuck at segment tail */
volatile float   g_nav_dbg_cross = 0.0f;  /* G4b: mode-3 cross-track at last tick (diag) */
volatile float   g_nav_dbg_fd    = 0.0f;  /* G4b: distance to current waypoint (diag) */
volatile float   g_nav_dbg_t     = 0.0f;  /* G4b: projection along current leg (diag) */
/* 内置路线状态 */
static uint8_t s_route_on = 0;
static uint8_t s_route_i  = 0;
/* R1 (strict-ortho line mode) forces yaw_mode=3 for arc corners;
   restore the previous mode when the route stops / finishes. */
static uint8_t s_route_mode_saved  = 2;
static uint8_t s_route_mode_forced = 0;
static void s_route_mode_restore(void)
{
    if (s_route_mode_forced)
    {
        g_yaw_mode = s_route_mode_saved;
        s_route_mode_forced = 0;
    }
}
/* 停稳再走: 到点后需速度归零并保持 NAV_ROUTE_SETTLE_MS 才规划下一点 */
static uint32_t s_route_settle_ms = 0;
#define NAV_ROUTE_SETTLE_MS   300u
#define NAV_ROUTE_SETTLE_V    0.02f   /* m/s */
#define NAV_ROUTE_SETTLE_W    0.05f   /* rad/s */

/* 规划临时区 (主循环用) */
static uint8_t s_cells[MAP_CELLS * 2];
static int16_t s_px[MAP_CELLS];
static int16_t s_py[MAP_CELLS];
static float   s_tx[NAV_WP_MAX];
static float   s_ty[NAV_WP_MAX];
static uint8_t s_tn = 0;
static uint8_t s_task_valid = 0;      /* 1 = s_ttask 由航线装载生成, 可信 */
static uint8_t s_load_bad = 0;        /* 1 = 有作业点被障碍盖住/不可达, 不许起跑 */      /* 1 = s_ttask 由航线装载生成, 可信 */
static uint8_t s_ttask[NAV_WP_MAX];   /* 与 s_tx/s_ty 平行: 1 = 任务点(到点停车) */
static uint8_t s_wtask[NAV_WP_MAX];   /* 该航点是否任务点(停车) */
static int16_t s_wf[NAV_WP_MAX];      /* 该航点的到点朝向(deg), 999=自动 */   /* 运行时的任务标记(中断只读) */
#define NAV_GUIDE_MAX  40
static float   s_gx[NAV_GUIDE_MAX];   /* 参考路径(世界 mm), 只给 A* 做引导 */
static float   s_gy[NAV_GUIDE_MAX];

/* 正交化临时缓冲 */
#define NAV_WP_BUF   (NAV_WP_MAX * 2)
static float   s_ox[NAV_WP_BUF];
static float   s_oy[NAV_WP_BUF];
static uint8_t s_otask[NAV_WP_BUF];
static uint8_t s_pdev[MAP_CELLS];     /* 临时: 本次 A* 路径每格离参考线的距离(格) */   /* 与 s_ox/s_oy 平行 */

/* ---- 2026-11-30: 每段"走直了没有"的统计 ----
   跑歪只有两种原因, 这两个数能把它们分开:
     yaw_dev 大            -> 车头真的歪了, 是 yaw 漂(6 轴 IMU 没有绝对参考,
                              漂移按【时间】累积, 和转了几圈无关)
     cross_dev 大 yaw_dev 小 -> 车头正但横向滑了, 是打滑/里程计看不见的侧滑,
                              软件改不了, 只能降速、清胶辊、加配重
   只在直段的有效区间采样(段首/段尾各留 150mm), 避开转向过渡。 */
static float s_leg_cross_max = 0.0f;
static float s_leg_yaw_max   = 0.0f;
static float s_leg_len       = 0.0f;
static float s_leg_fx, s_leg_fy, s_leg_tx, s_leg_ty;
static uint32_t s_leg_t0     = 0;
static volatile uint8_t s_done_pending = 0;
/* 2026-12-03: 任务点标识 —— 到站时记录"这一站是不是任务点", 并在主循环打印一次事件,
   方便现场确认 / 以后挂机械臂动作。 */
static uint8_t          s_done_task    = 0;
/* 方案A: 到站后先等车头转到"到点朝向", 转完才发任务事件 */
static uint8_t  s_evt_wait    = 0;
static uint8_t  s_evt_wait_no = 0;
static uint8_t  s_evt_wait_wp = 0;
static float    s_evt_wait_x  = 0.0f;
static float    s_evt_wait_y  = 0.0f;
static volatile uint8_t s_task_evt_no  = 0;   /* 第几个任务点(1..9) */
static uint8_t          s_task_no      = 0;
static volatile uint8_t s_pause        = 0;   /* 1 = 到站后暂停推进 */
static volatile uint8_t s_task_busy    = 0;   /* 1 = 任务执行中(抑制 why=8) */
static volatile uint8_t s_task_evt     = 0;
static volatile uint8_t s_task_evt_wp  = 0;
static volatile float   s_task_evt_x   = 0.0f;
static volatile float   s_task_evt_y   = 0.0f;
static float s_done_cross = 0.0f, s_done_yaw = 0.0f, s_done_len = 0.0f;
static float s_done_fx, s_done_fy, s_done_tx, s_done_ty;
static uint32_t s_done_ms = 0;
static uint8_t  s_done_idx = 0;

static void s_leg_begin(void)
{
    s_leg_cross_max = 0.0f;
    s_leg_yaw_max   = 0.0f;
    s_leg_t0        = Tick;
    s_leg_fx = s_seg_x0;
    s_leg_fy = s_seg_y0;
    s_leg_tx = s_wpx[s_wpi];
    s_leg_ty = s_wpy[s_wpi];
    s_leg_len = sqrtf((s_leg_tx - s_leg_fx) * (s_leg_tx - s_leg_fx) +
                      (s_leg_ty - s_leg_fy) * (s_leg_ty - s_leg_fy));
}

/* 中断里调用: 把刚跑完的一段打包给主循环(中断里不能 printf) */
static void s_leg_close(void)
{
    s_done_cross = s_leg_cross_max;
    s_done_yaw   = s_leg_yaw_max;
    s_done_len   = s_leg_len;
    s_done_fx = s_leg_fx;  s_done_fy = s_leg_fy;
    s_done_tx = s_leg_tx;  s_done_ty = s_leg_ty;
    s_done_ms = (uint32_t)(Tick - s_leg_t0);
    s_done_idx = s_wpi;
    /* 2026-12-03: 这一站是不是任务点(s_wtask[] 就是路线任务表) */
    s_done_task = (s_wpi < s_wpn && s_wtask[s_wpi]) ? 1u : 0u;
    /* 2026-12-04: pause-at-task —— 到任务站立刻在中断里把导航冻住。
       以前要等主循环转到 Task_Poll 才 Hold, 中间还有 HAL_Delay(150),
       0.75m/s 下就是 110mm 的"往前飘"(实测停车点总是过站)。 */
    if (s_done_task) s_pause = 1;
    if (s_done_task && s_task_no < 255u) s_task_no++;
    s_done_pending = 1;
    if (s_done_task && !s_task_evt && !s_evt_wait)
    {
        if (s_dock_on)      /* 还要转车头 -> 先挂起, 等 Nav_TaskEventTick 再发 */
        {
            s_evt_wait    = 1;
            s_evt_wait_no = s_task_no;
            s_evt_wait_wp = s_wpi;
            s_evt_wait_x  = s_wpx[s_wpi];
            s_evt_wait_y  = s_wpy[s_wpi];
        }
        else
        {
            s_task_evt    = 1;
            s_task_evt_no = s_task_no;
            s_task_evt_wp = s_wpi;
            s_task_evt_x  = s_wpx[s_wpi];
            s_task_evt_y  = s_wpy[s_wpi];
        }
    }
}

/* 主循环调用: 一段跑完打一行 */
static void s_leg_report(void)
{
    if (!s_done_pending) return;
    s_done_pending = 0;
    printf("# leg %d (%.0f,%.0f)->(%.0f,%.0f) %.0fmm %lums  yaw_dev=%+.1fdeg  cross_dev=%+.0fmm  task=%d\r\n",
           (int)s_done_idx, s_done_fx, s_done_fy, s_done_tx, s_done_ty,
           s_done_len, (unsigned long)s_done_ms, s_done_yaw, s_done_cross,
           (int)s_done_task);
    /* 到站任务事件不清除: 由 Task_Poll() 通过 Nav_TakeTaskEvent() 消费 */
}

/* 手动模式看门狗: v 命令无刷新超过该时长自动停 */
uint8_t  g_nav_manual_wd = 1;
static uint32_t s_manual_tick = 0;
#define NAV_MANUAL_TIMEOUT_MS   800u

/* 原地转向保护: 限速(降电流峰值/防打滑) + 超时(防无限转) */
#define NAV_SHORT_MM            60.0f /* 末段 <=60mm 才锁车头横移(只为扫码那种几十毫米的微调); 130~200mm 的段必须正常转向 */
/* 转向「真正完成」的角速度阈值: 只看角度会在还转着的时候就放行,
   表现为「没转到位就开始直走」, 且边走边拧的麦轮打滑最大. */
#define NAV_TURN_SETTLE_RATE   0.08f   /* rad/s, 约 6.9 度/秒 (0.2->0.12: 起步前真正停稳) */
/* 模式3 纯追踪: 前瞻距离(mm). 越大越平滑, 但拐角会切得更靠内 */
/* pure-pursuit lookahead (mm). 2026-11-29: default 100mm (was 150)
   to reduce 90 deg corner cutting; channel centre margin is 62.5mm.
   Tune with the 4th arg of <<X gate k warn carrot>>. */
#define NAV_CARROT_DEF_MM      250.0f  /* G5: 100 was below the recommended
                                             pure-pursuit lookahead and oscillated */
#define NAV_FOLD_MM             30.0f  /* G4c: fold collinear micro legs < this */
#define NAV_REV_MM              90.0f  /* G4f: on a reversal leg, advance once within this */
#define NAV_TURN_LATE_MM        100.0f /* G10: hold the heading this far from the waypoint, then swing */
#define NAV_BLEND_MM            80.0f  /* G4h: last mm of a leg where heading may leave the segment */
#define NAV_SPIN_GATE           2.443f /* G4g: 140 deg. 95 deg made 90 deg corners
                                          spin sometimes; 140 keeps every 90 deg
                                          corner an arc and only 180 reversals spin */
static float s_carrot_mm = NAV_CARROT_DEF_MM;
/* 2026-12-01: 巡航速度改 0.75 m/s (按用户要求)。
   注意 g_odom_scale=0.9755 就是在 0.75 m/s 下标定的, 所以这个速度下里程计最准。
   现场可用 <<V x>> 随时改回 0.30。 */
static float s_nav_vmax = 0.75f;
/* 拐前减速: 到拐点还剩这么多 mm, 且接下来要拐 >45 度 -> 先把速度压到 NAV_CORNER_V */
/* 拐前减速: 到拐点还剩 350mm 且要拐 >45 度时, 先把速度压到 0.25。
   (2026-12-01 曾试过 450/0.12, 摆尾是小了但整圈慢 8 秒、拖得更长, 已回滚) */
/* 2026-12-01: 圆角转弯 = 提前转向(见 nav_corner_blend) + 拐前适度减速。
   0.75 全速过 90 度弯, 弧半径 625mm, 400mm 通道根本放不下。 */
#define NAV_CORNER_MM   500.0f
/* 2026-12-04: 到点前多少 mm 允许二维(含横移)纠偏, 见下面 nav.nearvy */
#define NAV_NEAR_MM     150.0f
#define NAV_CORNER_V    0.30f   /* 2026-12-01: 按用户要求关掉拐前减速(等于不生效) */
static float s_turn_ahead = 0.0f;   /* 本段终点之后要拐多少(rad, 带符号) */
/* G19: S-curve. NAV_JERK limits how fast the speed command may change
   (m/s^3). 4.0 => acceleration ramps 0..1.0 m/s^2 in 0.25s. */
#define NAV_JERK   1.5f   /* 2026-12-01: 4.0 -> 1.5, 指令本身更圆滑 */
static float s_v_cmd = 0.0f;      /* last commanded speed magnitude (m/s) */
/* G9 P1: split-turn state (from Go.c go_split_start) */
static float   s_lock_yaw  = 0.0f;
static uint8_t s_split_wpi = 0xFF;
/* ---- 纯追踪横向闭环 (2026-11-29) ----
   离线仿真实测: 本图通道最薄余量仅 62.5mm (4格膨胀200mm - 车半宽137.5mm),
   而纯追踪「越过即推进」理想无误差就有 ~78mm 终点偏差, 会把车带进禁区。
   加 cross-track 回正 + 越过门限, 把横向误差压在余量内。 */
#define NAV_CROSS_K        0.60f   /* 前瞻点横向回拉系数 */
#define NAV_CROSS_GATE_MM  45.0f   /* 越过航点前允许的最大横向偏差 */
#define NAV_CROSS_WARN_MM 100.0f   /* 偏航告警 + 强制降速门限 */
#define NAV_LOS_CLEAR       4      /* LOS 显式要求 dist>=4格(200mm) */
uint8_t g_nav_cross_warn = 0;
/* 三个参数改成可写变量, 可用 <<X gate k warn>> 现场扫参;
   <<X 0>> 把 gate 设成极大、k 设 0, 等价于关闭横向闭环。 */
static float s_cross_k    = NAV_CROSS_K;
static float s_cross_gate = NAV_CROSS_GATE_MM;
static float s_cross_warn = NAV_CROSS_WARN_MM;

void Nav_SetCross(float gate_mm, float k, float warn_mm)
{
    if (gate_mm > 0.0f) s_cross_gate = gate_mm;
    if (k >= 0.0f)     s_cross_k    = k;
    if (warn_mm > 0.0f) s_cross_warn = warn_mm;
}
void Nav_GetCross(float *gate_mm, float *k, float *warn_mm)
{
    if (gate_mm) *gate_mm = s_cross_gate;
    if (k)       *k       = s_cross_k;
    if (warn_mm) *warn_mm = s_cross_warn;
}
/* 原地转向限速(rad/s): 宏改成变量, 可用 <<T wz>> 现场调 */
/* pure-pursuit lookahead tuning: 4th arg of <<X gate k warn carrot>> */
void Nav_SetCarrot(float mm)
{
    /* F2: lower bound 80mm. Measured carrot=60mm on short 50mm legs
       combined with strong cross gain produced a limit cycle at wp=8.
       Do not allow going below 80mm from the console. */
    if (mm >= 80.0f && mm <= 300.0f) s_carrot_mm = mm;
}
float Nav_GetCarrot(void) { return s_carrot_mm; }

static float s_turn_wz_max = 0.85f;   /* 1.20 -> 0.85: 降低转向速度, 减少原地打滑漂移 */
/* 最小转向角速度: 麦轮原地转的静摩擦很大, 误差小的时候纯 P 输出只有 0.1 rad/s,
   车根本转不动 -> 卡在差 1~2 度处直到超时. 加个下限把它推过去. */
#define NAV_TURN_MIN_WZ   0.18f   /* G18: 0.25 overshot at the gate */
/* ---- F1/F2 control-loop stabilisation (2026-11-29) ----
   R1 ran fine once but drifted off-axis / circled at wp=8 on other runs.
   Root causes fixed here:
   1) the cross-track correction corr was applied to BOTH the translation
      target and the heading target, so lateral error also twisted the
      chassis heading -> positive feedback ("runs more and more crooked").
      An omnidirectional chassis can strafe back to the line with the
      heading locked to the segment direction.
   2) mode 3 never clamped wz (mode 2 / NAV_ALIGN did) -> huge yaw_err
      produced a violent spin-in-place (limit cycle).
   3) up to 3 waypoint advances per 5ms tick made segment direction jump.
   4) no timeout when the car sat at a segment tail with cross > gate.
   Tune on site with <<X gate k warn carrot>>; <<X 0>> still disables
   the cross-track loop entirely. */
#define NAV_HEAD_LIM        0.3491f  /* max heading offset from segment: 20 deg */
/* ---- G4 2026-11-30: one-shot fix for R1 spinning after the first waypoint ----
   Root cause: the mode-3 carrot lookahead called s_wp_next() to find a point
   on a LATER leg, which advanced the REAL waypoint index every 5ms tick. With
   carrot=100mm and 50mm legs, 25 waypoints were consumed in ~125ms while the
   car moved only a few mm -> seg_yaw flipped every tick, wz saturated, and
   reaching the last leg early entered NAV_ALIGN (dock armed from route start
   by F3) -> endless spin that <<v 0 0 0>> could not override.
   A: lookahead is purely local, never touches s_wpi.
   B: advancing requires real distance to the corner; stuck tails now FAIL
      with why=6 instead of force-advancing into another circle.
   C: line-mode final dock is armed only at the real end of the route.
   D: <<v>> fully takes over (route/dock cancelled) and hard-stops.
   E: yaw_tgt telemetry reports the real head_tgt. */
#define NAV_TAIL_TIMEOUT_MS   1500u  /* stuck at segment tail -> FAIL why=6 (was 800u force-advance) */
static float    s_line_final_yaw = 999.0f;  /* G4: line route final dock deg, 999 = none */
static volatile float s_yaw_dbg = 0.0f;     /* G4: real heading target for telemetry */

/* ---- H3 2026-11-30: 航向反馈冻结保护 ----
   fb_wz 是四轮编码器实测(Chassis.c), yaw_rate 是 IMU 陀螺。车真在自转
   但 IMU 说没转 => g_pose.yaw 冻结 => 航向环永不收敛 + 里程计用固定 90 度
   积分出假轨迹(实车乱跑)。持续 NAV_YAWFZ_MS 就立刻停车报 FAIL。 */
#define NAV_YAWFZ_WZ_MIN    0.15f  /* G18: catch slow frozen-IMU spin */  /* 编码器实测自转门限 rad/s */
#define NAV_YAWFZ_RATE_MAX  0.02f  /* IMU 角速度「几乎为零」门限 rad/s */
#define NAV_YAWFZ_MS        300u   /* 连续满足多久判冻结 (Tick 单位 1ms) */
static uint32_t s_yawfz_t0 = 0;
/* 2026-12-01: 主循环心跳 + 欧拉角冻结 + 边走边转失控 三个保护 */
volatile uint32_t g_nav_main_beat = 0;
#define NAV_MAIN_STALL_MS   500u    /* 主循环 500ms 没动静 -> 停车 */
static float    s_euler_prev = 0.0f;
static uint32_t s_eulerstuck_t0 = 0;
#define NAV_EULERSTUCK_MS   300u
static uint32_t s_align_bad_t0 = 0;
#define NAV_ALIGN_BAD_MS    1500u   /* 平移时车头差 >60 度持续这么久 -> 停车 */    /* 冻结计时起点 */
#define NAV_TURN_TIMEOUT_MS    3500u   /* 兜底值, 实际用「卡住检测」见 NAV_TURN_STUCK_MS */
/* 2026-12-01: 转向"卡住检测" —— 只要还在转就一直等, 800ms 不动才算失败 */
static uint32_t s_turn_prog_ms  = 0;
static float    s_turn_last_yaw = 0.0f;
#define NAV_TURN_STUCK_MS   800u
#define NAV_TURN_HARD_MS    20000u   /* 7s 转不到位就判失败 (原来 4s: 转向降到 0.9 后 180 度要 4.1s, 必然误判) */
static uint32_t s_turn_ms = 0;

/* 转到位后的「停稳驻留」: 命令零速度, 等实际反馈速度真的归零并保持一小段时间,
   才允许开始平移。
   避免「还在转就起步」: 转向残余 + 平移叠加时, 麦轮侧向刮地, 而这段滑移在
   里程计里完全看不见 (fb_vx/fb_vy 只反映轮子转速, 不反映车体侧滑)。
   2026-11-21 实测: 单腿直线误差 0mm, 组合整圈物理偏差 115mm, 怀疑点即此过渡。 */
#define NAV_SETTLE_WAIT_MS   200u    /* G11: 300->100, shorter dwell per waypoint */
#define NAV_SETTLE_MAX_EXTRA 600u    /* 最长再等多久(卡住也不无限等) */
#define NAV_SETTLE_V       0.003f  /* m/s,   平移速度归零阈值 */
#define NAV_SETTLE_WZ        0.03f   /* rad/s, 角速度归零阈值 */
uint16_t g_nav_settle_ms = NAV_SETTLE_WAIT_MS;
static uint8_t  s_turn_phase   = 0;  /* 0=需要对准  1=停稳驻留中  2=已放行可平移 */
#define NAV_R1_N   17
static uint8_t rt_line = 0;                    /* G66: R1 直线模式标记 */
static uint8_t s_is_task_now = 1;              /* G66: 当前航点是否任务点 */
static const uint8_t s_r1_task[NAV_R1_N];      /* G66: R1 任务点标记（定义在文件后部） */
static uint32_t s_settle_ms    = 0;  /* 最近一次检测到静止的时刻 */
static uint32_t s_settle_t0    = 0;  /* 进入停稳驻留的时刻 */

void Nav_ManualKick(void) { s_manual_tick = Tick; }

/* G4 2026-11-30: <<v>> must fully take over from ANY route / dock / ALIGN.
   Old code only set g_nav_state = NAV_MANUAL; a stale line route
   (s_route_on stays 1 until DONE) and an armed dock could survive, so the
   car sometimes kept turning even after <<v 0 0 0>>. */
void Nav_ManualOverride(void)
{
    g_nav_state       = NAV_MANUAL;
    s_route_on        = 0;
    s_route_mode_restore();
    s_route_settle_ms = 0;
    g_force_strafe    = 0;
    s_wpn = 0;  s_wpi = 0;
    s_turn_ms    = 0;
    s_yawfz_t0   = 0;
    s_turn_phase = 0;
    s_dock_on    = 0;
    s_line_final_yaw = 999.0f;
    Nav_ManualKick();
}
void Nav_SetManualWd(uint8_t on) { g_nav_manual_wd = on ? 1 : 0; }

/* 增益 */
static float s_kp_pos = 6.00f;
static float s_kd_pos = 0.00f;
static float s_kp_yaw = 4.00f;
static float s_kd_yaw = 0.00f;
/* 2026-12-01: 航向积分。纯 P 环会留 0.4 度稳态偏差 -> 每米横移 7mm (往返 25mm) */
static float s_yaw_i    = 0.00f;
/* 2026-12-01: 1 = 每个拐点都停车转正(不再摆尾过弯) */
static uint8_t s_all_stop = 0;
/* 2026-12-01: 航线整体偏置(mm), <<Q>> 现场调 */
static float s_route_dx = 0.0f;
/* 2026-12-01: 大角度掉头前的倒退量(mm) 与执行状态 */
static float   s_backoff_mm   = 0.0f;
/* 2026-12-01: 1 = 平移相不用横移纠偏, 改成航向偏置斜切回线 */
static uint8_t s_no_strafe    = 1;
/* 2026-12-01: 圆角转弯的航向提前量, 由 Nav_Update 每拍算一次 */
static float   s_lead         = 0.0f;
static uint8_t s_backing      = 0;
static float   s_bo_x = 0.0f, s_bo_y = 0.0f;
static float s_route_dy = 0.0f;
#define NAV_KI_YAW     1.0f      /* 积分增益 (1/s^2) */
#define NAV_YW_I_MAX   0.25f     /* 积分项限幅 rad/s */

/*-----------------------------------------------------------------*/
static void s_cell_to_xy(int r, int c, float *x, float *y)
{
    *x = ((float)c + 0.5f) * MAP_CELL_MM;
    *y = ((float)(MAP_N - 1 - r) + 0.5f) * MAP_CELL_MM;
}

static void s_xy_to_cell(float x, float y, int *r, int *c)
{
    int cc = (int)(x / MAP_CELL_MM);
    int rr = (MAP_N - 1) - (int)(y / MAP_CELL_MM);
    if (cc < 0) cc = 0;  if (cc > MAP_N - 1) cc = MAP_N - 1;
    if (rr < 0) rr = 0;  if (rr > MAP_N - 1) rr = MAP_N - 1;
    *r = rr;  *c = cc;
}

/* 从 (r,c) 往外找最近的可行格 */
static uint8_t s_find_free(int *r, int *c)
{
    int rad, dr, dc;
    if (Map_Free(*r, *c)) return 1;
    for (rad = 1; rad <= 6; rad++)
    {
        for (dr = -rad; dr <= rad; dr++)
        {
            for (dc = -rad; dc <= rad; dc++)
            {
                if (Map_Free(*r + dr, *c + dc))
                {
                    *r += dr;  *c += dc;
                    return 1;
                }
            }
        }
    }
    return 0;
}

/* 两点之间能否直线通过 (按 0.25 格步长采样) */
static uint8_t s_los(float x0, float y0, float x1, float y1)
{
    float dx = x1 - x0, dy = y1 - y0;
    float len = sqrtf(dx * dx + dy * dy);
    int n = (int)(len / (MAP_CELL_MM * 0.25f)) + 1;
    int i, r, c;
    for (i = 0; i <= n; i++)
    {
        float t = (float)i / (float)n;
        s_xy_to_cell(x0 + dx * t, y0 + dy * t, &r, &c);
        if (!Map_Free(r, c)) return 0;
        /* footprint-aware: 不依赖 Map_Free 内部实现, 显式要求中心线
           到最近不可走格 >= 4 格(200mm) > 车半宽 137.5mm */
        if (Map_Dist(r, c) < NAV_LOS_CLEAR) return 0;
    }
    return 1;
}

/*-----------------------------------------------------------------*/
/* axis-aligned LOS: only horizontal or vertical segments are allowed.
   2026-11-29: planning layer must not emit diagonal legs, otherwise
   yaw-follow modes drive the car along a 2..24 deg tilted direction. */
static uint8_t s_los_axis(float x0, float y0, float x1, float y1)
{
    float dx = x1 - x0, dy = y1 - y0;
    if (fabsf(dx) > 0.5f && fabsf(dy) > 0.5f) return 0;
    return s_los(x0, y0, x1, y1);
}

void Nav_Init(void)
{
    int r, c;
    Map_Init();

    /* 默认车放在下方启停区内侧 (row44, col44) = (2225,175).
       原来用 (45,45)=(2275,125), 车体 275mm 会压出场地边界 12.5mm. */
    r = 44;  c = 44;
    s_cell_to_xy(r, c, &g_pose.x, &g_pose.y);
    g_pose.yaw = NAV_YAW_INIT;          /* 初始车头朝地图上方(+y) */
    s_yaw_off  = NAV_YAW_INIT;
    s_yaw_t    = NAV_YAW_INIT;
    g_nav_state = NAV_IDLE;
    s_wpn = 0;  s_wpi = 0;
}

void Nav_ResetPose(uint8_t row, uint8_t col)
{
    s_cell_to_xy(row, col, &g_pose.x, &g_pose.y);
    Attitude_ZeroYaw();                 /* 摆车时车头须朝地图上方 */
    /* 2026-12-01: 直读欧拉角模式下 Attitude_ZeroYaw() 是空的(下个 5ms 就被
       欧拉角覆盖), 必须按当前欧拉角反算基准, 否则 <<q>> 报的朝向与实际差一个
       euler 值 —— 摆正了也会斜着跑。 */
    s_yaw_off  = Attitude_WrapPi(NAV_YAW_INIT - g_att.yaw);
    g_pose.yaw = NAV_YAW_INIT;
    s_yaw_t    = NAV_YAW_INIT;
    __disable_irq();
    g_nav_state = NAV_IDLE;
    s_wpn = 0;  s_wpi = 0;
    s_route_on = 0;  g_force_strafe = 0;   /* 重置位姿同时停掉路线 */
    __enable_irq();
    Chassis_Hold();
}

/* 带朝向的重置: yaw_deg 是车的【真实】车头角 (0=右 90=上 -90=下 180=左).
   摆车不正时用它把真实朝向告诉软件, 否则整条路线会整体旋转。 */
void Nav_ResetPoseTo(uint8_t row, uint8_t col, float yaw_deg)
{
    float ya = yaw_deg * 0.0174532925f;
    Nav_ResetPose(row, col);
    __disable_irq();
    s_yaw_off = Attitude_WrapPi(ya - g_att.yaw);
    g_pose.yaw = ya;
    s_yaw_t   = ya;
    __enable_irq();
}

/* 按【毫米坐标】设位姿: 比 <<r row col>> 精确, 可让车中心停在任意点
   (例如启停区真正的中心 (2250,150) 不在任何格心上). */
void Nav_SetPoseMm(float x_mm, float y_mm, float yaw_deg)
{
    float ya = yaw_deg * 0.0174532925f;
    __disable_irq();
    g_pose.x = x_mm;
    g_pose.y = y_mm;
    Attitude_ZeroYaw();
    s_yaw_off = Attitude_WrapPi(ya - g_att.yaw);
    g_pose.yaw = ya;
    s_yaw_t   = ya;
    s_wpn = 0;  s_wpi = 0;
    s_turn_ms = 0;
    s_route_on = 0;  g_force_strafe = 0;
    __enable_irq();
    g_nav_state = NAV_IDLE;
    Chassis_Hold();
}

/* 相对当前角度再转 deg 度(正=逆时针). 用于连续转向测试, 例如 <<A 90>> x16 = 4 圈. */
void Nav_RotateBy(float deg)
{
    float cur = g_pose.yaw * 57.29578f;
    Nav_RotateTo(cur + deg);
}

/* 原地转到指定角度(度), 不移动. 进 NAV_ALIGN 状态, 转到位后自动回 IDLE. */
/* 2026-12-04: 路线中途的到点朝向: 原地转到 deg, 完成后自动回到路线推进(不结束路线) */
void Nav_AlignMid(float deg)
{
    s_mid_align = 1;
    Nav_RotateTo(deg);
}

void Nav_RotateTo(float deg)
{
    Nav_SetDockYaw(deg);
    s_turn_ms = 0;
    g_nav_state = NAV_ALIGN;
}
/* 2026-12-04: aligncancel —— 放弃"到点朝向"的原地对准。
   不破坏航线: 有航线就回 NAV_RUN(由 s_pause 决定要不要立刻走), 否则停车。 */
void Nav_AlignCancel(void)
{
    s_dock_on   = 0;
    s_mid_align = 0;
    s_turn_ms   = 0;
    Chassis_Hold();
    if (g_nav_state == NAV_ALIGN)
        g_nav_state = s_route_on ? NAV_RUN : NAV_DONE;
}

void Nav_Stop(void)
{
    g_nav_state = NAV_IDLE;
    s_yawfz_t0 = 0;
    s_wpn = 0;  s_wpi = 0;
    s_turn_ms = 0;
    s_line_final_yaw = 999.0f;
    s_route_on = 0;  g_force_strafe = 0;
    s_route_mode_restore();
    Chassis_Hold();
}

/**
  * @brief  设定到点后对准的朝向
  * @param  deg  地图坐标角度(度): 0=右(+x) 90=上(+y) 180/-180=左 -90=下
  *              传 999 或超出 +-360 表示取消
  */
void Nav_SetDockYaw(float deg)
{
    if (deg < -360.0f || deg > 360.0f)
    {
        s_dock_on = 0;
        s_line_final_yaw = 999.0f;   /* G4: cancelling dock also drops pending final dock */
        return;
    }
    while (deg > 180.0f)  deg -= 360.0f;
    while (deg < -180.0f) deg += 360.0f;
    s_dock_yaw = deg * 0.0174532925f;
    s_dock_on  = 1;
}

void Nav_SetGains(float kp, float kd, float kpy, float kdy)
{
    if (kp  > 0.0f) s_kp_pos = kp;
    if (kd >= 0.0f) s_kd_pos = kd;
    if (kpy > 0.0f) s_kp_yaw = kpy;
    if (kdy >= 0.0f) s_kd_yaw = kdy;
}

void Nav_GetGains(float *kp, float *kd, float *kpy, float *kdy)
{
    *kp = s_kp_pos;  *kd = s_kd_pos;
    *kpy = s_kp_yaw; *kdy = s_kd_yaw;
}

/*-----------------------------------------------------------------*
 *  里程计: 四轮正解 + yaw, 5ms 积分
 *-----------------------------------------------------------------*/
void Odom_Update(void)
{
    float c = cosf(g_pose.yaw);
    float s = sinf(g_pose.yaw);
    float vx = g_chassis.fb_vx * g_odom_scale;
    float vy = g_chassis.fb_vy * g_odom_scale;

#if NAV_ACC_FUSE
    {
        float ax = -g_att.acc[0];                  /* 车体前后轴，前进为负 */
        s_acc_lp[0] += 0.02f * (ax - s_acc_lp[0]); /* 低通追重力+零偏 */
        float ahp = ax - s_acc_lp[0];              /* 高通后 = 运动加速度 */
        s_va[0] += ahp * 0.005f;                   /* 段内积分成速度 */
        vx = 0.75f * vx + 0.25f * s_va[0];         /* G37: 更信加计，压打滑累积 */
        s_va[0] += 0.05f * (g_chassis.fb_vx * g_odom_scale - s_va[0]);  /* 泄漏防漂 */
    }
#endif

    g_pose.x += (vx * c - vy * s) * 5.0f;       /* 0.005s * 1000mm/m */
    g_pose.y += (vx * s + vy * c) * 5.0f;
    /* yaw 漂移补偿: 基准每秒再转 s_yaw_trim 弧度 (<<K 度/秒>>) */
    if (s_yaw_trim != 0.0f)
        s_yaw_off = Attitude_WrapPi(s_yaw_off + s_yaw_trim * 0.005f);
    g_pose.yaw = Attitude_WrapPi(g_att.yaw + s_yaw_off);
}

/*-----------------------------------------------------------------*
 *  跟随: 车头对准段方向, 拐点先原地转向再前进
 *-----------------------------------------------------------------*/

/*=================================================================
 *  按转向策略挑选本段目标航向
 *  mode 2: 车头跟随段方向 (原行为)
 *  mode 1: 段方向与当前车头差 >100 度才转, 否则锁车头直接平移
 *          (90 度拐弯用横移代替 -> 少一半转向, 也就少一半转向打滑)
 *  mode 0: 永不转, 全程锁定进入本次规划时的车头
 *  g_force_strafe 优先: 该段强制横移
 *=================================================================*/
static float s_yaw_pick(float seg_yaw)
{
    if (g_force_strafe) return s_yaw_lock;
    if (g_yaw_mode == 0) return s_yaw_lock;
    if (g_yaw_mode == 1)
    {
        float e = Attitude_WrapPi(seg_yaw - g_pose.yaw);
        return (fabsf(e) > 1.745f) ? seg_yaw : s_yaw_lock;   /* >100 度才转 */
    }
    return seg_yaw;
}

/* 段航向: 从段起点指向段终点 (世界系, rad) */
static float s_seg_yaw(float x0, float y0, float x1, float y1)
{
    float dx = x1 - x0, dy = y1 - y0;
    if (dx * dx + dy * dy < 1.0f) return s_yaw_t;   /* 段长<1mm 保持原航向 */
    return atan2f(dy, dx);
}

/* 2026-12-01: 算"这一段走完还要拐多少度", 供拐前减速用 */
static void s_turn_ahead_update(void)
{
    s_turn_ahead = 0.0f;
    if (s_wpi + 1 < s_wpn)
    {
        float a1 = atan2f(s_wpy[s_wpi] - s_seg_y0, s_wpx[s_wpi] - s_seg_x0);
        float a2 = atan2f(s_wpy[s_wpi + 1] - s_wpy[s_wpi],
                          s_wpx[s_wpi + 1] - s_wpx[s_wpi]);
        s_turn_ahead = Attitude_WrapPi(a2 - a1);
    }
}

/* 推进到下一航点: 新段起点=刚过的航点, 更新段航向 */
static void s_wp_next(void)
{
    s_mid_align = 0;      /* 防御: 推进新航点时清掉中途对准标志 */
    s_turn_phase = 0;
    s_settle_ms  = 0;
    s_settle_t0  = 0;
    s_leg_close();
    s_wpi++;
    g_nav_wp_index = s_wpi;
    if (s_wpi >= s_wpn)
    {
        s_wpn = 0;
        Chassis_Hold();
        /* G4: the line-mode final dock is armed HERE, at the real end of the
           route, not at route start (F3 used to arm it from tick 1, so a
           false early finish immediately entered NAV_ALIGN and spun). */
        if (s_line_final_yaw < 360.0f)
        {
            float dyaw = s_line_final_yaw;
            s_line_final_yaw = 999.0f;      /* one-shot */
            Nav_SetDockYaw(dyaw);
        }
        if (s_dock_on)
        {
            s_turn_ms = 0;                 /* fresh timeout for the final turn */
            g_nav_state = NAV_ALIGN;
            return;
        }
        g_nav_state = NAV_DONE;
        return;
    }
    s_yaw_i = 0.0f;                 /* 2026-12-01: 新段, 积分清零 */
    s_backing = 0;
    s_seg_x0 = s_wpx[s_wpi - 1];
    s_seg_y0 = s_wpy[s_wpi - 1];
    s_leg_begin();

    /* 最后一段若是「短段」(<= NAV_SHORT_MM): 不强制车头对准段方向,
       锁定进入该段时的朝向, 纯平移到位.
       理由: 麦轮可任意方向平移; 到点拍照/扫码/放置往往不需要特定朝向,
       为 50mm 的横移原地转 90 度既慢又容易过冲(实测在扫码区白转一大圈).
       长段仍按段方向走: 侧向长时间横移麦轮打滑大, 里程计误差会累积.
       若确实需要到点朝向, 用 <<f 角度>> 指定, 到点后会自动对准. */
    {
        float sy = s_seg_yaw(s_seg_x0, s_seg_y0, s_wpx[s_wpi], s_wpy[s_wpi]);
        if (s_wpi + 1 >= s_wpn)
        {
            float lx = s_wpx[s_wpi] - s_seg_x0;
            float ly = s_wpy[s_wpi] - s_seg_y0;
            if (lx * lx + ly * ly <= NAV_SHORT_MM * NAV_SHORT_MM)
                sy = g_pose.yaw;         /* 末段短: 纯平移 */
        }
        s_yaw_t = s_yaw_pick(sy);
    }
    s_turn_ahead_update();
}

/* 2026-11-30: 到点停车判定。
   原来这里用的是 s_wpx[s_wpi] 的任务标记 = 本段的【终点】, 而这几个分支是在
   【段首】执行的 -> 车在每个十字的前一个节点停车转向, 到了十字本身反而被带过。
   实车日志: 停车段耗时 ~5.1s / 带过段 ~3.1s, 且带过段 yaw_dev 有 +4~5 度
   (边走边转), 正好对上。改成"刚到达的那个航点"(s_wpi - 1): 该停的站停,
   纯拐点继续带过。单点导航 <<p>> 没有任务表 -> 每个航点都停。 */
static uint8_t s_stop_at(uint8_t wpi)
{
    if (!rt_line) return 1;
    if (wpi == 0) return 0;
    return s_wtask[wpi - 1];
}

/* 2026-12-01: 判断"正在去的那一站"本身是不是停靠点。
   s_stop_at(wpi) 返回的是【刚离开的那一站】(决定出发时要不要原地对准);
   这里要看【目的地】(决定这一段要不要圆角过渡 / 能不能中途停车)。
   两者混用会出大问题: 从停靠点出发的那一段被当成"任务段", 中途一歪就停车。 */
static uint8_t s_dest_stop(void)
{
    if (!rt_line) return 1;
    if (s_wpi >= s_wpn) return 0;
    return s_wtask[s_wpi] ? 1 : 0;
}

/* 2026-12-04: arrive-tol 到点判据。
   分三档: 末点最严(5mm) / 任务站 12mm(要停车做动作, 停准一点) /
   普通拐点 40mm(太小会以 0.19m/s 冲过头, 反而更不准)。 */
static float s_arrive_tol(void)
{
    if (s_wpi + 1u >= s_wpn) return NAV_FINAL_MM;
    if (s_wtask[s_wpi])      return NAV_TASK_MM;
    return NAV_ARRIVE_MM;
}

void Nav_Update(void)
{
    float ex, ey, d, c, s, bx, by, vx, vy, wz, yaw_err, vlim, vn;

    if (g_nav_state == NAV_MANUAL)
    {
        if (g_nav_manual_wd && (uint32_t)(Tick - s_manual_tick) > NAV_MANUAL_TIMEOUT_MS)
            g_nav_state = NAV_IDLE;             /* 手动超时自动停 */
        else
            return;
    }

    /* ---- IMU 失效保护: yaw 已不可信, 自动导航一律立刻停车 ----
       手动模式(v) 不受影响, 因为它只用车体速度, 不依赖 yaw. */
    if (g_imu_dead && (g_nav_state == NAV_RUN || g_nav_state == NAV_ALIGN))
    {
        Chassis_Hold();
        g_nav_fail_why = 1;
        g_nav_state = NAV_FAIL;
        s_turn_ms = 0;
        return;
    }

    /* ---- H3: 航向反馈冻结保护 (2026-11-30) ----
       本函数在 TIM4 中断里, 不能 printf; 告警由 Nav_RoutePoll() 打印。 */
    if (g_nav_state == NAV_RUN)
    {
        if (fabsf(g_chassis.fb_wz) > NAV_YAWFZ_WZ_MIN &&
            fabsf(g_att.yaw_rate) < NAV_YAWFZ_RATE_MAX)
        {
            if (s_yawfz_t0 == 0u) s_yawfz_t0 = Tick;
            else if ((uint32_t)(Tick - s_yawfz_t0) > NAV_YAWFZ_MS)
            {
                s_yawfz_t0 = 0;
                Chassis_Hold();
                g_nav_fail_why = 5;
                g_nav_state = NAV_FAIL;
                s_turn_ms = 0;
                return;
            }
        }
        else s_yawfz_t0 = 0;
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

        if (!s_task_busy && (uint32_t)(Tick - g_nav_main_beat) > NAV_MAIN_STALL_MS) bad = 8;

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

        /* 车真在平移(|fb_vx|/|fb_vy| 有量)却一直转不过去 -> 已经不在跟航向了。
           原地对准阶段 fb_vx/vy 接近 0, 不会被误判。 */
        if (!s_backing &&
            (fabsf(g_chassis.fb_vx) > 0.02f || fabsf(g_chassis.fb_vy) > 0.02f) &&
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

    /* ---- 2026-12-01: 大角度掉头前先倒退 <<B mm>> ----
       目的: 原地转的扫掠圆心压在物料上会碰, 先退开一段再转。 */
    if (g_nav_state == NAV_RUN && s_is_task_now && s_turn_phase == 0 &&
        s_backoff_mm > 0.0f && fabsf(Attitude_WrapPi(s_yaw_t - g_pose.yaw)) > 2.60f)
    {
        if (!s_backing)
        {
            s_backing = 1;
            s_bo_x = g_pose.x;  s_bo_y = g_pose.y;
        }
        else
        {
            float bx = g_pose.x - s_bo_x, by = g_pose.y - s_bo_y;
            if (sqrtf(bx * bx + by * by) >= s_backoff_mm)
            {
                s_backing = 0;
                Chassis_Hold();
                s_turn_ms = 0;
                return;
            }
            Chassis_SetBodyVel(-0.12f, 0.0f, 0.0f);   /* 沿当前航向倒车 */
            return;
        }
    }
    else if (s_turn_phase != 0) s_backing = 0;

    /* ---- 到点后对准指定朝向 ---- */
    if (g_nav_state == NAV_ALIGN)
    {
        s_yaw_dbg = s_dock_yaw;          /* G4: telemetry = real dock target */
        yaw_err = Attitude_WrapPi(s_dock_yaw - g_pose.yaw);
        wz = s_kp_yaw * yaw_err - s_kd_yaw * g_att.yaw_rate;
        /* 0.030 rad = 1.72 度, 太松: 实测总停在 1.5 度左右.
           收到 0.0087 rad = 0.5 度 */
        if (fabsf(yaw_err) < 0.0350f)   /* 原 0.0087(0.5°) -> 2°, 避免最后几度转不动卡死 */
        {
            s_turn_ms = 0;
            Chassis_Hold();
            s_dock_on = 0;                  /* 关键: 对准完成必须清掉, 否则后续任务事件被挂起 */
            if (s_mid_align)
            {
                s_mid_align = 0;
                g_nav_state = NAV_RUN;      /* 中途对准完成: 回路线推进 */
            }
            else
            {
                g_nav_state = NAV_DONE;     /* 路线终点对准 */
            }
            return;
        }
        if (wz >  s_turn_wz_max) wz =  s_turn_wz_max;
        if (wz < -s_turn_wz_max) wz = -s_turn_wz_max;
        /* 死区补偿: 与运行段的转向分支保持一致。
           尾段 wz = 4.0 * err, 差 0.5 度时只有 0.035 rad/s, 麦轮静摩擦转不动,
           会一直等到 NAV_TURN_TIMEOUT_MS 判 why=2 失败 (180 度对准必踩)。 */
        if (fabsf(wz) < NAV_TURN_MIN_WZ)
            wz = (yaw_err > 0.0f) ? NAV_TURN_MIN_WZ : -NAV_TURN_MIN_WZ;
        if (s_turn_ms == 0)
        {
            s_turn_ms = Tick;
            s_turn_prog_ms  = Tick;
            s_turn_last_yaw = g_pose.yaw;
        }
        else
        {
            float dy = fabsf(Attitude_WrapPi(g_pose.yaw - s_turn_last_yaw));
            if (dy > 0.02f) { s_turn_prog_ms = Tick; s_turn_last_yaw = g_pose.yaw; }
            if ((uint32_t)(Tick - s_turn_prog_ms) > NAV_TURN_STUCK_MS ||
                (uint32_t)(Tick - s_turn_ms)      > NAV_TURN_HARD_MS)
            {
                /* 2026-12-04: align-fail —— 站内原地对准转不动(麦轮打滑/
                   压到东西)时, 不要判整圈 FAIL: 那会直接把全图任务终结。
                   放弃这次对准回 RUN, 由 Task_Poll 的 6s 兜底继续做动作。 */
                if (s_mid_align)
                {
                    Nav_AlignCancel();
                }
                else
                {
                    s_turn_ms = 0;
                    s_dock_on = 0;      /* 失败也要清, 否则到站事件永远发不出去 */
                    Chassis_Hold();
                    g_nav_fail_why = 2;
                    g_nav_state = NAV_FAIL;
                }
                return;
            }
        }
        Chassis_SetBodyVel(0.0f, 0.0f, wz);
        return;
    }

    /* ---- 非运行态(IDLE/DONE/FAIL): 一律硬停, 不做航向保持 ----
       否则 s_yaw_t 保留上一段航向 + IMU 零偏漂移 -> 持续输出 wz -> 车原地自转 */
    if (g_nav_state != NAV_RUN || s_wpn == 0)
    {
        s_turn_phase = 0;
        Chassis_Hold();
        return;
    }

    /* ================= 模式 3: 纯追踪圆弧过渡 =================
       不停车、不原地转: 在路径上取「前瞻点」(车投影点前方 s_carrot_mm 处),
       车朝它走, 转角大时自动降速。前瞻点越过拐点后自动切下一段,
       于是拐角被走成圆弧而不是「停下-转-再走」。
       注意: 圆弧会切到路径内侧, 窄通道里慎用。 */
    /* ================= mode 3: point-to-point + turn at waypoint =================
       G10: 采用省赛 GO_To(x,y,dyaw) 的语义，不做连续纯追踪。
       1) 直行段：车头锁「上一段方向」（一定是 0/90/180），只朝航点平移；
       2) 剩余 <= NAV_TURN_LATE_MM(100mm) 才甩头对准本段方向；
       3) 推进 = 位置到位(NAV_ARRIVE_MM) && 角度到位(5deg)：到点转完才走下一段。
       这样转向集中在航点前 100mm，不会整段斜走，也不会锁在 45 度中间角。 */
    if (g_yaw_mode == 3)
    {
        float ux, uy, ul, lx, ly, fx, fy, fd, seg_yaw, yaw_ref, ye;

        ux = s_wpx[s_wpi] - s_seg_x0;
        uy = s_wpy[s_wpi] - s_seg_y0;
        ul = sqrtf(ux * ux + uy * uy);
        if (ul < 1.0f) { ul = 1.0f; ux = 1.0f; uy = 0.0f; }
        ux /= ul;  uy /= ul;
        seg_yaw = atan2f(uy, ux);

        fx = s_wpx[s_wpi] - g_pose.x;
        fy = s_wpy[s_wpi] - g_pose.y;
        fd = sqrtf(fx * fx + fy * fy);

        /* new leg -> lock the PREVIOUS leg direction (never the live heading,
           which may still be mid-turn at 45 deg) */
        if (s_split_wpi != s_wpi)
        {
            s_split_wpi = s_wpi;
            if (s_wpi >= 2)
            {
                float px = s_wpx[s_wpi - 1] - s_wpx[s_wpi - 2];
                float py = s_wpy[s_wpi - 1] - s_wpy[s_wpi - 2];
                s_lock_yaw = (px * px + py * py > 1.0f) ? atan2f(py, px) : seg_yaw;
            }
            else s_lock_yaw = seg_yaw;
        }

        yaw_ref = (fd > NAV_TURN_LATE_MM) ? s_lock_yaw : seg_yaw;
        ye = Attitude_WrapPi(yaw_ref - g_pose.yaw);
        wz = s_kp_yaw * ye - s_kd_yaw * g_att.yaw_rate;
        if (wz >  s_turn_wz_max) wz =  s_turn_wz_max;
        if (wz < -s_turn_wz_max) wz = -s_turn_wz_max;
        s_yaw_dbg = yaw_ref;

        /* translation target = the waypoint itself (point-to-point) */
        lx = fx;
        ly = fy;
        c = cosf(g_pose.yaw);
        s = sinf(g_pose.yaw);
        bx = ( lx * c + ly * s) * 0.001f;
        by = (-lx * s + ly * c) * 0.001f;

        /* braking envelope on distance-to-waypoint */
        vlim = sqrtf(2.0f * g_nav_a_dec * fd * 0.001f);
        if (vlim > s_nav_vmax) vlim = s_nav_vmax;
        if (vlim < 0.10f)      vlim = 0.10f;

        vx = s_kp_pos * bx - s_kd_pos * g_chassis.fb_vx;
        vy = s_kp_pos * by - s_kd_pos * g_chassis.fb_vy;
        vn = sqrtf(vx * vx + vy * vy);
        if (vn > vlim && vn > 0.0001f)
        {
            vx = vx * vlim / vn;
            vy = vy * vlim / vn;
        }

        /* arrive = position AND heading (turn finished) */
        if (fd <= NAV_ARRIVE_MM &&
            fabsf(Attitude_WrapPi(seg_yaw - g_pose.yaw)) <= 0.0873f)
        {
            s_wp_next();
            return;
        }

        Chassis_SetBodyVel(vx, vy, wz);
        return;
    }

    /* ---- 航向环: 目标 = 当前段方向 (仅运行段工作) ---- */
    s_yaw_dbg = s_yaw_t;                  /* G4: telemetry = real heading target */
    /* G66: 任务点判定 —— 只有任务点才停车转向 */
    s_is_task_now = 1;
    if (rt_line) s_is_task_now = s_stop_at(s_wpi);
    if (s_all_stop) s_is_task_now = 1;

    /* 2026-12-03: 到站任务期间暂停推进(保持 RUN, 放行后从当前段继续) */
    if (s_pause && g_nav_state == NAV_RUN)
    {
        /* 2026-12-04: pause-sc —— 驻车期间把 S 曲线状态清零,
           放行时不会一下跳到上次的 0.75m/s(轮子空转/打滑, 里程计还看不见) */
        s_v_cmd = 0.0f;
        Chassis_Hold();
        return;
    }   /* <<J 1>>: 所有拐点都停车转正 */

    /* 2026-12-01: 圆角转弯 —— 拐点前 600mm 内把目标航向从本段方向渐变到下一段,
       车就会沿一条圆弧过去。停靠点(s_is_task_now=1)不渐变, 那里必须停正。 */
    s_lead = 0.0f;
    if (s_no_strafe && s_turn_ahead != 0.0f && !s_dest_stop() && s_wpi + 1 < s_wpn)
    {
        float ldx = s_wpx[s_wpi] - g_pose.x;
        float ldy = s_wpy[s_wpi] - g_pose.y;
        /* 2026-12-01: 弧半径 ≈ 提前量/1.6。600mm -> 380mm 太大,
           改成 320mm -> 弧半径约 200mm, 刚好在 400mm 通道里贴住拐点。 */
        float ldk = 1.0f - sqrtf(ldx * ldx + ldy * ldy) / 320.0f;
        if (ldk < 0.0f) ldk = 0.0f;
        if (ldk > 1.0f) ldk = 1.0f;
        s_lead = s_turn_ahead * ldk;
    }

    yaw_err = Attitude_WrapPi(s_yaw_t - g_pose.yaw);
    wz = s_kp_yaw * yaw_err - s_kd_yaw * g_att.yaw_rate;

    /* 2026-12-01: 航向小积分。只在"正在平移"(phase 2)且偏差小于 8.6 度时累加,
       大角度转向/对准阶段清零, 避免积分饱和。作用: 把 0.4 度的稳态偏差压到 0。 */
    if (s_turn_phase == 2 && fabsf(yaw_err) < 0.15f)
    {
        s_yaw_i += yaw_err * NAV_KI_YAW * 0.005f;
        if (s_yaw_i >  NAV_YW_I_MAX) s_yaw_i =  NAV_YW_I_MAX;
        if (s_yaw_i < -NAV_YW_I_MAX) s_yaw_i = -NAV_YW_I_MAX;
    }
    else s_yaw_i = 0.0f;
    wz += s_yaw_i;

    /* G51: 第一段（出启停区）斜向平移 —— 车头不动、不原地转。
       车长 270，转到斜角后包围盒会超出启停区角落，所以这一段保持车头,
       用 vx+vy 合成直接平移出去。后续段恢复正常 mode2。 */
    /* G51 只对航线模式(第一段斜着出启停区)生效。2026-12-01: 单点 <<p>> 反向时
       第一个航点也在脚下, 以前也被这条锁住车头 -> 倒车 180 度 -> why=9 停车。 */
    if (s_wpi == 1 && rt_line)
    {
        s_turn_phase = 2;      /* 直接进入平移相 */
        wz = 0.0f;             /* 不转车头 */
    }

    /* ---- 拐点状态机: 0=需要对准  1=停稳驻留  2=已放行(之后连续平移) ---- */
    {
        /* 2026-12-01: no-strafe 下航向偏置会主动让车斜切回线(最多 8 度), 门槛放宽到 15 度 */
        float gate = s_no_strafe ? 0.26f : NAV_TURN_GATE;
        /* 判据要用"含圆角提前量"的目标, 否则 90 度的提前转向会被当成"歪了",
           状态机退出平移相 -> 横移纠偏接管 -> 车一边横移一边转 = 绕拐点半圆。 */
        /* 2026-12-01: 只有"终点是停靠点"的段才允许"歪了就停车对准"。
           带过的段一旦复位, 车会中途停车重新对准, 圆角提前转向全废
           (实测: 车头一直保持 180 度, 越过拐点才开始转)。 */
        if (s_turn_phase != 0 && s_dest_stop() &&
            fabsf(Attitude_WrapPi(s_yaw_t + s_lead - g_pose.yaw)) > gate)
            s_turn_phase = 0;
    }              /* 平移中航向跑偏过大 -> 重新停下对准 */

    if (s_turn_phase == 0 && s_is_task_now)
    {
        if (fabsf(yaw_err) > NAV_TURN_GATE ||
            fabsf(g_att.yaw_rate) > NAV_TURN_SETTLE_RATE)
        {
            /* 限速: 四轮同时最大出力电流峰值大, 且麦轮原地转易打滑 */
            if (wz >  s_turn_wz_max) wz =  s_turn_wz_max;
            if (wz < -s_turn_wz_max) wz = -s_turn_wz_max;

            /* 死区补偿: 角度还差得多时保证最小角速度, 否则麦轮静摩擦会让它卡在最后几度 */
            if (fabsf(yaw_err) > NAV_TURN_GATE && fabsf(wz) < NAV_TURN_MIN_WZ)
                wz = (yaw_err > 0.0f) ? NAV_TURN_MIN_WZ : -NAV_TURN_MIN_WZ;

            /* 超时: 转不动就判失败, 绝不无限转。2026-12-01: 按起始角度给足时间,
               否则 180 度掉头(实测 3.5s)会正好撞上固定 3.5s 的阈值。 */
            if (s_turn_ms == 0)
            {
                s_turn_ms = Tick;
                s_turn_prog_ms  = Tick;
                s_turn_last_yaw = g_pose.yaw;
            }
            else
            {
                float dy = fabsf(Attitude_WrapPi(g_pose.yaw - s_turn_last_yaw));
                if (dy > 0.02f) { s_turn_prog_ms = Tick; s_turn_last_yaw = g_pose.yaw; }
                if ((uint32_t)(Tick - s_turn_prog_ms) > NAV_TURN_STUCK_MS ||
                    (uint32_t)(Tick - s_turn_ms)      > NAV_TURN_HARD_MS)
                {
                    s_turn_ms = 0;
                    s_settle_ms = 0;  s_settle_t0 = 0;
                    Chassis_Hold();
                    g_nav_fail_why = 2;
                    g_nav_state = NAV_FAIL;
                    return;
                }
            }
            Chassis_SetBodyVel(0.0f, 0.0f, wz);
            return;
        }
        /* 角度和角速度都到位 -> 进入停稳驻留 */
        s_turn_phase = 1;
        s_settle_t0  = Tick;
        s_settle_ms  = Tick;
        s_turn_ms    = 0;
    }

    /* ---- 停稳驻留: 命令零速度, 等实际反馈速度真的归零, 并保持一小段时间 ----
       修 bug: 原来驻留结束后立刻把标志清 0, 下一周期又从头进入驻留,
       结果 120ms 里只有 5ms 在平移 -> 车几乎不动。改成 phase 2 放行后保持。 */
    if (s_turn_phase == 1 && s_is_task_now)
    {
        if (fabsf(g_chassis.fb_vx) > NAV_SETTLE_V ||
            fabsf(g_chassis.fb_vy) > NAV_SETTLE_V ||
            fabsf(g_chassis.fb_wz) > NAV_SETTLE_WZ)
            s_settle_ms = Tick;                     /* 还在动: 重新计时 */
        Chassis_SetBodyVel(0.0f, 0.0f, 0.0f);
        s_v_cmd = 0.0f;                  /* G19: stopped -> next leg ramps from 0 */
        if ((uint32_t)(Tick - s_settle_ms) < (uint32_t)g_nav_settle_ms &&
            (uint32_t)(Tick - s_settle_t0)  < ((uint32_t)g_nav_settle_ms + NAV_SETTLE_MAX_EXTRA))
            return;
        s_turn_phase = 2;                           /* 放行, 之后连续平移 */
    }

    /* ---- 误差 ---- */
    ex = s_wpx[s_wpi] - g_pose.x;
    ey = s_wpy[s_wpi] - g_pose.y;
    d  = sqrtf(ex * ex + ey * ey);
    /* ---- 2026-11-30: 本段走直程度采样(只取直段中部的有效区间) ---- */
    if (fabsf(g_att.yaw_rate) < 0.35f)      /* 正在甩头的采样丢掉 */
    {
        float lx = s_wpx[s_wpi] - s_seg_x0;
        float ly = s_wpy[s_wpi] - s_seg_y0;
        float ll = sqrtf(lx * lx + ly * ly);
        if (ll > 300.0f)
        {
            float t = ((g_pose.x - s_seg_x0) * lx + (g_pose.y - s_seg_y0) * ly) / ll;
            if (t > 150.0f && t < ll - 150.0f)
            {
                float ct = ((g_pose.x - s_seg_x0) * (-ly) +
                            (g_pose.y - s_seg_y0) * lx) / ll;
                float ye = Attitude_WrapPi(g_pose.yaw - s_yaw_t) * 57.29578f;
                if (fabsf(ct) > fabsf(s_leg_cross_max)) s_leg_cross_max = ct;
                if (fabsf(ye) > fabsf(s_leg_yaw_max))   s_leg_yaw_max   = ye;
            }
        }
    }

    /* ---- 到点/越过判据 ---- */
    if (d < s_arrive_tol())
    {
        /* G16: waypoint position reset (grid snapping).
           The car is at the waypoint; force the odometry pose to the exact
           waypoint coordinate so wheel-slip error does not accumulate over the
           route. Heading is NOT touched (IMU owns it). Provincial firmware does
           the same via GO_SetTaskPos(). */
        {
            /* G37: 软纠正。原先把坐标写死到航点，等于把"车其实没到"这件事掩盖掉，
               下一段继续偏。现在只拉 70%，且偏差 >80mm 时不纠正（那说明车真没到，
               强行改写只会让轨迹跳变）。 */
            float dx = s_wpx[s_wpi] - g_pose.x;
            float dy = s_wpy[s_wpi] - g_pose.y;
            if (fabsf(dx) < 80.0f && fabsf(dy) < 80.0f)
            {
                g_pose.x += 0.70f * dx;
                g_pose.y += 0.70f * dy;
            }
            s_va[0] = g_chassis.fb_vx * g_odom_scale;
        }
        s_wp_next();
        return;
    }
    if ((s_wpi + 1 < s_wpn) && s_wpi > 0)
    {
        float ux = s_wpx[s_wpi] - s_wpx[s_wpi - 1];
        float uy = s_wpy[s_wpi] - s_wpy[s_wpi - 1];
        float ul = sqrtf(ux * ux + uy * uy);
        if (ul > 1.0f)
        {
            ux /= ul;  uy /= ul;
            if (((-ex) * ux + (-ey) * uy) > NAV_PASS_MM)
            {
                s_wp_next();          /* 越过即推进, 不停车 */
                return;
            }
        }
    }

    /* ---- 世界 -> 车体 ---- */
    c = cosf(g_pose.yaw);
    s = sinf(g_pose.yaw);
    bx = ( ex * c + ey * s) * 0.001f;
    by = (-ex * s + ey * c) * 0.001f;

    /* ---- 位置环 + 速度阻尼 (vy 只做小的横向纠偏) ---- */
    vx = s_kp_pos * bx - s_kd_pos * g_chassis.fb_vx;
    vy = s_kp_pos * by - s_kd_pos * g_chassis.fb_vy;

    /* ---- 到点前按距离限速 (减速度 0.8 m/s^2) ---- */
    /* T: max allowed by braking。2026-12-01: 二阶斜坡停车会多走 v*a/(2*j),
       所以把这段余量从可用距离里扣掉(迭代一次足够)。 */
    {
        float am = g_nav_a_dec;
        float dj = (g_ch_acc_jerk > 0.2f) ? g_ch_acc_jerk : 0.2f;
        float de = d * 0.001f;
        float v0 = sqrtf(2.0f * am * (de > 0.001f ? de : 0.001f));
        float ex = v0 * am / (2.0f * dj);
        /* 2026-12-01: 余量最多扣掉一半。以前余量>d 时 de 被夹到 1mm,
           速度压到 0.055 m/s, 每段最后 200mm 蠕行 2 秒, 一圈白白多 30 秒。 */
        if (ex > de * 0.5f) ex = de * 0.5f;
        de -= ex;
        if (de < 0.001f) de = 0.001f;
        vlim = sqrtf(2.0f * am * de);
    }
    if (vlim > s_nav_vmax) vlim = s_nav_vmax;
    /* 2026-12-01: 拐前减速。0.75 m/s 下一段直线 1.3 秒就到了, 等到拐点再拐
       弧半径 625mm 会直接甩出 400mm 通道; 所以离拐点 350mm 且要拐 >45 度时先压到 0.25。 */
    if (d < NAV_CORNER_MM && fabsf(s_turn_ahead) > 0.7854f && vlim > NAV_CORNER_V)
        vlim = NAV_CORNER_V;
    /* G19: S-curve - limit the change of the speed command per 5ms tick */
    {
        float dv = NAV_JERK * 0.005f;                /* 0.02 m/s per tick at J=4 */
        if (vlim > s_v_cmd + dv)      vlim = s_v_cmd + dv;
        else if (vlim < s_v_cmd - dv) vlim = s_v_cmd - dv;
        if (vlim < 0.0f) vlim = 0.0f;
        s_v_cmd = vlim;
    }
    vn = sqrtf(vx * vx + vy * vy);
    if (vn > vlim && vn > 0.0001f)
    {
        vx = vx * vlim / vn;
        vy = vy * vlim / vn;
    }

    /* 2026-12-01: 不用横移纠偏。麦轮横移打滑, 里程计会虚增位移。
       改成把横向偏差折算成航向偏置(最多 8 度), 像汽车一样斜着切回线。
       首段(G51 出启停区的斜向平移)保持原样。 */
    if (s_no_strafe && s_turn_phase == 2 && s_wpi != 1)
    {
        float gx = s_wpx[s_wpi] - s_seg_x0;
        float gy = s_wpy[s_wpi] - s_seg_y0;
        float gl = sqrtf(gx * gx + gy * gy);
        /* 2026-12-04: nav.nearvy —— 到点前最后 NAV_NEAR_MM 允许正常二维纠偏。
           圆角提前转向会让车头在离拐点 60mm 时已经转了 70~80 度, 剩下的航点
           误差几乎全落在【车体横向】; 禁横移把 vy 置 0 后位置环两个方向都是 0,
           车就钉在离航点 50~60mm 处不动(仿真稳定复现; 实车表现为到拐点前不走)。
           最后 150mm 才放开, 长段依旧是"航向切回线", 不会累积横移漂移。 */
        vy = 0.0f;
        if (d < NAV_NEAR_MM)
        {
            vy = s_kp_pos * by;
        }
        else if (fabsf(bx) < 0.03f && fabsf(by) > 0.03f)
        {
            /* 2026-12-03 的兜底: 悬崖判据 0.06 -> 0.03, 不再卡在 59mm 处 */
            vy = s_kp_pos * by * 0.5f;
        }
        if (gl > 100.0f)
        {
            float ct = ((g_pose.x - s_seg_x0) * (-gy) +
                        (g_pose.y - s_seg_y0) * gx) / gl;
            float look = (d > 300.0f) ? d : 300.0f;
            float bias = -atanf(ct / look);
            float we;
            if (bias >  0.26f) bias =  0.26f;
            if (bias < -0.26f) bias = -0.26f;
            /* 2026-12-01: 圆角转弯 —— 拐点前 600mm 内把目标航向从本段方向
               平滑过渡到下一段方向, 车就会走出一条圆弧, 而不是到点才甩 90 度。
               停靠点(s_is_task_now=1)不做过渡, 那里必须停正。 */
            we = Attitude_WrapPi(s_yaw_t + s_lead + bias - g_pose.yaw);
            wz = s_kp_yaw * we - s_kd_yaw * g_att.yaw_rate + s_yaw_i;
            if (wz >  s_turn_wz_max) wz =  s_turn_wz_max;
            if (wz < -s_turn_wz_max) wz = -s_turn_wz_max;
        }
    }
    Chassis_SetBodyVel(vx, vy, wz);
}

/*-----------------------------------------------------------------*/
/* 把 s_tx/s_ty 原子地交给中断 */
static void s_commit(void)
{
    uint8_t i;
    __disable_irq();
    s_turn_phase = 0;
    s_settle_ms  = 0;
    s_yawfz_t0   = 0;
    s_settle_t0  = 0;
    s_split_wpi  = 0xFF;
    s_wpn = s_tn;
    for (i = 0; i < s_tn; i++)
    {
        s_wpx[i] = s_tx[i];
        s_wpy[i] = s_ty[i];
        s_wtask[i] = s_task_valid ? s_ttask[i] : 1;
    }
    s_wpi = 0;
    g_nav_wp_total = s_tn;
    g_nav_wp_index = 0;
    /* 2026-12-04: commit-clean —— 新航线/新规划, 丢掉上一次没消费掉的到站事件,
       否则 <<R 1>> 之后第一次轮询就会把旧事件当成"刚到站"直接跑机械臂 */
    s_task_evt = 0;
    s_evt_wait = 0;
    s_task_no  = 0;
    s_v_cmd    = 0.0f;
    s_seg_x0 = g_pose.x;
    s_seg_y0 = g_pose.y;

    /* 若首个航点就在脚下(<=40mm), 跳过它, 改用第二点的方向定航向.
       否则 s_yaw_t 会指成'到格心'的斜角, 车先原地乱转一大圈才开始走. */
    if (s_wpn >= 2)
    {
        float d0x = s_wpx[0] - g_pose.x;
        float d0y = s_wpy[0] - g_pose.y;
        if (d0x * d0x + d0y * d0y < 1600.0f)
        {
            s_wpi = 1;
            g_nav_wp_index = 1;
            s_seg_x0 = s_wpx[0];
            s_seg_y0 = s_wpy[0];
        }
    }

    s_leg_begin();
    s_yaw_i = 0.0f;                 /* 2026-12-01: 新规划, 积分清零 */
    s_yaw_lock = g_pose.yaw;
    if (s_wpi == 1)
        s_yaw_t = s_yaw_pick(s_seg_yaw(s_wpx[0], s_wpy[0], s_wpx[1], s_wpy[1]));
    else
        s_yaw_t = s_yaw_pick(s_seg_yaw(s_seg_x0, s_seg_y0, s_wpx[0], s_wpy[0]));
    s_turn_ahead_update();
    g_nav_state = NAV_RUN;
    __enable_irq();

    /* ---- 调试: 打印航点表与各段航向 ---- */
    printf("# WP total=%d  pose=(%.0f,%.0f) yaw=%.1f deg\r\n",
           s_wpn, g_pose.x, g_pose.y, g_pose.yaw * 57.29578f);
    for (i = 0; i < s_wpn; i++)
    {
        float a = -999.0f;
        if (i > 0)
        {
            float ax = s_wpx[i] - s_wpx[i - 1];
            float ay = s_wpy[i] - s_wpy[i - 1];
            if (ax * ax + ay * ay > 1.0f) a = atan2f(ay, ax) * 57.29578f;
        }
        printf("   [%d] (%.0f,%.0f)  seg=%+.1f deg\r\n", i, s_wpx[i], s_wpy[i], a);
    }
}

/*-----------------------------------------------------------------*
 *  正交化: 把斜线段折成 L 形(两条正交腿),
 *  拐角优先延续当前车头方向, 并合并共线航点.
 *  结果: 所有航段都平行于地图轴, 拐点全是 90 度
 *-----------------------------------------------------------------*/
/* 合并共线: 连续三点方向相同则去掉中间点 */
static void s_merge_collinear(void)
{
    uint8_t i, m = 0;

    for (i = 0; i < s_tn; i++)
    {
        if (m >= 2)
        {
            float ax = s_ox[m - 1] - s_ox[m - 2];
            float ay = s_oy[m - 1] - s_oy[m - 2];
            float bx = s_tx[i]    - s_ox[m - 1];
            float by = s_ty[i]    - s_oy[m - 1];
            float la = sqrtf(ax * ax + ay * ay);
            float lb = sqrtf(bx * bx + by * by);

            if (la > 0.5f && lb > 0.5f)
            {
                float cr = (ax * by - ay * bx) / (la * lb);
                if (fabsf(cr) < 0.05f && (ax * bx + ay * by) > 0.0f)
                {
                    s_ox[m - 1] = s_tx[i];      /* 覆盖上一点, 不新增 */
                    s_oy[m - 1] = s_ty[i];
                    continue;
                }
            }
        }
        s_ox[m] = s_tx[i];
        s_oy[m] = s_ty[i];
        m++;
    }

    for (i = 0; i < m; i++)
    {
        s_tx[i] = s_ox[i];
        s_ty[i] = s_oy[i];
    }
    s_tn = m;
}

/* 去掉与前一点距离 < minmm 的中间点(首尾保留) */
static void s_drop_short(float minmm)
{
    uint8_t i, m = 1;
    float lx = s_tx[0], ly = s_ty[0];
    float lim = minmm * minmm;

    for (i = 1; i < s_tn; i++)
    {
        float dx = s_tx[i] - lx, dy = s_ty[i] - ly;
        if ((i == s_tn - 1) || (dx * dx + dy * dy) > lim)
        {
            s_tx[m] = s_tx[i];
            s_ty[m] = s_ty[i];
            lx = s_tx[i];  ly = s_ty[i];
            m++;
        }
    }
    s_tn = m;
}

static void s_emit(uint8_t *m, float x, float y, uint8_t task)
{
    if (*m >= NAV_WP_MAX) return;               /* 容量保护 */

    /* 合并共线: 与上一点方向相同则覆盖上一点 */
    if (*m >= 2)
    {
        float ax = s_ox[*m - 1] - s_ox[*m - 2];
        float ay = s_oy[*m - 1] - s_oy[*m - 2];
        float bx = x - s_ox[*m - 1];
        float by = y - s_oy[*m - 1];
        float la = sqrtf(ax * ax + ay * ay);
        float lb = sqrtf(bx * bx + by * by);
        if (la > 0.5f && lb > 0.5f && !s_otask[*m - 1])
        {
            float cr = (ax * by - ay * bx) / (la * lb);
            if (fabsf(cr) < 0.03f && (ax * bx + ay * by) > 0.0f) (*m)--;
        }
    }
    s_ox[*m] = x;
    s_oy[*m] = y;
    s_otask[*m] = task;
    (*m)++;
}

/* 2026-11-29: s_keep_diag() removed. Keeping a "small tilt" diagonal
   leg made the car head follow a 2..24 deg direction and drift into
   no-go zones. Every diagonal is now folded into an L by s_ortho(). */

/* 2026-11-29 strict orthogonalisation:
   Every diagonal leg is folded into an L (two axis-aligned legs).
   The old version kept diagonals in two cases (start-zone first leg,
   and "both L blocked"), which produced tilted straight runs.
   If neither L passes the safety check we still fold (shape first) and
   print one warning: A* endpoints already passed Map_Dist>=4 and
   Map_Narrow, so the folded corner normally stays in the corridor. */
/* G4c 2026-11-30: fold collinear micro legs.
   s_line_route_load must NOT call s_drop_short() (dropping an L corner would
   turn two axis-aligned legs into a diagonal), so a <30mm stub can survive -
   e.g. the user's table starts (2163,225)->(2163,275)->(2175,275) [12mm]->
   (2125,275) [-50mm], because the pose (2163,225) is not on the 50mm grid.
   Pure pursuit then sees t<0 on the 12mm stub and never advances the waypoint.
   We only delete a point when its neighbours are COLLINEAR with it (same row
   or same column) AND one of the adjacent legs is shorter than NAV_FOLD_MM, so
   every remaining leg stays axis-aligned. A real 90deg corner is never touched
   (its three points are not collinear). */
static void s_fold_short(void)
{
    uint8_t i = 1;
    while (i + 1 < s_tn)
    {
        float ax = s_tx[i - 1], ay = s_ty[i - 1];
        float bx = s_tx[i],     by = s_ty[i];
        float qx = s_tx[i + 1], qy = s_ty[i + 1];
        float d1 = fabsf(bx - ax) + fabsf(by - ay);
        float d2 = fabsf(qx - bx) + fabsf(qy - by);
        uint8_t row = (fabsf(ay - by) < 1.0f && fabsf(by - qy) < 1.0f);
        uint8_t col = (fabsf(ax - bx) < 1.0f && fabsf(bx - qx) < 1.0f);
        if ((row || col) && (d1 < NAV_FOLD_MM || d2 < NAV_FOLD_MM) && !s_ttask[i])
        {
            uint8_t k;
            for (k = i; k + 1 < s_tn; k++)
            {
                s_tx[k] = s_tx[k + 1];
                s_ty[k] = s_ty[k + 1];
            }
            s_tn--;
            if (i > 1) i--;
            continue;
        }
        i++;
    }
}

static void s_ortho(void)
{
    uint8_t i, m, warn = 0;
    float cur;

    if (s_tn == 0) return;

    cur = g_pose.yaw;
    s_ox[0] = s_tx[0];
    s_oy[0] = s_ty[0];
    s_otask[0] = 0;
    m = 1;

    for (i = 1; i < s_tn; i++)
    {
        float x0 = s_tx[i - 1], y0 = s_ty[i - 1];
        float x1 = s_tx[i],     y1 = s_ty[i];
        float ax = x1 - x0, ay = y1 - y0;

        /* G69: 第一段保留斜线（起步斜向侧移），不折 L */
        if (i == 1 && fabsf(ax) > 20.0f && fabsf(ay) > 20.0f)
        {
            s_emit(&m, x1, y1, 0);
            cur = atan2f(ay, ax);
        }
        else if (fabsf(ax) < 0.5f || fabsf(ay) < 0.5f)
        {
            s_emit(&m, x1, y1, 0);
            cur = atan2f(ay, ax);
        }
        else
        {
            float c1x, c1y, c2x, c2y;
            if (fabsf(sinf(cur)) > fabsf(cosf(cur)))
            {
                c1x = x0;  c1y = y1;
                c2x = x1;  c2y = y0;
            }
            else
            {
                c1x = x1;  c1y = y0;
                c2x = x0;  c2y = y1;
            }

            if (s_los_axis(x0, y0, c1x, c1y) && s_los_axis(c1x, c1y, x1, y1))
            {
                s_emit(&m, c1x, c1y, 0);
                s_emit(&m, x1, y1, 0);
                cur = atan2f(y1 - c1y, x1 - c1x);
            }
            else if (s_los_axis(x0, y0, c2x, c2y) && s_los_axis(c2x, c2y, x1, y1))
            {
                s_emit(&m, c2x, c2y, 0);
                s_emit(&m, x1, y1, 0);
                cur = atan2f(y1 - c2y, x1 - c2x);
            }
            else
            {
                s_emit(&m, c1x, c1y, 0);
                s_emit(&m, x1, y1, 0);
                cur = atan2f(y1 - c1y, x1 - c1x);
                warn++;
            }
        }
    }

    if (warn)
        printf("# ortho WARN: %d diag leg(s) folded without safe L, check map\r\n", warn);

    for (i = 0; i < m; i++)
    {
        s_tx[i] = s_ox[i];
        s_ty[i] = s_oy[i];
    }
    s_tn = m;
}

/* 格序列 -> 毫米点 + 视线简化 */
static void s_build_from_cells(int n)
{
    int i, j;
    s_task_valid = 0;   /* 单点导航没有任务表 */
    s_tn = 0;
    for (i = 0; i < n; i++)
    {
        float x, y;
        s_cell_to_xy(s_cells[2 * i], s_cells[2 * i + 1], &x, &y);
        s_px[i] = (int16_t)x;
        s_py[i] = (int16_t)y;
    }
    /* 精确终点: 用 <<p>> 请求的 mm 取代最后一个格心(仍在同一格内),
       让后面的视线简化与正交化自然折 L, 不会事后多插一段倒退小段. */
    if (s_goal_exact && n > 1)
    {
        s_px[n - 1] = (int16_t)s_goal_x;
        s_py[n - 1] = (int16_t)s_goal_y;
    }
    /* 起点: 用车的真实位姿, 不用格心.
       用格心会凭空多出一段'先走到格心'的斜线, 初始航向被算成斜角 -> 原地乱转. */
    s_px[0] = (int16_t)g_pose.x;
    s_py[0] = (int16_t)g_pose.y;
    s_tx[0] = g_pose.x;
    s_ty[0] = g_pose.y;
    s_tn = 1;
    i = 0;
    while (i < n - 1)
    {
        j = n - 1;
        /* 2026-12-01: 同行/同列的判断给 30mm 容差。
           以前用 int16 精确相等: 车停在 2074.95 和终点 2075 就差 0.05mm,
           截断成 2074 != 2075, 直连被拒 -> 留下 A* 格心的 37mm 横移
           (实车为这 37mm 要转两个 90 度, 2.2 秒白打滑)。
           30mm / 1650mm 不到 1 度, 肉眼就是一条直线。 */
        while (j > i + 1)
        {
            if ((fabsf((float)s_px[j] - (float)s_px[i]) < 30.0f ||
                 fabsf((float)s_py[j] - (float)s_py[i]) < 30.0f) &&
                s_los((float)s_px[i], (float)s_py[i],
                      (float)s_px[j], (float)s_py[j])) break;
            j--;
        }
        i = j;
        if (s_tn < NAV_WP_MAX)
        {
            s_tx[s_tn] = (float)s_px[i];
            s_ty[s_tn] = (float)s_py[i];
            s_tn++;
        }
    }

    s_ortho();                          /* 斜线折 L, 全段正交化 */
    s_drop_short(25.0f);                /* 合并 <25mm 的碎腿(精确终点常见), 避免多余的 90 度转向 */
    s_merge_collinear();                /* 再合并方向相同的连续点, 少一次到点判据/减速 */
}

/**
  * @brief  规划到指定格子
  * @retval 1 成功  0 失败
  */
static uint8_t s_plan_cells(uint8_t row, uint8_t col)
{
    int sr, sc, gr, gc, n;

    rt_line = 0;                 /* 2026-12-01: 单点规划不是航线模式 */

    s_xy_to_cell(g_pose.x, g_pose.y, &sr, &sc);
    if (!s_find_free(&sr, &sc)) { g_nav_fail_why = 4; g_nav_state = NAV_FAIL; return 0; }

    gr = row;  gc = col;
    if (!s_find_free(&gr, &gc)) { g_nav_fail_why = 4; g_nav_state = NAV_FAIL; return 0; }

    n = AStar_Search(sr, sc, gr, gc, s_cells, MAP_CELLS);
    if (n <= 0) { g_nav_fail_why = 3; g_nav_state = NAV_FAIL; return 0; }

    s_build_from_cells(n);
    if (s_tn == 0) { g_nav_fail_why = 3; g_nav_state = NAV_FAIL; return 0; }
    if (s_tn == 1)                       /* 已经在该格 */
    {
        g_nav_state = NAV_DONE;
        return 1;
    }
    s_commit();
    return 1;
}

uint8_t Nav_PlanToCell(uint8_t row, uint8_t col)
{
    s_goal_exact = 0;                 /* 按格心规划 */
    return s_plan_cells(row, col);
}

/**
  * @brief  某个功能区的停靠格 (离区域质心最近的可规划格)
  * @param  kind 2/3/4/5   idx 同类第几个 (2: 0=下方 1=上方; 3: 0=左侧 1=底部)
  */
uint8_t Nav_DockCell(uint8_t kind, uint8_t idx, uint8_t *row, uint8_t *col)
{
    int r, c, cnt = 0;
    float cx = 0.0f, cy = 0.0f;
    float bd = 1e9f;
    int br = -1, bc = -1;

    for (r = 0; r < MAP_N; r++)
    {
        for (c = 0; c < MAP_N; c++)
        {
            if (Map_Kind(r, c) != (uint8_t)kind) continue;
            /* 同类分区 */
            if (kind == 2)
            {
                if (idx == 0 && r < 24) continue;
                if (idx == 1 && r >= 24) continue;
            }
            else if (kind == 3)
            {
                if (idx == 0 && c >= 10) continue;
                if (idx == 1 && c < 10) continue;
            }
            cx += (float)r;  cy += (float)c;  cnt++;
        }
    }
    if (cnt == 0) return 0;
    cx /= (float)cnt;  cy /= (float)cnt;

    for (r = 0; r < MAP_N; r++)
    {
        for (c = 0; c < MAP_N; c++)
        {
            float dr, dc, d;
            if (!Map_Free(r, c)) continue;
            dr = (float)r - cx;  dc = (float)c - cy;
            d = dr * dr + dc * dc;
            if (d < bd) { bd = d;  br = r;  bc = c; }
        }
    }
    if (br < 0) return 0;
    *row = (uint8_t)br;
    *col = (uint8_t)bc;
    return 1;
}

/**
  * @brief  规划到精确世界坐标
  * @param  x_mm / y_mm  地图毫米坐标, x 向右 y 向上, 原点 = 左下角
  * @retval 1 成功  0 失败
  */
uint8_t Nav_PlanToMm(float x_mm, float y_mm)
{
    int r, c;
    uint8_t ok;
    float lim = (float)MAP_N * MAP_CELL_MM;

    if (x_mm < 0.0f)      x_mm = 0.0f;
    if (x_mm > lim)       x_mm = lim;
    if (y_mm < 0.0f)      y_mm = 0.0f;
    if (y_mm > lim)       y_mm = lim;

    s_xy_to_cell(x_mm, y_mm, &r, &c);
    /* 精确终点: 先把目标 mm 交给 s_build_from_cells, 让它参与正交化.
       早先的做法是规划完再把最后一个航点改成 mm 并补一个 L 拐角,
       若精确点在来向后方, 这个 L 会造出 20mm 的倒退段 ->
       车到点后先原地掉头 180 度再走, 看起来就是「乱转」. */
    /* 失败原因必须在规划之前清: 规划过程中 5ms 中断可能已经把
       NAV_FAIL + why 一起置上了, 事后再清会把原因擦掉(表现为 why=0) */
    g_nav_fail_why = 0;

    s_goal_x = x_mm;
    s_goal_y = y_mm;
    s_goal_exact = 1;
    ok = s_plan_cells((uint8_t)r, (uint8_t)c);
    s_goal_exact = 0;
    return ok;
}

/* ---------------- 5x5 大格障碍封锁 (2026-11-30) ----------------
   视觉/上位机扫到障碍物落在哪个大格, 就把那一整块封掉:
   地图重建 -> 下一次 <<R>> 规划时 A* 绕开整块。
   正在跑图时收到新障碍物会先停车: 已经装好的航点表里没有这个障碍。 */
uint8_t Nav_SetObstacle(uint8_t i, uint8_t j, uint8_t on)
{
    float x0 = 0.0f, y0 = 0.0f, x1 = 0.0f, y1 = 0.0f;

    if (!AStar_SetBigBlock((int)i, (int)j, on)) return 0;
    Map_Init();
    AStar_BigRect((int)i, (int)j, &x0, &y0, &x1, &y1);

    if (s_route_on)
    {
        s_route_on = 0;
        s_route_mode_restore();
        g_force_strafe = 0;
        Nav_Stop();
        printf("# obstacle: route STOPPED (waypoint table is stale) -> re-send <<R 1>>\r\n");
    }
    printf("# obstacle %s big[%d][%d]  x=%.0f..%.0f  y=%.0f..%.0f\r\n",
           on ? "BLOCK" : "clear", (int)i, (int)j, x0, x1, y0, y1);
    return 1;
}

void Nav_ClearObstacles(void)
{
    AStar_ClearBigBlock();
    Map_Init();
    if (s_route_on)
    {
        s_route_on = 0;
        s_route_mode_restore();
        g_force_strafe = 0;
        Nav_Stop();
        printf("# obstacle: route STOPPED -> re-send <<R 1>>\r\n");
    }
    printf("# obstacles cleared\r\n");
}

/* 打印 5x5 封锁表: 1 = 固定障碍, 2 = 本次封锁, 0 = 可走 */
void Nav_PrintObstacles(void)
{
    int i, j;

    printf("# 5x5 big cells (i=0 bottom .. 4 top, j=0 left .. 4 right)\r\n");
    for (i = BIG_N - 1; i >= 0; i--)
    {
        printf("#   ");
        for (j = 0; j < BIG_N; j++)
        {
            float x0 = 0.0f, y0 = 0.0f, x1 = 0.0f, y1 = 0.0f;
            int rc, cc;
            char ch;

            if (AStar_GetBigBlock(i, j))
            {
                ch = '2';
            }
            else
            {
                AStar_BigRect(i, j, &x0, &y0, &x1, &y1);
                rc = MAP_N - (int)(((y0 + y1) * 0.5f) / MAP_CELL_MM);
                cc = (int)(((x0 + x1) * 0.5f) / MAP_CELL_MM);
                ch = (Map_Kind(rc, cc) == 1) ? '1' : '0';
            }
            printf("%c", ch);
        }
        printf("   i=%d\r\n", i);
    }
}

uint8_t Nav_PlanToZone(uint8_t kind, uint8_t idx)
{
    uint8_t r = 0, c = 0;
    if (!Nav_DockCell(kind, idx, &r, &c)) return 0;
    return Nav_PlanToCell(r, c);
}

void Nav_SetNoStrafe(uint8_t on)
{
    s_no_strafe = on ? 1 : 0;
    printf("# no-strafe = %d  (1=航向切回线, 0=旧横移纠偏)\r\n", s_no_strafe);
}
uint8_t Nav_GetNoStrafe(void) { return s_no_strafe; }
/* 2026-12-03: 当前这一段的目的地是不是任务点(停靠点) */
uint8_t Nav_DestIsTask(void) { return s_dest_stop() ? 1u : 0u; }
/* 2026-12-03: 到站任务联动接口 */
void Nav_HoldPause(uint8_t on)
{
    s_pause = on ? 1u : 0u;
    /* 2026-12-04: holdpause-sc —— 冻结时把 S 曲线清零, 放行不突跳 */
    if (on) s_v_cmd = 0.0f;
}
void Nav_TaskBusy(uint8_t on)  { s_task_busy = on ? 1u : 0u; }

/* 方案A: 主循环调用. 车头对准(到点朝向)完成后才把挂起的任务事件发出去 */
void Nav_TaskEventTick(void)
{
    if (!s_evt_wait) return;
    if (s_dock_on)   return;          /* 还在转, 下次再看 */
    if (s_task_evt)  return;
    s_evt_wait    = 0;
    s_task_evt    = 1;
    s_task_evt_no = s_evt_wait_no;
    s_task_evt_wp = s_evt_wait_wp;
    s_task_evt_x  = s_evt_wait_x;
    s_task_evt_y  = s_evt_wait_y;
}
/* 1 = 到点精对准(转到到点朝向)还在进行中 */
uint8_t Nav_DockBusy(void)     { return s_dock_on ? 1u : 0u; }
uint8_t Nav_TakeTaskEvent(uint8_t *n, uint8_t *wp, float *x, float *y)
{
    if (!s_task_evt) return 0;
    s_task_evt = 0;
    if (n)  *n  = s_task_evt_no;
    if (wp) *wp = s_task_evt_wp;
    if (x)  *x  = s_task_evt_x;
    if (y)  *y  = s_task_evt_y;
    return 1;
}

void Nav_SetBackoff(float mm)
{
    if (mm >= 0.0f && mm <= 400.0f) s_backoff_mm = mm;
    printf("# backoff before big turn = %.0f mm  (<<B 0>> off)\r\n", s_backoff_mm);
}
float Nav_GetBackoff(void) { return s_backoff_mm; }

void Nav_SetRouteOffset(float dx, float dy)
{
    if (dx > -300.0f && dx < 300.0f) s_route_dx = dx;
    if (dy > -300.0f && dy < 300.0f) s_route_dy = dy;
    printf("# route offset = (%+.0f, %+.0f) mm  (takes effect on next <<R>>)\r\n",
           s_route_dx, s_route_dy);
}
float Nav_GetRouteOffsetX(void) { return s_route_dx; }
float Nav_GetRouteOffsetY(void) { return s_route_dy; }

void Nav_SetAllStop(uint8_t on)
{
    s_all_stop = on ? 1 : 0;
    printf("# all-stop = %d  (1=每个拐点都停车转正)\r\n", s_all_stop);
}
uint8_t Nav_GetAllStop(void) { return s_all_stop; }

void Nav_SetVmax(float v)
{
    if (v >= 0.10f && v <= 0.75f) s_nav_vmax = v;
    printf("# vmax = %.2f m/s\r\n", s_nav_vmax);
}
float Nav_GetVmax(void) { return s_nav_vmax; }

void Nav_SetYawTrim(float deg_per_s)
{
    if (deg_per_s > -2.0f && deg_per_s < 2.0f)
        s_yaw_trim = deg_per_s * 0.0174532925f;
    printf("# yaw trim = %+.3f deg/s\r\n", s_yaw_trim * 57.29578f);
}
float Nav_GetYawTrim(void) { return s_yaw_trim * 57.29578f; }

void Nav_PrintInfo(void)
{
    int r, c;
    s_xy_to_cell(g_pose.x, g_pose.y, &r, &c);
    printf("# pose x=%.1f y=%.1f mm  cell(%d,%d)  yaw=%.2f deg  state=%d  wp=%d/%d\r\n",
           g_pose.x, g_pose.y, r, c, g_pose.yaw * 57.29578f,
           g_nav_state, g_nav_wp_index, g_nav_wp_total);
    printf("# cross_warn=%d  (纯追踪横向偏差 > %.0fmm 时降速告警)\r\n",
           g_nav_cross_warn, s_cross_warn);
    printf("# yaw_mode=%d  carrot=%.0fmm  (R1 auto mode 3; <<X g k w carrot>>)\r\n",
           g_yaw_mode, s_carrot_mm);
    printf("# odom vx=%.3f vy=%.3f wz=%.3f  wheel fb %.2f / %.2f / %.2f / %.2f rad/s\r\n",
           g_chassis.fb_vx, g_chassis.fb_vy, g_chassis.fb_wz,
           g_chassis.fb_rad[0], g_chassis.fb_rad[1],
           g_chassis.fb_rad[2], g_chassis.fb_rad[3]);
    printf("# dir = %+.0f / %+.0f / %+.0f / %+.0f   (0=左前 1=右前 2=左后 3=右后)\r\n",
           g_chassis.dir[0], g_chassis.dir[1], g_chassis.dir[2], g_chassis.dir[3]);
}

/*=================================================================
 *  内置路线（一键跑图）  <<R 1>> 开始   <<R 0>> 停止
 *
 *  路线来源: 工创地图\路线规划器.html 导出后人工确认
 *    - 每点是一段独立 A* 规划的目标
 *    - strafe=1 表示该段锁定车头纯平移(横移), 不转向
 *    - 已校验: 15 段全部可规划; 转向点最小余量 56mm (不再走中间走廊里掉头)
 *=================================================================*/
#define NAV_R2_N   8
#define NAV_R3_N   8

/* ---- 路线 1: 直线模式(2026-11-29 改) ----
       用户用路线生成器标定了 10 个点, 要求"完全按标注点走, 小距离横移直接横移".
       因此 R1 改为【直线模式】(rt_line=1):
         - 不做 A* 网格规划, 直接把每个标注点用直线连起来;
         - 一次性把 10 个点全部装载进航点表, 靠 carrot 机制"越过即推进",
           中途不停车 -> 转弯连续、不会每段停 300ms;
         - 不再由 A* 产生 L 形绕行, 也就没有"转两个 90 度弯"的问题.
       起点位姿由 <<q 2275 125 90>> 给定, [[这里只列目标点]]:
         (2075,1225) -> (1175,2075) -> (1175,425) -> (375,1175)
         -> (1175,2075) -> (1175,425) -> (375,1175)
         -> (375,325) -> (2075,325) -> (2275,125)
       注意 3/6 与 4/7 是重复点: 这是刻意的折返路线, 不是笔误。 */
static const float s_r1_x[NAV_R1_N] =
{
   2250, 2075, 2075, 2075, 1200, 1200, 375, 375, 375, 1200, 1200, 375, 375, 375,
   1200, 2075, 2250,
};
static const float s_r1_y[NAV_R1_N] =
{
   150, 375, 1225, 2050, 2050, 375, 375, 1225, 2050, 2050, 375, 375, 1225, 375,
   375, 375, 150,
};
static const uint8_t s_r1_s[NAV_R1_N] =
{
  0,   0,   0,   0,   0,   0,   0,   0,   0,   0,   0,   0,   0,   0,   0,   0,   0
};
/* 到点朝向 (度, 0=右 90=上 -90=下 180=左; 999 = 不指定, 车头跟随段方向)
   最后一点指定 90 度: 跑完车头朝上, 与出发点一致, 可以直接接着跑下一轮。 */
static const int16_t s_r1_f[NAV_R1_N] =
{
   999, 999, 90, 999, 0, 180, 999, 90, 999, 0, 180, 999, 90, 999,
   999, 999, 90,
};

/* G65: 1 = 任务点(停车执行)，0 = 途经点(不停车) */
static const uint8_t s_r1_task[NAV_R1_N] =
{
   1, 0, 1, 0, 1, 1, 0, 1, 0, 1, 1, 0, 1, 0,
   0, 0, 1,
};



/* ---- 路线 2: 2026-11-22 用户标定
       扫码 -> [夹取 -> 初加工 -> 暂存] x2 -> 回启停
       起点: <<q 2250 136 90>>    末点 (2250,136) 严格闭环
       工具逐段核过: 14458mm / 18 航点 / 12 次转向 / 可规划
       备注: y=136 处车横过来(朝左右)时右侧面会越过场地线 9mm,
             若场地外沿没有护栏/桌面余量足够, 不影响行驶。 ---- */
static const float   s_r2_x[NAV_R2_N] =
{
     2055,  1195,  1195,   405,  1195,  1195,   405,  2251
};
static const float   s_r2_y[NAV_R2_N] =
{
     1195,  2055,   355,  1205,  2055,   355,  1205,   135
};
static const int16_t s_r2_f[NAV_R2_N] =
{
      999,   999,   999,   999,   999,   999,   999,   999
};

/* ---- 编译期长度检查 ----
   数组初始化项少于 NAV_R?_N 时 C 会用 0 补齐，那个点是 (0,0) 会跑到地图角落，
   而且编译不报错。这里用一个负数组长度的 typedef 把这种情况变成编译错误。 */
/* ---- 路线 3: 2026-11-30 用户手绘 (<<p>> 序列), line 模式圆弧 ----
   起点 <<q 2249 138 90>>, 末点回到起点, 不指定末点朝向 (<<f 999>>). */
static const float   s_r3_x[NAV_R3_N] =
{
     2085,  1185,  1195,   385,  1185,  1195,   385,  2249
};
static const float   s_r3_y[NAV_R3_N] =
{
     1185,  2065,   385,  1195,  2065,   385,  1195,   138
};
static const uint8_t s_r3_s[NAV_R3_N] =
{
        0,     0,     0,     0,     0,     0,     0,     0
};
static const int16_t s_r3_f[NAV_R3_N] =
{
      999,   999,   999,   999,   999,   999,   999,   999
};

typedef char s_r1_len_chk[(sizeof(s_r1_x)/sizeof(s_r1_x[0])) == NAV_R1_N ? 1 : -1];
typedef char s_r1_len_chk2[(sizeof(s_r1_y)/sizeof(s_r1_y[0])) == NAV_R1_N ? 1 : -1];
typedef char s_r2_len_chk[(sizeof(s_r2_x)/sizeof(s_r2_x[0])) == NAV_R2_N ? 1 : -1];
typedef char s_r2_len_chk2[(sizeof(s_r2_y)/sizeof(s_r2_y[0])) == NAV_R2_N ? 1 : -1];
typedef char s_r3_len_chk[(sizeof(s_r3_x)/sizeof(s_r3_x[0])) == NAV_R3_N ? 1 : -1];
typedef char s_r3_len_chk2[(sizeof(s_r3_y)/sizeof(s_r3_y[0])) == NAV_R3_N ? 1 : -1];

/* ---- 当前绑定的路线 ---- */
static const float   *rt_x;
static const float   *rt_y;
static const uint8_t *rt_s;
static const int16_t *rt_f;
static uint8_t rt_n  = 0;
static uint8_t rt_id = 0;
static const uint8_t *rt_task = 0;   /* 当前路线的任务点表; 0 = 每个点都停车 */

/*-----------------------------------------------------------------*
 *  2026-11-30: 参考路径引导 + L 形归并 + 任务点随行
 *
 *  1) AStar_SetGuide(人画的整条航线) -> A* 就算要绕行也贴着人画的线;
 *  2) A* 出来的格序列按"能不能一跳(同轴/L形/斜线)到更远的格"归并,
 *     不再保留 25mm 一折的楼梯。楼梯的后果: 车头每 25~50mm 被要求摆 90 度,
 *     麦轮原地摩擦大, 走起来就是画龙(实测 R1 起点 9 个碎段)。
 *  3) 任务点(rt_task)跟着航点走, 不再用坐标 +-10mm 匹配:
 *     - 精确终点被拒时航点会落在格心, 差 12mm 就匹配不上了;
 *     - 折线归并会把 (2075,400)->(2075,1225)->(2075,2050) 中间的扫码点删掉。
 *     这两条都会让车"跑过任务点不停车"。
 *-----------------------------------------------------------------*/

/* 这条直线段是否整段都落在参考线走廊内。
   有参考线时才检查: 每 50mm 采一点, 全部要在 ASTAR_GUIDE_BAND 格(125mm)内。
   没有参考线(单点导航 <<p>>)时一律放行。 */
static uint8_t s_near_guide(float x0, float y0, float x1, float y1, float lim)
{
    int i, n;

    if (!AStar_GuideOn()) return 1u;
    n = (int)(sqrtf((x1 - x0) * (x1 - x0) + (y1 - y0) * (y1 - y0)) / 50.0f) + 1;
    for (i = 0; i <= n; i++)
    {
        float tt = (float)i / (float)n;
        int r, c;
        s_xy_to_cell(x0 + (x1 - x0) * tt, y0 + (y1 - y0) * tt, &r, &c);
        if (AStar_GuideDistMm(r, c) > lim) return 0u;
    }
    return 1u;
}

/* 两点之间能不能一跳到位:
   1) 同轴直连(最优先: 车头不用转)
   2) L 形(两段都安全); 两个拐角都行时选离参考线更近的那个
   3) allow_diag 时再试斜线直连(启停区角落那种口袋地形只能斜着出来)
   成功时把拐角写回 *cx, *cy(不需要拐角时就是终点), 返回 1 */
static uint8_t s_jump(float x0, float y0, float x1, float y1,
                      float *cx, float *cy, uint8_t allow_diag, float allow_mm)
{
    *cx = x1;
    *cy = y1;
    if (s_los_axis(x0, y0, x1, y1) && s_near_guide(x0, y0, x1, y1, allow_mm))
        return 1;                                             /* 1) 同轴 */

    {
        uint8_t ok1 = (uint8_t)(s_los_axis(x0, y0, x1, y0) &&
                                s_los_axis(x1, y0, x1, y1));
        uint8_t ok2 = (uint8_t)(s_los_axis(x0, y0, x0, y1) &&
                                s_los_axis(x0, y1, x1, y1));

        if (ok1 && ok2 && AStar_GuideOn())
        {
            int ra, ca, rb, cb;
            s_xy_to_cell(x1, y0, &ra, &ca);
            s_xy_to_cell(x0, y1, &rb, &cb);
            if (AStar_GuideDistMm(rb, cb) + 1.0f < AStar_GuideDistMm(ra, ca))
                ok1 = 0;                                          /* 另一个拐角更贴参考线 */
            else
                ok2 = 0;
        }
        /* L 的两条腿都要整段贴着参考线, 否则老老实实走 A*(A* 本身也被限在走廊里):
           不然会出现 (1937,2050)->(1937,387) 这种抄近路 —— 拐角离轨道只有一格,
           但那条 1663mm 的竖腿离最近的竖直轨道 138mm, 车就走出谁也没画过的线了。 */
        /* 有参考线时不用 L 抄近路: L 会在轨道旁边另立一条竖线/横线(实测差 38~138mm)。
           这段路本来就是"横-竖-横"的直角路径, 沿 A* 的格子走 = 沿轨道走。 */
        if (AStar_GuideOn()) { ok1 = 0; ok2 = 0; }
        if (ok1 && !s_near_guide(x0, y0, x1, y0, allow_mm)) ok1 = 0;
        if (ok1 && !s_near_guide(x1, y0, x1, y1, allow_mm)) ok1 = 0;
        if (ok2 && !s_near_guide(x0, y0, x0, y1, allow_mm)) ok2 = 0;
        if (ok2 && !s_near_guide(x0, y1, x1, y1, allow_mm)) ok2 = 0;
        if (ok1) { *cx = x1;  *cy = y0;  return 1; }
        if (ok2) { *cx = x0;  *cy = y1;  return 1; }
    }

    /* 3) 斜线兜底: 整段贴线(启停区口袋那两条斜线本来就在参考线上) */
    if (allow_diag && s_los(x0, y0, x1, y1) && s_near_guide(x0, y0, x1, y1, allow_mm)) return 1;
    return 0;
}

/* 合并共线航点, 但任务点一个都不许丢
   (原 s_merge_collinear 会把共线中间点直接删掉, 扫码点/暂存点就是这样丢的) */
static void s_merge_collinear_t(void)
{
    uint8_t i, m = 0;

    for (i = 0; i < s_tn; i++)
    {
        if (m >= 2 && !s_ttask[m - 1])
        {
            float ax = s_tx[m - 1] - s_tx[m - 2];
            float ay = s_ty[m - 1] - s_ty[m - 2];
            float bx = s_tx[i]     - s_tx[m - 1];
            float by = s_ty[i]     - s_ty[m - 1];
            float la = sqrtf(ax * ax + ay * ay);
            float lb = sqrtf(bx * bx + by * by);

            if (la > 0.5f && lb > 0.5f)
            {
                float cr = (ax * by - ay * bx) / (la * lb);
                if (fabsf(cr) < 0.05f && (ax * bx + ay * by) > 0.0f)
                {
                    s_tx[m - 1]    = s_tx[i];
                    s_ty[m - 1]    = s_ty[i];
                    s_ttask[m - 1] = s_ttask[i];
                    continue;
                }
            }
        }
        s_tx[m]    = s_tx[i];
        s_ty[m]    = s_ty[i];
        s_ttask[m] = s_ttask[i];
        m++;
    }
    s_tn = m;
}

/* 折叠 <=40mm 的碎段: 删掉 i 之后如果 i-1 -> i+1 的直线仍然安全就删。
   典型来源是启停区口袋里 A* 留下的 12/17mm 折角: 为一个 17mm 的段让车头摆 40 度,
   麦轮根本来不及, 结果就是出启停区时画一个 S。 */
static void s_fold_stub(void)
{
    uint8_t i = 1;

    while (i + 1 < s_tn)
    {
        float l1 = sqrtf((s_tx[i] - s_tx[i - 1]) * (s_tx[i] - s_tx[i - 1]) +
                         (s_ty[i] - s_ty[i - 1]) * (s_ty[i] - s_ty[i - 1]));
        float l2 = sqrtf((s_tx[i + 1] - s_tx[i]) * (s_tx[i + 1] - s_tx[i]) +
                         (s_ty[i + 1] - s_ty[i]) * (s_ty[i + 1] - s_ty[i]));

        if (!s_ttask[i] && (l1 < 50.0f || l2 < 50.0f) &&
            s_los(s_tx[i - 1], s_ty[i - 1], s_tx[i + 1], s_ty[i + 1]))
        {
            uint8_t k;
            for (k = i; k + 1 < s_tn; k++)
            {
                s_tx[k]    = s_tx[k + 1];
                s_ty[k]    = s_ty[k + 1];
                s_ttask[k] = s_ttask[k + 1];
            }
            s_tn--;
            if (i > 1) i--;
            continue;
        }
        i++;
    }
}

static void s_line_route_load(void)
{
    uint8_t i;
    float cx = g_pose.x, cy = g_pose.y;
    float lim = (float)MAP_N * MAP_CELL_MM;
    float dev_max = 0.0f;
    uint8_t astar_legs = 0;
    uint8_t offline_legs = 0;

    s_load_bad = 0;
    s_tn = 0;

    /* 2026-12-01: 位姿离航线起点太远 -> 多半是忘了 <<q x y yaw>> */
    if (rt_n > 0)
    {
        float ddx = cx - rt_x[0];
        float ddy = cy - rt_y[0];
        if (ddx * ddx + ddy * ddy > 160000.0f)          /* 400mm */
            printf("# route%d WARN: pose (%.0f,%.0f) is far from the route start (%.0f,%.0f)"
                   " - did you forget <<q x y yaw>> ?\r\n",
                   rt_id, cx, cy, rt_x[0], rt_y[0]);
    }
    s_tx[0] = cx;  s_ty[0] = cy;  s_ttask[0] = 0;  s_tn = 1;

    /* --- 整条人画航线 -> 参考路径(只有 A* 绕行时才会用到它) --- */
    {
        uint8_t gn = 0;

        s_gx[gn] = cx;  s_gy[gn] = cy;  gn++;
        for (i = 0; i < rt_n && gn < NAV_GUIDE_MAX; i++)
        {
            float x = rt_x[i] + s_route_dx, y = rt_y[i] + s_route_dy;
            if (x < 0.0f) x = 0.0f;
            if (x > lim)  x = lim;
            if (y < 0.0f) y = 0.0f;
            if (y > lim)  y = lim;
            s_gx[gn] = x;
            s_gy[gn] = y;
            gn++;
        }
        AStar_SetGuide(s_gx, s_gy, (int)gn);
        printf("# route%d: guide = %d-leg hand-drawn reference (%s)\r\n",
               rt_id, (int)gn - 1, AStar_GuideOn() ? "A* on" : "A* plain");
        if (s_route_dx != 0.0f || s_route_dy != 0.0f)
            printf("# route%d: offset (%+.0f, %+.0f) mm applied\r\n",
                   rt_id, s_route_dx, s_route_dy);
    }

    for (i = 0; i < rt_n; i++)
    {
        float tx = rt_x[i] + s_route_dx, ty = rt_y[i] + s_route_dy;
        uint8_t task = (rt_task != 0) ? rt_task[i] : 1;
        uint8_t appended = 0;

        if (tx < 0.0f) tx = 0.0f;
        if (tx > lim)  tx = lim;
        if (ty < 0.0f) ty = 0.0f;
        if (ty > lim)  ty = lim;

        if (s_tn >= NAV_WP_MAX)
        {
            printf("# route%d WARN: waypoint table FULL, target %d..%d SKIPPED\r\n",
                   rt_id, i + 1, rt_n);
            break;
        }

        /* 目标就在脚下(第一个点通常就是): 不新增航点 */
        if (fabsf(tx - cx) < 1.0f && fabsf(ty - cy) < 1.0f)
        {
            cx = tx;  cy = ty;
            continue;
        }

        /* 1) 同轴 / L 形直连 */
        {
            float jx, jy;
            if (s_jump(cx, cy, tx, ty, &jx, &jy, 0,
                       (float)(ASTAR_GUIDE_BAND * MAP_CELL_MM)))
            {
                if ((fabsf(jx - tx) > 0.5f || fabsf(jy - ty) > 0.5f) &&
                    (s_tn + 1 < NAV_WP_MAX))
                {
                    s_tx[s_tn] = jx;  s_ty[s_tn] = jy;  s_ttask[s_tn] = 0;  s_tn++;
                }
                s_tx[s_tn] = tx;  s_ty[s_tn] = ty;  s_ttask[s_tn] = task;  s_tn++;
                appended = 1;
            }
        }

        /* 2) 不通 -> 4 邻域 A* 绕行, 再把楼梯归并成少量 L */
        if (!appended)
        {
            int sr, sc, gr, gc, n, j, m, k;

            s_xy_to_cell(cx, cy, &sr, &sc);
            s_xy_to_cell(tx, ty, &gr, &gc);

            if (s_find_free(&sr, &sc) && s_find_free(&gr, &gc))
            {
                n = AStar_Search(sr, sc, gr, gc, s_cells, MAP_CELLS);
                if (n > 1)
                {
                    astar_legs++;
                    if (g_astar_offline) offline_legs++;   /* 走廊被堵死, 这条是出线绕的 */
                    if (AStar_PathDevMm() > dev_max) dev_max = AStar_PathDevMm();

                    for (j = 0; j < n; j++)
                    {
                        float px, py;
                        s_cell_to_xy(s_cells[2 * j], s_cells[2 * j + 1], &px, &py);
                        s_px[j] = (int16_t)px;
                        s_py[j] = (int16_t)py;
                    }
                    s_px[0] = (int16_t)cx;      /* 段首用真实位姿, 不用格心 */
                    s_py[0] = (int16_t)cy;
                    for (j = 0; j < n; j++)
                    {
                        float d = AStar_GuideDistMm(s_cells[2 * j], s_cells[2 * j + 1]);
                        if (d > 6000.0f) d = 6000.0f;
                        s_pdev[j] = (uint8_t)(d / MAP_CELL_MM + 0.5f);
                    }

                    k = 0;
                    while (k < n - 1 && s_tn < NAV_WP_MAX)
                    {
                        int reached = n - 1;
                        int jumped  = 0;
                        float jx = (float)s_px[k + 1];
                        float jy = (float)s_py[k + 1];
                        float allow_mm = (float)(ASTAR_GUIDE_BAND * MAP_CELL_MM);
                        uint8_t allow_diag = 1;

                        /* 窄走廊入口必须留一个航点, 否则会带着横向误差切内角 */
                        for (j = k + 1; j < n - 1; j++)
                        {
                            if (Map_Narrow(s_cells[2 * j], s_cells[2 * j + 1]))
                            {
                                reached = j;
                                break;
                            }
                        }
                        /* 从最远点往回退, 找第一个"能一跳过去"的格 */
                        for (m = reached; m > k + 1; m--)
                        {
                            /* 允许的偏离额度 = 这段 A* 路径自己的最大偏离 + 1 格:
                               近路不许比它替掉的那段路更远离人画的轨道。
                               plen 顺便把这小段 A* 路径的长度算出来, 用于判断 L 值不值得。 */
                            uint8_t devp = s_pdev[k];
                            int jj;
                            float plen = 0.0f;

                            for (jj = k; jj <= m; jj++)
                            {
                                if (s_pdev[jj] > devp) devp = s_pdev[jj];
                                if (jj > k)
                                    plen += fabsf((float)s_px[jj] - (float)s_px[jj - 1]) +
                                            fabsf((float)s_py[jj] - (float)s_py[jj - 1]);
                            }
                            allow_mm = (float)devp * MAP_CELL_MM + MAP_CELL_MM;
                            if (allow_mm < 50.0f) allow_mm = 50.0f;   /* 下限 2 格: 盖住格心 12.5mm 的量化误差 */

                            /* 这段 A* 路径拐了几次? 直角/L(<=3) 只许同轴跳, 沿格子走;
                               真是楼梯(>=4 次)才用斜线一步收掉, 免得又回到 9 个碎段。 */
                            {
                                int turns = 0;
                                int pr = 0, pc = 0;
                                for (jj = k + 1; jj <= m; jj++)
                                {
                                    int dr = (int)s_px[jj] - (int)s_px[jj - 1];
                                    int dc = (int)s_py[jj] - (int)s_py[jj - 1];
                                    int sr = (dr > 0) - (dr < 0);
                                    int sc = (dc > 0) - (dc < 0);
                                    if (jj > k + 1 && (sr != pr || sc != pc)) turns++;
                                    pr = sr;  pc = sc;
                                }
                                allow_diag = (uint8_t)(turns >= 4);
                            }

                            if (s_jump((float)s_px[k], (float)s_py[k],
                                       (float)s_px[m], (float)s_py[m],
                                       &jx, &jy, allow_diag, allow_mm))
                            {
                                if (fabsf(jx - (float)s_px[m]) > 0.5f ||
                                    fabsf(jy - (float)s_py[m]) > 0.5f)
                                {
                                    /* 需要拐角(不是直着过去): 只在真的省路时才用 */
                                    float slen = fabsf(jx - (float)s_px[k]) + fabsf(jy - (float)s_py[k]) +
                                                 fabsf((float)s_px[m] - jx) + fabsf((float)s_py[m] - jy);
                                    if (plen - slen < 150.0f) continue;
                                }
                                jumped = 1;
                                break;
                            }
                        }
                        if (!jumped)
                        {
                            m  = k + 1;
                            jx = (float)s_px[m];
                            jy = (float)s_py[m];
                        }
                        /* 需要拐角时先落拐角点(不是任务点) */
                        if ((fabsf(jx - (float)s_px[m]) > 0.5f ||
                             fabsf(jy - (float)s_py[m]) > 0.5f) &&
                            s_tn < NAV_WP_MAX)
                        {
                            s_tx[s_tn] = jx;  s_ty[s_tn] = jy;  s_ttask[s_tn] = 0;  s_tn++;
                        }
                        if (s_tn >= NAV_WP_MAX) break;
                        s_tx[s_tn] = (float)s_px[m];
                        s_ty[s_tn] = (float)s_py[m];
                        s_ttask[s_tn] = 0;
                        s_tn++;
                        k = m;
                    }

                    /* 终点用精确 mm: (tx,ty) 落在同一格里, 改坐标不会跑出可走格。
                       前提是这一格本身可走 —— 如果障碍正好盖住了作业点,
                       硬改坐标会让车往障碍物里开, 那就保留最后一个可走格并标记降级。 */
                    if (s_tn > 1)
                    {
                        int tr, tc;
                        s_xy_to_cell(tx, ty, &tr, &tc);
                        if (Map_Free(tr, tc))
                        {
                            s_tx[s_tn - 1] = tx;
                            s_ty[s_tn - 1] = ty;
                        }
                        else
                        {
                            if (task) s_load_bad = 1;
                            printf("# route%d WARN: target %d (%.0f,%.0f) is INSIDE an obstacle, stop at (%.0f,%.0f)\r\n",
                                   rt_id, i + 1, tx, ty, s_tx[s_tn - 1], s_ty[s_tn - 1]);
                        }
                        s_ttask[s_tn - 1] = task;   /* 停靠点: 坐标怎么调整都还是任务点 */
                    }
                    appended = 1;
                }
                else
                {
                    printf("# route%d WARN: target %d A* fail why=%d (%.0f,%.0f)\r\n",
                           rt_id, i + 1, g_astar_fail_why, tx, ty);
                }
            }
        }

        if (!appended)
        {
            if (task) s_load_bad = 1;
            printf("# route%d WARN: target %d (%.0f,%.0f) unreachable, SKIPPED\r\n",
                   rt_id, i + 1, tx, ty);
        }

        /* 下一段从"实际落下来的最后一个航点"出发 */
        cx = s_tx[s_tn - 1];
        cy = s_ty[s_tn - 1];
    }

    AStar_ClearGuide();          /* 规划完就撤掉, 免得影响 <<p>> 单点导航 */

    s_merge_collinear_t();       /* 合并共线(任务点除外) */
    s_fold_stub();               /* 折叠 <=40mm 的碎段(任务点除外) */
    s_fold_short();              /* 去掉 <30mm 的共线碎腿(任务点除外) */
    s_task_valid = 1;            /* 这张任务表交给 s_commit */

    printf("# route%d planned: %d targets -> %d waypoints, %d A* detour(s) (%d off-line), worst deviation %.0fmm\r\n",
           rt_id, rt_n, s_tn, astar_legs, offline_legs, dev_max);
    {
        uint8_t t;
        printf("# route%d task stops (%d):", rt_id, s_tn);
        for (t = 0; t < s_tn; t++)
        {
            if (s_ttask[t]) printf(" %d(%.0f,%.0f)", t, s_tx[t], s_ty[t]);
        }
        printf("\r\n");
    }
}

static void s_route_bind(uint8_t id)
{
    if (id == 1)
    {
        rt_x = s_r1_x;  rt_y = s_r1_y;  rt_s = s_r1_s;  rt_f = s_r1_f;
        rt_n = NAV_R1_N;
        rt_task = s_r1_task;
        rt_line = 1;                 /* 路线 1 = 直线模式, 不走 A* */
    }
    else if (id == 3)
    {
        rt_x = s_r3_x;  rt_y = s_r3_y;  rt_s = s_r3_s;   rt_f = s_r3_f;
        rt_n = NAV_R3_N;
        rt_task = 0;
        rt_line = 1;                 /* G4g: route 3 uses line mode (arc corners) */
    }
    else
    {
        rt_x = s_r2_x;  rt_y = s_r2_y;  rt_s = 0;        rt_f = s_r2_f;
        rt_n = NAV_R2_N;
        rt_task = 0;
        rt_line = 1;
    }
    rt_id = id;
}

/* 按表设置该点的到点朝向; 没有表或 999 就取消 */
static void s_route_dock_yaw(uint8_t i)
{
    if (rt_f && rt_f[i] != 999) Nav_SetDockYaw((float)rt_f[i]);
    else                        Nav_SetDockYaw(999.0f);
}

void Nav_RouteStart(uint8_t which)
{
    if (which == 0)
    {
        s_route_on = 0;
        s_route_mode_restore();
        s_route_settle_ms = 0;
        g_force_strafe = 0;
        Nav_SetDockYaw(999.0f);
        Nav_Stop();
        printf("# route stopped at %d\r\n", s_route_i + 1);
        return;
    }
    if (which < 1 || which > 3)
    {
        printf("# route: 1 / 2 / 3\r\n");
        return;
    }

    /* IMU 失效时直接拒绝: yaw 不可信, 强行跑只会乱转 */
    if (g_imu_dead)
    {
        s_route_on = 0;
        g_force_strafe = 0;
        printf("# route refused: IMU DEAD (FDCAN3 无角速度帧); 固件每2s自动软复位, 可发 <<I>> 强制恢复\r\n");
        return;
    }

    s_route_bind(which);
    s_route_on = 1;
    s_route_i  = 0;
    s_route_settle_ms = 0;
    g_force_strafe = rt_s ? rt_s[0] : 0;
    /* G4: do NOT arm the final dock at route start. F3 armed it from tick 1
       (s_r1_f[9]=90 -> s_dock_on=1), so any false early finish jumped into
       NAV_ALIGN and spun forever. Line mode now stores the final heading and
       arms it only when the LAST waypoint is really reached (s_wp_next).
       Non-line mode still advances point by point -> index 0. */
    if (rt_line)
    {
        Nav_SetDockYaw(999.0f);      /* clear any dock from a previous run */
        /* 逐航点到点朝向: 999 = 不转(交给 s_wp_next 武装 dock) */
        {
            uint16_t q;
            for (q = 0; q < NAV_WP_MAX; q++)
                s_wf[q] = (int16_t)999;
            if (rt_f)
                for (q = 0; q < (uint16_t)rt_n && q < NAV_WP_MAX; q++)
                    s_wf[q] = (rt_f[q] != 999) ? (int16_t)rt_f[q] : (int16_t)999;
        }
        s_line_final_yaw = (rt_f && rt_f[rt_n - 1] != 999)
                         ? (float)rt_f[rt_n - 1] : 999.0f;
    }
    else
    {
        s_line_final_yaw = 999.0f;
        s_route_dock_yaw(0);
    }

    if (rt_line)
    {
        /* 2026-11-29: R1 = strict-ortho line mode. Force yaw_mode=3 so the
           90 deg corners are driven as continuous arcs (pure pursuit),
           not stop-turn-go. Restore on stop / DONE / FAIL. */
        s_route_mode_saved  = g_yaw_mode;
        /* G4f: mode 3 (arc, never stops) is restored. Reversal legs spin in
           place briefly (see NAV_SPIN_GATE) because a 180 deg turn cannot be
           an arc in a 50mm corridor; 90 deg corners stay continuous arcs. */
        g_yaw_mode          = 2;   /* G11: mecanum strafes slip on this chassis -> stop-turn-go (no strafe) */
        s_route_mode_forced = 1;
        printf("# route%d: yaw_mode -> 2 (stop-turn-go, no strafe), saved %d\r\n",
               rt_id, s_route_mode_saved);
        s_line_route_load();
        if (s_load_bad)
        {
            /* 有作业点被障碍盖住 / 规划不到: 宁可不跑, 也不要少停一站还跑完 */
            s_route_on = 0;
            s_route_mode_restore();
            Nav_Stop();
            printf("# route%d REFUSED: a task station is blocked by an obstacle. Send <<O>> to check the 5x5 mask.\r\n",
                   rt_id);
            return;
        }
        s_commit();
        printf("# route%d LINE mode: %d targets -> %d waypoints (L-merged)\r\n",
               rt_id, rt_n, s_tn);
        return;
    }

    if (Nav_PlanToMm(rt_x[0], rt_y[0]))
        printf("# route%d start: 1/%d%s\r\n", rt_id, rt_n,
               (rt_s && rt_s[0]) ? " (strafe)" : "");
    else
    {
        s_route_on = 0;
        g_force_strafe = 0;
        printf("# route%d FAIL at 1\r\n", rt_id);
    }
}

void Nav_RoutePoll(void)
{
    static uint8_t s_fail_printed = 0;

    g_nav_main_beat = Tick;   /* 2026-12-01: 主循环活着的心跳 */
    /* 2026-12-04: tasktick-call —— 以前主循环里根本没人调这个函数,
       一旦到站事件因为"到点朝向还没转完"被挂起(s_evt_wait), 就永久卡死。 */
    Nav_TaskEventTick();

    /* 2026-12-01: 单点规划(<<p>>/<<g>>)没有航线, 失败原因以前不打, 这里补上 */
    if (g_nav_state == NAV_FAIL && !s_route_on && !s_fail_printed)
    {
        s_fail_printed = 1;
        printf("# nav FAIL  why=%d  (1=IMU失效 2=转向超时 3=规划失败 4=起终点不可规划 5=yaw冻结 7=欧拉角冻结 8=主循环卡死 9=边走边转失控)\r\n",
               g_nav_fail_why);
    }
    if (g_nav_state != NAV_FAIL) s_fail_printed = 0;
    s_leg_report();          /* 2026-11-30: 每段跑完打一行航向/横向统计 */
    if (!s_route_on) return;

    if (g_nav_state == NAV_FAIL)
    {
        s_route_on = 0;
        s_route_mode_restore();
        s_route_settle_ms = 0;
        g_force_strafe = 0;
        Nav_SetDockYaw(999.0f);
        printf("# route%d FAIL at %d  why=%d  imu_dead=%d  state=%d\r\n",
               rt_id, s_route_i + 1, g_nav_fail_why, g_imu_dead, g_nav_state);
        if (g_nav_fail_why == 5)
            printf("#   -> yaw feedback frozen: wheels turn but IMU yaw_rate ~0; send <<I>> or power-cycle\r\n");
        if (g_nav_fail_why == 6)
            printf("#   -> stuck at segment tail: t=%.1f fd=%.1f cross=%.1f gate=%.0f\r\n",
                   g_nav_dbg_t, g_nav_dbg_fd, g_nav_dbg_cross, s_cross_gate);
        if (g_nav_fail_why == 7)
            printf("#   -> IMU euler frozen: gyro says turning but euler yaw not moving; send <<I>> or power-cycle\r\n");
        if (g_nav_fail_why == 8)
            printf("#   -> main loop stalled >%ums (printf/UART/fault); car stopped by the 5ms ISR\r\n",
                   (unsigned)NAV_MAIN_STALL_MS);
        if (g_nav_fail_why == 9)
            printf("#   -> heading never caught up while translating (slip/lock); check wheel contact\r\n");
        return;
    }
    /* 直线模式: 全部航点已在 s_wpx 里连续推进, 这里只等整条路线跑完,
       不能再逐段 Nav_PlanToMm(那会退化成每段停 300ms + 重新 A*)。 */
    if (rt_line)
    {
        if (g_nav_state != NAV_DONE) return;

        s_route_on = 0;
        s_route_mode_restore();
        s_route_settle_ms = 0;
        g_force_strafe = 0;
        Nav_SetDockYaw(999.0f);   /* F3: clear global dock, else later <<p>> turns 90 deg */
        /* 2026-11-30: 拆成两条 printf。原来 "/%d %d + 3 个 double/" 混在一条里,
           armcc 把第一个 %d 的实参漏装了(反汇编里没有 LDRB r1,[rt_id]),
           打印出来的是上一条语句 Nav_SetDockYaw 残留的 r1=0 -> "route1" 变 "route0"。 */
        printf("# route%d DONE (LINE, %d pts)\r\n", (int)rt_id, (int)rt_n);
        printf("#   final odom=(%.0f,%.0f) yaw=%.1f\r\n",
               g_pose.x, g_pose.y, g_pose.yaw * 57.29578f);
        return;
    }

    if (g_nav_state != NAV_DONE)
    {
        s_route_settle_ms = 0;
        return;
    }

    /* ---- 停稳再走 ---- */
    if (fabsf(g_chassis.fb_vx) > NAV_ROUTE_SETTLE_V ||
        fabsf(g_chassis.fb_vy) > NAV_ROUTE_SETTLE_V ||
        fabsf(g_chassis.fb_wz) > NAV_ROUTE_SETTLE_W)
    {
        s_route_settle_ms = 0;
        return;
    }
    if (s_route_settle_ms == 0) { s_route_settle_ms = Tick; return; }
    if ((uint32_t)(Tick - s_route_settle_ms) < NAV_ROUTE_SETTLE_MS) return;
    s_route_settle_ms = 0;

    s_route_i++;
    if (s_route_i >= rt_n)
    {
        s_route_on = 0;
        s_route_mode_restore();
        s_route_settle_ms = 0;
        g_force_strafe = 0;
        Nav_SetDockYaw(999.0f);
        /* 2026-11-30: 拆成两条 printf。原来 "/%d %d + 3 个 double/" 混在一条里,
           armcc 把第一个 %d 的实参漏装了(反汇编里没有 LDRB r1,[rt_id]),
           打印出来的是上一条语句 Nav_SetDockYaw 残留的 r1=0 -> "route1" 变 "route0"。 */
        printf("# route%d DONE (%d pts)\r\n", (int)rt_id, (int)rt_n);
        printf("#   final odom=(%.0f,%.0f) yaw=%.1f\r\n",
               g_pose.x, g_pose.y, g_pose.yaw * 57.29578f);
        return;
    }

    g_force_strafe = rt_s ? rt_s[s_route_i] : 0;
    s_route_dock_yaw(s_route_i);
    /* 点位到达时的里程计位姿: 和卷尺实测逐点对照, 才能分清是"里程计漂"还是"没走到" */
    printf("# wp%d reached  odom=(%.0f,%.0f) yaw=%.1f  ->  next target (%.0f,%.0f)\r\n",
           s_route_i, g_pose.x, g_pose.y, g_pose.yaw * 57.29578f,
           rt_x[s_route_i], rt_y[s_route_i]);
    if (Nav_PlanToMm(rt_x[s_route_i], rt_y[s_route_i]))
        printf("# route%d %d/%d%s%s\r\n", rt_id, s_route_i + 1, rt_n,
               (rt_s && rt_s[s_route_i]) ? " (strafe)" : "",
               (rt_f && rt_f[s_route_i] != 999) ? " (dock)" : "");
    else
    {
        s_route_on = 0;
        s_route_mode_restore();
        s_route_settle_ms = 0;
        g_force_strafe = 0;
        printf("# route%d FAIL at %d\r\n", rt_id, s_route_i + 1);
    }
}

/* 供遥测使用: 当前段的目标航向 (rad) */
float Nav_GetYawTarget(void) { return s_yaw_dbg; }

void  Nav_SetTurnWz(float wz)
{
    if (wz >= 0.3f && wz <= 2.5f) s_turn_wz_max = wz;
}
float Nav_GetTurnWz(void) { return s_turn_wz_max; }

void  Nav_SetADec(float a)
{
    if (a > 0.10f && a < 8.0f) g_nav_a_dec = a;
}
float Nav_GetADec(void) { return g_nav_a_dec; }

void Nav_SetSettleMs(uint16_t ms)
{
    if (ms <= 800u) g_nav_settle_ms = ms;   /* 超过 800ms 不接受, 防止把路线拖死 */
}
uint16_t Nav_GetSettleMs(void) { return g_nav_settle_ms; }

/* 任务做完后恢复路线: 清掉转向/驻留/暂停状态, 回到 NAV_RUN */
void Nav_ResumeAfterTask(void)
{
    /* 关键顺序: 先喂一次主循环心跳, 再清 s_task_busy,
       否则 5ms 中断会看到“心跳停在 40 秒前”而判 why=8 */
    g_nav_main_beat = Tick;
    s_pause      = 0;
    s_task_busy  = 0;
    s_mid_align  = 0;
    s_dock_on    = 0;
    s_turn_phase = 0;
    s_settle_ms  = 0;
    s_settle_t0  = 0;
    s_turn_ms    = 0;
    s_yawfz_t0   = 0;      /* yaw 冻结计时 */
    s_turn_prog_ms   = 0;  /* 转向进度检测 */
    s_turn_last_yaw  = g_pose.yaw;
    s_align_bad_t0   = 0;
    s_eulerstuck_t0  = 0;
    s_route_settle_ms = 0;
    /* 关键: 用车的实际位置作为本段起点重新开始
       (1) 重新武装当前段, 避免“本段已经结束”的旧标志卡死
       (2) 顺便吸收停车时的漂移(转向打滑 80mm 左右) */
    s_seg_x0 = g_pose.x;
    s_seg_y0 = g_pose.y;
    s_leg_begin();
    s_v_cmd    = 0.0f;      /* 2026-12-04: 放行从 0 起步 */
    s_evt_wait = 0;         /* 丢掉过期的挂起事件 */

    if (s_route_on && g_nav_state != NAV_FAIL)
    {
        if (s_wpi < s_wpn)
        {
            g_nav_state = NAV_RUN;   /* 航线还有下一段: 直接续跑(不重规划) */
        }
        else
        {
            /* 2026-12-04: resume-tail —— 已经到航线末尾, 没有下一段。
               以前会留一个 NAV_RUN + s_wpn=0 的空转态, 看着像卡死。 */
            s_wpn      = 0;
            s_route_on = 0;
            s_route_mode_restore();
            g_nav_state = NAV_IDLE;
        }
    }
}

/* 任务后重新规划到下一站: 规划 + 末航点标记为任务点 */
uint8_t Nav_PlanToStation(float x_mm, float y_mm)
{
    uint8_t i;
    if (!Nav_PlanToMm(x_mm, y_mm)) return 0;
    /* A* 会插入中间拐点, 这些拐点不能当任务点(否则每个拐点都停车+发事件) */
    for (i = 0; i + 1u < s_wpn; i++) s_wtask[i] = 0;
    if (s_wpn > 0u) s_wtask[s_wpn - 1u] = 1;   /* 只有末点停车 */
    return 1;
}

/* 2026-12-04: routeleft —— 航线里还有没跑完的航点吗 */
uint8_t Nav_RouteLeft(void)
{
    return (s_route_on && s_wpn > 0u && s_wpi < s_wpn) ? 1u : 0u;
}

uint8_t Nav_RouteBusy(void)  { return s_route_on; }
uint8_t Nav_RouteIndex(void) { return s_route_i; }
