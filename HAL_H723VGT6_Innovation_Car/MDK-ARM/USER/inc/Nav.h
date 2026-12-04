#ifndef __NAV_H__
#define __NAV_H__

#include "main.h"

/*==========================================================================
 * 导航: 位姿推算 + A* 路径 + 车头跟随转向
 *   - 定位只有轮速里程计 + IMU yaw
 *   - 初始车头朝地图上方(+y, 即 row 减小方向)
 *   - 控制策略: 车头对准当前段方向前进, 走到拐点先停车原地转向,
 *     对准下一段后再前进 (原地转向注意窄道扫壁风险)
 *   - 位置环: 车体系 P + 速度反馈阻尼; 航向环: P + 角速度阻尼
 *==========================================================================*/

#define NAV_WP_MAX        128
#define NAV_ARRIVE_MM     40.0f    /* 10->40mm: 车在 0.36m/s 进站时 1cm 停不住会冲过头, 4cm 正常刹停(视觉对准足够) */
#define NAV_FINAL_MM      5.0f      /* 终点到达判据 (8->5, 实测原来总差 7.5mm) */
/* 2026-12-04: task-mm —— 任务站(到站要停车做机械臂/视觉动作)的到达判据。
   40mm 对"要拍照/对圆"的站太宽(停早了偏 4cm, 相机视野边缘畸变大);
   12mm 兼顾精度和"不用蠕行太久"。普通拐点仍用 NAV_ARRIVE_MM。 */
#define NAV_TASK_MM      12.0f
#define NAV_PASS_MM       25.0f     /* 越过判据(沿段方向投影) */
#define NAV_TURN_GATE    0.026f   /* 段航向偏差>2度: 先原地转向再平移
                                      (2->1 度: 为了压掉每圈累积的几度) */
#define NAV_YAW_INIT     1.570796f /* 初始车头朝向: 地图上方(+y)=90度 */
#define NAV_CELL_MM       MAP_CELL_MM

/*---- 车体 275x275, 半宽 137.5, 余量 15 -> 152.5mm -> 4 格 ----*/
#define NAV_CAR_SIZE_MM   275.0f
#define NAV_CAR_HALF_MM   137.5f
#define NAV_CLEAR_MM      152.5f
#define NAV_CLEAR_CELLS   4

/*---- 状态 ----*/
#define NAV_IDLE          0
#define NAV_RUN           1
#define NAV_DONE          2
#define NAV_FAIL          3
#define NAV_MANUAL        4
#define NAV_ALIGN         5     /* 到点后对准指定朝向 */

typedef struct
{
    float x;        /* mm, 地图 x, 向右为正 */
    float y;        /* mm, 地图 y, 向上为正 (row 47 底 -> row 0 顶) */
    float yaw;      /* rad, 逆时针为正 */
} Pose_t;

extern Pose_t  g_pose;
extern float   g_odom_scale;        /* 里程计比例标定, 默认 1.0 */
extern float   g_nav_a_dec;         /* 减速度 m/s^2 (T 形下降段), <<D>> 现场改 */
extern uint16_t g_nav_settle_ms;    /* 转向后停稳驻留时长 ms, <<S>> 现场改 */
extern uint8_t g_nav_state;
extern uint8_t g_nav_wp_total;
extern uint8_t g_nav_wp_index;

/* 2026-11-29: 纯追踪偏航告警(横向偏差 > NAV_CROSS_WARN_MM 时置 1 并降速) */
extern uint8_t g_nav_cross_warn;

void    Nav_Init(void);
void    Nav_Update(void);                    /* 5 ms, 中断里跑 */
void    Odom_Update(void);                   /* 5 ms, 中断里跑 */
void    Nav_ResetPose(uint8_t row, uint8_t col);
void    Nav_ResetPoseTo(uint8_t row, uint8_t col, float yaw_deg);  /* 指定真实车头角 */
void    Nav_SetPoseMm(float x_mm, float y_mm, float yaw_deg);      /* 直接按 mm 设位姿 */
void    Nav_RotateTo(float deg);
void    Nav_AlignMid(float deg);    /* 路线中途到点朝向: 转完回到路线推进 */                                   /* 原地转到指定角度 */
void    Nav_RotateBy(float deg);                                   /* 相对当前角度再转 deg */
float   Nav_GetYawTarget(void);                                    /* 当前段目标航向 rad */
void    Nav_SetTurnWz(float wz);                                   /* 原地转向限速 rad/s */
float   Nav_GetTurnWz(void);
void    Nav_SetADec(float a);                                     /* 减速度 m/s^2 */
float   Nav_GetADec(void);
void     Nav_SetSettleMs(uint16_t ms);                            /* 转向后停稳驻留 ms */
uint16_t Nav_GetSettleMs(void);
/* 2026-11-29: 纯追踪横向闭环现场调参, <<X 0>> 可一键关闭回退 */
void    Nav_SetCross(float gate_mm, float k, float warn_mm);
void    Nav_GetCross(float *gate_mm, float *k, float *warn_mm);
void    Nav_SetCarrot(float mm);
float   Nav_GetCarrot(void);
uint8_t Nav_PlanToCell(uint8_t row, uint8_t col);
uint8_t Nav_PlanToMm(float x_mm, float y_mm);
uint8_t Nav_PlanToZone(uint8_t kind, uint8_t idx);
void    Nav_Stop(void);
void    Nav_SetGains(float kp, float kd, float kpy, float kdy);
void    Nav_SetDockYaw(float deg);           /* 到点朝向, 999=取消 */
void    Nav_ManualKick(void);
void    Nav_ManualOverride(void);      /* G4: <<v>> cancels route/dock/ALIGN */
void    Nav_SetManualWd(uint8_t on);
extern uint8_t g_nav_manual_wd;
void    Nav_GetGains(float *kp, float *kd, float *kpy, float *kdy);
uint8_t Nav_DockCell(uint8_t kind, uint8_t idx, uint8_t *row, uint8_t *col);
void    Nav_PrintInfo(void);
/* 2026-12-01: yaw 漂移补偿 (度/秒)。正数 = 基准 yaw 每秒往上加。
   IMU 静止时 pose_yaw 若以 +0.1 度/秒 爬, 就 <<K -0.1>> 压掉它。 */
/* 2026-12-01: 巡航速度现场可调 <<V x>> (0.10~0.75 m/s) */
/* 2026-12-01: <<J 1>> 每个拐点都停车转正(关掉摆尾), 精度换时间 */
/* 2026-12-01: <<Q dx dy>> 整条航线整体平移 mm, 抵消系统性偏置 */
/* 2026-12-01: <<B mm>> 大角度掉头前先倒退, 把自转圆心挪离物料 */
/* 2026-12-01: <<F 0/1>> 1=不用横移纠偏(默认), 改成航向切回线 */
void    Nav_SetNoStrafe(uint8_t on);
uint8_t Nav_GetNoStrafe(void);
uint8_t Nav_DestIsTask(void);      /* 1 = 当前目的地是任务点 */
uint8_t Nav_DestIsTask(void);
/* 2026-12-03: 到站任务联动 */
void    Nav_HoldPause(uint8_t on);   /* 1=原地保持, 0=放行 */
void    Nav_TaskBusy(uint8_t on);
uint8_t Nav_DockBusy(void);
void    Nav_TaskEventTick(void);   /* 主循环调用: 车头对准完才发任务事件 */     /* 1 = 到点精对准(车头转向)进行中 */    /* 1=任务执行中(抑制 why=8) */
uint8_t Nav_TakeTaskEvent(uint8_t *n, uint8_t *wp, float *x, float *y);      /* 1 = 当前目的地是任务点 */
void    Nav_SetBackoff(float mm);
float   Nav_GetBackoff(void);
void    Nav_SetRouteOffset(float dx, float dy);
float   Nav_GetRouteOffsetX(void);
float   Nav_GetRouteOffsetY(void);
void    Nav_SetAllStop(uint8_t on);
uint8_t Nav_GetAllStop(void);
void    Nav_SetVmax(float v);
float   Nav_GetVmax(void);
void    Nav_SetYawTrim(float deg_per_s);
float   Nav_GetYawTrim(void);

/* 内置路线: <<R 1>> / <<R 2>> 一键跑图, <<R 0>> 停止 */
/* 转向策略: 0=锁车头永不转 1=只在大角度(>100度)转 2=默认,车头跟随段方向
   3=纯追踪圆弧过渡(不停车、不原地转, 前瞻点引导, 转角大时自动降速) */
extern uint8_t g_yaw_mode;

/* 失败原因: 1=IMU失效 2=转向超时 3=规划失败 4=起点/终点不可规划
   7=欧拉角冻结 8=主循环卡死 9=边走边转失控 */
/* fail reason: 1=IMU dead 2=turn timeout 3=plan fail 4=bad start/goal
   5=yaw feedback frozen 6=stuck at segment tail (G4) */
extern volatile uint8_t g_nav_fail_why;
extern volatile uint32_t g_nav_main_beat;   /* 主循环心跳, 5ms 中断里检查它 */
extern volatile float   g_nav_dbg_cross, g_nav_dbg_fd, g_nav_dbg_t;  /* G4b diag */
void    Nav_RouteStart(uint8_t on);
void    Nav_RoutePoll(void);        /* 主循环调用: 到点后推进下一点 */
uint8_t Nav_RouteBusy(void);
uint8_t Nav_PlanToStation(float x_mm, float y_mm);   /* 规划到下一站(末航点标为任务点) */
void    Nav_ResumeAfterTask(void);   /* 任务做完后恢复路线 */
/* 2026-12-04: 航线里还有没跑完的航点吗(1=有)。任务做完优先沿已装好的航线
   续跑, 不再每站重新 A* —— 重规划会丢掉人画的圆角/带过拐点, 整圈慢一大截。 */
uint8_t Nav_RouteLeft(void);
/* 2026-12-04: 放弃"到点朝向"的原地对准(站内转不动/任务层等不及)。
   不破坏航线: 有航线就回 NAV_RUN 继续推进, 否则停车。 */
void    Nav_AlignCancel(void);
uint8_t Nav_RouteIndex(void);

/* 5x5 大格障碍封锁 (2026-11-30): 详细分界见 AStar.h 的 BIG_N 注释。
   调用后地图整张重建(距离场/可规划表), 正在跑图会先把车停住。 */
uint8_t Nav_SetObstacle(uint8_t i, uint8_t j, uint8_t on);
void    Nav_ClearObstacles(void);
void    Nav_PrintObstacles(void);

#endif
