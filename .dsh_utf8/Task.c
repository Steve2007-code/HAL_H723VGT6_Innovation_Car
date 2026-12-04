#include <stdio.h>
#include <string.h>
#include "Task.h"
#include "Nav.h"
#include "Chassis.h"
#include "Link.h"

/*==========================================================================
 * 说明:
 *   1) 占位数据都在 Task.h 顶部, 改那里
 *   2) Task_OnStop() 里是空的骨架, 你按注释写流程
 *   3) 下面"s_"开头的是内部积木, 对外用 Task_xxx()
 *
 * 为什么每个站都要 Task_LearnRings():
 *   A/Yaw 的位置是"相对车身"的, 而车每次停的位置都不一样,
 *   所以每个站放料之前都要用视觉重新对准 1/2/3 号圆并记录一次。
 *==========================================================================*/

static void s_lift(void);   /* 控制: 只升 B 到抬起高度 */

/*==========================================================================
 * 一、底层封装(带 TASK_ENABLE_ARM_ACTIONS 开关)
 *==========================================================================*/
static ArmErr s_move(uint32_t a, uint32_t b, float yaw, uint16_t t)
{
#if TASK_ENABLE_ARM_ACTIONS
    return Arm_MoveTo(a, b, yaw, t);
#else
    printf("#   dry: move A=%lu B=%lu Yaw=%.0f\r\n",
           (unsigned long)a, (unsigned long)b, (double)yaw);
    HAL_Delay(30); (void)t;
    return ARM_OK;
#endif
}

static void s_grip(uint8_t level)
{
#if TASK_ENABLE_ARM_ACTIONS
    (void)Arm_Grip(level, T_GRIP_MS);
#else
    printf("#   dry: grip %u\r\n", level); HAL_Delay(20);
#endif
}

static uint8_t s_vsel(uint8_t color)
{
#if TASK_ENABLE_ARM_ACTIONS
    return Arm_VisionSelect(color);
#else
    printf("#   dry: vision color %u\r\n", color); HAL_Delay(20); return 1;
#endif
}

static Came s_track(void)
{
#if TASK_ENABLE_ARM_ACTIONS
    return Arm_TrackUntilStable(CAM_STABLE_MS, CAM_TRACK_TO_MS);
#else
    printf("#   dry: track stable\r\n"); HAL_Delay(20); return CAME_OK;
#endif
}

static void s_track_stop(void)
{
#if TASK_ENABLE_ARM_ACTIONS
    Arm_TrackStop();
#endif
}

static ArmErr s_ring_align(uint8_t ring)
{
#if TASK_ENABLE_ARM_ACTIONS
    return Arm_RingAlign(ring, T_RING_MS);
#else
    printf("#   dry: ring align %u\r\n", ring); HAL_Delay(20); return ARM_OK;
#endif
}

static ArmErr s_ring_place(uint8_t ring)
{
#if TASK_ENABLE_ARM_ACTIONS
    return Arm_RingPlace(ring, T_RING_MS);
#else
    printf("#   dry: ring place %u\r\n", ring); HAL_Delay(20); return ARM_OK;
#endif
}

static ArmErr s_ring_pick(uint8_t ring)
{
#if TASK_ENABLE_ARM_ACTIONS
    return Arm_RingPick(ring, T_RING_MS);
#else
    printf("#   dry: ring pick %u\r\n", ring); HAL_Delay(20); return ARM_OK;
#endif
}

static void s_flow_chk(const char *what, ArmErr e)
{
    if (e == ARM_OK || e == ARM_E_CLAMP) return;
    printf("#   !! %s 失败 err=%d (1超时 2钳位 3无应答 4未同步)\r\n", what, (int)e);
    if (e == ARM_E_NOACK)
        printf("#      提示: F103 没启动流程。常见原因——没扫任务码(F103 LCD 仍显示 000+000) / 固件版本不匹配\r\n");
}


/* 安全中转: 先把 B 抬到 20000, 再把 A 缩回 4000, 最后才转 Yaw
   顺序必须是 B -> A -> Yaw, 否则伸着的臂旋转会撞车上的东西 */
static void s_safe(float yaw)
{
    s_flow_chk("safe B", Arm_MoveB_NQ(POS_HOME_B, ARM_B_PPS_DEF, T_MOVE_MS));
    s_flow_chk("safe A", Arm_MoveA_NQ(POS_TRAVEL_A, ARM_A_PPS_DEF, T_MOVE_MS));
    s_flow_chk("safe Y", Arm_MoveYaw(yaw, ARM_YAW_DPS_DEF, T_MOVE_MS));
}

/*==========================================================================
 * 二、对外积木
 *==========================================================================*/
void Task_Home(void)
{
    /* 行驶位: 收臂 A=1000, B=20000, Yaw=-115 */
    s_flow_chk("travel", s_move(POS_DRIVE_A, POS_HOME_B, POS_HOME_YAW, T_MOVE_MS));
}
void Task_Retract(void)
{
    /* 收拢位: 上电回零后 / 收车时 */
    s_flow_chk("retract", s_move(POS_RETRACT_A, POS_HOME_B, POS_HOME_YAW, T_MOVE_MS));
}



void Task_Grip(uint8_t level)
{
    s_grip(level);
}

/* 记录 1/2/3 号圆: 每站放料前都要调用一次 */
void Task_LearnRings(void)
{
    uint8_t r;
    s_safe(POS_SCAN_YAW);                  /* 先 A4000/B20000/Y+90 (相机朝向识别区) */
    printf("#   记录 1/2/3 号圆位姿\r\n");
    for (r = 1; r <= 3u; r++)
    {
        /* B 由 F103 在第一个圆时降到 9000, 之后一直保持; 三个圆识别完再抬回 20000 */
        printf("#   对准 %u 号圆...\r\n", r);
        s_flow_chk("ring align", s_ring_align(r));
    }
    s_flow_chk("scan up", Arm_MoveB_NQ(POS_HOME_B, ARM_B_PPS_DEF, T_MOVE_MS));
}

/* 从车上取一件: 选色 -> 视觉对准 -> 去取料位 -> 夹紧 -> 抬起 */

/* 放到 ring 号圆: F103 去记录的位姿 + B 降到环面 + 开爪 + 抬回
   stack=1 时用叠放高度(先按 POS_STACK_B 下去, 再开爪) */
void Task_PutOnRing(uint8_t ring, uint8_t stack)
{
    if (stack)
    {
        /* 叠放: 先到环的水平位, 再降到叠放高度 */
        s_flow_chk("ring goto", s_ring_align(ring));   /* 视觉对准: A/Yaw 停在环的水平位 */
#if TASK_ENABLE_ARM_ACTIONS
        (void)Arm_MoveB_NQ(POS_STACK_B, ARM_B_PPS_DEF, T_MOVE_MS);   /* 只动 B: 降到叠放高度 */
#else
        printf("#   dry: B down to %u (stack)\r\n", (unsigned)POS_STACK_B);
        HAL_Delay(20);
#endif
        s_grip(ARM_GRIP_OPEN);
        s_lift();
    }
    else
    {
        s_flow_chk("ring place", s_ring_place(ring));
    }
}

/* 从 ring 号圆取回一件 */
void Task_GetFromRing(uint8_t ring)
{
    s_flow_chk("ring pick", s_ring_pick(ring));
}

/* 手里有件, 放回车上物料盘 */
/* 放回车上第 slot(0~2) 号槽 */
void Task_PutBackToSlot(uint8_t slot)
{
    uint32_t a = POS_SLOT_A0;
    float    y = POS_SLOT_YAW0;
    if (slot == 1u) { a = POS_SLOT_A1; y = POS_SLOT_YAW1; }
    if (slot >= 2u) { a = POS_SLOT_A2; y = POS_SLOT_YAW2; }

    s_safe(y);                             /* 先 B20000/A4000, Yaw 到位 */
    s_flow_chk("putback A", Arm_MoveA_NQ(a, ARM_A_PPS_DEF, T_MOVE_MS));
    s_flow_chk("putback B", Arm_MoveB_NQ(POS_SLOT_B_PUT, ARM_B_PPS_DEF, T_MOVE_MS));
    s_grip(ARM_GRIP_OPEN);
    s_lift();
}



/* 叠放: 用"下面那件物料的颜色"做视觉对准, 再把 B 降到叠放高度放上去
   流程: 选色(开 A/Yaw 跟随) -> 等稳定 -> 锁定 -> 只降 B -> 开爪 -> 抬起
   注意: 调用时手里必须已经拿着件(夹紧 50 度) */
/* 抬起: 只升 B 到抬起高度, A/Yaw 保持不动(避免多标两个量) */
/* 抬起/避让: 先 B 抬到 20000, 再把 A 缩回 4000 (之后才允许转 Yaw) */
static void s_lift(void)
{
#if TASK_ENABLE_ARM_ACTIONS
    (void)Arm_MoveB_NQ(POS_B_LIFT, ARM_B_PPS_DEF, T_MOVE_MS);
    (void)Arm_MoveA_NQ(POS_TRAVEL_A, ARM_A_PPS_DEF, T_MOVE_MS);
#else
    printf("#   dry: B up %u + A back %u\r\n", (unsigned)POS_B_LIFT, (unsigned)POS_TRAVEL_A);
    HAL_Delay(20);
#endif
}


/* 从车上第 slot(0~2) 号槽取一件: 固定位姿, 不走视觉 */
void Task_TakeFromSlot(uint8_t slot)
{
    uint32_t a = POS_SLOT_A0;
    float    y = POS_SLOT_YAW0;
    if (slot == 1u) { a = POS_SLOT_A1; y = POS_SLOT_YAW1; }
    if (slot >= 2u) { a = POS_SLOT_A2; y = POS_SLOT_YAW2; }

    s_safe(y);                             /* 先 B20000/A4000, Yaw 到位 */
    printf("#   取车上第%u号槽 (A=%lu B=%u Yaw=%.1f)\r\n",
           slot + 1u, (unsigned long)a, (unsigned)POS_SLOT_B_GRAB, (double)y);
    /* 顺序: 先到 A 位(缩回) -> 再降 B -> 夹 -> 升 B + 回避让位 */
    s_flow_chk("slot A", Arm_MoveA_NQ(a, ARM_A_PPS_DEF, T_MOVE_MS));
    s_flow_chk("slot B", Arm_MoveB_NQ(POS_SLOT_B_GRAB, ARM_B_PPS_DEF, T_MOVE_MS));
    s_grip(ARM_GRIP_CLAMPED);
    s_lift();
}


void Task_StackOnColor(uint8_t lower_color)
{
    s_safe(POS_SCAN_YAW);                  /* 先 A4000/B20000/Y+90 再开视觉 */
    printf("#   叠放: 对准颜色 %u 的上方\r\n", lower_color);
    s_vsel(lower_color);
    if (s_track() != CAME_OK) printf("#   !! 叠放对准未稳定(color=%u)\r\n", lower_color);
    s_track_stop();                        /* 锁定: A/Yaw 停在目标正上方 */
#if TASK_ENABLE_ARM_ACTIONS
    (void)Arm_MoveB_NQ(POS_STACK_B, ARM_B_PPS_DEF, T_MOVE_MS);   /* 只降 B */
#else
    printf("#   dry: B down to %u (stack)\r\n", (unsigned)POS_STACK_B);
    HAL_Delay(20);
#endif
    s_grip(ARM_GRIP_OPEN);                 /* 松开 */
    s_lift();
}


/* ---- 可选: F103 固定位姿整段流程 ---- */
void Task_PickupAll(uint8_t batch)
{
#if TASK_ENABLE_ARM_ACTIONS
    s_flow_chk("AutoPickup", Arm_PickupAll(batch, T_FLOW_MS));
#else
    printf("#   dry: AutoPickup\r\n"); HAL_Delay(20);
#endif
}

void Task_PlaceAll(void)
{
#if TASK_ENABLE_ARM_ACTIONS
    s_flow_chk("AutoPlace", Arm_PlaceAll(T_FLOW_MS));
#else
    printf("#   dry: AutoPlace\r\n"); HAL_Delay(20);
#endif
}

void Task_UnloadAll(void)
{
#if TASK_ENABLE_ARM_ACTIONS
    s_flow_chk("AutoUnload", Arm_UnloadAll(T_FLOW_MS));
#else
    printf("#   dry: AutoUnload\r\n"); HAL_Delay(20);
#endif
}

/*==========================================================================
 * 三、任务码(可选)
 *==========================================================================*/
static char    s_code[16] = "";
static uint8_t s_g[4][3];
static uint8_t s_ok = 0;

void Task_SetMissionCode(const char *s)
{
    uint8_t i, k, grp = 0;
    if (s == NULL) return;
    while (*s == ' ') s++;
    strncpy(s_code, s, 15); s_code[15] = 0;
    for (i = 0; i < 15u; i++) if (s_code[i] == '\r' || s_code[i] == '\n') s_code[i] = 0;
    s_ok = 0;
    for (k = 0; k < 4u; k++) for (i = 0; i < 3u; i++) s_g[k][i] = 0;
    i = 0;
    while (s_code[i] && grp < 4u)
    {
        uint8_t j;
        for (j = 0; j < 3u; j++)
        {
            if (s_code[i] < '0' || s_code[i] > '9') return;
            s_g[grp][j] = (uint8_t)(s_code[i] - '0'); i++;
        }
        grp++;
        if (grp < 4u)
        {
            if (s_code[i] != '+' && s_code[i] != '/' && s_code[i] != ',' && s_code[i] != '-') return;
            i++;
        }
    }
    s_ok = (grp == 4u) ? 1u : 0u;
    if (s_ok)
        printf("# 任务码 %s: 批1色%u%u%u 环%u%u%u | 批2色%u%u%u 环%u%u%u\r\n", s_code,
               s_g[0][0], s_g[0][1], s_g[0][2], s_g[1][0], s_g[1][1], s_g[1][2],
               s_g[2][0], s_g[2][1], s_g[2][2], s_g[3][0], s_g[3][1], s_g[3][2]);
    else
        printf("# 任务码解析失败: %s\r\n", s_code);
}

const char *Task_GetMissionCode(void) { return s_code; }
uint8_t     Task_MissionOK(void)      { return s_ok; }

uint8_t Task_Color(uint8_t batch, uint8_t i)
{
    if (i > 2u) return 0;
    if (batch == 1u) return s_g[0][i];
    if (batch == 2u) return s_g[2][i];
    return 0;
}

uint8_t Task_Ring(uint8_t batch, uint8_t i)
{
    if (i > 2u) return 0;
    if (batch == 1u) return s_g[1][i];
    if (batch == 2u) return s_g[3][i];
    return 0;
}

uint8_t Task_RingOfColor(uint8_t color)
{
    uint8_t i;
    for (i = 0; i < 3u; i++) if (s_g[0][i] == color) return s_g[1][i];
    return 0;
}

/*==========================================================================
 * Stop8 叠放: 先扫描记录 3 个堆叠位置, 再逐个取料去放
 *   环 r 上是什么颜色 = 第1批里"放到 r 号环"的那一件的颜色
 *   (Task_Ring(1,i) == r  ->  colour = Task_Color(1,i))
 *==========================================================================*/
static uint32_t s_stk_a[4];        /* 按环号 1~3 存 A */
static float    s_stk_yaw[4];      /* 按环号 1~3 存 Yaw */
static uint8_t  s_stk_ok[4];

/* 环 r 上是第1批的哪个颜色 */
static uint8_t s_color_on_ring(uint8_t r)
{
    uint8_t i;
    for (i = 0; i < 3u; i++)
        if (Task_Ring(1, i) == r) return Task_Color(1, i);
    return 0;
}

/* 扫描 3 个环的位置(按该环上物料的颜色识别), 记录 A/Yaw */
void Task_ScanStackPositions(void)
{
    uint8_t r, col;
    ArmPos_t p;

    s_safe(POS_SCAN_YAW);                 /* B20000 / A4000 / Yaw +90 */
    for (r = 0; r <= 3u; r++) s_stk_ok[r] = 0;

    for (r = 1; r <= 3u; r++)
    {
        col = s_color_on_ring(r);
        printf("#   扫描 %u 号环 (上面是颜色 %u)...\r\n", r, col);
        if (col < 1u || col > 6u)
        {
            printf("#   !! 任务码里没有放到 %u 号环的物料\r\n", r);
            continue;
        }
        s_vsel(col);
        if (s_track() != CAME_OK)
        {
            printf("#   !! 颜色 %u 对准未稳定\r\n", col);
            continue;
        }
        s_track_stop();
        if (Arm_GetPos(&p, 500u) == ARM_OK)
        {
            s_stk_a[r]   = (p.a > 0) ? (uint32_t)p.a : 0u;
            s_stk_yaw[r] = p.yaw_act;
            s_stk_ok[r]  = 1u;
            printf("#   -> 记录: A=%lu Yaw=%.1f\r\n", (unsigned long)s_stk_a[r], (double)p.yaw_act);
        }
    }
    /* 扫描完抬 B 回 20000, 准备去取料 */
    (void)Arm_MoveB_NQ(POS_HOME_B, ARM_B_PPS_DEF, T_MOVE_MS);
}

/* 去记录的环位置, 只降 B 到叠放高度 -> 开爪 -> 抬 */
void Task_StackAtRing(uint8_t ring)
{
    if (ring < 1u || ring > 3u || !s_stk_ok[ring])
    {
        printf("#   !! %u 号环没有记录位置, 跳过\r\n", ring);
        return;
    }
    s_flow_chk("stack goto", Arm_MoveTo(s_stk_a[ring], POS_HOME_B, s_stk_yaw[ring], T_MOVE_MS));
    s_flow_chk("stack down", Arm_MoveB_NQ(POS_STACK_B, ARM_B_PPS_DEF, T_MOVE_MS));
    s_grip(ARM_GRIP_OPEN);
    s_lift();
}

/*==========================================================================
 * 四、★★★ 你写流程的地方 ★★★
 *
 * 可用积木:
 *   Task_Home()                    回待机位
 *   Task_LearnRings()              记录 1/2/3 号圆(每站放料前必须调)
 *   Task_TakeFromCar(color)        从车上取一件(1红2黄3蓝4绿5黑6浅蓝)
 *   Task_PutOnRing(ring, stack)    放到 ring 号圆, stack=1 表示叠放
 *   Task_GetFromRing(ring)         从 ring 号圆取回
 *   Task_PutBackToCar()            放回车上物料盘
 *   Task_Grip(level)               0=夹紧 1=松开 2=大打开 3=让开摄像头
 *   Task_PickupAll/PlaceAll/UnloadAll   F103 的固定位姿整段流程(不用视觉)
 *   Arm_MoveTo(a,b,yaw,ms)         想自己动轴时直接用
 *==========================================================================*/
/* 原地把车头转到指定朝向(deg, 0=+X/右, 90=+Y/上), 用导航融合的 g_pose.yaw 闭环
   只在本函数里控制底盘, 调用时导航已暂停, 不会冲突 */

void Task_OnStop(uint8_t n)
{
    uint8_t i;                     /* C90: 声明放函数开头, 不能写在 for 里 */

#if !TASK_ENABLE_ARM_ACTIONS
    /* dry 模式: 不跑任何任务流程, 只打一行 */
    printf("#   [dry] station %u: arm not moved\r\n", n);
    return;
#endif


    switch (n)
    {
    /* ---- 1 启停区: 出发 ---- */
    case 1:
        break;

    /* ---- 2 扫码点: 码由 K230d -> F103 自己处理 ---- */
    case 2:
        break;

    /* ---- 3 夹取区 第1批: 转盘抓 3 件上车 ---- */
    case 3:
        Task_PickupAll(1);   /* 批1: 任务码第1组颜色 */          /* M,12 颜色顺序 F103 自己从二维码取 */
        Task_Home();
        break;

    /* ---- 4 粗加工 第1批: 记录圆 -> 放 3 件 -> 全部取回车上 ---- */
    case 4:
        Task_LearnRings();         /* 必须: 停车位置每站不同, 要重新记录 */
        for (i = 0; i < 3; i++)
        {
            printf("#   [批1] 第%u件: 颜色=%u  目标环=%u\r\n",
                   i + 1u, Task_Color(1, i), Task_Ring(1, i));
            Task_TakeFromSlot(i);
            Task_PutOnRing(Task_Ring(1, i), 0);
        }
        for (i = 0; i < 3; i++)
        {
            Task_GetFromRing(Task_Ring(1, i));    /* 从圆上取回 */
            Task_PutBackToSlot(i);                /* 放回车上第 i 号槽 */
        }
        Task_Home();
        break;

    /* ---- 5 暂存区 第1批: 放到暂存区的圆, 不取回 ---- */
    case 5:
        Task_LearnRings();                            /* 暂存区的 1/2/3 号圆 */
        for (i = 0; i < 3; i++)
        {
            Task_TakeFromSlot(i);
            Task_PutOnRing(Task_Ring(1, i), 0);
        }
        Task_Home();
        break;

    /* ---- 6 夹取区 第2批 ---- */
    case 6:
        Task_PickupAll(2);   /* 批2: 任务码第3组颜色 */
        Task_Home();
        break;

    /* ---- 7 粗加工 第2批: 用第2批的颜色与环号 ---- */
    case 7:
        Task_LearnRings();
        for (i = 0; i < 3; i++)
        {
            Task_TakeFromSlot(i);                     /* 第2批第 i 件 */
            Task_PutOnRing(Task_Ring(2, i), 0);   /* 第2批的环号 */
        }
        for (i = 0; i < 3; i++)
        {
            Task_GetFromRing(Task_Ring(2, i));
            Task_PutBackToSlot(i);
        }
        Task_Home();
        break;

    /* ---- 8 暂存区 第2批: 先扫描记录 3 个堆叠位置, 再逐个取料去叠 ----
       环 r 上的颜色 = 第1批里"放到 r 号环"的那件的颜色 (Task_Ring(1,i)/Task_Color(1,i)) */
    case 8:
        Task_ScanStackPositions();                    /* ① 一次性识别并记录 3 个位置 */
        for (i = 0; i < 3; i++)
        {
            Task_TakeFromSlot(i);                     /* ② 取车上第2批第 i 件 */
            Task_StackAtRing(Task_Ring(1, i));        /* ③ 去第1批第 i 件所在环的记录位置叠放 */
        }
        Task_Home();
        break;

    /* ---- 9 回启停区: 收臂 ---- */
    case 9:
        Task_Retract();
        break;

    default:
        break;
    }
}

/*==========================================================================
 * 五、调度(不用改)
 *==========================================================================*/
void Task_Init(void)
{
    Arm_Init();
}

/* 只执行第 n 号任务点的动作, 不启动/不推进路线(远程调试、抱车测试用)
   与正常到站完全相同: 暂停路线 + 抑制主循环停顿看门狗 + 跑任务 + 放行 */
void Task_RunStation(uint8_t n)
{
    if (n < 1u || n > 9u)
    {
        printf("# usage: <<R Stop1>> .. <<R Stop9>>\r\n");
        return;
    }

    /* 手动模式不会走 Task_Poll, 这里必须自己同步一次任务码 */
    Task_SyncMissionFromArm();

    /* 需要任务码的站: 码不全就不动, 避免环号=0 跑到错位置 */
#if TASK_ENABLE_ARM_ACTIONS
    if ((n == 4u || n == 5u || n == 7u || n == 8u) && !Task_MissionOK())
#else
    if (0)      /* dry 模式(不动机械臂): 不拦截, 方便只跑路线调朝向 */
#endif
    {
        printf("#   !! 没有任务码(颜色/环号全是0), 拒绝执行 n=%u\r\n", n);
        printf("#      先扫码(F103 LCD 会显示码), 或 <<W 213+123+321+321>> 手动设\r\n");
        return;
    }

    printf("# TASK n=%u (manual, car held)\r\n", n);
    Nav_HoldPause(1);
    Nav_TaskBusy(1);
    Task_OnStop(n);
    /* 2026-12-04: runstation —— 必须"先喂心跳再清 busy", 直接 Nav_TaskBusy(0)
       会让 5ms 中断看到"心跳停在 90 秒前", 立刻判 why=8 把车停死。 */
    Nav_ResumeAfterTask();
    Nav_HoldPause(0);
}

/* 发车瞬间把臂切到行驶避让位: 只下发指令, 立刻返回
   (不能用 Arm_MoveTo: 它会等 yaw 转到位, 阻塞主循环 -> why=8) */
void Task_TravelAsync(void)
{
#if TASK_ENABLE_ARM_ACTIONS
    Link_SendM(3, -2007, 1800, 3);   /* yaw -115 deg */
    Link_SendM(2, 22000, 0, 3);      /* B 22000 */
    Link_SendM(1, 1000, 0, 3);       /* A 1000 (行驶时收回) */
#endif
}

/* 2026-12-04: visit-scope —— 访问计数提到文件级, 才能被 <<R 1>> 复位。
   以前是 s_station_no() 里的 static: 跑第二圈时起点坐标的计数已经是 1,
   于是 <<R 1>> 后到起点就被判成 9 号站(收臂站), 整圈直接"全部完成"不动。 */
static uint8_t s_visit[5];

/* 按坐标把到站映射成任务点编号(1..9), 不怕 A* 插点/合并
   同一坐标会去两次, 用访问计数区分: 第1次/第2次 */
static uint8_t s_station_no(float x, float y)
{
    static const struct { float x, y; uint8_t n1, n2; } T[] = {
        { 2250.0f,  150.0f, 1, 9 },   /* 启停区: 第1次=出发(空), 第2次=收臂 */
        { 2075.0f, 1225.0f, 2, 2 },   /* 扫码点 */
        { 1200.0f, 2050.0f, 3, 6 },   /* 夹取区: 批1 / 批2 */
        { 1200.0f,  375.0f, 4, 7 },   /* 粗加工: 批1 / 批2 */
        {  375.0f, 1225.0f, 5, 8 }    /* 暂存区: 批1 / 批2 */
    };
    uint8_t i;

    for (i = 0; i < 5u; i++)
    {
        float dx = x - T[i].x, dy = y - T[i].y;
        if (dx < 0.0f) dx = -dx;
        if (dy < 0.0f) dy = -dy;
        if (dx <= 30.0f && dy <= 30.0f)   /* 60->30mm: 防止 A* 拐点路过时误匹配站点 */
        {
            uint8_t k = (s_visit[i] == 0u) ? T[i].n1 : T[i].n2;
            if (s_visit[i] < 200u) s_visit[i]++;
            return k;
        }
    }
    return 0;
}

/* 2026-12-04: reset-fn —— 任务调度状态提到文件级,
   这样 <<R 1>> 重新跑图时能整体复位(否则 s_ph/s_n 残留 + 站点计数污染)。 */
static uint8_t  s_ph    = 0;      /* 0=收事件 1=等车头转向 2=跑任务 */
static uint8_t  s_n     = 0;
static uint32_t s_t0    = 0;
static float    s_tgt   = 0.0f;   /* 目标朝向(rad) */
static float    s_tdeg  = 0.0f;   /* 目标朝向(deg) */
static uint8_t  s_tries = 0;      /* 本次转车头已经补发了几次 */

#define TASK_FACE_TOL   0.045f    /* 2.6 度: 车头到位判据 */
#define TASK_FACE_MS    6000u     /* 单站转车头硬超时(到点就不等了) */
#define TASK_SETTLE_MS  60u       /* 到站后先等 60ms 让车停稳再做动作 */

void Task_ResetStations(void)
{
    uint8_t i;
    s_ph    = 0u;
    s_n     = 0u;
    s_t0    = 0u;
    s_tgt   = 0.0f;
    s_tdeg  = 0.0f;
    s_tries = 0u;
    for (i = 0; i < 5u; i++) s_visit[i] = 0u;
    /* 2026-12-04: task.startcount —— 出发点就在启停区时, 先把它记成"已访问 1 次"。
       航线装载会把脚下那一点跳过(不发事件、也不计访问), 不补这一下, 跑完一圈
       回到启停区会被判成"第 1 次到访" = 1 号站, 然后又去跑第二圈。 */
    if (g_pose.x > 2200.0f && g_pose.x < 2300.0f &&
        g_pose.y >  100.0f && g_pose.y <  200.0f)
        s_visit[0] = 1u;
    printf("# 站点计数已复位 (<<R 1>> 重新跑图)\r\n");
}

void Task_Poll(void)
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
            printf("#   -> 车头已到 %.1f deg\r\n", (double)(g_pose.yaw * 57.29578f));
            s_ph = 2u;
            return;
        }

        if (el >= TASK_FACE_MS || s_tries >= 2u)              /* 兜底: 不再等 */
        {
            Nav_AlignCancel();                                /* 停掉原地转, 别抢底盘 */
            printf("#   -> 转车头没到位(现在 %.1f deg, 差 %.1f), 继续任务\r\n",
                   (double)(g_pose.yaw * 57.29578f), (double)(e * 57.29578f));
            s_ph = 2u;
            return;
        }

        s_tries++;
        printf("#   -> 车头还差 %.1f deg, 再下一次原地对准\r\n", (double)(e * 57.29578f));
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

        printf("# TASK n=%u (车头已就位) -> 开始任务\r\n", s_n);
        Task_OnStop(s_n);

        Nav_ResumeAfterTask();   /* 先喂心跳再清 busy, 然后回 NAV_RUN */
        printf("#   [resume] state=%u wp=%u yaw=%.1f tgt=%.1f\r\n",
               (unsigned)g_nav_state, (unsigned)g_nav_wp_index,
               (double)(g_pose.yaw * 57.29578f),
               (double)(Nav_GetYawTarget() * 57.29578f));

        nxt = (s_n < 9u) ? (uint8_t)(s_n + 1u) : 0u;

        if (Nav_RouteLeft())
        {
            /* 2026-12-04: 航线还装着下一段 -> 直接续跑。
               以前每站都重新 A* 规划: 丢掉人画的圆角/带过拐点, 每个拐点都
               停车转向 + 200ms 驻留, 整圈白白多几十秒, 还容易在窄道里蹭。 */
            printf("#   -> 沿航线继续 (wp=%u/%u)\r\n",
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
                printf("#   -> 已规划到下一站 n=%u (%.0f,%.0f)\r\n",
                       (unsigned)nxt, (double)sx[nxt], (double)sy[nxt]);
            else
                printf("#   !! 规划到 n=%u 失败\r\n", (unsigned)nxt);
        }
        else
        {
            printf("#   全部站点完成\r\n");
        }
        printf("# TASK n=%u done -> resume\r\n", s_n);
        return;
    }

    /* ---------- 阶段0: 收到到站事件, 先把车头转到地图朝向 ---------- */
    if (!Nav_TakeTaskEvent(&n, &wp, &x, &y)) return;

    /* 导航已经判失败: 事件直接丢掉, 不要带着不可信的朝向去做机械臂动作 */
    if (g_nav_state == NAV_FAIL)
    {
        printf("# TASK wp=%u: 导航已失败(why=%u), 丢弃本次到站事件\r\n",
               (unsigned)wp, (unsigned)g_nav_fail_why);
        return;
    }

    /* n 就是导航给的"第几个到站任务点"(1..8); 坐标匹配失败时用它兜底 */
    {
        uint8_t n_evt = n;
        n = s_station_no(x, y);
        if (n == 0u && n_evt >= 1u && n_evt <= 8u)
        {
            /* 2026-12-04: 位姿漂了几十毫米就匹配不上(+-30mm 窗口) -> 以前整站被跳过。
               R1 航线的第 k 个到站任务点就是 k+1 号站(1 号站是出发点, 不发事件)。 */
            n = (uint8_t)(n_evt + 1u);
            printf("# TASK wp=%u (%.0f,%.0f): 坐标没匹配上, 按到站序号取 n=%u\r\n",
                   (unsigned)wp, (double)x, (double)y, (unsigned)n);
        }
    }
    if (n == 0u)
    {
        printf("# TASK wp=%u (%.0f,%.0f): 未匹配到任务点, 跳过\r\n",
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

        printf("# TASK n=%u  wp=%u  (%.0f,%.0f) 当前车头=%.1f deg\r\n",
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
                printf("#   -> 车头已对准 %.0f deg, 不必转\r\n", (double)s_tdeg);
                s_ph = 2u;
            }
            else
            {
                printf("#   -> 转车头到 %.0f deg\r\n", (double)s_tdeg);
                Nav_AlignMid(s_tdeg);   /* 导航自己原地转, 完成自动回 NAV_RUN */
                s_ph = 1u;
            }
        }
    }
}

void Task_SyncMissionFromArm(void)
{
    int32_t g[4];
    char    s[20];
    uint8_t i, k;

    if (Task_MissionOK()) return;
    if (!Arm_GetMissionCode(g, 200u)) return;   /* 只查一次, 别阻塞主循环(why=8) */

    for (i = 0; i < 4u; i++)
    {
        int32_t v = g[i];
        if (v < 0) v = 0;
        if (v > 999) v = 999;
        s[i * 4u + 0u] = (char)('0' + (v / 100) % 10);
        s[i * 4u + 1u] = (char)('0' + (v / 10) % 10);
        s[i * 4u + 2u] = (char)('0' + v % 10);
        if (i < 3u) s[i * 4u + 3u] = '+';
    }
    s[15] = 0;
    (void)k;
    Task_SetMissionCode(s);
}
