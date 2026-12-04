#ifndef __TASK_H__
#define __TASK_H__

#include "main.h"
#include "Arm.h"

/*==========================================================================
 * 到站任务层
 *   Nav 到任务点 -> Task_Poll() 暂停路线 -> Task_OnStop(n) -> 放行 -> 下一段
 *   n = 第几个任务点(1..9):
 *     1 启停区  2 扫码  3 夹取①  4 粗加工①  5 暂存①
 *     6 夹取②  7 粗加工②  8 暂存②  9 回启停区
 *==========================================================================*/

/* 安全开关: 0 = 只打印不动作; 1 = 真动作 */
#define TASK_ENABLE_ARM_ACTIONS   1   /* 0 = 只跑路线不动机械臂(调朝向用) */   /* 1 = 真动作, 0 = 只打印(dry run) */

/* ===================== 实测位姿数据 ===================== */
/* 轴范围: A 0~6500 步, B 0~20000 步, Yaw -130~+130 度 */

/* ---- ① 车上 3 个物料槽口(水平位置: A 与 Yaw 每个槽都不同) ---- */
#define POS_SLOT_A0         500         /* 1 号槽 A */
#define POS_SLOT_A1         400         /* 2 号槽 A */
#define POS_SLOT_A2         700         /* 3 号槽 A */
#define POS_SLOT_YAW0    (-121.5f)      /* 1 号槽 Yaw(度) */
#define POS_SLOT_YAW1    (-98.0f)       /* 2 号槽 Yaw */
#define POS_SLOT_YAW2    (-74.0f)       /* 3 号槽 Yaw */

/* ---- ② 槽位的两个高度 ---- */
#define POS_SLOT_B_GRAB  16000          /* 从车上夹取物料时的 B */
#define POS_SLOT_B_PUT   18000          /* 把物料放到车上时的 B */

/* ---- ③ 放置高度 ---- */
#define POS_RING_B           0          /* 放到环面时的 B */
#define POS_STACK_B       9000          /* 叠在第二层(另一个物料上方)时的 B */

/* ---- ④ 抬起高度(动作做完一律回到 20000) ---- */
#define POS_B_LIFT       22000

/* ---- ⑤ 行驶避让位 / 上电收拢位 ---- */
#define POS_TRAVEL_A      4000          /* 避让位 A: 转向/取放之间用 */
#define POS_DRIVE_A       1000          /* 行驶位 A: 每站任务做完收臂用 */
#define POS_RETRACT_A     1000          /* 上电回零后 A 收回到 1000 */
#define POS_HOME_B       22000
#define POS_HOME_YAW   (-115.0f)
#define POS_SCAN_B       9000           /* 视觉识别圆时 B 降到这个高度 */
#define POS_SCAN_YAW     90.0f          /* 视觉识别姿态: yaw +90, 相机朝向圆/物料区 */

/* ---- 夹取物料区(转盘): 到位后 B 降到 16000 抓料(由 F103 AutoPickup 内部执行) ---- */
#define POS_TURNTABLE_B  16000          /* 到达物料盘时的 B(悬停/对准高度) */
#define POS_TURNTABLE_GRAB_B  16000          /* 物料盘抓取时的 B(最低位) */

/* ---- 视觉 ---- */
#define CAM_DEADZONE_PX  2        /* 稳定死区: ±2 像素 */
/* 2026-12-04: 统一对准判据 —— 连续 3 帧 |dx|,|dy| <= 2px 就算对准。
   170ms 是按 30fps 折算的 5 帧, 多等 2 帧; 现在按 3 帧(≈100ms)。 */
#define CAM_STABLE_MS    100      /* 连续稳定 100ms ≈ 3 帧 */
#define CAM_TRACK_TO_MS    8000         /* 等稳定超时(ms) */

/* ---- 超时 ---- */
#define T_FLOW_MS         90000u        /* F103 整段流程超时 */
#define T_MOVE_MS          8000u        /* 单次三轴移动超时 */
#define T_RING_MS         18000u   /* > F103 内部 15s 对准超时 */        /* 单圆对准/放料超时 */
#define T_GRIP_MS           800u        /* 夹爪动作等待 */

/* 夹爪档位(见 Arm.h): 0=50夹紧 1=65松开 2=100大打开 3=130让开摄像头 */

void Task_Init(void);
void Task_Poll(void);
void Task_ResetStations(void);   /* <<R 1>> 重新跑图: 清站点访问计数/调度状态 */

/* ---- 你写的业务函数 ---- */
void Task_OnStop(uint8_t n);
void Task_RunStation(uint8_t n);   /* <<R StopN>>: 车不动, 只跑该站任务 */

/* ---- 现成积木(随便调) ---- */
void    Task_Home(void);                        /* 行驶避让位 A4000/B20000/-115 */
void    Task_Retract(void);
void    Task_TravelAsync(void);    /* 发车时切避让位: 只发指令不等待(不阻塞主循环) */                     /* 收拢位 A1000/B20000/-115 */
void    Task_LearnRings(void);                  /* 记录 1/2/3 号圆位姿(每站都要重记) */
void    Task_TakeFromSlot(uint8_t slot);        /* ★ 从车上第 slot(0~2) 号槽取一件 */
void    Task_PutOnRing(uint8_t ring, uint8_t stack);  /* 放到 ring 号圆, stack=1 用叠放高度 */
void    Task_GetFromRing(uint8_t ring);         /* 从 ring 号圆取回一件 */
void    Task_PutBackToSlot(uint8_t slot);       /* 放回车上第 slot(0~2) 号槽 */
void    Task_StackOnColor(uint8_t lower_color);
void    Task_ScanStackPositions(void);            /* n=8: 先扫描记录 3 个堆叠位置 */
void    Task_StackAtRing(uint8_t ring);           /* n=8: 去记录位置叠放 */  /* 按"下面那件的颜色"视觉对准后叠放 */
void    Task_Grip(uint8_t level);               /* 直接控制夹爪 */

/* ---- 可选: F103 现成的固定位姿整段流程(不用视觉) ---- */
void    Task_PickupAll(uint8_t batch);                   /* M,12 抓 3 件上车 */
void    Task_PlaceAll(void);                    /* M,8  放 3 件到圆 */
void    Task_UnloadAll(void);                   /* M,11 从圆取回 3 件 */

/* ---- 任务码(可选, F103 自己也会从二维码取) ---- */
void        Task_SetMissionCode(const char *s);
const char *Task_GetMissionCode(void);
uint8_t     Task_MissionOK(void);
void        Task_SyncMissionFromArm(void);
uint8_t     Task_Color(uint8_t batch, uint8_t i);
uint8_t     Task_Ring (uint8_t batch, uint8_t i);
uint8_t     Task_RingOfColor(uint8_t color);

#endif
