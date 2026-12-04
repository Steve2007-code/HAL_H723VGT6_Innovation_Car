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
#define TASK_ENABLE_ARM_ACTIONS   0

/* ===================== 占位数据(改这里) ===================== */
/* 轴范围: A 0~6500 步, B 0~20000 步, Yaw -130~+130 度 */

#define POS_HOME_A        2500          /* 待机位 A, 已与 F103 上电回零位同步为 2500 */
#define POS_HOME_B       20000          /* 已确认 待机位 B */
#define POS_HOME_YAW     (-115.0f)      /* 已确认 待机位 Yaw(度) */

#define POS_PICK_A        1200          /* 待填: 车上取料位 A */
#define POS_PICK_B        3000          /* 待填: 车上取料位 B */
#define POS_PICK_YAW       0.0f         /* 待填 */

#define POS_LIFT_A        1800          /* 待填: 抬起(避让)位 A */
#define POS_LIFT_B       12000          /* 待填: 抬起位 B */
#define POS_LIFT_YAW       0.0f

#define POS_SLOT_A0       1000          /* 待填: 车上 1 号槽 A */
#define POS_SLOT_A1       1000          /* 待填: 车上 2 号槽 A */
#define POS_SLOT_A2       1000          /* 待填: 车上 3 号槽 A */
#define POS_SLOT_B        3000          /* 待填: 车上槽位 B(三槽共用) */
#define POS_SLOT_YAW       0.0f         /* 待填: 车上槽位 Yaw */

#define POS_TRAY_A        1000          /* 待填: 物料盘 A */
#define POS_TRAY_B        6000          /* 待填: 物料盘 B */
#define POS_TRAY_YAW      90.0f

#define POS_RING_B            0         /* 已确认 环面 B = 0 */
#define POS_STACK_B       17000         /* 待填 叠放高度(叠在第一层上) */

/* 视觉 */
#define CAM_DEADZONE_PX      12         /* 稳定死区(像素) */
#define CAM_STABLE_MS       300         /* 连续稳定时间(ms) */
#define CAM_TRACK_TO_MS    8000         /* 等稳定超时(ms) */

/* 时间 */
#define T_FLOW_MS         90000u        /* F103 整段流程超时 */
#define T_MOVE_MS          8000u        /* 单次三轴移动超时 */
#define T_RING_MS         25000u        /* 单圆对准/放料超时 */
#define T_GRIP_MS           800u        /* 夹爪动作等待 */

/* 夹爪档位(见 Arm.h): 0=50夹紧 1=65松开 2=100大打开 3=130让开摄像头 */

void Task_Init(void);
void Task_Poll(void);

/* ---- 你写的业务函数 ---- */
void Task_OnStop(uint8_t n);

/* ---- 现成积木(随便调) ---- */
void    Task_Home(void);                       /* 回待机位 */
void    Task_LearnRings(void);                  /* 记录 1/2/3 号圆位姿(每站都要重记) */
void    Task_TakeFromCar(uint8_t color);        /* 从车上取一件(旧: 用 POS_PICK) */
void    Task_TakeFromSlot(uint8_t slot);        /* ★ 从车上第 slot(0~2) 号槽取一件 */
void    Task_PutOnRing(uint8_t ring, uint8_t stack);  /* 放到 ring 号圆, stack=1 用叠放高度 */
void    Task_GetFromRing(uint8_t ring);         /* 从 ring 号圆取回一件 */
void    Task_PutBackToCar(void);                /* 放回车上(默认 1 号槽) */
void    Task_PutBackToSlot(uint8_t slot);       /* 放回车上第 slot(0~2) 号槽 */
void    Task_StackOnColor(uint8_t lower_color);  /* 按"下面那件的颜色"视觉对准后叠放 */
void    Task_Grip(uint8_t level);               /* 直接控制夹爪 */

/* ---- 可选: F103 现成的固定位姿整段流程(不用视觉) ---- */
void    Task_PickupAll(void);                   /* M,12 抓 3 件上车 */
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
