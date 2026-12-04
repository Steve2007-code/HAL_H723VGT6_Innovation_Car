#ifndef __ARM_H__
#define __ARM_H__

#include "main.h"

/*==========================================================================
 * 机械臂封装 (H723 侧)
 *   链路:  H723 --UART7(M/S)--> F103 --USART1--> 摄像头
 *   A/B 轴: 步进, 无编码器 -> 只能靠"软件位置(步数)+理论耗时"判定到位
 *   Yaw 轴: 达妙 4340, 有真反馈 -> 用 S 帧里的 yact 闭环判到位
 *==========================================================================*/

/* ---- 轴限位 (与 F103 固件一致, 单位 = 步/脉冲, 32 细分) ---- */
#define ARM_A_MIN            0
#define ARM_A_MAX            6500
#define ARM_B_MIN            0
#define ARM_B_MAX            22000

/* ---- 转台限位 (度) ---- */
#define ARM_YAW_MIN_DEG      (-130.0f)
#define ARM_YAW_MAX_DEG      (130.0f)

/* ---- 速度 ---- */
#define ARM_PPS_DEF          3000      /* 兼容旧名: A 轴默认 */
#define ARM_A_PPS_DEF        24000          /* 0 = 让 F103 用它自己的 A 默认(12000) */      /* A 轴默认 pps (与 AutoPickup 一致) */
#define ARM_B_PPS_DEF        24000          /* 0 = 让 F103 用它自己的 B 默认(24000) */      /* B 轴默认 pps (与 AutoPickup 一致) */       /* <<M A/B>> 不填 pps 时 F103 的默认值 */
#define ARM_PPS_MAX          24000      /* 命令层上限(stepper 内部 24000 到不了) */
#define ARM_ACCEL_MS         300        /* F103 的 CMD_ACCEL_MS 加减速斜坡 */
#define ARM_YAW_DPS_DEF      180.0f     /* 转台默认角速度 deg/s */
#define ARM_YAW_DPS_MAX      343.0f     /* 协议上限 */

/* ---- 到位判据 ---- */
#define ARM_TOL_STEP         6          /* A/B 软件位置容差(步) */
#define ARM_TOL_YAW_DEG      0.8f       /* 转台容差(度) */
#define ARM_STABLE_CNT       3          /* 连续几次采样都到位才算稳 */

/* ---- 夹爪(舵机角度档位, 单位=度) ----
   0 -> 50 度: 夹紧物料
   1 -> 65 度: 松开
   2 -> 100 度: 大打开
   3 -> 130 度: 视觉识别时让开, 不遮挡摄像头 */
#define ARM_GRIP_CLAMPED     0   /* 50 度 */
#define ARM_GRIP_OPEN        1
#define ARM_GRIP_WIDE        2
#define ARM_GRIP_CAM_CLEAR   3

/* ---- 归位目标(按你的机械结构改这三个数) ---- */
#define ARM_HOME_A           1800
#define ARM_HOME_B           1200
#define ARM_HOME_YAW_DEG     0.0f

/* ---- 视觉追踪 ---- */
/* 2026-12-04: 12px 太松(叠放时会差 1cm 以上就判"对准了"), 收到和
   F103 侧一致的 ±2px; 配合 CAM_STABLE_MS=100ms(3 帧) 判稳。 */
#define ARM_CAM_DZ_PX        2          /* 稳定死区(像素), 运行时可用 Arm_SetCamDz 改 */
#define ARM_CAM_LOST_MS      500u       /* 连续这么久都收到 9999 -> 目标丢了 */

typedef enum
{
    ARM_OK        = 0,
    ARM_E_TIMEOUT = 1,   /* 等超时 */
    ARM_E_CLAMP   = 2,   /* 目标越界, 已钳到边界(动作仍然做了) */
    ARM_E_NOACK   = 3,   /* F103 没回 S 帧 */
    ARM_E_NOSYNC  = 4,   /* 软件位置没走到目标(指令丢了/被覆盖) */
    ARM_E_PARAM   = 5    /* 参数非法 */
} ArmErr;

typedef enum
{
    CAME_OK      = 0,    /* 视觉稳定, 可以夹了 */
    CAME_TIMEOUT = 1,    /* 超时还没稳定 */
    CAME_LOST    = 2,    /* 一直 9999, 目标丢失 */
    CAME_NOACK   = 3     /* F103 没回 S 帧 / 追踪没启动 */
} Came;

typedef struct
{
    uint32_t a, b;          /* 软件位置(步) */
    float    yaw_tgt;       /* 转台目标角(度) */
    float    yaw_act;       /* 转台实际角(度, 来自 4340 的 A 帧, 真反馈) */
    int16_t  dx, dy;        /* 视觉偏差(像素), -9999 = 没找到 */
    uint8_t  trun;          /* 1 = A 轴正在视觉跟随 */
    uint8_t  yman;          /* 1 = Yaw 手动, 0 = Yaw 跟随视觉 */
    int32_t  step;          /* F103 当前流程步号, 0 = 没有流程 */
    int32_t  code[4];       /* 任务码 4 组, 全 0 = F103 还没读到 */
} ArmPos_t;

/* ---------- 查询 / 定位 ---------- */
void    Arm_Init(void);
uint8_t Arm_GetMissionCode(int32_t out[4], uint16_t timeout_ms);
ArmErr  Arm_GetPos(ArmPos_t *p, uint16_t timeout_ms);

ArmErr  Arm_MoveA  (uint32_t a, uint16_t pps, uint16_t timeout_ms);
ArmErr  Arm_MoveB  (uint32_t b, uint16_t pps, uint16_t timeout_ms);
/* 快速版: 不先查询(省 100~300ms 往返), 直接下发并等到位 */
ArmErr  Arm_MoveA_NQ(uint32_t a, uint16_t pps, uint16_t timeout_ms);
ArmErr  Arm_MoveB_NQ(uint32_t b, uint16_t pps, uint16_t timeout_ms);
ArmErr  Arm_MoveYaw(float yaw_deg, float deg_per_s, uint16_t timeout_ms);

/* ★ 你要的那个: 直接填 A/B/Yaw, 内部自动读当前位置、限幅、等到位 */
ArmErr  Arm_MoveTo(uint32_t a, uint32_t b, float yaw_deg, uint16_t timeout_ms);

/* ---------- 夹爪 / 归位 ---------- */
ArmErr  Arm_Grip   (uint8_t level, uint16_t timeout_ms);   /* ARM_GRIP_xxx */
ArmErr  Arm_Home   (uint16_t timeout_ms);
ArmErr  Arm_WaitIdle(uint16_t timeout_ms);                 /* 等 F103 流程空闲 */

/* ---------- 视觉 (经 F103 转发到摄像头) ---------- */
uint8_t Arm_VisionSelect(uint8_t color);   /* 1红 2黄 3蓝 4绿 5黑 6浅蓝, 0=停止 */
uint8_t Arm_VisionRing  (uint8_t ring);    /* 0=圆模式不跟踪, 1~3=第N号圆 */
uint8_t Arm_TrackStop(void);

/* ★ 启动追踪后一直等到稳定; 返回 CAME_OK 时就可以夹了 */
Came    Arm_TrackUntilStable(uint16_t stable_ms, uint16_t timeout_ms);

/* ---------- 整段流程 (F103 现成的高层流程, 一次触发等它跑完) ---------- */
/* 原料转盘抓 3 件上车(顺序/颜色由 F103 从二维码摄像头自己取) */
ArmErr  Arm_PickupAll(uint8_t batch, uint32_t timeout_ms);   /* batch=1/2 */
/* 把车上 3 件依次放到 1/2/3 号圆 */
ArmErr  Arm_PlaceAll(uint32_t timeout_ms);
/* 依次从 3/2/1 号圆取回, 送到抓取位 */
ArmErr  Arm_UnloadAll(uint32_t timeout_ms);

/* ---------- 地面霍夫圆 (F103 记录位姿, H723 只发号) ---------- */
/* 对准第 ring 号圆(视觉), 并把到达的 A/Yaw 记进 F103 的表里 */
ArmErr  Arm_RingAlign(uint8_t ring, uint16_t timeout_ms);
/* 去记录的位姿并把物料放下(B 降->开爪->B 升) */
ArmErr  Arm_RingPlace(uint8_t ring, uint16_t timeout_ms);
/* 去记录的位姿并把物料取回(开爪下->夹紧->B 升) */
ArmErr  Arm_RingPick(uint8_t ring, uint16_t timeout_ms);
/* 清空圆位姿表 */
ArmErr  Arm_RingClear(uint16_t timeout_ms);

void    Arm_SetCamDz(int16_t px);
int16_t Arm_GetCamDz(void);

#endif
