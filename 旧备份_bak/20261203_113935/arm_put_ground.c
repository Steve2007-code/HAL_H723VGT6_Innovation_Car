/**
 * arm_put_ground.c —— 地面放置原子动作（单个物料 -> 第 ring 号 Hough 圆）
 *
 * 前提：底盘已由 H723 导航到该环附近，并借 <<X,dx,Y,dy>> 微调到环心。
 *       本模块只负责机械臂：抬 B -> A 到环位 -> B 下降 -> 松爪 -> 抬 B。
 *
 * 与 auto_place 的区别：auto_place 是"3 个物料放到车上盘"的固定批量；
 * 本模块是"1 个物料放到地面某个环"，环位由参数 ring 决定。
 */
#include "arm_put_ground.h"
#include "stepper.h"
#include "servo.h"
#include "track.h"

/* 三个环对应的 A 轴位置（微步），待现场标定后改 */
static const int32_t APG_A_POS[3] = { 1000, 2000, 3000 };
/* 环面高度对应的 B 轴位置 */
#define APG_B_DOWN      16000
#define APG_B_UP        20000
#define APG_A_PPS       4000
#define APG_B_PPS       16000
#define APG_ACCEL_MS    300

typedef enum {
    APG_IDLE = 0,
    APG_UP_B,       /* 抬 B */
    APG_MOVE_A,     /* A 到环位 */
    APG_DOWN_B,     /* B 降到环面 */
    APG_OPEN,       /* 松爪 */
    APG_UP_B2,      /* 抬 B 离开 */
    APG_DONE
} APGState;

static APGState s_st = APG_IDLE;
static int32_t  s_b_down = 16000;   /* 当前目标 B 下降位置（叠放时更低） */
static uint8_t  s_ring = 1;
static uint32_t s_t0 = 0;

static uint8_t busy(void)
{
    return Stepper_IsBusy(AXIS_A) || Stepper_IsBusy(AXIS_B);
}

void ArmPutGround_Start(uint8_t ring)
{
    ArmPutGround_StartEx(ring, APG_B_DOWN);
}

void ArmPutGround_StartEx(uint8_t ring, int32_t b_down)
{
    if (ring < 1 || ring > 3) return;
    s_ring = ring;
    s_b_down = b_down;
    s_st = APG_UP_B;
    s_t0 = g_ms;
    Servo_SetAngle(50.0f);          /* 先闭合夹住 */
}

void ArmPutGround_Stop(void)
{
    s_st = APG_IDLE;
    Stepper_Stop(AXIS_A, 300);
    Stepper_Stop(AXIS_B, 300);
}

uint8_t ArmPutGround_IsRunning(void)
{
    return (s_st != APG_IDLE && s_st != APG_DONE) ? 1 : 0;
}

void ArmPutGround_Tick(void)
{
    if (s_st == APG_IDLE || s_st == APG_DONE) return;

    switch (s_st) {
    case APG_UP_B:
        if (!busy()) {
            Stepper_MoveTo(AXIS_B, APG_B_UP, APG_B_PPS, APG_ACCEL_MS);
            s_st = APG_MOVE_A;
        }
        break;

    case APG_MOVE_A:
        if (!busy()) {
            Stepper_MoveTo(AXIS_A, APG_A_POS[s_ring - 1], APG_A_PPS, APG_ACCEL_MS);
            s_st = APG_DOWN_B;
        }
        break;

    case APG_DOWN_B:
        if (!busy()) {
            Stepper_MoveTo(AXIS_B, s_b_down, APG_B_PPS, APG_ACCEL_MS);
            s_st = APG_OPEN;
            s_t0 = g_ms;
        }
        break;

    case APG_OPEN:
        if (!busy() && g_ms - s_t0 > 300) {
            Servo_SetAngle(65.0f);          /* 微松，物料落到环上 */
            s_st = APG_UP_B2;
            s_t0 = g_ms;
        }
        break;

    case APG_UP_B2:
        if (g_ms - s_t0 > 300) {
            Stepper_MoveTo(AXIS_B, APG_B_UP, APG_B_PPS, APG_ACCEL_MS);
            s_st = APG_DONE;
        }
        break;

    case APG_DONE:
        if (!busy()) s_st = APG_IDLE;
        break;

    default:
        s_st = APG_IDLE;
        break;
    }
}
