/**
 * auto_ring.c —— 地面霍夫圆对准（照 auto_pickup 的结构）
 *
 * 流程（与 auto_pickup 一致）：
 *   1) 发 <<ring N>> 让视觉切到"识别第 N 号圆"
 *   2) YawTrack_SetAuto() + Track_SetRun(1)：yaw 跟 dx、A 轴跟 dy
 *   3) 等 Track_GetValid() 且 |dx|,|dy| 小于容差 -> 锁定
 *   4) 调 ArmPutGround_Start(ring) 放料
 *
 * 触发：<<M R,N>>（H723 -> F103）或串口 <<R>>
 */
#include "auto_ring.h"
#include "yaw_track.h"
#include "track.h"
#include "vision.h"
#include "arm_put_ground.h"
#include "mcu_link.h"

#define AR_TOL_PX       8       /* 偏差小于此像素算对准 */
#define AR_LOCK_MS      400     /* 对准后保持多久才算稳 */
#define AR_TIMEOUT_MS   15000   /* 单环最长找圆时间 */

typedef enum {
    AR_IDLE = 0,
    AR_SEND_REQ,     /* 发 <<ring N>> */
    AR_TRACK,        /* yaw/A 跟随 */
    AR_LOCK,         /* 锁定，等稳定 */
    AR_PUT,          /* 放料 */
    AR_DONE
} ARState;

static ARState  s_st = AR_IDLE;
static uint8_t  s_ring = 1;
static uint32_t s_t0 = 0;
static uint32_t s_lock_t0 = 0;

void AutoRing_Start(uint8_t ring)
{
    if (ring < 1 || ring > 3) return;
    s_ring = ring;
    s_st = AR_SEND_REQ;
    s_t0 = g_ms;
}

void AutoRing_Stop(void)
{
    s_st = AR_IDLE;
    Track_SetRun(0);
    YawTrack_SetManual(YawTrack_GetPos(), 1500);
}

uint8_t AutoRing_IsRunning(void)
{
    return (s_st != AR_IDLE && s_st != AR_DONE) ? 1 : 0;
}

uint8_t AutoRing_GetRing(void)
{
    return s_ring;
}

void AutoRing_Tick(void)
{
    if (s_st == AR_IDLE) return;

    if (s_st != AR_DONE && g_ms - s_t0 > AR_TIMEOUT_MS) {
        s_st = AR_DONE;
    }

    switch (s_st) {
    case AR_SEND_REQ:
    {
        char buf[16];
        int n = 0;
        const char *h = "<<ring ";
        while (*h) buf[n++] = *h++;
        buf[n++] = (char)('0' + s_ring);
        buf[n++] = '>';
        buf[n++] = '>';
        buf[n] = 0;
        Vision_SendStr(buf);          /* USART1：让视觉切到第 N 号圆 */
        s_t0 = g_ms;
        s_st = AR_TRACK;
        break;
    }

    case AR_TRACK:
    {
        int32_t dx, dy;
        YawTrack_SetAuto();           /* yaw 跟随 dx */
        Track_SetRun(1);              /* A 轴跟随 dy */
        if (!Track_GetValid()) return;
        dx = Track_GetDx();
        dy = Track_GetDy();
        if (dx > -AR_TOL_PX && dx < AR_TOL_PX &&
            dy > -AR_TOL_PX && dy < AR_TOL_PX) {
            s_st = AR_LOCK;
            s_lock_t0 = g_ms;
        }
        break;
    }

    case AR_LOCK:
        /* 停追踪，锁住 yaw 与 A */
        Track_SetRun(0);
        YawTrack_SetManual(YawTrack_GetPos(), 1500);
        if (g_ms - s_lock_t0 >= AR_LOCK_MS) {
            ArmPutGround_Start(s_ring);
            s_st = AR_PUT;
        }
        break;

    case AR_PUT:
        if (!ArmPutGround_IsRunning()) {
            s_st = AR_DONE;
        }
        break;

    case AR_DONE:
        s_st = AR_IDLE;
        break;

    default:
        s_st = AR_IDLE;
        break;
    }
}
