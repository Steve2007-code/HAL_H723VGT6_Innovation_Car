#include "auto_ring.h"
#include "stepper.h"
#include "track.h"
#include "yaw_track.h"
#include "vision.h"
#include "servo.h"
#include "mcu_link.h"   /* Link_GetYawPos / Link_IsLost */

/*==========================================================================
 * 参数
 *==========================================================================*/
#define R_DZ             2        /* 对准死区(像素): ±2 */
/* 2026-12-04: 判据从"170ms 计时"改成"连续 3 帧 |dx|,|dy| <= R_DZ",
   和 auto_pickup 的 PU_ALIGN_FRAMES 统一。计时法的问题: 相机掉一帧
   照样累计时间, 会在只有 2 帧达标时就判"对准"。 */
#define R_ALIGN_FRAMES   3u       /* 连续 3 帧都在 ±2px 内就判对准 */
#define R_STABLE_MS      100u     /* 仅用于日志/兼容, 不再参与判据 */
#define R_ALIGN_TO_MS   15000u  /* 对准总超时 */
#define R_MOVE_TO_MS    8000u   /* 轴运动超时 */

#define R_B_UP          22000u  /* B 抬起 */
#define R_SCAN_B        9000u   /* 识别圆时 B 降到这个高度 */
#define R_B_PPS         24000u  /* B 速度 = AutoPickup 的 PU_B_PPS */
#define R_B_DOWN        0u      /* B 到环面 */
#define R_A_PARK        4000u   /* A 收回(避让) */

#define R_PPS           24000u  /* A 速度 = AutoPickup 的 PU_A_PPS */
#define R_ACCEL_MS      250u    /* = PU_ACCEL_MS */
#define R_YAW_VEL       1800    /* = PU_YAW_VEL */    /* mrad/s */
#define R_YAW_TOL       20      /* yaw 到位容差(mrad) */

#define R_GRIP_CLAMP    50.0f   /* 夹紧 */
#define R_GRIP_OPEN     65.0f   /* 松开 */

/* 内部步号(S 帧上报: 100 + step) */
enum
{
    R_S_IDLE = 0,
    R_S_ALIGN_SEND,
    R_S_SCAN_DOWN,
    R_S_ALIGN_WAIT,
    R_S_ALIGN_LOCK,
    R_S_ALIGN_REC,
    R_S_GOTO_YAW,
    R_S_WAIT_YAW,
    R_S_GOTO_A,
    R_S_B_UP,
    R_S_B_WAIT,
    R_S_PLACE_DOWN,
    R_S_PLACE_OPEN,
    R_S_PLACE_UP,
    R_S_PICK_DOWN,
    R_S_PICK_CLOSE,
    R_S_PICK_UP,
    R_S_PARK,
    R_S_DONE
};

/*==========================================================================*/
static uint8_t  s_state = R_S_IDLE;
static uint8_t  s_ring  = 0;       /* 目标圆 1..3 */
static uint8_t  s_err   = 0;
static uint32_t s_t0    = 0;       /* 进入本状态的时间 */
static uint32_t s_ok_t0 = 0;       /* 视觉稳定起始 */

/* 位姿表: 0 号不用, 1..3 */
/* 2026-12-04: 对准帧计数(只在收到新视觉帧时 +1) */
static uint32_t s_align_seen = 0;
static uint8_t  s_align_cnt  = 0;

static int32_t  s_pos_a[AUTO_RING_NUM + 1];
static int32_t  s_yaw  [AUTO_RING_NUM + 1];
static uint8_t  s_has  [AUTO_RING_NUM + 1];

/*==========================================================================*/
static void s_enter(uint8_t st)
{
    s_state = st;
    s_t0 = g_ms;
}

static void s_fail(uint8_t e)
{
    s_err = e;
    s_state = R_S_IDLE;
}

static uint16_t s_elapsed(void)
{
    uint32_t d = g_ms - s_t0;
    return (d > 0xFFFFu) ? 0xFFFFu : (uint16_t)d;
}

static void s_track_off(void)
{
    Track_SetRun(0);
    Stepper_TrackOn(AXIS_A, 0);
    YawTrack_SetManual(YawTrack_GetTargetMrad(), R_YAW_VEL);
}

/* B 动作完成后该去哪(放料 or 取料), 由 Start 时设定 */
static uint8_t s_after_b = R_S_PLACE_DOWN;

/*==========================================================================*/
void AutoRing_Init(void)
{
    uint8_t i;
    s_state = R_S_IDLE;
    s_ring = 0;
    s_err  = 0;
    for (i = 0; i <= AUTO_RING_NUM; i++)
    {
        s_pos_a[i] = 0;
        s_yaw[i]   = 0;
        s_has[i]   = 0;
    }
}

uint8_t AutoRing_IsRunning(void) { return (s_state != R_S_IDLE) ? 1u : 0u; }
uint8_t AutoRing_GetStep(void)   { return s_state; }
uint8_t AutoRing_GetErr(void)    { return s_err; }

int32_t AutoRing_GetPosA(uint8_t ring)
{
    if (ring < 1u || ring > AUTO_RING_NUM || !s_has[ring]) return -1;
    return s_pos_a[ring];
}

int32_t AutoRing_GetYawMrad(uint8_t ring)
{
    if (ring < 1u || ring > AUTO_RING_NUM || !s_has[ring]) return 0;
    return s_yaw[ring];
}

void AutoRing_Clear(void)
{
    uint8_t i;
    for (i = 0; i <= AUTO_RING_NUM; i++) s_has[i] = 0;
    s_err = 0;
}

void AutoRing_Stop(void)
{
    s_track_off();
    Stepper_Stop(AXIS_A, 200);
    Stepper_Stop(AXIS_B, 200);
    s_state = R_S_IDLE;
}

/*--------------------------------------------------------------------------*/
void AutoRing_Start(uint8_t ring)
{
    if (ring < 1u || ring > AUTO_RING_NUM) return;
    s_ring = ring;
    s_err  = 0;
    s_enter(R_S_ALIGN_SEND);
}

void AutoRing_Goto(uint8_t ring)
{
    if (ring < 1u || ring > AUTO_RING_NUM) return;
    if (!s_has[ring]) { s_err = AUTO_RING_E_NOREC; return; }
    s_ring = ring;
    s_err  = 0;
    s_after_b = R_S_PLACE_DOWN;        /* 放料 */
    s_enter(R_S_GOTO_YAW);
}

void AutoRing_Pick(uint8_t ring)
{
    if (ring < 1u || ring > AUTO_RING_NUM) return;
    if (!s_has[ring]) { s_err = AUTO_RING_E_NOREC; return; }
    s_ring = ring;
    s_err  = 0;
    s_after_b = R_S_PICK_DOWN;         /* 取料 */
    s_enter(R_S_GOTO_YAW);
}

/*--------------------------------------------------------------------------*/
void AutoRing_Tick(void)
{
    uint16_t dt;

    if (s_state == R_S_IDLE) return;
    dt = s_elapsed();

    switch (s_state)
    {
    /* ---------- 对准 ---------- */
    case R_S_ALIGN_SEND:
        /* 只发一条 <<ring N>>: 相机不能接收贴在一起的两条命令,
           否则只认第一条(<<ring 0>> = 圆模式但不跟随) */
        YawTrack_SetAuto();
        Track_SetRun(1);
        Stepper_TrackOn(AXIS_A, 1);
        /* 用字面量直接发(和已验证 OK 的 M,19 完全一致), 不用栈上缓冲区拼串 */
        if (s_ring < 1u || s_ring > 3u) s_ring = 1u;
        if (s_ring == 1u)      Vision_SendStr("<<ring 1>>");
        else if (s_ring == 2u) Vision_SendStr("<<ring 2>>");
        else                   Vision_SendStr("<<ring 3>>");
        s_ok_t0 = 0;
        s_align_seen = 0;              /* 2026-12-04: 新圆, 帧计数清零 */
        s_align_cnt  = 0;
        s_enter(R_S_SCAN_DOWN);        /* 边降 B 边对齐 */
        break;

    case R_S_SCAN_DOWN:
        /* 识别已开始(<<ring N>> 已发), 现在把 B 降到 9000, 下降过程中视觉继续对齐 */
        Stepper_MoveTo(AXIS_B, (int32_t)R_SCAN_B, R_B_PPS, R_ACCEL_MS);
        s_enter(R_S_ALIGN_WAIT);
        break;

    case R_S_ALIGN_WAIT:
    {
        int16_t dx = Track_GetDx();
        int16_t dy = Track_GetDy();

        /* 2026-12-04: 连续 3 帧 ±2px。只在收到【新的视觉帧】时数一次:
           本函数 10ms 跑一次, 相机才 20~30fps, 不判帧号会把同一帧数 3 遍。 */
        if (g_last_frame_ms != s_align_seen)
        {
            s_align_seen = g_last_frame_ms;
            if (Track_GetValid() &&
                dx <= R_DZ && dx >= -R_DZ &&
                dy <= R_DZ && dy >= -R_DZ)
            {
                if (s_align_cnt < 255u) s_align_cnt++;
            }
            else s_align_cnt = 0;
        }
        /* 连续 3 帧都在死区 + B 轴已经降到 9000 停稳 -> 锁定 */
        if (s_align_cnt >= R_ALIGN_FRAMES && !Stepper_IsBusy(AXIS_B))
        {
            s_ok_t0 = g_ms;
            s_enter(R_S_ALIGN_LOCK);
        }

        if (dt > R_ALIGN_TO_MS) s_fail(AUTO_RING_E_VISION);
        break;
    }

    case R_S_ALIGN_LOCK:
        s_track_off();                            /* 锁 A/Yaw */
        s_enter(R_S_ALIGN_REC);
        break;

    case R_S_ALIGN_REC:
        /* 记录该圆的 A / Yaw 位置 */
        s_pos_a[s_ring] = Stepper_GetPos(AXIS_A);
        s_yaw[s_ring]   = YawTrack_GetTargetMrad();
        s_has[s_ring]   = 1;
        /* 记录完不升 B: 保持 9000 继续识别下一个圆;
           三个圆都识别完由 H723 统一抬回 20000 */
        Vision_SendStr("<<ring 0>>");             /* 退出圆模式 */
        s_enter(R_S_DONE);
        break;

    /* ---------- 去位姿 ---------- */
    case R_S_GOTO_YAW:
        YawTrack_SetManual(s_yaw[s_ring], R_YAW_VEL);
        s_enter(R_S_WAIT_YAW);
        break;

    case R_S_WAIT_YAW:
    {
        /* 先等 yaw 到位, 再动 A (避免伸着的臂旋转) */
        int32_t d = Link_GetYawPos() - s_yaw[s_ring];
        if (d < 0) d = -d;
        if ((!Link_IsLost() && d < R_YAW_TOL) || dt > R_MOVE_TO_MS)
        {
            Stepper_MoveTo(AXIS_A, s_pos_a[s_ring], R_PPS, R_ACCEL_MS);
            s_enter(R_S_GOTO_A);
        }
        break;
    }

    case R_S_GOTO_A:
        if (!Stepper_IsBusy(AXIS_A)) s_enter(R_S_B_UP);
        else if (dt > R_MOVE_TO_MS) s_fail(AUTO_RING_E_STEPPER);
        break;

    /* ---------- B 抬起(放料前先确保高位) ---------- */
    case R_S_B_UP:
        Stepper_MoveTo(AXIS_B, (int32_t)R_B_UP, R_PPS, R_ACCEL_MS);
        s_enter(R_S_B_WAIT);
        break;

    case R_S_B_WAIT:
        if (!Stepper_IsBusy(AXIS_B)) s_enter(s_after_b);   /* 放料 / 取料 */
        else if (dt > R_MOVE_TO_MS) s_fail(AUTO_RING_E_STEPPER);
        break;

    /* ---------- 放料: B 降到环面 -> 开爪 -> B 抬回 ---------- */
    case R_S_PLACE_DOWN:
        Stepper_MoveTo(AXIS_B, (int32_t)R_B_DOWN, R_PPS, R_ACCEL_MS);
        s_enter(R_S_PLACE_OPEN);
        break;

    case R_S_PLACE_OPEN:
        if (!Stepper_IsBusy(AXIS_B))
        {
            Servo_SetAngle(R_GRIP_OPEN);
            s_enter(R_S_PLACE_UP);
        }
        else if (dt > R_MOVE_TO_MS) s_fail(AUTO_RING_E_STEPPER);
        break;

    case R_S_PLACE_UP:
        if (!Servo_IsBusy())
        {
            Stepper_MoveTo(AXIS_B, (int32_t)R_B_UP, R_PPS, R_ACCEL_MS);
            s_enter(R_S_PARK);
        }
        break;

    /* ---------- 取料: 开爪下 -> 夹紧 -> B 抬回 ---------- */
    case R_S_PICK_DOWN:
        Servo_SetAngle(R_GRIP_OPEN);
        Stepper_MoveTo(AXIS_B, (int32_t)R_B_DOWN, R_PPS, R_ACCEL_MS);
        s_enter(R_S_PICK_CLOSE);
        break;

    case R_S_PICK_CLOSE:
        if (!Stepper_IsBusy(AXIS_B) && !Servo_IsBusy())
        {
            Servo_SetAngle(R_GRIP_CLAMP);
            s_enter(R_S_PICK_UP);
        }
        else if (dt > R_MOVE_TO_MS) s_fail(AUTO_RING_E_STEPPER);
        break;

    case R_S_PICK_UP:
        if (!Servo_IsBusy())
        {
            Stepper_MoveTo(AXIS_B, (int32_t)R_B_UP, R_PPS, R_ACCEL_MS);
            s_enter(R_S_PARK);
        }
        break;

    /* ---------- A 收回, 收尾 ---------- */
    case R_S_PARK:
        if (!Stepper_IsBusy(AXIS_B))
        {
            Stepper_MoveTo(AXIS_A, (int32_t)R_A_PARK, R_PPS, R_ACCEL_MS);
            s_enter(R_S_DONE);
        }
        break;

    case R_S_DONE:
        if (!Stepper_IsBusy(AXIS_A) && !Stepper_IsBusy(AXIS_B)) s_state = R_S_IDLE;   /* step 归 0 -> H723 收到完成 */
        break;

    default:
        s_state = R_S_IDLE;
        break;
    }
}
