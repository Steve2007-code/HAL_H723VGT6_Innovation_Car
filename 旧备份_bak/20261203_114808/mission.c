/**
 * mission.c —— 全流程任务编排（F103 主控）
 *
 * 流程（按用户描述）：
 *   自检 -> 等二维码 -> 显示任务码 -> 导航扫码..
 *   第1批: 夹取点抓3个 -> 粗加工点放3个(Hough圆) -> 原地点按第1组颜色取回车上
 *          -> 暂存点放3个(Hough圆, 第2组环位)
 *   第2批: 夹取点抓3个 -> 粗加工点放3个 -> 取回 -> 暂存点叠放到第1批上面
 *   -> 回启停 -> 显示计数
 *
 * 依赖：
 *   AutoPickup_Start()/GetOrderColor()   抓 3 个到车上盘（已有）
 *   AutoPlace_Start()/AutoUnload_Start() 车上盘 <-> 地面?（现有的是盘，地面需新原子动作）
 *   Link_SendM(10, point_id)             请求 H723 导航到停车点（待实现）
 *   Vision 用 <<color N>> 切目标（已有）
 *
 * 停车点编号（全局顺序，用户确认）：
 *   1 = 扫码点
 *   2 = 夹取点（唯一固定车位）
 *   3 = 粗加工点
 *   4 = 暂存点
 *   5 = 启停点
 */
#include "mission.h"
#include "auto_pickup.h"
#include "auto_place.h"
#include "stepper.h"
#include "yaw_track.h"
#include "arm_put_ground.h"
#include "auto_ring.h"
#include "mcu_link.h"
#include "qr_scan.h"
#include "track.h"
#include "lcd.h"

/* ---------------- 停车点编号 ---------------- */
#define PT_SCAN     1
#define PT_PICK     2
#define PT_ROUGH    3
#define PT_STAGE    4
#define PT_HOME     5

/* 待机位（与上电一致） */
#define REST_A      2500
#define REST_B      20000
#define REST_YAW    (-2007)     /* -115 度 (mrad) */
#define REST_YAW_V  1500

typedef enum {
    MS_IDLE = 0,      /* 等二维码 */
    MS_QR_OK,         /* 解析完成 */
    MS_NAV,           /* 导航到某点（等回执） */
    MS_GRAB_BATCH,    /* 抓 3 个上车 */
    MS_PUT_ROUGH,     /* 放 3 个到粗加工环 */
    MS_TAKE_BACK,     /* 从粗加工环取回 */
    MS_PUT_STAGE,     /* 放 3 个到暂存环 */
    MS_PUT_STAGE2,    /* 第2批叠放 */
    MS_HOME,
    MS_REST,          /* 回待机位 */
    MS_DONE
} MissionState;

static MissionState s_st = MS_IDLE;
static uint8_t      s_batch = 0;        /* 0=第1批 1=第2批 */
static uint8_t      s_item  = 0;        /* 0..2 */
static uint32_t     s_t0    = 0;
static int32_t      s_nav_target = -1;
static uint8_t      s_nav_wait = 0;
static uint8_t      s_started  = 0;
static uint8_t      s_no_nav   = 0;   /* 当前自动流程是否已启动 */

/* 任务码：4 组，交替 颜色 / 环位 */
static uint8_t s_colors[2][3];          /* 第1、2批颜色顺序 */
static uint8_t s_rings[2][3];           /* 第1、2批对应环位 */
static uint8_t s_code_ready = 0;

/* ---------- 工具 ---------- */
static void nav_to(int32_t pt)
{
    if (s_no_nav) {                     /* 人工抱车：不导航 */
        if (pt == PT_PICK)       s_st = MS_GRAB_BATCH;
        else if (pt == PT_ROUGH) s_st = MS_PUT_ROUGH;
        else if (pt == PT_STAGE) s_st = MS_PUT_STAGE;
        else if (pt == PT_HOME)  s_st = MS_DONE;
        return;
    }
    Link_SendNavReq(pt);           /* M,10,<point> 请求底盘导航 */
    s_nav_target = pt;
    s_nav_wait = 1;
    s_st = MS_NAV;
    s_t0 = g_ms;
}

/* 解析 "156+123+516+231" -> s_colors/s_rings */
static uint8_t parse_code(const char *code)
{
    uint8_t g[4][3];
    uint8_t gi = 0, di = 0, i;
    for (i = 0; code[i] && gi < 4; i++) {
        char c = code[i];
        if (c == '+') { gi++; di = 0; continue; }
        if (c >= '0' && c <= '9') {
            if (di < 3) g[gi][di++] = (uint8_t)(c - '0');
        }
    }
    if (gi < 3) return 0;               /* 至少 3 段 */
    for (i = 0; i < 3; i++) {
        s_colors[0][i] = g[0][i];
        s_rings[0][i]  = g[1][i];
        s_colors[1][i] = g[2][i];
        s_rings[1][i]  = (gi >= 3) ? g[3][i] : 0;
    }
    return 1;
}

/* ---------- 对外 ---------- */
void Mission_StartStep(uint8_t n)
{
    s_no_nav = 1; s_started = 0; s_item = 0;
    s_batch = (n >= 4) ? 1 : 0;
    switch (n) {
    case 1: case 4: s_st = MS_GRAB_BATCH; break;
    case 2: case 5: s_st = MS_PUT_ROUGH;  break;
    case 3:         s_st = MS_PUT_STAGE;  break;
    case 6:         s_st = MS_PUT_STAGE2; break;
    default: s_no_nav = 0; s_st = MS_IDLE; break;
    }
}

uint8_t Mission_IsBusy(void)
{
    return (s_st != MS_IDLE && s_st != MS_DONE) ? 1 : 0;
}

void Mission_Init(void)
{
    s_st = MS_IDLE;
    s_batch = 0; s_item = 0;
    s_code_ready = 0;
    s_nav_target = -1;
}

void Mission_Tick(void)
{
    switch (s_st) {
    case MS_IDLE:
        if (g_qr_ready) {
            g_qr_ready = 0;
            if (parse_code(g_qr_code)) {
                s_code_ready = 1;
                s_st = MS_QR_OK;
            }
        }
        break;

    case MS_QR_OK:
        /* 显示任务码（lcd 侧已有 show_task_code，这里只切状态） */
        s_batch = 0; s_item = 0;
        nav_to(PT_PICK);
        break;

    case MS_NAV:
        /* 等 H723 回执：S 帧 nav_done 或超时 */
        if (Link_IsLost()) { /* 断链则重发导航 */ nav_to(s_nav_target); }
        if (Mission_IsNavDone() || (g_ms - s_t0 > 20000)) {
            s_nav_wait = 0;
            if (s_nav_target == PT_PICK)  s_st = MS_GRAB_BATCH;
            else if (s_nav_target == PT_ROUGH) s_st = MS_PUT_ROUGH;
            else if (s_nav_target == PT_STAGE) s_st = MS_PUT_STAGE;
            else if (s_nav_target == PT_HOME)  s_st = MS_DONE;
            else s_st = MS_IDLE;
        }
        break;

    case MS_GRAB_BATCH:
        /* 抓 3 个上车（现有流程，按第 batch 组颜色） */
        if (!s_started) {
            AutoPickup_Start();          /* TODO: 按 s_colors[s_batch] 顺序 */
            s_started = 1;
            s_t0 = g_ms;
        } else if (!AutoPickup_IsRunning() && g_ms - s_t0 > 500) {
            s_started = 0;
            if (s_no_nav) { s_st = MS_REST; s_started = 0; }   /* 单步模式：做完回待机 */
            else nav_to(PT_ROUGH);
        }
        break;

    case MS_PUT_ROUGH:
        /* 逐环：第 batch 批的第 item 个环 */
        if (!s_started) {
            AutoRing_Start(s_rings[s_batch][s_item]);
            s_started = 1;
            s_t0 = g_ms;
        } else if (!AutoRing_IsRunning()) {
            s_started = 0;
            if (++s_item >= 3) {
                s_item = 0;
                if (s_no_nav) { s_st = MS_REST; }        /* 单步：放完就回待机 */
                else s_st = MS_TAKE_BACK;
            }
        }
        break;

    case MS_TAKE_BACK:
        /* 原地点按第 batch 组颜色顺序取回（AutoUnload 反向） */
        if (!s_started) { AutoUnload_Start(); s_started = 1; s_t0 = g_ms; }
        else if (!AutoPlace_IsRunning() && g_ms - s_t0 > 500) {
            s_started = 0;
            s_item = 0;
            nav_to(PT_STAGE);
        }
        break;

    case MS_PUT_STAGE:
        /* 逐环放到暂存（第 2 组环位） */
        if (!s_started) {
            AutoRing_Start(s_rings[s_batch][s_item]);
            s_started = 1;
            s_t0 = g_ms;
        } else if (!AutoRing_IsRunning()) {
            s_started = 0;
            if (++s_item >= 3) {
                s_item = 0;
                if (s_no_nav) { s_st = MS_REST; }        /* 单步：放完回待机 */
                else if (s_batch == 0) { s_batch = 1; s_st = MS_QR_OK; }
                else { s_st = MS_PUT_STAGE2; }
            }
        }
        break;

    case MS_REST:
        /* 回待机：A2500 / B20000 / Yaw -115 */
        if (!s_started) {
            Track_SetRun(0);
            YawTrack_SetManual(REST_YAW, REST_YAW_V);
            Stepper_MoveTo(AXIS_B, REST_B, 16000, 300);
            Stepper_MoveTo(AXIS_A, REST_A, 4000, 300);
            s_started = 1;
            s_t0 = g_ms;
        } else if (!Stepper_IsBusy(AXIS_A) && !Stepper_IsBusy(AXIS_B)
                   && g_ms - s_t0 > 800) {
            s_started = 0;
            s_st = MS_IDLE;          /* 待命，等下一个 <<M,20,N>> */
        }
        break;

    case MS_PUT_STAGE2:
        /* 第2批叠放：先视觉记录第1批位置 -> 逐个叠放到它上面（B 更低） */
        if (!s_started) {
            /* TODO: 视觉记录第一批 3 个位置（发 <<color N>> 切识别，收 <<X,dx,Y,dy>>） */
            ArmPutGround_StartEx(s_rings[1][s_item], 17000);  /* 17000 = 叠放高度，待标定 */
            s_started = 1;
            s_t0 = g_ms;
        } else if (!ArmPutGround_IsRunning() && g_ms - s_t0 > 300) {
            s_started = 0;
            if (++s_item >= 3) {
                s_item = 0;
                nav_to(PT_HOME);
            } else {
                ArmPutGround_StartEx(s_rings[1][s_item], 17000);
                s_started = 1;
                s_t0 = g_ms;
            }
        }
        break;

    case MS_HOME:
    case MS_DONE:
        break;

    default:
        s_st = MS_IDLE;
        break;
    }
}

uint8_t Mission_IsNavDone(void)
{
    /* H723 到点后发 <<K,5>>; 消费一次后清掉，避免重复触发 */
    if (Link_GetKCode() == 5) {
        Link_ClearKCode();
        return 1;
    }
    return 0;
}
