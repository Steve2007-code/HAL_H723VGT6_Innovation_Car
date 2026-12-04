# -*- coding: utf-8 -*-
"""apply63: F103 侧新增 auto_ring 模块（霍夫圆对准/记录/放料/取料）
   1) 新建 auto_ring.c / auto_ring.h
   2) mcu_cmd.c: 加 case 15/16/17/18 + 把 auto_ring 的步号并进 step 上报
   3) main.c: AutoRing_Init() / AutoRing_Tick()
   4) D36A_main.uvprojx: 加入两个新文件
   全部 GBK + CRLF。
"""
import os
import shutil
import xml.etree.ElementTree as ET

ROOT = 'CMSIS _F103C8T6_Cartesian_Robot'
os.makedirs(os.path.join('tools', 'patch', 'orig63'), exist_ok=True)

AUTO_RING_H = r'''#ifndef __AUTO_RING_H
#define __AUTO_RING_H

#include "stm32f10x.h"

/*==========================================================================
 * 地面霍夫圆: 对准 + 记录位姿 + 放料/取料  (10ms 非阻塞状态机)
 *
 * 用法:
 *   M,15,ring  对准第 ring 号圆(视觉), 把到达的 A/Yaw 记进内部表
 *   M,16,ring  去表里的位姿, 放料(B 降到环面 -> 开爪 -> B 抬回)
 *   M,17,ring  去表里的位姿, 取料(开爪下 -> 夹紧 -> B 抬回)
 *   M,18       清空圆位姿表
 *
 * S 帧的 step 字段: auto_ring 在跑时上报 100+内部步号, 空闲时为 0
 *==========================================================================*/

#define AUTO_RING_NUM        3       /* 1~3 号圆 */

void    AutoRing_Init(void);
void    AutoRing_Start(uint8_t ring);   /* 对准 + 记录 */
void    AutoRing_Goto(uint8_t ring);    /* 去位姿 + 放料 */
void    AutoRing_Pick(uint8_t ring);    /* 去位姿 + 取料 */
void    AutoRing_Stop(void);
void    AutoRing_Clear(void);

void    AutoRing_Tick(void);            /* 主循环 10ms 调用 */
uint8_t AutoRing_IsRunning(void);
uint8_t AutoRing_GetStep(void);         /* 0 = 空闲, 非 0 = 内部步号 */
uint8_t AutoRing_GetErr(void);          /* 0 = 无错, 见 AUTO_RING_E_xxx */

int32_t AutoRing_GetPosA(uint8_t ring); /* 记录的 A 步数, -1 = 未记录 */
int32_t AutoRing_GetYawMrad(uint8_t ring);

/* 错误码 */
#define AUTO_RING_E_NONE     0
#define AUTO_RING_E_NOREC    1   /* 该圆还没记录过位姿 */
#define AUTO_RING_E_VISION   2   /* 视觉超时/丢失 */
#define AUTO_RING_E_STEPPER  3   /* 步进超时 */

#endif
'''

AUTO_RING_C = r'''#include "auto_ring.h"
#include "stepper.h"
#include "track.h"
#include "yaw_track.h"
#include "vision.h"
#include "servo.h"

/*==========================================================================
 * 参数
 *==========================================================================*/
#define R_DZ            8       /* 对准死区(像素) */
#define R_STABLE_MS     400u    /* 连续稳定时间 */
#define R_ALIGN_TO_MS   15000u  /* 对准总超时 */
#define R_MOVE_TO_MS    8000u   /* 轴运动超时 */

#define R_B_UP          20000u  /* B 抬起 */
#define R_B_DOWN        0u      /* B 到环面 */
#define R_A_PARK        2500u   /* A 收回(避让) */

#define R_PPS           3000u
#define R_ACCEL_MS      300u
#define R_YAW_VEL       1500    /* mrad/s */

#define R_GRIP_CLAMP    50.0f   /* 夹紧 */
#define R_GRIP_OPEN     65.0f   /* 松开 */

/* 内部步号(S 帧上报: 100 + step) */
enum
{
    R_S_IDLE = 0,
    R_S_ALIGN_SEND,
    R_S_ALIGN_WAIT,
    R_S_ALIGN_LOCK,
    R_S_ALIGN_REC,
    R_S_GOTO_YAW,
    R_S_GOTO_A,
    R_S_B_UP,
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

static void s_go_b(uint32_t pos)
{
    Stepper_MoveTo(AXIS_B, (int32_t)pos, R_PPS, R_ACCEL_MS);
    s_enter(R_S_B_UP);          /* 统一的 B 动作等待状态, 由 s_after_b() 决定下一步 */
}

/* B 动作完成后该去哪, 用一个小变量记住 */
static uint8_t s_after_b = R_S_IDLE;
static void s_after_b_set(uint8_t st) { s_after_b = st; }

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
    s_enter(R_S_GOTO_YAW);
}

void AutoRing_Pick(uint8_t ring)
{
    if (ring < 1u || ring > AUTO_RING_NUM) return;
    if (!s_has[ring]) { s_err = AUTO_RING_E_NOREC; return; }
    s_ring = ring;
    s_err  = 0;
    s_after_b_set(R_S_PICK_DOWN);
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
        Vision_SendStr("<<ring 0>>");            /* 先清跟踪, 避免旧目标 */
        YawTrack_SetAuto();
        Track_SetRun(1);
        Stepper_TrackOn(AXIS_A, 1);
        Vision_SendStr("<<ring 1>>");
        Vision_SendStr("<<ring 2>>");
        Vision_SendStr("<<ring 3>>");
        /* 上面三条只是确认通道; 真正选圆重新发一次 */
        {
            char buf[16];
            buf[0] = '<'; buf[1] = '<'; buf[2] = 'r'; buf[3] = 'i'; buf[4] = 'n';
            buf[5] = ' '; buf[6] = (char)('0' + s_ring); buf[7] = '>';
            buf[8] = '>'; buf[9] = 0;
            Vision_SendStr(buf);
        }
        s_ok_t0 = 0;
        s_enter(R_S_ALIGN_WAIT);
        break;

    case R_S_ALIGN_WAIT:
    {
        int16_t dx = Track_GetDx();
        int16_t dy = Track_GetDy();
        uint8_t ok;
        ok = (Track_GetValid() &&
              dx <= R_DZ && dx >= -R_DZ &&
              dy <= R_DZ && dy >= -R_DZ) ? 1u : 0u;
        if (ok)
        {
            if (s_ok_t0 == 0) s_ok_t0 = g_ms;
            else if ((uint32_t)(g_ms - s_ok_t0) >= R_STABLE_MS) s_enter(R_S_ALIGN_LOCK);
        }
        else s_ok_t0 = 0;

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
        Vision_SendStr("<<ring 0>>");             /* 退出圆模式 */
        s_enter(R_S_DONE);
        break;

    /* ---------- 去位姿 ---------- */
    case R_S_GOTO_YAW:
        YawTrack_SetManual(s_yaw[s_ring], R_YAW_VEL);
        Stepper_MoveTo(AXIS_A, s_pos_a[s_ring], R_PPS, R_ACCEL_MS);
        s_enter(R_S_GOTO_A);
        break;

    case R_S_GOTO_A:
        if (!Stepper_IsBusy(AXIS_A)) s_enter(R_S_B_UP);
        else if (dt > R_MOVE_TO_MS) s_fail(AUTO_RING_E_STEPPER);
        break;

    /* ---------- B 抬起(放料前先确保高位) ---------- */
    case R_S_B_UP:
        Stepper_MoveTo(AXIS_B, (int32_t)R_B_UP, R_PPS, R_ACCEL_MS);
        s_enter(R_S_PLACE_DOWN);                  /* 用一个中间态等 B */
        s_after_b_set((s_after_b == R_S_PICK_DOWN) ? R_S_PICK_DOWN : R_S_PLACE_DOWN);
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
        if (!Stepper_IsBusy(AXIS_A)) s_state = R_S_IDLE;   /* step 归 0 -> H723 收到完成 */
        break;

    default:
        s_state = R_S_IDLE;
        break;
    }
}
'''


def load(p):
    raw = open(p, 'rb').read()
    return raw, b'\r\n' in raw


def save(p, t, crlf):
    if crlf:
        t = t.replace('\r\n', '\n').replace('\n', '\r\n')
    open(p, 'wb').write(t.encode('gbk'))


def rep(t, old, new, tag):
    if t.count(old) != 1:
        raise SystemExit('%s anchor=%d' % (tag, t.count(old)))
    return t.replace(old, new, 1)


# ---------- 1) 新文件 ----------
for name, body in (('auto_ring.h', AUTO_RING_H), ('auto_ring.c', AUTO_RING_C)):
    p = os.path.join(ROOT, name)
    if os.path.exists(p):
        shutil.copy2(p, os.path.join('tools', 'patch', 'orig63', name))
    save(p, body, True)
    print('%s written' % name)

# ---------- 2) mcu_cmd.c ----------
p = os.path.join(ROOT, 'mcu_cmd.c')
raw, crlf = load(p)
shutil.copy2(p, os.path.join('tools', 'patch', 'orig63', 'mcu_cmd.c'))
t = raw.replace(b'\r\n', b'\n').decode('gbk')

if 'auto_ring.h' not in t:
    t = rep(t, '#include "auto_pickup.h"', '#include "auto_pickup.h"\n#include "auto_ring.h"', 'cmd-inc')

t = rep(t,
        '    case 14:',
        '    /* ---- 2026-12-03: 霍夫圆(由 auto_ring.c 处理) ---- */\n'
        '    case 15:                                    /* 对准第 N 号圆 + 记录位姿 */\n'
        '        if (n < 1) return;\n'
        '        AutoRing_Start((uint8_t)v[0]);\n'
        '        break;\n\n'
        '    case 16:                                    /* 去记录位姿 + 放料 */\n'
        '        if (n < 1) return;\n'
        '        AutoRing_Goto((uint8_t)v[0]);\n'
        '        break;\n\n'
        '    case 17:                                    /* 去记录位姿 + 取料 */\n'
        '        if (n < 1) return;\n'
        '        AutoRing_Pick((uint8_t)v[0]);\n'
        '        break;\n\n'
        '    case 18:                                    /* 清空圆位姿表 */\n'
        '        AutoRing_Clear();\n'
        '        break;\n\n'
        '    case 14:',
        'cmd-cases')

t = rep(t,
        '        if (AutoPickup_IsRunning())      step_now = (int32_t)AutoPickup_GetStep();\n'
        '        else if (AutoPlace_IsRunning())  step_now = (int32_t)AutoPlace_GetStep();',
        '        if (AutoPickup_IsRunning())      step_now = (int32_t)AutoPickup_GetStep();\n'
        '        else if (AutoPlace_IsRunning())  step_now = (int32_t)AutoPlace_GetStep();\n'
        '        else if (AutoRing_IsRunning())   step_now = 100 + (int32_t)AutoRing_GetStep();  /* 圆: 100+ */',
        'cmd-step')

t = rep(t, 'if (sub >= 1 && sub <= 14)', 'if (sub >= 1 && sub <= 18)', 'cmd-range')
save(p, t, crlf)
print('mcu_cmd.c patched')

# ---------- 3) main.c ----------
p = os.path.join(ROOT, 'main.c')
raw, crlf = load(p)
shutil.copy2(p, os.path.join('tools', 'patch', 'orig63', 'main.c'))
t = raw.replace(b'\r\n', b'\n').decode('gbk')
if 'auto_ring.h' not in t:
    t = rep(t, '#include "auto_pickup.h"', '#include "auto_pickup.h"\n#include "auto_ring.h"', 'main-inc')
t = rep(t, '    YawTrack_Init();', '    YawTrack_Init();\n    AutoRing_Init();', 'main-init')
t = rep(t, '            AutoPickup_Tick();', '            AutoRing_Tick();            /* 霍夫圆状态机 10ms */\n            AutoPickup_Tick();', 'main-tick')
save(p, t, crlf)
print('main.c patched')

# ---------- 4) uvprojx ----------
p = os.path.join(ROOT, 'D36A_main.uvprojx')
raw, crlf = load(p)
shutil.copy2(p, os.path.join('tools', 'patch', 'orig63', 'uvprojx'))
t = raw.replace(b'\r\n', b'\n').decode('gbk')
if 'auto_ring.c' not in t:
    anchor = ('            <File>\n'
              '              <FileName>auto_pickup.c</FileName>\n'
              '              <FileType>1</FileType>\n'
              '              <FilePath>.\\auto_pickup.c</FilePath>\n'
              '            </File>\n')
    if t.count(anchor) != 1:
        # 退一步: 用文件名定位
        i = t.find('<FileName>auto_pickup.c</FileName>')
        if i < 0:
            raise SystemExit('uvprojx: auto_pickup.c 找不到, 请手动加 auto_ring.c')
        j = t.find('</File>', i) + len('</File>\n')
        add = ('            <File>\n'
               '              <FileName>auto_ring.c</FileName>\n'
               '              <FileType>1</FileType>\n'
               '              <FilePath>.\\auto_ring.c</FilePath>\n'
               '            </File>\n'
               '            <File>\n'
               '              <FileName>auto_ring.h</FileName>\n'
               '              <FileType>5</FileType>\n'
               '              <FilePath>.\\auto_ring.h</FilePath>\n'
               '            </File>\n')
        t = t[:j] + add + t[j:]
    else:
        add = anchor + ('            <File>\n'
                        '              <FileName>auto_ring.c</FileName>\n'
                        '              <FileType>1</FileType>\n'
                        '              <FilePath>.\\auto_ring.c</FilePath>\n'
                        '            </File>\n'
                        '            <File>\n'
                        '              <FileName>auto_ring.h</FileName>\n'
                        '              <FileType>5</FileType>\n'
                        '              <FilePath>.\\auto_ring.h</FilePath>\n'
                        '            </File>\n')
        t = t.replace(anchor, add, 1)
save(p, t, crlf)
try:
    ET.parse(p)
    print('uvprojx: auto_ring 加入, XML OK')
except Exception as e:
    shutil.copy2(os.path.join('tools', 'patch', 'orig63', 'uvprojx'), p)
    raise SystemExit('uvprojx XML 坏了已回滚: %s' % e)
print('apply63 done')
