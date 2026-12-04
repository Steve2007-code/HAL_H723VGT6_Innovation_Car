/******************************************************************************
 * track_config.h  --  视觉跟随可调参数（集中在这里，标定只改本文件）
 *
 * 说明：A 轴是水平轴，跟随摄像头 X 方向像素误差；B 轴是上下轴，不参与 PID。
 ******************************************************************************/
#ifndef __TRACK_CONFIG_H
#define __TRACK_CONFIG_H

#include "stepper.h"

/* ---------- 串口 ---------- */
#define TRACK_UART_BAUD        115200
#define TRACK_TIMEOUT_MS       250        /* 超过这么久没收到有效帧就判丢失 */

/* ---------- 控制周期 ---------- */
#define TRACK_PERIOD_MS        10         /* PID 周期，TIM3 定时置标志 */

/* ---------- 方向（需要现场标定 1） ---------- */
/* dx > 0 表示目标在画面右侧。若电机跑反了，把 -1 改成 +1 即可 */
#define TRACK_SIGN             (1)       /* 已实车标定: A 轴跟 dy 时 +1 为正确方向 */

/* ---------- PID（需要现场标定 2） ---------- */
#define TRACK_KP               72.0f     /* 单位 pps/px (36 -> 72, 小/中误差响应再翻倍) */
#define TRACK_KI               0.0f
#define TRACK_KD               0.0f
/* 2026-12-04: 死区必须 <= 对准判据(±2px)。原来 3px 比判据还大:
   PID 把 2~3px 的误差直接当 0, 轴停在 3px 外面, 3 帧判据永远凑不齐,
   结果每次都靠 12s 超时才去抓/放(既慢又偏)。 */
#define TRACK_DEAD_PX          2         /* 死区(px): 与对准判据 ±2px 对齐 */
#define TRACK_OUT_MAX_PPS      12000      /* 输出限幅 (6000 -> 12000, 与 MAX_PPS 同步) */
#define TRACK_MIN_PPS          600       /* 小误差保底速度 (300 -> 600, 微小误差也快速贴合) */
#define TRACK_INTEG_MAX        200.0f    /* 积分抗饱和 */

/* ---------- 执行层 ---------- */
#define TRACK_AXIS             AXIS_A
#define TRACK_ACC_PPS_PER_MS   24        /* 速度斜坡 (16 -> 24, 到 12000pps 约 500ms; 丢步降回 16) */
#define TRACK_LPF_ALPHA        0.5f      /* dy 一阶低通，1.0 表示不滤波 */

/* ---------- 2026-12-04: 短距离误差压缩 ----------
   |dy| 进入 TRACK_SOFT_PX 以后: 输出先按 (|dy|-死区)/(压缩区-死区) 压一次,
   保底速度也从 TRACK_MIN_PPS 线性降到 TRACK_SOFT_MIN_PPS。
   目的: 2px 附近不再"一冲就过头、回头再冲", 才能连续 3 帧落进死区。
   现场觉得末段太慢就调大 SOFT_MIN_PPS, 觉得来回蹭就调小。 */
#define TRACK_SOFT_PX          10        /* 压缩区: |dy| < 10px 开始压 */
#define TRACK_SOFT_MIN_PPS     120       /* 压缩区内的保底速度(600 -> 120) */

/* ---------- 协议 ---------- */
#define LOST_SENTINEL          9999      /* 未识别到目标时 x、y 的默认值 */

#endif
