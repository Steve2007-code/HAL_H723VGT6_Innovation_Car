#ifndef __AUTO_RING_H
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
