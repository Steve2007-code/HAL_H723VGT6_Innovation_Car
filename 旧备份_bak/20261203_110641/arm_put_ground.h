#ifndef __ARM_PUT_GROUND_H
#define __ARM_PUT_GROUND_H

#include "stm32f10x.h"

/* 地面放置原子动作：单个物料 -> 第 ring 号 Hough 圆（1~3）
 *   ArmPutGround_Start(ring)  开始
 *   ArmPutGround_Tick()       主循环 10ms 调用
 *   ArmPutGround_IsRunning()  是否在跑
 *   ArmPutGround_Stop()       中止
 */
void    ArmPutGround_Start(uint8_t ring);
void    ArmPutGround_Stop(void);
void    ArmPutGround_Tick(void);
uint8_t ArmPutGround_IsRunning(void);

#endif
