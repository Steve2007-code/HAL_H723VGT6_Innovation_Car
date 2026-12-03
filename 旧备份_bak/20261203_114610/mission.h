#ifndef __MISSION_H
#define __MISSION_H

#include "stm32f10x.h"

/* 全流程任务编排（F103 主控）
 *   Mission_Init()  上电初始化
 *   Mission_Tick()  主循环 10ms 调用
 *   Mission_IsNavDone()  H723 导航到位回执（由 S 帧 nav_done 提供）
 */
void    Mission_Init(void);
void    Mission_Tick(void);
uint8_t Mission_IsNavDone(void);
void    Mission_StartStep(uint8_t n);   /* 1..6 单步（底盘不动） */
uint8_t Mission_IsBusy(void);

#endif
