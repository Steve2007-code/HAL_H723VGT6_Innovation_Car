/* PC 侧替身: 顶掉 MDK-ARM/USER/inc/Time.h (真身依赖 TIM_HandleTypeDef 与 2812LED.h) */
#ifndef __TIME_H__
#define __TIME_H__

#include "main.h"

extern uint32_t Tick;

void Time_Init(void);

#endif
