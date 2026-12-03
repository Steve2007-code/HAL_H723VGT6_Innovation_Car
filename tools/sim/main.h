/* 主机侧(PC)编译用的假 main.h —— 只为了让 Nav.c / AStar.c 能在 gcc 下编过,
 * 不参与 Keil 固件构建。真正的 main.h 在 Core/Inc。
 * 目录顺序: -Itools/sim 必须排在 -I.../USER/inc 前面, 才能顶掉板级头文件。 */
#ifndef __MAIN_H
#define __MAIN_H

#include <stdint.h>
#include <stdio.h>
#include <math.h>
#include <string.h>

typedef struct { int dummy; } TIM_HandleTypeDef;
typedef struct { int dummy; } SPI_HandleTypeDef;
typedef struct { int dummy; } UART_HandleTypeDef;
typedef struct { int dummy; } GPIO_TypeDef;
typedef struct { int dummy; } DMA_HandleTypeDef;
typedef struct { int dummy; } FDCAN_HandleTypeDef;
typedef struct { int dummy; } IWDG_HandleTypeDef;
static inline uint32_t HAL_GetTick(void) { return 0u; }
static inline void HAL_Delay(uint32_t ms) { (void)ms; }
typedef int HAL_StatusTypeDef;

/* CMSIS 关中断: PC 上无意义, 空实现 */
static inline void __disable_irq(void) {}
static inline void __enable_irq(void) {}

#endif
