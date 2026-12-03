#ifndef __AUTO_RING_H
#define __AUTO_RING_H

#include "stm32f10x.h"

/* 地面霍夫圆对准（照 auto_pickup 结构）：发 <<ring N>> -> yaw 跟 dx / A 跟 dy
 * -> 对准锁定 -> ArmPutGround 放料
 *   AutoRing_Start(ring)  开始（<<M R,N>> 或 <<R>>）
 *   AutoRing_Tick()       主循环 10ms 调用
 */
void    AutoRing_Start(uint8_t ring);
void    AutoRing_Stop(void);
void    AutoRing_Tick(void);
uint8_t AutoRing_IsRunning(void);
uint8_t AutoRing_GetRing(void);

#endif
