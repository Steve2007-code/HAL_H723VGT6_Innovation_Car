#ifndef __ASTAR_H__
#define __ASTAR_H__

#include "main.h"

/*==========================================================================
 * 工创赛 48x48 地图 (每格 50 mm, 整图 2400x2400 mm)
 *   0 可走    1 实体障碍(不可走)   2 启停区(可走，2 选 1)
 *   3 物料放置区(不可走)           4 物料夹取区(不可走)   5 扫码区(不可走)
 * 障碍膨胀不用"整格膨胀"，而用真实间隙判据:
 *   路径中心到实体障碍(1)的距离 >= 车半宽 + 余量，车才过得去
 *==========================================================================*/

#define MAP_N          96
#define MAP_CELLS      (MAP_N * MAP_N)
#define MAP_CELL_MM    25.0f

extern const char MAP_DATA[MAP_N][MAP_N + 1];

/* 路径中心离实体障碍的最小格数 (切比雪夫)，由车宽决定，见 Nav.h */
extern uint8_t g_map_clear_cells;

/* 2026-11-29 重构: 软性离墙代价(与 工创地图/路线规划器.html 的 WALL_MARGIN/WALL_W 一致)
   代价在 clearance >= margin 处饱和, 只把路径拉向通道中线, 不封死窄路。
   octile 启发仍是 step(>=10) 的下界, 保持 A* 可采纳性。 */
#define ASTAR_WALL_MARGIN   12      /* 软 margin(格) = 300mm */
#define ASTAR_WALL_W        3

/* G46: 走廊约束半宽（格）。A* 只在「起终点连线 +- 此值」的走廊内搜索。
   8 格 x 25mm = 200mm（走廊总宽 400mm）。0 = 不限制。 */
#define ASTAR_CORR_HALF     8      /* 每格 clearance 差罚 2 */

/* A* 失败原因: 0=成功 1=起/终点不可规划 2=堆满 3=open集穷尽(不可达) 4=回溯断链 */
extern uint8_t g_astar_fail_why;

void    Map_Init(void);
uint8_t Map_Free(int r, int c);          /* 1 = 可规划 */
uint8_t Map_Kind(int r, int c);          /* 原始 0..5 */
uint8_t Map_Dist(int r, int c);          /* 到实体障碍的切比雪夫格数 */
uint8_t Map_Narrow(int r, int c);        /* 1=窄走廊入口, 视线简化时强制保留 */

/* 返回路径格数(含起终点), 结果写入 out(成对 r,c); 失败返回 -1 */
/* 2026-11-29: AStar_Search expands 4 neighbours only (no diagonals).
   Output cell path is axis-aligned; Nav.c folds any residual diagonal
   (current pose -> first cell centre) into an L, so every leg is 0/90/180/270 deg. */
int     AStar_Search(int sr, int sc, int gr, int gc, uint8_t *out, int max_cells);

#endif
