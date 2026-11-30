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
#define ASTAR_WALL_W        3      /* 每格 clearance 差罚 2 */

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

/* ---- 参考路径引导 (2026-11-30) ----
   把"人画的航线"整条折线(世界 mm)喂给规划器: A* 仍然只走可规划格,
   但会按"离参考线多远"付代价, 于是绕行也贴着人画的线走。
   不调用或调用 AStar_ClearGuide() 时 = 普通 A*(与改动前一致)。 */
#define ASTAR_GUIDE_MAX   64
void    AStar_SetGuide(const float *x_mm, const float *y_mm, int n);
void    AStar_ClearGuide(void);
uint8_t AStar_GuideOn(void);
float   AStar_GuideDistMm(int r, int c);   /* 该格到参考线的距离(mm), 诊断用 */
float   AStar_PathDevMm(void);             /* 上次 A* 结果对参考线的最大偏离(mm) */

/* ---- 5x5 大格封锁 (2026-11-30) ----
   场地按"3 条通道 + 2 条障碍带"切成 5x5 = 25 个大格, 分界线正好压在地图格边界上:
     X: 0 550 1000 1425 1875 2400        Y: 0 500 1000 1400 1850 2400
   固定四块障碍占 (1,1)(1,3)(3,1)(3,3)。新扫到的障碍只要落进某一大格,
   就把这一整格标成 kind=6(实体), 让 A* 绕开整块, 而不是贴着障碍物边边蹭。
   i: 0=最下(y 小) .. 4=最上      j: 0=最左(x 小) .. 4=最右
   注意: 只改了 s_big_block 掩码, 真正生效要重新 Map_Init() (Nav_SetObstacle 里做)。 */
#define BIG_N   5
/* 有参考线时 A* 只在参考线两侧这么多格(5 格 = 125mm)内搜索:
   绕行也顺着人画的轨道绕, 不抄近路切到两条轨道中间的空白里。 */
#define ASTAR_GUIDE_BAND  5
extern uint8_t g_astar_offline;   /* 1 = 这次 A* 走出了参考线走廊 */
uint8_t AStar_SetBigBlock(int i, int j, uint8_t on);   /* 1=成功 0=越界 */
uint8_t AStar_GetBigBlock(int i, int j);
void    AStar_ClearBigBlock(void);
void    AStar_BigRect(int i, int j, float *x0, float *y0, float *x1, float *y1);

#endif
