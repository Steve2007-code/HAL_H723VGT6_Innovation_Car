/* ---------------- 参考路径引导 (2026-11-30) ----------------
   动手改之前这里是 G47: 参考线 = 本段 起点格->终点格 的连线。
   那种"段内弦"只在单段内有效, 换段就断; 而且它把 A* 硬往这条弦上拽,
   必须绕行的时候反而把路拽向墙角。现在换成【整条人画航点折线】:
     - 参考线只是代价, 不是约束: 每个格子按"离参考线多远"加代价,
       所以参考线被障碍挡住时 A* 照样绕行, 绕过去之后自己贴回参考线;
     - 偏离超过 GUIDE_CAP_CELLS(250mm) 之后不再加码, 否则绕行会被硬拽回去;
     - 启发函数仍然只用曼哈顿距离(可采纳), 于是返回的是该代价下的最短路,
       参考线只影响"选哪条路", 不影响"能不能到"。
   代价量级: 基础步长 10/格, 贴墙罚 ASTAR_WALL_W(3)/格间隙, 参考线 GUIDE_K(4)/格偏离。 */
#define GUIDE_K          4
#define GUIDE_CAP_CELLS  10

static float   s_gpx[ASTAR_GUIDE_MAX];
static float   s_gpy[ASTAR_GUIDE_MAX];
static int     s_gn = 0;
static uint8_t s_gdist[MAP_CELLS];
static float   s_path_dev_mm = 0.0f;

/* 世界 mm -> 格坐标(浮点). 与 Nav.c 的 s_cell_to_xy 互逆:
   格( r,c ) 的格心 mm = ( (c+0.5)*25, (95.5-r)*25 ) */
static void s_mm_to_cellf(float x, float y, float *fc, float *fr)
{
    *fc = x / MAP_CELL_MM - 0.5f;
    *fr = (float)(MAP_N - 1) + 0.5f - y / MAP_CELL_MM;
}

/* 格心 (c,r) 到参考折线的最短距离, 单位: 格 */
static float s_guide_distf(int r, int c)
{
    float px = (float)c;
    float py = (float)r;
    float best = 1.0e6f;
    int i;

    for (i = 0; i + 1 < s_gn; i++)
    {
        float ax = s_gpx[i];
        float ay = s_gpy[i];
        float ex = s_gpx[i + 1] - ax;
        float ey = s_gpy[i + 1] - ay;
        float l2 = ex * ex + ey * ey;
        float dx, dy, d2;

        if (l2 < 1.0e-4f)
        {
            dx = px - ax;
            dy = py - ay;
        }
        else
        {
            float t = ((px - ax) * ex + (py - ay) * ey) / l2;
            if (t < 0.0f) t = 0.0f;
            if (t > 1.0f) t = 1.0f;
            dx = px - (ax + t * ex);
            dy = py - (ay + t * ey);
        }
        d2 = dx * dx + dy * dy;
        if (d2 < best) best = d2;
    }
    if (best >= 1.0e6f) return 0.0f;
    return sqrtf(best);
}

void AStar_ClearGuide(void)
{
    s_gn = 0;
    memset(s_gdist, 0, sizeof(s_gdist));
    s_path_dev_mm = 0.0f;
}

/* 装载参考折线: x_mm/y_mm 为世界毫米坐标(原点=左下角), n 为点数 */
void AStar_SetGuide(const float *x_mm, const float *y_mm, int n)
{
    int i, r, c;
    float lim = (float)MAP_N * MAP_CELL_MM;

    AStar_ClearGuide();
    if (x_mm == 0 || y_mm == 0 || n < 2) return;
    if (n > ASTAR_GUIDE_MAX) n = ASTAR_GUIDE_MAX;

    for (i = 0; i < n; i++)
    {
        float x = x_mm[i], y = y_mm[i], fc, fr;

        if (x < 0.0f) x = 0.0f;
        if (x > lim)  x = lim;
        if (y < 0.0f) y = 0.0f;
        if (y > lim)  y = lim;
        s_mm_to_cellf(x, y, &fc, &fr);
        if (s_gn > 0 &&
            fabsf(fc - s_gpx[s_gn - 1]) < 0.01f &&
            fabsf(fr - s_gpy[s_gn - 1]) < 0.01f) continue;     /* 去掉重合点 */
        s_gpx[s_gn] = fc;
        s_gpy[s_gn] = fr;
        s_gn++;
    }
    if (s_gn < 2) { s_gn = 0; return; }

    /* 预计算"每格到参考线的距离"场: 搜索里只查表, 不再算距离 */
    for (r = 0; r < MAP_N; r++)
    {
        for (c = 0; c < MAP_N; c++)
        {
            float d = s_guide_distf(r, c);
            if (d > (float)GUIDE_CAP_CELLS) d = (float)GUIDE_CAP_CELLS;
            s_gdist[IDX(r, c)] = (uint8_t)(d + 0.5f);
        }
    }
}

uint8_t AStar_GuideOn(void) { return (uint8_t)(s_gn >= 2); }

float AStar_GuideDistMm(int r, int c)
{
    if (s_gn < 2) return 0.0f;
    if (r < 0 || r >= MAP_N || c < 0 || c >= MAP_N) return 1.0e6f;
    return s_guide_distf(r, c) * MAP_CELL_MM;
}

float AStar_PathDevMm(void) { return s_path_dev_mm; }

/* 曼哈顿启发(x10). 只算"还要走几格", 不含贴墙/参考线代价 ->
   可采纳, A* 返回的一定是"我们定义的那个代价"下的最短路。 */
static uint16_t s_h(int r, int c, int gr, int gc)
{
    int dr = (r > gr) ? (r - gr) : (gr - r);
    int dc = (c > gc) ? (c - gc) : (gc - c);
    return (uint16_t)(10 * (dr + dc));
}

/* 参考线偏离代价: 偏 1 格 = 多走 GUIDE_K/10 格 */
static uint16_t s_guide_cost(int r, int c)
{
    return (uint16_t)(GUIDE_K * (int)s_gdist[IDX(r, c)]);
}

/**
  * @brief  A* 搜索
  * @param  sr,sc 起点格  gr,gc 终点格  out 输出缓冲(2*格数 字节)  max_cells 缓冲上限
  * @retval 路径格数, 失败 -1
  */
int AStar_Search(int sr, int sc, int gr, int gc, uint8_t *out, int max_cells)
{
    int i, r, c, nr, nc, dr, dc, cur, n = 0;
    uint16_t ng;
    int16_t t;

    g_astar_fail_why = 0;
    if (!Map_Free(sr, sc) || !Map_Free(gr, gc)) { g_astar_fail_why = 1; return -1; }

    /* 参考线由调用方用 AStar_SetGuide() 预先装好, 这里只查距离场 */
    s_path_dev_mm = 0.0f;

    for (i = 0; i < MAP_CELLS; i++)
