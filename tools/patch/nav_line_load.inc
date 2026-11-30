/*-----------------------------------------------------------------*
 *  2026-11-30: 参考路径引导 + L 形归并 + 任务点随行
 *
 *  1) AStar_SetGuide(人画的整条航线) -> A* 就算要绕行也贴着人画的线;
 *  2) A* 出来的格序列按"能不能一跳(同轴/L形/斜线)到更远的格"归并,
 *     不再保留 25mm 一折的楼梯。楼梯的后果: 车头每 25~50mm 被要求摆 90 度,
 *     麦轮原地摩擦大, 走起来就是画龙(实测 R1 起点 9 个碎段)。
 *  3) 任务点(rt_task)跟着航点走, 不再用坐标 +-10mm 匹配:
 *     - 精确终点被拒时航点会落在格心, 差 12mm 就匹配不上了;
 *     - 折线归并会把 (2075,400)->(2075,1225)->(2075,2050) 中间的扫码点删掉。
 *     这两条都会让车"跑过任务点不停车"。
 *-----------------------------------------------------------------*/

/* 两点之间能不能一跳到位:
   1) 同轴直连(最优先: 车头不用转)
   2) L 形(两段都安全); 两个拐角都行时选离参考线更近的那个
   3) allow_diag 时再试斜线直连(启停区角落那种口袋地形只能斜着出来)
   成功时把拐角写回 *cx, *cy(不需要拐角时就是终点), 返回 1 */
static uint8_t s_jump(float x0, float y0, float x1, float y1,
                      float *cx, float *cy, uint8_t allow_diag)
{
    *cx = x1;
    *cy = y1;
    if (s_los_axis(x0, y0, x1, y1)) return 1;                 /* 1) 同轴 */

    {
        uint8_t ok1 = (uint8_t)(s_los_axis(x0, y0, x1, y0) &&
                                s_los_axis(x1, y0, x1, y1));
        uint8_t ok2 = (uint8_t)(s_los_axis(x0, y0, x0, y1) &&
                                s_los_axis(x0, y1, x1, y1));

        if (ok1 && ok2 && AStar_GuideOn())
        {
            int ra, ca, rb, cb;
            s_xy_to_cell(x1, y0, &ra, &ca);
            s_xy_to_cell(x0, y1, &rb, &cb);
            if (AStar_GuideDistMm(rb, cb) + 1.0f < AStar_GuideDistMm(ra, ca))
                ok1 = 0;                                          /* 另一个拐角更贴参考线 */
            else
                ok2 = 0;
        }
        if (ok1) { *cx = x1;  *cy = y0;  return 1; }
        if (ok2) { *cx = x0;  *cy = y1;  return 1; }
    }

    if (allow_diag && s_los(x0, y0, x1, y1)) return 1;        /* 3) 斜线兜底 */
    return 0;
}

/* 合并共线航点, 但任务点一个都不许丢
   (原 s_merge_collinear 会把共线中间点直接删掉, 扫码点/暂存点就是这样丢的) */
static void s_merge_collinear_t(void)
{
    uint8_t i, m = 0;

    for (i = 0; i < s_tn; i++)
    {
        if (m >= 2 && !s_ttask[m - 1])
        {
            float ax = s_tx[m - 1] - s_tx[m - 2];
            float ay = s_ty[m - 1] - s_ty[m - 2];
            float bx = s_tx[i]     - s_tx[m - 1];
            float by = s_ty[i]     - s_ty[m - 1];
            float la = sqrtf(ax * ax + ay * ay);
            float lb = sqrtf(bx * bx + by * by);

            if (la > 0.5f && lb > 0.5f)
            {
                float cr = (ax * by - ay * bx) / (la * lb);
                if (fabsf(cr) < 0.05f && (ax * bx + ay * by) > 0.0f)
                {
                    s_tx[m - 1]    = s_tx[i];
                    s_ty[m - 1]    = s_ty[i];
                    s_ttask[m - 1] = s_ttask[i];
                    continue;
                }
            }
        }
        s_tx[m]    = s_tx[i];
        s_ty[m]    = s_ty[i];
        s_ttask[m] = s_ttask[i];
        m++;
    }
    s_tn = m;
}

/* 折叠 <=40mm 的碎段: 删掉 i 之后如果 i-1 -> i+1 的直线仍然安全就删。
   典型来源是启停区口袋里 A* 留下的 12/17mm 折角: 为一个 17mm 的段让车头摆 40 度,
   麦轮根本来不及, 结果就是出启停区时画一个 S。 */
static void s_fold_stub(void)
{
    uint8_t i = 1;

    while (i + 1 < s_tn)
    {
        float l1 = fabsf(s_tx[i] - s_tx[i - 1]) + fabsf(s_ty[i] - s_ty[i - 1]);
        float l2 = fabsf(s_tx[i + 1] - s_tx[i]) + fabsf(s_ty[i + 1] - s_ty[i]);

        if (!s_ttask[i] && (l1 < 40.0f || l2 < 40.0f) &&
            s_los(s_tx[i - 1], s_ty[i - 1], s_tx[i + 1], s_ty[i + 1]))
        {
            uint8_t k;
            for (k = i; k + 1 < s_tn; k++)
            {
                s_tx[k]    = s_tx[k + 1];
                s_ty[k]    = s_ty[k + 1];
                s_ttask[k] = s_ttask[k + 1];
            }
            s_tn--;
            if (i > 1) i--;
            continue;
        }
        i++;
    }
}

static void s_line_route_load(void)
{
    uint8_t i;
    float cx = g_pose.x, cy = g_pose.y;
    float lim = (float)MAP_N * MAP_CELL_MM;
    float dev_max = 0.0f;
    uint8_t astar_legs = 0;

    s_tn = 0;
    s_tx[0] = cx;  s_ty[0] = cy;  s_ttask[0] = 0;  s_tn = 1;

    /* --- 整条人画航线 -> 参考路径(只有 A* 绕行时才会用到它) --- */
    {
        uint8_t gn = 0;

        s_gx[gn] = cx;  s_gy[gn] = cy;  gn++;
        for (i = 0; i < rt_n && gn < NAV_GUIDE_MAX; i++)
        {
            float x = rt_x[i], y = rt_y[i];
            if (x < 0.0f) x = 0.0f;
            if (x > lim)  x = lim;
            if (y < 0.0f) y = 0.0f;
            if (y > lim)  y = lim;
            s_gx[gn] = x;
            s_gy[gn] = y;
            gn++;
        }
        AStar_SetGuide(s_gx, s_gy, (int)gn);
        printf("# route%d: guide = %d-leg hand-drawn reference (%s)\r\n",
               rt_id, (int)gn - 1, AStar_GuideOn() ? "A* on" : "A* plain");
    }

    for (i = 0; i < rt_n; i++)
    {
        float tx = rt_x[i], ty = rt_y[i];
        uint8_t task = (rt_task != 0) ? rt_task[i] : 1;
        uint8_t appended = 0;

        if (tx < 0.0f) tx = 0.0f;
        if (tx > lim)  tx = lim;
        if (ty < 0.0f) ty = 0.0f;
        if (ty > lim)  ty = lim;

        if (s_tn >= NAV_WP_MAX)
        {
            printf("# route%d WARN: waypoint table FULL, target %d..%d SKIPPED\r\n",
                   rt_id, i + 1, rt_n);
            break;
        }

        /* 目标就在脚下(第一个点通常就是): 不新增航点 */
        if (fabsf(tx - cx) < 1.0f && fabsf(ty - cy) < 1.0f)
        {
            cx = tx;  cy = ty;
            continue;
        }

        /* 1) 同轴 / L 形直连 */
        {
            float jx, jy;
            if (s_jump(cx, cy, tx, ty, &jx, &jy, 0))
            {
                if ((fabsf(jx - tx) > 0.5f || fabsf(jy - ty) > 0.5f) &&
                    (s_tn + 1 < NAV_WP_MAX))
                {
                    s_tx[s_tn] = jx;  s_ty[s_tn] = jy;  s_ttask[s_tn] = 0;  s_tn++;
                }
                s_tx[s_tn] = tx;  s_ty[s_tn] = ty;  s_ttask[s_tn] = task;  s_tn++;
                appended = 1;
            }
        }

        /* 2) 不通 -> 4 邻域 A* 绕行, 再把楼梯归并成少量 L */
        if (!appended)
        {
            int sr, sc, gr, gc, n, j, m, k;

            s_xy_to_cell(cx, cy, &sr, &sc);
            s_xy_to_cell(tx, ty, &gr, &gc);

            if (s_find_free(&sr, &sc) && s_find_free(&gr, &gc))
            {
                n = AStar_Search(sr, sc, gr, gc, s_cells, MAP_CELLS);
                if (n > 1)
                {
                    astar_legs++;
                    if (AStar_PathDevMm() > dev_max) dev_max = AStar_PathDevMm();

                    for (j = 0; j < n; j++)
                    {
                        float px, py;
                        s_cell_to_xy(s_cells[2 * j], s_cells[2 * j + 1], &px, &py);
                        s_px[j] = (int16_t)px;
                        s_py[j] = (int16_t)py;
                    }
                    s_px[0] = (int16_t)cx;      /* 段首用真实位姿, 不用格心 */
                    s_py[0] = (int16_t)cy;

                    k = 0;
                    while (k < n - 1 && s_tn < NAV_WP_MAX)
                    {
                        int reached = n - 1;
                        int jumped  = 0;
                        float jx = (float)s_px[k + 1];
                        float jy = (float)s_py[k + 1];

                        /* 窄走廊入口必须留一个航点, 否则会带着横向误差切内角 */
                        for (j = k + 1; j < n - 1; j++)
                        {
                            if (Map_Narrow(s_cells[2 * j], s_cells[2 * j + 1]))
                            {
                                reached = j;
                                break;
                            }
                        }
                        /* 从最远点往回退, 找第一个"能一跳过去"的格 */
                        for (m = reached; m > k + 1; m--)
                        {
                            if (s_jump((float)s_px[k], (float)s_py[k],
                                       (float)s_px[m], (float)s_py[m],
                                       &jx, &jy, 1))
                            {
                                jumped = 1;
                                break;
                            }
                        }
                        if (!jumped)
                        {
                            m  = k + 1;
                            jx = (float)s_px[m];
                            jy = (float)s_py[m];
                        }
                        /* 需要拐角时先落拐角点(不是任务点) */
                        if ((fabsf(jx - (float)s_px[m]) > 0.5f ||
                             fabsf(jy - (float)s_py[m]) > 0.5f) &&
                            s_tn < NAV_WP_MAX)
                        {
                            s_tx[s_tn] = jx;  s_ty[s_tn] = jy;  s_ttask[s_tn] = 0;  s_tn++;
                        }
                        if (s_tn >= NAV_WP_MAX) break;
                        s_tx[s_tn] = (float)s_px[m];
                        s_ty[s_tn] = (float)s_py[m];
                        s_ttask[s_tn] = 0;
                        s_tn++;
                        k = m;
                    }

                    /* 终点一律用精确 mm: (tx,ty) 落在同一格里, 改坐标不会跑出可走格。
                       这一步很关键: 不改的话每个停靠点都停在格心(和图上差 12.5mm),
                       下一段开头还得再横移 12.5mm 去对线 -> 又变成一个碎段。 */
                    if (s_tn > 1)
                    {
                        s_tx[s_tn - 1] = tx;
                        s_ty[s_tn - 1] = ty;
                        s_ttask[s_tn - 1] = task;   /* 停靠点: 坐标怎么调整都还是任务点 */
                    }
                    appended = 1;
                }
                else
                {
                    printf("# route%d WARN: target %d A* fail why=%d (%.0f,%.0f)\r\n",
                           rt_id, i + 1, g_astar_fail_why, tx, ty);
                }
            }
        }

        if (!appended)
        {
            printf("# route%d WARN: target %d (%.0f,%.0f) unreachable, SKIPPED\r\n",
                   rt_id, i + 1, tx, ty);
        }

        /* 下一段从"实际落下来的最后一个航点"出发 */
        cx = s_tx[s_tn - 1];
        cy = s_ty[s_tn - 1];
    }

    AStar_ClearGuide();          /* 规划完就撤掉, 免得影响 <<p>> 单点导航 */

    s_merge_collinear_t();       /* 合并共线(任务点除外) */
    s_fold_stub();               /* 折叠 <=40mm 的碎段(任务点除外) */
    s_fold_short();              /* 去掉 <30mm 的共线碎腿(任务点除外) */
    s_task_valid = 1;            /* 这张任务表交给 s_commit */

    printf("# route%d planned: %d targets -> %d waypoints, %d A* detour(s), worst deviation from reference %.0fmm\r\n",
           rt_id, rt_n, s_tn, astar_legs, dev_max);
    {
        uint8_t t;
        printf("# route%d task stops (%d):", rt_id, s_tn);
        for (t = 0; t < s_tn; t++)
        {
            if (s_ttask[t]) printf(" %d(%.0f,%.0f)", t, s_tx[t], s_ty[t]);
        }
        printf("\r\n");
    }
}
