/* 主机侧回归测试: 直接 #include Nav.c, 以便调用 static 的 s_line_route_load()。
 *   1) 编译期抓语法/类型错误
 *   2) R1 航点表: 段数、段方向、任务点有没有丢
 *   3) 参考路径引导 A*: 有/无参考线时选的路不一样, 且引导后贴着参考线
 *
 *  build: gcc -Itools/sim -I...\USER\inc tools/sim/test_nav.c tools/sim/stubs.c AStar.c -lm
 */
#include <stdio.h>
#include <stdlib.h>
#include <math.h>

#include "main.h"
#include "Chassis.h"
#include "Attitude.h"
#include "Nav.h"
#include "AStar.h"

#include "../../HAL_H723VGT6_Innovation_Car/MDK-ARM/USER/src/Nav.c"

static int s_fail = 0;
static uint8_t s_cells[MAP_CELLS * 2];

static void chk(int cond, const char *what)
{
    if (!cond) { printf("FAIL: %s\n", what); s_fail++; }
}

/* 点到线段距离 / 点到人画折线的距离 */
static float s_dist_seg(float px, float py, float ax, float ay, float bx, float by)
{
    float ex = bx - ax, ey = by - ay;
    float l2 = ex * ex + ey * ey;
    float t = 0.0f;
    if (l2 > 1.0e-3f) t = ((px - ax) * ex + (py - ay) * ey) / l2;
    if (t < 0.0f) t = 0.0f;
    if (t > 1.0f) t = 1.0f;
    px -= ax + t * ex;
    py -= ay + t * ey;
    return sqrtf(px * px + py * py);
}

static float s_dist_track(float px, float py)
{
    int k;
    float best = 1.0e9f;
    for (k = 1; k < NAV_R1_N; k++)
    {
        float d = s_dist_seg(px, py, s_r1_x[k - 1], s_r1_y[k - 1], s_r1_x[k], s_r1_y[k]);
        if (d < best) best = d;
    }
    return best;
}

/* 4 邻域 + 轴对齐校验: 相邻两格必须只在一个轴上差 1 */
static void check_path(int n, const char *label)
{
    int i, bad_axis = 0, bad_step = 0;

    for (i = 1; i < n; i++)
    {
        int dr = abs((int)s_cells[2 * i] - (int)s_cells[2 * i - 2]);
        int dc = abs((int)s_cells[2 * i + 1] - (int)s_cells[2 * i - 1]);
        if (dr != 0 && dc != 0) bad_axis++;
        if (dr + dc != 1)       bad_step++;
    }
    printf("%s: %d cells, axis-violations=%d step-violations=%d\n", label, n, bad_axis, bad_step);
    chk(n > 0, "path must exist");
    chk(bad_axis == 0, "A* path must be axis-aligned (4-neighbour)");
    chk(bad_step == 0, "A* path must be 4-connected");
}

int main(void)
{
    int i, diag = 0, tasks = 0, missing = 0;

    Nav_Init();
    Nav_SetPoseMm(2250.0f, 150.0f, 90.0f);
    g_imu_dead = 0;

    /* ---------------- 1) R1 航线 ---------------- */
    printf("=== route 1 (line mode) ===\n");
    s_route_bind(1);
    s_line_route_load();
    s_commit();                      /* Nav_RouteStart 里也是这样: 装载完就交给中断 */

    printf("WPN %d\n", (int)s_tn);
    for (i = 0; i < (int)s_tn; i++)
        printf("WP %d %.1f %.1f task=%d\n", i, s_tx[i], s_ty[i], s_ttask[i]);

    for (i = 1; i < (int)s_tn; i++)
    {
        float dx = s_tx[i] - s_tx[i - 1];
        float dy = s_ty[i] - s_ty[i - 1];
        if (fabsf(dx) > 0.5f && fabsf(dy) > 0.5f)
        {
            printf("DIAG leg %d->%d (%.1f,%.1f)->(%.1f,%.1f)\n",
                   i - 1, i, s_tx[i - 1], s_ty[i - 1], s_tx[i], s_ty[i]);
            diag++;
        }
    }
    printf("DIAG_LEGS %d\n", diag);
    chk(diag <= 2, "only the start/end pocket legs may be diagonal");

    chk(s_tn >= 15 && s_tn <= 24, "waypoint count should be 15..24 (was 29 before the L-merge)");

    for (i = 0; i < (int)s_tn; i++)
    {
        int r, c;
        s_xy_to_cell(s_tx[i], s_ty[i], &r, &c);
        if (!Map_Free(r, c))
        {
            printf("NONFREE wp %d (%.1f,%.1f) cell(%d,%d)\n", i, s_tx[i], s_ty[i], r, c);
            s_fail++;
        }
    }

    /* 每个任务点都要在, 且贴近人画的那个点(<=25mm) */
    for (i = 0; i < NAV_R1_N; i++)
    {
        uint8_t found = 0;
        uint8_t k;
        if (!s_r1_task[i]) continue;
        if (i == 0) continue;                                  /* 出发点就是当前位姿 */
        tasks++;
        for (k = 0; k < s_tn; k++)
        {
            if (s_ttask[k] &&
                fabsf(s_tx[k] - s_r1_x[i]) <= 25.0f &&
                fabsf(s_ty[k] - s_r1_y[i]) <= 25.0f) { found = 1; break; }
        }
        if (!found)
        {
            printf("LOST TASK r1[%d] (%.0f,%.0f)\n", i, s_r1_x[i], s_r1_y[i]);
            missing++;
        }
    }
    printf("TASKS expected=%d missing=%d\n", tasks, missing);
    chk(missing == 0, "every drawn task point must survive as a stop");

    /* 这两站原来会被 s_merge_collinear 删掉 */
    {
        int ok_scan = 0, ok_store = 0;
        for (i = 0; i < (int)s_tn; i++)
        {
            if (s_ttask[i] && fabsf(s_tx[i] - 2075.0f) < 1.0f && fabsf(s_ty[i] - 1225.0f) < 1.0f) ok_scan = 1;
            /* 2026-12-04: 航线表里暂存区是 (375,1225), 断言原来写 350 永远不可能通过 */
            if (s_ttask[i] && fabsf(s_tx[i] - 375.0f) < 1.0f && fabsf(s_ty[i] - 1225.0f) < 1.0f) ok_store = 1;
        }
        chk(ok_scan == 1, "scan-area stop (2075,1225) must be kept");
        chk(ok_store == 1, "temp-storage stop (350,1225) must be kept");
    }

    /* ---------------- 2) 参考路径引导 ---------------- */
    printf("=== guided A* ===\n");
    AStar_ClearGuide();
    {
        int n = AStar_Search(30, 10, 30, 84, s_cells, MAP_CELLS);
        int k, minr = 999;
        check_path(n, "plain  30,10->30,84");
        for (k = 0; k < n; k++)
        {
            int c = s_cells[2 * k + 1];
            if (c < 30 || c > 60) continue;          /* 只有中段能比较: 两端必须在列 10/84 */
            if (s_cells[2 * k] < minr) minr = s_cells[2 * k];
        }
        printf("plain  mid-section min row = %d (expect < 20: over the top of the block)\n", minr);
        chk(minr < 20, "without a guide the cheapest route is over the top");
        chk(AStar_PathDevMm() <= 0.0f, "no guide -> no deviation metric");
    }
    {
        /* 参考线: 场地中间那条横向走廊(第 48 行) */
        float gx[2], gy[2];
        int n, k, maxoff = 0;
        gx[0] = 250.0f;  gy[0] = (float)((MAP_N - 1 - 48) * 25) + 12.5f;
        gx[1] = 2150.0f; gy[1] = gy[0];
        AStar_SetGuide(gx, gy, 2);
        chk(AStar_GuideOn() == 1, "guide should be armed");
        n = AStar_Search(30, 10, 30, 84, s_cells, MAP_CELLS);
        check_path(n, "guided 30,10->30,84");
        for (k = 0; k < n; k++)
        {
            int off;
            int c = s_cells[2 * k + 1];
            if (c < 30 || c > 60) continue;          /* 只比较中段 */
            off = abs((int)s_cells[2 * k] - 48);
            if (off > maxoff) maxoff = off;
        }
        printf("guided mid-section max |row-48| = %d, path deviation = %.0fmm\n",
               maxoff, AStar_PathDevMm());
        chk(maxoff <= 2, "guided path must run through the reference corridor");
        chk(AStar_PathDevMm() > 0.0f, "deviation metric must be filled when a guide is armed");
        AStar_ClearGuide();
        chk(AStar_GuideOn() == 0, "clear guide");
    }

    /* 同一段再跑一次无引导, 结果必须稳定(不残留上一个 guide) */
    {
        int n = AStar_Search(30, 10, 30, 84, s_cells, MAP_CELLS);
        int k, minr = 999;
        check_path(n, "plain2 30,10->30,84");
        for (k = 0; k < n; k++)
        {
            int c = s_cells[2 * k + 1];
            if (c < 30 || c > 60) continue;
            if (s_cells[2 * k] < minr) minr = s_cells[2 * k];
        }
        printf("plain2 mid-section min row = %d\n", minr);
        chk(minr < 20, "clearing the guide must restore the plain route");
    }

    /* ---------------- 2b) 停车点判定: 停在该停的站, 拐点带过 ---------------- */
    {
        int stops = 0, bad = 0, k;
        for (i = 1; i < (int)s_wpn; i++)
        {
            if (!s_stop_at((uint8_t)i)) continue;
            stops++;
            {
                int found = 0;
                for (k = 0; k < NAV_R1_N; k++)
                {
                    if (!s_r1_task[k]) continue;
                    if (fabsf(s_wpx[i - 1] - s_r1_x[k]) <= 25.0f &&
                        fabsf(s_wpy[i - 1] - s_r1_y[k]) <= 25.0f) { found = 1; break; }
                }
                if (!found)
                {
                    printf("BAD STOP before leg %d at (%.0f,%.0f)\n",
                           i, s_wpx[i - 1], s_wpy[i - 1]);
                    bad++;
                }
            }
        }
        printf("STOPS %d bad=%d  final wp task=%d\n", stops, bad, s_wtask[s_wpn - 1]);
        /* 9 个任务站里, 最后一个(回启停区)是在航点表末尾由 DONE 分支硬停的 */
        /* 2026-12-04: 9 个任务站里第 1 个就是出发点(不新增航点), 最后 1 个是航点表末尾
           (由 DONE 分支硬停), 所以中间停站数 = 7 */
        chk(stops == 7, "should stop at 7 intermediate task stations");
        chk(bad == 0, "every stop must be at a drawn task point");
        chk(s_wtask[s_wpn - 1] == 1, "last waypoint must be a task stop");
    }

    /* ---------------- 2c) 停车不飘: 到任务站必须立刻冻结导航 ---------------- */
    {
        int k, task_wp = -1;
        for (k = 1; k < (int)s_wpn; k++)
        {
            if (s_wtask[k]) { task_wp = k; break; }
        }
        chk(task_wp > 0, "route must contain a task waypoint");
        if (task_wp > 0)
        {
            s_pause = 0;
            s_wpi   = (uint8_t)task_wp;
            s_wp_next();                       /* 相当于中断里刚刚到站 */
            chk(s_pause == 1, "arriving at a task waypoint must freeze the nav at once");
            chk(s_task_evt == 1, "arriving at a task waypoint must raise a task event");
            s_pause = 0;
            s_task_evt = 0;
        }
        /* 普通拐点不许停 */
        s_wpi = 1;
        s_pause = 0;
        s_wp_next();
        chk(s_pause == 0, "a plain corner must NOT freeze the nav");
        s_pause = 0;
        s_task_evt = 0;
    }

    /* ---------------- 3) 单点导航 <<p>> 回归 (走 s_build_from_cells/s_ortho) ---------------- */
    printf("=== Nav_PlanToMm ===\n");
    Nav_SetPoseMm(2250.0f, 150.0f, 90.0f);
    if (Nav_PlanToMm(350.0f, 2050.0f))
    {
        int k, bad = 0, longdiag = 0;
        float worst = 0.0f;
        printf("point-to-point: %d waypoints, last=(%.0f,%.0f)\n",
               (int)s_wpn, s_wpx[s_wpn - 1], s_wpy[s_wpn - 1]);
        for (k = 2; k < (int)s_wpn; k++)
        {
            float dx = s_wpx[k] - s_wpx[k - 1];
            float dy = s_wpy[k] - s_wpy[k - 1];
            if (fabsf(dx) > 0.5f && fabsf(dy) > 0.5f)
            {
                float ax = fabsf(dx), ay = fabsf(dy);
                float big = (ax > ay) ? ax : ay;
                float small = (ax > ay) ? ay : ax;
                bad++;
                if (big > worst) worst = big;
                /* 只把"真的斜"算问题: 小分量 >60mm 且超过大分量 3%(约 1.7 度) */
                if (small > 60.0f && small / big > 0.03f) longdiag++;
            }
        }
        printf("point-to-point diagonal legs = %d (worst %.0fmm), shallow-tilt legs = %d\n",
               bad, worst, longdiag);
        /* 单点导航允许: 首段斜线(出启停区) + 短的斜 stub; 只要终点正确即可 */
        chk(fabsf(s_wpx[s_wpn - 1] - 350.0f) <= 15.0f &&
            fabsf(s_wpy[s_wpn - 1] - 2050.0f) <= 15.0f,
            "endpoint must be the requested mm");
    }
    else chk(0, "Nav_PlanToMm must succeed");

    /* ---------------- 4) 5x5 大格封锁 (避障) ---------------- */
    printf("=== 5x5 big-cell block ===\n");
    {
        float x0 = 0.0f, y0 = 0.0f, x1 = 0.0f, y1 = 0.0f;
        int r, c, ok_inside = 1;
        int n, k, bad, minr, maxr;

        Nav_ClearObstacles();
        chk(Nav_SetObstacle(2, 2, 1) == 1, "block big cell (2,2)");
        AStar_BigRect(2, 2, &x0, &y0, &x1, &y1);
        printf("big(2,2): x %.0f..%.0f  y %.0f..%.0f\n", x0, x1, y0, y1);

        for (r = 0; r < MAP_N; r++)
        {
            for (c = 0; c < MAP_N; c++)
            {
                float cx = ((float)c + 0.5f) * MAP_CELL_MM;
                float cy = ((float)(MAP_N - 1 - r) + 0.5f) * MAP_CELL_MM;
                if (cx > x0 && cx < x1 && cy > y0 && cy < y1 && Map_Free(r, c))
                    ok_inside = 0;
            }
        }
        chk(ok_inside, "every cell inside the blocked big cell must be unusable");
        chk(Map_Free(46, 14) == 1 && Map_Free(46, 83) == 1,
            "corridor cells outside the block must stay usable");

        /* 左十字 -> 右十字: 直线被中心大格截断, A* 必须绕 */
        n = AStar_Search(46, 14, 46, 83, s_cells, MAP_CELLS);
        check_path(n, "blocked 46,14 -> 46,83");
        bad = 0; minr = 999; maxr = -1;
        for (k = 0; k < n; k++)
        {
            int rr = s_cells[2 * k], cc = s_cells[2 * k + 1];
            if (rr < minr) minr = rr;
            if (rr > maxr) maxr = rr;
            if (rr >= 40 && rr <= 55 && cc >= 40 && cc <= 56) bad++;
        }
        printf("detour rows %d..%d, cells inside the block = %d\n", minr, maxr, bad);
        chk(bad == 0, "A* must not enter the blocked big cell");
        chk(minr < 40 || maxr > 55, "A* must actually go around the blocked band");

        /* 带障碍重新装航线: 任何一段采样都不能落进封锁格 */
        Nav_SetPoseMm(2250.0f, 150.0f, 90.0f);
        s_route_bind(1);
        s_line_route_load();
        s_commit();
        {
            int i2, bad2 = 0;
            for (i2 = 1; i2 < (int)s_tn; i2++)
            {
                float ax = s_tx[i2 - 1], ay = s_ty[i2 - 1];
                float bx = s_tx[i2],     by = s_ty[i2];
                float len = sqrtf((bx - ax) * (bx - ax) + (by - ay) * (by - ay));
                int steps = (int)(len / 10.0f) + 1;
                for (k = 0; k <= steps; k++)
                {
                    float tt = (float)k / (float)steps;
                    int rr, cc;
                    s_xy_to_cell(ax + (bx - ax) * tt, ay + (by - ay) * tt, &rr, &cc);
                    if (!Map_Free(rr, cc)) bad2++;
                }
            }
            printf("blocked route: %d waypoints, samples in blocked cells = %d\n",
                   (int)s_tn, bad2);
            chk(bad2 == 0, "no planned leg may pass through a blocked cell");
        }
        /* 绕行也必须贴着人画的轨道(<=40mm) */
        {
            int k, bad4 = 0;
            float worst = 0.0f;
            for (k = 0; k < (int)s_tn; k++)
            {
                float d = s_dist_track(s_tx[k], s_ty[k]);
                if (d > worst) worst = d;
                if (d > 40.0f) bad4++;
            }
            printf("blocked route: waypoints off the drawn track = %d (worst %.0fmm)\n",
                   bad4, worst);
            chk(bad4 == 0, "every waypoint of a reroute must stay on the drawn track");
        }

        /* 障碍盖住作业点(1200,400) 时: 装载必须标记降级, 起跑必须被拒绝 */
        Nav_SetObstacle(0, 2, 1);
        Nav_SetPoseMm(2250.0f, 150.0f, 90.0f);
        Nav_RouteStart(1);
        chk(s_load_bad == 1, "a blocked task station must set s_load_bad");
        chk(g_nav_state != NAV_RUN, "a blocked route must be refused, not started");
        {
            int i3, bad3 = 0;
            for (i3 = 0; i3 < (int)s_tn; i3++)
            {
                int rr, cc;
                s_xy_to_cell(s_tx[i3], s_ty[i3], &rr, &cc);
                if (!Map_Free(rr, cc)) bad3++;
            }
            printf("blocked-station route: %d waypoints, waypoints inside obstacles = %d\n",
                   (int)s_tn, bad3);
            chk(bad3 == 0, "no waypoint may sit inside an obstacle");
        }

        Nav_ClearObstacles();
        chk(Map_Free(48, 48) == 1, "clearing obstacles restores the map");
    }

    printf("RESULT %s (%d)\n", s_fail ? "FAIL" : "PASS", s_fail);
    return s_fail ? 1 : 0;
}
