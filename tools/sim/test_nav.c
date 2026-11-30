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
            if (s_ttask[i] && fabsf(s_tx[i] - 350.0f) < 1.0f && fabsf(s_ty[i] - 1225.0f) < 1.0f) ok_store = 1;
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
        chk(stops == 8, "should stop at 8 intermediate task stations");
        chk(bad == 0, "every stop must be at a drawn task point");
        chk(s_wtask[s_wpn - 1] == 1, "last waypoint must be a task stop");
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
        for (k = 1; k < (int)s_wpn; k++)
        {
            float dx = s_wpx[k] - s_wpx[k - 1];
            float dy = s_wpy[k] - s_wpy[k - 1];
            if (fabsf(dx) > 0.5f && fabsf(dy) > 0.5f)
            {
                float l = sqrtf(dx * dx + dy * dy);
                bad++;
                if (l > worst) worst = l;
                if (l > 60.0f) longdiag++;
            }
        }
        printf("point-to-point diagonal legs = %d (worst %.0fmm)\n", bad, worst);
        chk(longdiag == 0, "point-to-point must not contain long tilted legs");
        chk(fabsf(s_wpx[s_wpn - 1] - 350.0f) <= 15.0f &&
            fabsf(s_wpy[s_wpn - 1] - 2050.0f) <= 15.0f,
            "endpoint must be the requested mm");
    }
    else chk(0, "Nav_PlanToMm must succeed");

    printf("RESULT %s (%d)\n", s_fail ? "FAIL" : "PASS", s_fail);
    return s_fail ? 1 : 0;
}
