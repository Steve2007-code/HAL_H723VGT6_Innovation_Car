#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""第四刀: 按《对于避障.docx》实现 5x5 大格封锁避障。

思路(来自文档):
  场地按"3 条通道 + 2 条障碍带"切成 5x5 = 25 个大格, 分界线正好压在地图格边界上:
      X: 0 550 1000 1425 1875 2400     Y: 0 500 1000 1400 1850 2400
  固定四块障碍永远占 (1,1)(1,3)(3,1)(3,3)。新扫到的障碍只要落进某一大格,
  就把这一整格封成实体障碍(kind=6), 距离场/可规划表整张重建,
  于是 A* 绕开的是整块, 而不是像现在这样贴着障碍物边边蹭过去。
"""
import os

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
U = os.path.join(ROOT, "HAL_H723VGT6_Innovation_Car", "MDK-ARM", "USER")
PATCH = os.path.join(ROOT, "tools", "patch")


def read_gbk(path):
    raw = open(path, "rb").read()
    return raw.replace(b"\r\n", b"\n").decode("gbk"), (b"\r\n" in raw)


def write_gbk(path, text, crlf):
    if crlf:
        text = text.replace("\n", "\r\n")
    open(path, "wb").write(text.encode("gbk"))


def backup(path, tag):
    d = os.path.join(PATCH, "orig4")
    os.makedirs(d, exist_ok=True)
    dst = os.path.join(d, tag)
    if not os.path.exists(dst):
        open(dst, "wb").write(open(path, "rb").read())


def sub(t, old, new, tag, n=1):
    if t.count(old) != n:
        raise SystemExit("ANCHOR %s: %d hits (want %d)" % (tag, t.count(old), n))
    return t.replace(old, new, n)


# ============================ AStar.h ============================
p = os.path.join(U, "inc", "AStar.h")
backup(p, "AStar.h")
t, crlf = read_gbk(p)

API = u"""
/* ---- 5x5 大格封锁 (2026-11-30) ----
   场地按"3 条通道 + 2 条障碍带"切成 5x5 = 25 个大格, 分界线正好压在地图格边界上:
     X: 0 550 1000 1425 1875 2400        Y: 0 500 1000 1400 1850 2400
   固定四块障碍占 (1,1)(1,3)(3,1)(3,3)。新扫到的障碍只要落进某一大格,
   就把这一整格标成 kind=6(实体), 让 A* 绕开整块, 而不是贴着障碍物边边蹭。
   i: 0=最下(y 小) .. 4=最上      j: 0=最左(x 小) .. 4=最右
   注意: 只改了 s_big_block 掩码, 真正生效要重新 Map_Init() (Nav_SetObstacle 里做)。 */
#define BIG_N   5
uint8_t AStar_SetBigBlock(int i, int j, uint8_t on);   /* 1=成功 0=越界 */
uint8_t AStar_GetBigBlock(int i, int j);
void    AStar_ClearBigBlock(void);
void    AStar_BigRect(int i, int j, float *x0, float *y0, float *x1, float *y1);

#endif
"""
t = sub(t, "\n#endif\n", API, "astar.h-big")
write_gbk(p, t, crlf)
print("AStar.h  ok")

# ============================ AStar.c ============================
p = os.path.join(U, "src", "AStar.c")
backup(p, "AStar.c")
t, crlf = read_gbk(p)

# 1) 掩码表 + 分界坐标, 放在 IDX 宏后面
DECL = u"""#define IDX(r, c)   ((r) * MAP_N + (c))

/* 5x5 大格分界线(世界 mm), 与 MAP_DATA 里四块障碍的边界严格对齐 */
static const uint16_t s_big_x[BIG_N + 1] = { 0u, 550u, 1000u, 1425u, 1875u, 2400u };
static const uint16_t s_big_y[BIG_N + 1] = { 0u, 500u, 1000u, 1400u, 1850u, 2400u };
static uint8_t        s_big_block[BIG_N][BIG_N];
"""
t = sub(t, "#define IDX(r, c)   ((r) * MAP_N + (c))\n", DECL, "astar.c-decl")

# 2) Map_Init: 把封锁的大格涂成 kind=6 (必须在距离场/可规划表之前)
APPLY = u"""    /* 5x5 大格封锁 -> kind=6(实体). 必须放在距离场/可规划表之前算,
       这样整块都参与离墙膨胀, A* 不会贴着障碍物边边蹭过去。 */
    {
        int bi, bj;
        for (bi = 0; bi < BIG_N; bi++)
        {
            for (bj = 0; bj < BIG_N; bj++)
            {
                int c0, c1, r0, r1;
                if (!s_big_block[bi][bj]) continue;
                c0 = (int)((float)s_big_x[bj] / MAP_CELL_MM);
                c1 = (int)((float)s_big_x[bj + 1] / MAP_CELL_MM);
                r0 = MAP_N - (int)((float)s_big_y[bi + 1] / MAP_CELL_MM);
                r1 = MAP_N - (int)((float)s_big_y[bi] / MAP_CELL_MM);
                for (r = r0; r < r1; r++)
                {
                    for (c = c0; c < c1; c++)
                    {
                        s_kind[IDX(r, c)] = 6;
                    }
                }
            }
        }
    }

    /* 多源 BFS */"""
t = sub(t, "\n    /* 多源 BFS */", "\n" + APPLY, "astar.c-apply")

# 3) kind=6 也不能规划
t = sub(t,
        "            if (k == 1 || k == 3 || k == 4 || k == 5) continue;",
        "            if (k == 1 || k == 3 || k == 4 || k == 5 || k == 6) continue;",
        "astar.c-free")

# 4) 对外接口 (放在 AStar_PathDevMm 后面)
FUNCS = u"""float AStar_PathDevMm(void) { return s_path_dev_mm; }
"""
FUNCS_NEW = u"""float AStar_PathDevMm(void) { return s_path_dev_mm; }

uint8_t AStar_SetBigBlock(int i, int j, uint8_t on)
{
    if (i < 0 || i >= BIG_N || j < 0 || j >= BIG_N) return 0;
    s_big_block[i][j] = on ? 1u : 0u;
    return 1;
}

uint8_t AStar_GetBigBlock(int i, int j)
{
    if (i < 0 || i >= BIG_N || j < 0 || j >= BIG_N) return 0;
    return s_big_block[i][j];
}

void AStar_ClearBigBlock(void)
{
    memset(s_big_block, 0, sizeof(s_big_block));
}

void AStar_BigRect(int i, int j, float *x0, float *y0, float *x1, float *y1)
{
    if (i < 0 || i >= BIG_N || j < 0 || j >= BIG_N) return;
    if (x0) *x0 = (float)s_big_x[j];
    if (x1) *x1 = (float)s_big_x[j + 1];
    if (y0) *y0 = (float)s_big_y[i];
    if (y1) *y1 = (float)s_big_y[i + 1];
}
"""
t = sub(t, FUNCS, FUNCS_NEW, "astar.c-funcs")
write_gbk(p, t, crlf)
print("AStar.c  ok")

# ============================ Nav.h ============================
p = os.path.join(U, "inc", "Nav.h")
backup(p, "Nav.h")
t, crlf = read_gbk(p)
NAV_API = u"""
/* 5x5 大格障碍封锁 (2026-11-30): 详细分界见 AStar.h 的 BIG_N 注释。
   调用后地图整张重建(距离场/可规划表), 正在跑图会先把车停住。 */
uint8_t Nav_SetObstacle(uint8_t i, uint8_t j, uint8_t on);
void    Nav_ClearObstacles(void);
void    Nav_PrintObstacles(void);

#endif
"""
t = sub(t, "\n#endif\n", NAV_API, "nav.h-api")
write_gbk(p, t, crlf)
print("Nav.h    ok")

# ============================ Nav.c ============================
p = os.path.join(U, "src", "Nav.c")
backup(p, "Nav.c")
t, crlf = read_gbk(p)

NAVFUN = u"""/* ---------------- 5x5 大格障碍封锁 (2026-11-30) ----------------
   视觉/上位机扫到障碍物落在哪个大格, 就把那一整块封掉:
   地图重建 -> 下一次 <<R>> 规划时 A* 绕开整块。
   正在跑图时收到新障碍物会先停车: 已经装好的航点表里没有这个障碍。 */
uint8_t Nav_SetObstacle(uint8_t i, uint8_t j, uint8_t on)
{
    float x0 = 0.0f, y0 = 0.0f, x1 = 0.0f, y1 = 0.0f;

    if (!AStar_SetBigBlock((int)i, (int)j, on)) return 0;
    Map_Init();
    AStar_BigRect((int)i, (int)j, &x0, &y0, &x1, &y1);

    if (s_route_on)
    {
        s_route_on = 0;
        s_route_mode_restore();
        g_force_strafe = 0;
        Nav_Stop();
        printf("# obstacle: route STOPPED (waypoint table is stale) -> re-send <<R 1>>\\r\\n");
    }
    printf("# obstacle %s big[%d][%d]  x=%.0f..%.0f  y=%.0f..%.0f\\r\\n",
           on ? "BLOCK" : "clear", (int)i, (int)j, x0, x1, y0, y1);
    return 1;
}

void Nav_ClearObstacles(void)
{
    AStar_ClearBigBlock();
    Map_Init();
    if (s_route_on)
    {
        s_route_on = 0;
        s_route_mode_restore();
        g_force_strafe = 0;
        Nav_Stop();
        printf("# obstacle: route STOPPED -> re-send <<R 1>>\\r\\n");
    }
    printf("# obstacles cleared\\r\\n");
}

/* 打印 5x5 封锁表: 1 = 固定障碍, 2 = 本次封锁, 0 = 可走 */
void Nav_PrintObstacles(void)
{
    int i, j;

    printf("# 5x5 big cells (i=0 bottom .. 4 top, j=0 left .. 4 right)\\r\\n");
    for (i = BIG_N - 1; i >= 0; i--)
    {
        printf("#   ");
        for (j = 0; j < BIG_N; j++)
        {
            float x0 = 0.0f, y0 = 0.0f, x1 = 0.0f, y1 = 0.0f;
            int rc, cc;
            char ch;

            if (AStar_GetBigBlock(i, j))
            {
                ch = '2';
            }
            else
            {
                AStar_BigRect(i, j, &x0, &y0, &x1, &y1);
                rc = MAP_N - (int)(((y0 + y1) * 0.5f) / MAP_CELL_MM);
                cc = (int)(((x0 + x1) * 0.5f) / MAP_CELL_MM);
                ch = (Map_Kind(rc, cc) == 1) ? '1' : '0';
            }
            printf("%c", ch);
        }
        printf("   i=%d\\r\\n", i);
    }
}

uint8_t Nav_PlanToZone(uint8_t kind, uint8_t idx)"""
t = sub(t, "uint8_t Nav_PlanToZone(uint8_t kind, uint8_t idx)", NAVFUN, "nav.c-funcs")
write_gbk(p, t, crlf)
print("Nav.c    ok")

# ============================ Debug.c ============================
p = os.path.join(U, "src", "Debug.c")
backup(p, "Debug.c")
t, crlf = read_gbk(p)

t = sub(t,
        "    case 'D': case 'S': case 'M': case 'X': case 'I':",
        "    case 'D': case 'S': case 'M': case 'X': case 'I': case 'O':",
        "dbg.frame")

CASE = u"""    case 'O':
    {
        int i, j, on = 1;
        char *q = p;

        while (*q == ' ' || *q == ',') q++;
        if (*q == 0)                       /* <<O>>   只看当前 5x5 封锁表 */
        {
            Nav_PrintObstacles();
            break;
        }
        if (*q == 'c' || *q == 'C')        /* <<O c>>  全部解除 */
        {
            Nav_ClearObstacles();
            break;
        }
        i = s_atoi(&p);
        j = s_atoi(&p);
        {
            char *q2 = p;
            while (*q2 == ' ' || *q2 == ',') q2++;
            if (*q2 == '-' || (*q2 >= '0' && *q2 <= '9')) on = (s_atoi(&p) != 0);
        }
        if (!Nav_SetObstacle((uint8_t)i, (uint8_t)j, (uint8_t)(on ? 1 : 0)))
            printf("# O: i,j must be 0..4  (i=0 bottom..4 top, j=0 left..4 right)\\r\\n");
        break;
    }

    case 't':"""
t = sub(t, "    case 't':", CASE, "dbg.case")

HELP = u"""    printf(" ---- 5x5 big cell obstacle ----\\r\\n");
    printf(" O i j [0]          block / clear big cell (i=0 bottom..4 top, j=0 left..4 right)\\r\\n");
    printf(" O                  show 5x5 mask;     O c = clear all\\r\\n");
    printf("------------------------------------------\\r\\n");"""
t = sub(t, '    printf("------------------------------------------\\r\\n");', HELP, "dbg.help")

write_gbk(p, t, crlf)
print("Debug.c  ok")
