/* 把 Task.c 里的任务码解析逻辑原样搬出来跑一遍，验证它到底能不能用 */
#include <stdio.h>
#include <string.h>

static char    s_code[16];
static unsigned char s_g[4][3];
static unsigned char s_ok;

static void Task_SetMissionCode(const char *s)
{
    unsigned i, k, grp = 0;
    if (s == NULL) return;
    while (*s == ' ') s++;
    strncpy(s_code, s, 15); s_code[15] = 0;
    for (i = 0; i < 15u; i++) if (s_code[i] == '\r' || s_code[i] == '\n') s_code[i] = 0;
    s_ok = 0;
    for (k = 0; k < 4u; k++) for (i = 0; i < 3u; i++) s_g[k][i] = 0;
    i = 0;
    while (s_code[i] && grp < 4u)
    {
        unsigned j;
        for (j = 0; j < 3u; j++)
        {
            if (s_code[i] < '0' || s_code[i] > '9') return;
            s_g[grp][j] = (unsigned char)(s_code[i] - '0'); i++;
        }
        grp++;
        if (grp < 4u)
        {
            if (s_code[i] != '+' && s_code[i] != '/' && s_code[i] != ',' && s_code[i] != '-') return;
            i++;
        }
    }
    s_ok = (grp == 4u) ? 1u : 0u;
}

static void show(const char *in)
{
    Task_SetMissionCode(in);
    printf("输入 %-20s -> ok=%u  ", in, s_ok);
    if (s_ok)
        printf("批1色%u%u%u 环%u%u%u | 批2色%u%u%u 环%u%u%u",
               s_g[0][0], s_g[0][1], s_g[0][2], s_g[1][0], s_g[1][1], s_g[1][2],
               s_g[2][0], s_g[2][1], s_g[2][2], s_g[3][0], s_g[3][1], s_g[3][2]);
    printf("\n");
}

int main(void)
{
    show("542+321+425+213");   /* 正常 */
    show("542+321+425+213\r"); /* 带回车 */
    show("542 321 425 213");   /* 空格分隔(不支持) */
    show("542+321");           /* 缺组 */
    show("542+321+425+21A");   /* 非法字符 */
    show("156+123+516+231");   /* 另一个任务码 */
    return 0;
}
