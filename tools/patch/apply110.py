# -*- coding: utf-8 -*-
"""apply110: 任务后不再"恢复旧路线", 改为显式重新规划到下一站(确定性, 不会卡死)
   Nav.c: 新增 Nav_PlanToStation(x, y) = Nav_PlanToMm + 把末航点标记为任务点
   Nav.h: 声明
   Task.c: 阶段2 结束后调用它去下一站; 站点顺序由 s_seq 维护
"""
import os

INC = os.path.join('HAL_H723VGT6_Innovation_Car', 'MDK-ARM', 'USER', 'inc')
SRC = os.path.join('HAL_H723VGT6_Innovation_Car', 'MDK-ARM', 'USER', 'src')


def load(p):
    raw = open(p, 'rb').read()
    return raw, b'\r\n' in raw


def save(p, t, crlf):
    if crlf:
        t = t.replace('\r\n', '\n').replace('\n', '\r\n')
    open(p, 'wb').write(t.encode('gbk'))


def rep(t, a, b, tag):
    if t.count(a) != 1:
        raise SystemExit('%s anchor=%d' % (tag, t.count(a)))
    return t.replace(a, b, 1)


# ---------------- Nav.c ----------------
p = os.path.join(SRC, 'Nav.c')
raw, crlf = load(p)
t = raw.replace(b'\r\n', b'\n').decode('gbk')
if 'Nav_PlanToStation' not in t:
    t = rep(t, 'uint8_t Nav_RouteBusy(void)  { return s_route_on; }',
            '/* \u4efb\u52a1\u540e\u91cd\u65b0\u89c4\u5212\u5230\u4e0b\u4e00\u7ad9: \u89c4\u5212 + \u672b\u822a\u70b9\u6807\u8bb0\u4e3a\u4efb\u52a1\u70b9 */\n'
            'uint8_t Nav_PlanToStation(float x_mm, float y_mm)\n'
            '{\n'
            '    if (!Nav_PlanToMm(x_mm, y_mm)) return 0;\n'
            '    if (s_wpn > 0u) s_wtask[s_wpn - 1u] = 1;   /* \u5230\u8fbe\u540e\u53d1\u4efb\u52a1\u4e8b\u4ef6 */\n'
            '    return 1;\n'
            '}\n'
            '\n'
            'uint8_t Nav_RouteBusy(void)  { return s_route_on; }',
            'n1')
    save(p, t, crlf)
    print('Nav.c: Nav_PlanToStation')

# ---------------- Nav.h ----------------
p = os.path.join(INC, 'Nav.h')
raw, crlf = load(p)
t = raw.replace(b'\r\n', b'\n').decode('gbk')
if 'Nav_PlanToStation' not in t:
    t = rep(t, 'uint8_t Nav_RouteBusy(void);',
            'uint8_t Nav_RouteBusy(void);\n'
            'uint8_t Nav_PlanToStation(float x_mm, float y_mm);   /* \u89c4\u5212\u5230\u4e0b\u4e00\u7ad9(\u672b\u822a\u70b9\u6807\u4e3a\u4efb\u52a1\u70b9) */',
            'h1')
    save(p, t, crlf)
    print('Nav.h: 声明')

# ---------------- Task.c ----------------
p = os.path.join(SRC, 'Task.c')
raw, crlf = load(p)
t = raw.replace(b'\r\n', b'\n').decode('gbk')

# 站点序列表(坐标), 按访问顺序: 2,3,4,5,6,7,8,9
NEW_RESUME = '''        Nav_ResumeAfterTask();   /* 清状态 + 回到 NAV_RUN */
        printf("#   [resume] state=%u wp=%u yaw=%.1f tgt=%.1f\\r\\n",
               (unsigned)g_nav_state, (unsigned)g_nav_wp_index,
               (double)(g_pose.yaw * 57.29578f),
               (double)(Nav_GetYawTarget() * 57.29578f));

        /* 确定性推进: 直接重新规划去"下一站", 不再依赖旧路线的内部状态 */
        {
            /* 站点坐标表(与 s_station_no 一致) */
            static const float sx[10] = { 2250.0f, 2250.0f, 2075.0f, 1200.0f, 1200.0f,
                                          375.0f, 1200.0f, 1200.0f,  375.0f, 2250.0f };
            static const float sy[10] = {  150.0f,  150.0f, 1225.0f, 2050.0f,  375.0f,
                                         1225.0f, 2050.0f,  375.0f, 1225.0f,  150.0f };
            uint8_t nxt = (s_n < 9u) ? (uint8_t)(s_n + 1u) : 0u;

            if (nxt >= 2u && nxt <= 9u)
            {
                if (Nav_PlanToStation(sx[nxt], sy[nxt]))
                    printf("#   -> 已规划到下一站 n=%u (%.0f,%.0f)\\r\\n",
                           (unsigned)nxt, (double)sx[nxt], (double)sy[nxt]);
                else
                    printf("#   !! 规划到 n=%u 失败\\r\\n", (unsigned)nxt);
            }
            else
            {
                printf("#   全部站点完成\\r\\n");
            }
        }'''

i = t.find('        Nav_ResumeAfterTask();')
if i < 0:
    raise SystemExit('resume call not found')
# 找到该语句块结束(下一个 printf done -> resume 之前)
j = t.find('        printf("# TASK n=%u done -> resume', i)
if j < 0:
    raise SystemExit('done print not found')
t = t[:i] + NEW_RESUME + '\n' + t[j:]
save(p, t, crlf)
print('Task.c: 任务后重新规划到下一站')
