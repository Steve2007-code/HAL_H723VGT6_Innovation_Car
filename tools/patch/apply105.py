# -*- coding: utf-8 -*-
"""apply105: 逐航点"到点朝向" —— 每个任务点到达后先由导航转到 s_r1_f 指定角度,
   转完才发任务事件(配合已有的 s_evt_wait / Nav_TaskEventTick)
   Nav.c:
     + static int16_t s_wf[NAV_WP_MAX]
     + Nav_RouteStart 里填充
     + s_wp_next() 里武装 Nav_SetDockYaw
"""
import os

p = os.path.join('HAL_H723VGT6_Innovation_Car', 'MDK-ARM', 'USER', 'src', 'Nav.c')
raw = open(p, 'rb').read()
crlf = b'\r\n' in raw
t = raw.replace(b'\r\n', b'\n').decode('gbk')


def rep(t, a, b, tag):
    if t.count(a) != 1:
        raise SystemExit('%s anchor=%d' % (tag, t.count(a)))
    return t.replace(a, b, 1)


# 1) 数组声明
if 's_wf[' not in t:
    t = rep(t, 'static uint8_t s_wtask[NAV_WP_MAX];',
            'static uint8_t s_wtask[NAV_WP_MAX];   /* 该航点是否任务点(停车) */\n'
            'static int16_t s_wf[NAV_WP_MAX];      /* 该航点的到点朝向(deg), 999=自动 */',
            'n1')

# 2) 填充: 在 s_wtask[i] 那一行之后
t = rep(t, '        s_wtask[i] = s_task_valid ? s_ttask[i] : 1;',
        '        s_wtask[i] = s_task_valid ? s_ttask[i] : 1;\n'
        '        /* \u9010\u822a\u70b9\u5230\u70b9\u671d\u5411: 999 = \u4e0d\u8f6c */\n'
        '        s_wf[i] = (rt_f && i < (int)rt_n && rt_f[i] != 999) ? (int16_t)rt_f[i] : (int16_t)999;',
        'n2')

# 3) s_wp_next 里武装 dock: 在 s_wpi++ 之后
t = rep(t, '    s_wpi++;\n    g_nav_wp_index = s_wpi;',
        '    s_wpi++;\n'
        '    g_nav_wp_index = s_wpi;\n'
        '    /* \u4e0b\u4e00\u4e2a\u822a\u70b9\u662f\u4efb\u52a1\u70b9\u4e14\u914d\u4e86\u671d\u5411 -> \u5230\u7ad9\u540e\u5148\u8f6c\u8f66\u5934 */\n'
        '    if (s_wpi < s_wpn && s_wtask[s_wpi] && s_wf[s_wpi] != 999)\n'
        '        Nav_SetDockYaw((float)s_wf[s_wpi]);',
        'n3')

open(p, 'wb').write(t.replace('\n', '\r\n').encode('gbk') if crlf else t.encode('gbk'))
print('Nav.c: 逐航点到点朝向')
