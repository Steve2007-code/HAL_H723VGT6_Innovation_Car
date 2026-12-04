# -*- coding: utf-8 -*-
"""apply108: 导航支持"中途原地对准"(不结束路线)
   Nav.c:
     + static uint8_t s_mid_align
     + void Nav_AlignMid(float deg)  (中途对准入口)
     + NAV_ALIGN 完成时: 中途对准 -> NAV_RUN, 否则 NAV_DONE
   Nav.h: 声明
   Task.c: 阶段0 改调 Nav_AlignMid, 阶段0 不再冻结导航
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

# 1) 标志
if 's_mid_align' not in t:
    t = rep(t, 'static uint8_t s_dock_on  = 0;',
            'static uint8_t s_dock_on  = 0;\n'
            '/* 2026-12-04: 1 = 这次对准是"路线中途的到点朝向", 完成回 NAV_RUN 而不是 NAV_DONE */\n'
            'static uint8_t s_mid_align = 0;',
            'n1')

# 2) 对准完成分流
OLD = ('        if (fabsf(yaw_err) < 0.0087f)\n'
       '        {\n'
       '            s_turn_ms = 0;\n'
       '            Chassis_Hold();\n'
       '            g_nav_state = NAV_DONE;\n'
       '            return;\n'
       '        }')
NEW = ('        if (fabsf(yaw_err) < 0.0087f)\n'
       '        {\n'
       '            s_turn_ms = 0;\n'
       '            Chassis_Hold();\n'
       '            if (s_mid_align)\n'
       '            {\n'
       '                s_mid_align = 0;\n'
       '                g_nav_state = NAV_RUN;      /* 中途对准完成: 回路线推进 */\n'
       '            }\n'
       '            else\n'
       '            {\n'
       '                g_nav_state = NAV_DONE;     /* 路线终点对准 */\n'
       '            }\n'
       '            return;\n'
       '        }')
t = rep(t, OLD, NEW, 'n2')

# 3) 入口函数
if 'Nav_AlignMid' not in t:
    t = rep(t, 'void Nav_RotateTo(float deg)',
            '/* 2026-12-04: \u8def\u7ebf\u4e2d\u9014\u7684\u5230\u70b9\u671d\u5411: \u539f\u5730\u8f6c\u5230 deg, \u5b8c\u6210\u540e\u81ea\u52a8\u56de\u5230\u8def\u7ebf\u63a8\u8fdb(\u4e0d\u7ed3\u675f\u8def\u7ebf) */\n'
            'void Nav_AlignMid(float deg)\n'
            '{\n'
            '    s_mid_align = 1;\n'
            '    Nav_RotateTo(deg);\n'
            '}\n'
            '\n'
            'void Nav_RotateTo(float deg)',
            'n3')
save(p, t, crlf)
print('Nav.c: 中途对准')

# ---------------- Nav.h ----------------
p = os.path.join(INC, 'Nav.h')
raw, crlf = load(p)
t = raw.replace(b'\r\n', b'\n').decode('gbk')
if 'Nav_AlignMid' not in t:
    t = rep(t, 'void    Nav_RotateTo(float deg);',
            'void    Nav_RotateTo(float deg);\n'
            'void    Nav_AlignMid(float deg);    /* 路线中途到点朝向: 转完回到路线推进 */',
            'h1')
    save(p, t, crlf)
    print('Nav.h: 声明')

# ---------------- Task.c ----------------
p = os.path.join(SRC, 'Task.c')
raw, crlf = load(p)
t = raw.replace(b'\r\n', b'\n').decode('gbk')

# 阶段0: 去掉冻结, 改用 Nav_AlignMid
t = rep(t,
        '    Nav_HoldPause(1);      /* \u5148\u51bb\u7ed3\u5bfc\u822a: \u8f6c\u8f66\u5934\u671f\u95f4\u4e0d\u8bb8\u8dd1\u4e0b\u4e00\u6bb5 */\n'
        '    Nav_TaskBusy(1);       /* \u6291\u5236\u770b\u95e8\u72d7 */',
        '    Nav_TaskBusy(1);       /* \u6291\u5236\u770b\u95e8\u72d7(\u5bfc\u822a\u4fdd\u6301\u8fd0\u884c, \u8ba9\u5b83\u81ea\u5df1\u8f6c) */',
        'c1')

t = rep(t, '            s_tgt = s_face[n] * 0.0174532925f;\n            s_ph  = 1u;',
        '            s_tgt = s_face[n] * 0.0174532925f;\n'
        '            Nav_AlignMid(s_face[n]);   /* \u5bfc\u822a\u81ea\u5df1\u539f\u5730\u8f6c, \u5b8c\u6210\u81ea\u52a8\u56de NAV_RUN */\n'
        '            s_ph  = 1u;',
        'c2')
save(p, t, crlf)
print('Task.c: 改用 Nav_AlignMid')
