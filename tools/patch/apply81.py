# -*- coding: utf-8 -*-
"""apply81: 抑制 # ARM 刷屏
   - 加文件级 s_arm_print 标志
   - M 命令处理完置 1
   - 状态打印块只在该标志为 1 时打印一次
"""
import os

p = os.path.join('HAL_H723VGT6_Innovation_Car', 'MDK-ARM', 'USER', 'src', 'Debug.c')
raw = open(p, 'rb').read()
crlf = b'\r\n' in raw
t = raw.replace(b'\r\n', b'\n').decode('gbk')


def rep(a, b, tag):
    global t
    if t.count(a) != 1:
        raise SystemExit('%s anchor=%d' % (tag, t.count(a)))
    t = t.replace(a, b, 1)


# 1) 标志定义: 放在 s_help 之前
rep('static void s_help(void)',
    '/* 1 = 下一条状态帧打印成 # ARM ... (只在发 M 命令后打印, 避免 80ms 周期上报刷屏) */\n'
    'static uint8_t s_arm_print = 0;\n'
    '\n'
    'static void s_help(void)',
    'flag')

# 2) 打印块加门限
rep('        int32_t st[16];\n'
    '        if (Link_GetArmStat(st, 16))\n'
    '        {',
    '        int32_t st[16];\n'
    '        if (s_arm_print && Link_GetArmStat(st, 16))\n'
    '        {\n'
    '            s_arm_print = 0;',
    'gate')

open(p, 'wb').write(t.replace('\n', '\r\n').encode('gbk') if crlf else t.encode('gbk'))
print('Debug.c: s_arm_print 门限 + 标志')
